"""
Coordinate-based goal sending for the Yutong chassis.

The chassis docs explicitly cover only POI-name navigation via the /poi
service, but the rosbridge-style protocol also accepts standard
move_base_simple goals. The topic and message-type constants are at the
top of this file so you can swap them when the professor confirms the
correct values for the Yutong build.

Status codes published on /navi_status:
    600 waiting, 601 running, 602 cancelled, 603 success, 604 failed.
"""

from __future__ import annotations

import asyncio
import logging
import math
import time
from dataclasses import dataclass
from typing import Optional

from moonknight.robot_client import (
    MOVE_BASE_CANCEL_TOPIC,
    NAVI_STATUS_TOPIC,
    NAV_STATUS_CANCELLED,
    NAV_STATUS_FAILED,
    NAV_STATUS_RUNNING,
    NAV_STATUS_SUCCESS,
    NAV_STATUS_WAITING,
    RobotClient,
)

logger = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Constants -- swap these once the chassis-specific values are confirmed.
# ---------------------------------------------------------------------------

GOAL_TOPIC = "/move_base_simple/goal"
GOAL_TYPE = "geometry_msgs/PoseStamped"

CANCEL_TYPE = "actionlib_msgs/GoalID"


# ---------------------------------------------------------------------------
# Data
# ---------------------------------------------------------------------------


@dataclass
class Goal:
    """A 2D navigation goal in the map frame. Theta is in radians."""

    x: float
    y: float
    theta: float = 0.0


def euler_yaw_to_quaternion(yaw: float) -> dict:
    """
    Convert a yaw-only rotation to a quaternion {x, y, z, w}.

    Robot is on flat ground, so roll and pitch are zero -- the formula
    simplifies dramatically.
    """
    return {
        "x": 0.0,
        "y": 0.0,
        "z": math.sin(yaw / 2.0),
        "w": math.cos(yaw / 2.0),
    }


# ---------------------------------------------------------------------------
# Navigator
# ---------------------------------------------------------------------------


class CoordinateNavigator:
    """
    Send Cartesian navigation goals and (optionally) await their completion.

    Subscribes to /navi_status during initialize() so that send_goal_and_wait()
    can resolve as soon as a terminal status is reported by the chassis.
    """

    def __init__(self, client: RobotClient) -> None:
        self._client = client
        self._latest_status: Optional[int] = None
        self._status_event = asyncio.Event()
        self._initialized = False

    async def initialize(self) -> None:
        """Advertise the goal/cancel topics and subscribe to nav status."""
        if self._initialized:
            return
        await self._client.advertise(GOAL_TOPIC, GOAL_TYPE)
        await self._client.advertise(MOVE_BASE_CANCEL_TOPIC, CANCEL_TYPE)
        await self._client.subscribe(NAVI_STATUS_TOPIC, self._on_status)
        self._initialized = True

    def _on_status(self, msg: dict) -> None:
        # The chassis publishes either a bare integer or a wrapped object;
        # accept both.
        status = msg.get("status") if isinstance(msg, dict) else None
        if status is None and isinstance(msg, dict):
            status = msg.get("data")
        if status is None:
            return
        try:
            self._latest_status = int(status)
        except (TypeError, ValueError):
            return
        self._status_event.set()

    @property
    def latest_status(self) -> Optional[int]:
        return self._latest_status

    def _build_goal_msg(self, goal: Goal) -> dict:
        # PoseStamped with the map frame. Timestamp is best-effort -- some
        # rosbridge bridges accept 0/0 here, others require a real stamp.
        now = time.time()
        secs = int(now)
        nsecs = int((now - secs) * 1e9)
        return {
            "header": {
                "seq": 0,
                "stamp": {"secs": secs, "nsecs": nsecs},
                "frame_id": "map",
            },
            "pose": {
                "position": {"x": float(goal.x), "y": float(goal.y), "z": 0.0},
                "orientation": euler_yaw_to_quaternion(goal.theta),
            },
        }

    async def send_goal(self, goal: Goal) -> None:
        """Fire-and-forget goal send. Does not wait for completion."""
        if not self._initialized:
            await self.initialize()
        # Reset the status state so a stale terminal status isn't picked up by
        # a subsequent send_goal_and_wait().
        self._latest_status = None
        self._status_event.clear()
        msg = self._build_goal_msg(goal)
        await self._client.publish(GOAL_TOPIC, msg)
        logger.info("Sent goal x=%.3f y=%.3f theta=%.3f", goal.x, goal.y, goal.theta)

    async def send_goal_and_wait(
        self,
        goal: Goal,
        *,
        timeout: Optional[float] = None,
    ) -> int:
        """
        Send `goal` and await a terminal /navi_status. Returns the final status code.

        Terminal codes: 602 (cancelled), 603 (success), 604 (failed).
        Non-terminal: 600 (waiting), 601 (running) -- we keep waiting.

        Raises asyncio.TimeoutError on timeout.
        """
        await self.send_goal(goal)
        terminal = {NAV_STATUS_CANCELLED, NAV_STATUS_SUCCESS, NAV_STATUS_FAILED}
        deadline = None if timeout is None else asyncio.get_running_loop().time() + timeout

        while True:
            self._status_event.clear()
            remaining = None
            if deadline is not None:
                remaining = deadline - asyncio.get_running_loop().time()
                if remaining <= 0:
                    raise asyncio.TimeoutError("Navigation timed out")
            try:
                await asyncio.wait_for(self._status_event.wait(), timeout=remaining)
            except asyncio.TimeoutError:
                raise

            status = self._latest_status
            logger.debug("nav status=%s", status)
            if status in terminal:
                return status
            # 600/601 are non-terminal -- keep looping for the next status update.

    async def cancel(self) -> None:
        """Cancel the current navigation goal (best-effort)."""
        if not self._initialized:
            await self.initialize()
        # GoalID with empty id cancels the active goal in standard move_base.
        await self._client.publish(MOVE_BASE_CANCEL_TOPIC, {"stamp": {"secs": 0, "nsecs": 0}, "id": ""})
        logger.info("Cancel sent")
