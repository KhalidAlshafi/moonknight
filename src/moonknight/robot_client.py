"""
Async WebSocket client for the Yutong service-robot chassis.

The chassis speaks a JSON protocol modeled on rosbridge:
    op ∈ {subscribe, unsubscribe, publish, advertise, unadvertise,
          call_service, service_response, fragment}

This module provides three layers:

* RobotClient            -- protocol primitives, fragment reassembly,
                            auto-reconnect with state restoration,
                            service correlation, topic dispatch.
* RobotTeleopController  -- safe teleop with a 0.4s keep-alive loop and
                            exactly-once zero-velocity on stop.
* RobotStateMonitor      -- pre-built subscriber for /robot_pose and
                            /robot_status.

Important chassis quirks this code accommodates:

* A single velocity command is held by the chassis for ~0.6s, so the
  teleop loop must republish at < 0.6s intervals to maintain motion.
* Sending continuous zero-velocity commands puts the chassis into a
  manual-override lockout. We send exactly ONE zero-velocity on stop.
* /map data arrives base64-PNG-encoded and may be fragmented across
  multiple `op: fragment` packets that must be reassembled by id.
* /laser_data is in the robot frame, not the map frame.
* Navigation status codes:
      600 waiting, 601 running, 602 cancelled,
      603 success, 604 failed.
"""

from __future__ import annotations

import asyncio
import json
import logging
import uuid
from dataclasses import dataclass, field
from typing import Any, Awaitable, Callable, Optional

import websockets
from websockets.exceptions import ConnectionClosed

logger = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Protocol constants
# ---------------------------------------------------------------------------

CMD_VEL_TOPIC = "/cmd_vel_mux/input/teleop"
CMD_VEL_TYPE = "geometry_msgs/Twist"

ROBOT_POSE_TOPIC = "/robot_pose"
ROBOT_STATUS_TOPIC = "/robot_status"
LASER_TOPIC = "/laser_data"
MAP_TOPIC = "/map"
NAVI_STATUS_TOPIC = "/navi_status"

MOVE_BASE_CANCEL_TOPIC = "/move_base/cancel"
POI_SERVICE = "/poi"

# Nav status codes from the chassis.
NAV_STATUS_WAITING = 600
NAV_STATUS_RUNNING = 601
NAV_STATUS_CANCELLED = 602
NAV_STATUS_SUCCESS = 603
NAV_STATUS_FAILED = 604

# Teleop timing. The chassis holds a velocity command for ~0.6s; we republish
# at 0.4s to maintain a comfortable safety margin.
TELEOP_KEEPALIVE_INTERVAL = 0.4


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------


@dataclass
class _PendingFragments:
    """Accumulator for a fragmented message keyed by `id`."""

    total: int
    parts: dict[int, str] = field(default_factory=dict)

    def add(self, num: int, data: str) -> Optional[str]:
        """Add a fragment; return the reassembled payload when complete."""
        self.parts[num] = data
        if len(self.parts) == self.total:
            return "".join(self.parts[i] for i in sorted(self.parts))
        return None


# ---------------------------------------------------------------------------
# RobotClient
# ---------------------------------------------------------------------------


class RobotClient:
    """
    Low-level async WebSocket client for the Yutong chassis.

    Handles:
      * connect / auto-reconnect with exponential backoff
      * state restoration after reconnect (re-advertise, re-subscribe)
      * fragment reassembly for large messages (e.g. /map)
      * topic callback dispatch
      * service-call request/response correlation via Futures

    Typical usage:

        client = RobotClient("ws://192.168.1.100:9090")
        await client.connect()
        await client.subscribe("/robot_pose", on_pose)
        ...
        await client.close()
    """

    def __init__(
        self,
        url: str,
        *,
        reconnect: bool = True,
        max_reconnect_delay: float = 30.0,
    ) -> None:
        self._url = url
        self._reconnect = reconnect
        self._max_reconnect_delay = max_reconnect_delay

        self._ws: Optional[websockets.WebSocketClientProtocol] = None
        self._listen_task: Optional[asyncio.Task[None]] = None
        self._connected_event = asyncio.Event()
        self._closing = False

        # Subscriptions: topic -> list of callbacks.
        self._subscriptions: dict[str, list[Callable[[dict], Awaitable[None] | None]]] = {}
        # Topics we have advertised: topic -> message type.
        self._advertised: dict[str, str] = {}
        # Pending service calls: id -> Future for the response.
        self._pending_services: dict[str, asyncio.Future[dict]] = {}
        # Fragment accumulators: id -> _PendingFragments.
        self._fragments: dict[str, _PendingFragments] = {}

    # -- connection lifecycle -------------------------------------------------

    async def connect(self) -> None:
        """Connect to the chassis and start the listen loop."""
        self._closing = False
        await self._connect_once()
        # Keep a reference to the listen task to prevent it being GC'd while running.
        self._listen_task = asyncio.create_task(self._run(), name="robot-client-listen")

    async def _connect_once(self) -> None:
        logger.info("Connecting to %s", self._url)
        self._ws = await websockets.connect(self._url, max_size=None, ping_interval=20)
        self._connected_event.set()
        logger.info("Connected to %s", self._url)

    async def _run(self) -> None:
        """Main listen loop with auto-reconnect."""
        backoff = 1.0
        while not self._closing:
            try:
                if self._ws is None:
                    await self._connect_once()
                    await self._restore_state()
                    backoff = 1.0
                async for raw in self._ws:
                    await self._handle_message(raw)
            except ConnectionClosed:
                logger.warning("Connection closed")
            except Exception:
                logger.exception("Listen loop error")
            finally:
                self._connected_event.clear()
                self._ws = None

            if self._closing or not self._reconnect:
                break

            logger.info("Reconnecting in %.1fs", backoff)
            try:
                await asyncio.sleep(backoff)
            except asyncio.CancelledError:
                break
            backoff = min(backoff * 2, self._max_reconnect_delay)

    async def _restore_state(self) -> None:
        """Re-advertise topics and re-subscribe after a reconnect."""
        for topic, msg_type in self._advertised.items():
            await self._send({"op": "advertise", "topic": topic, "type": msg_type})
        for topic in self._subscriptions:
            await self._send({"op": "subscribe", "topic": topic})

    async def close(self) -> None:
        """Close the connection cleanly."""
        self._closing = True
        if self._ws is not None:
            try:
                await self._ws.close()
            except Exception:
                logger.debug("Error closing websocket", exc_info=True)
        if self._listen_task is not None:
            self._listen_task.cancel()
            try:
                await self._listen_task
            except (asyncio.CancelledError, Exception):
                pass
            self._listen_task = None
        # Fail any in-flight service calls so awaiters don't hang.
        for fut in self._pending_services.values():
            if not fut.done():
                fut.set_exception(ConnectionError("Client closed"))
        self._pending_services.clear()

    async def wait_connected(self, timeout: Optional[float] = None) -> None:
        """Wait until the WebSocket is connected (or timeout)."""
        await asyncio.wait_for(self._connected_event.wait(), timeout=timeout)

    # -- low-level send -------------------------------------------------------

    async def _send(self, msg: dict) -> None:
        if self._ws is None:
            raise ConnectionError("Not connected")
        await self._ws.send(json.dumps(msg))

    # -- message handling -----------------------------------------------------

    async def _handle_message(self, raw: str | bytes) -> None:
        try:
            msg = json.loads(raw)
        except (ValueError, TypeError):
            logger.warning("Dropping non-JSON message: %r", raw[:200])
            return

        op = msg.get("op")
        if op == "fragment":
            await self._handle_fragment(msg)
        elif op == "publish":
            await self._dispatch_publish(msg)
        elif op == "service_response":
            self._handle_service_response(msg)
        else:
            logger.debug("Unhandled op=%r: %s", op, msg)

    async def _handle_fragment(self, msg: dict) -> None:
        """Reassemble a fragmented message and re-dispatch it."""
        frag_id = msg.get("id")
        total = msg.get("total")
        num = msg.get("num")
        data = msg.get("data", "")

        # Defensive: any of these missing means we can't reassemble.
        if frag_id is None or total is None or num is None:
            logger.warning("Dropping malformed fragment: %s", msg)
            return

        acc = self._fragments.get(frag_id)
        if acc is None:
            acc = _PendingFragments(total=total)
            self._fragments[frag_id] = acc

        completed = acc.add(num, data)
        if completed is None:
            return  # still waiting for more parts

        # Use sentinel-aware pop -- never assume the key is still present, since
        # a duplicate final fragment could race here.
        self._fragments.pop(frag_id, None)
        try:
            inner = json.loads(completed)
        except ValueError:
            logger.exception("Reassembled fragment was not valid JSON")
            return
        await self._handle_message(json.dumps(inner))

    async def _dispatch_publish(self, msg: dict) -> None:
        topic = msg.get("topic")
        if topic is None:
            return
        callbacks = self._subscriptions.get(topic, [])
        for cb in callbacks:
            try:
                result = cb(msg.get("msg", {}))
                if asyncio.iscoroutine(result):
                    await result
            except Exception:
                logger.exception("Error in callback for topic %s", topic)

    def _handle_service_response(self, msg: dict) -> None:
        sid = msg.get("id")
        if sid is None:
            return
        fut = self._pending_services.pop(sid, None)
        if fut is None or fut.done():
            return
        fut.set_result(msg)

    # -- public protocol API --------------------------------------------------

    async def advertise(self, topic: str, msg_type: str) -> None:
        """Advertise a topic. Idempotent: re-advertising the same topic is a no-op."""
        if self._advertised.get(topic) == msg_type:
            return
        self._advertised[topic] = msg_type
        await self._send({"op": "advertise", "topic": topic, "type": msg_type})

    async def publish(self, topic: str, msg: dict) -> None:
        """Publish a message on `topic`. Caller is responsible for prior advertise()."""
        await self._send({"op": "publish", "topic": topic, "msg": msg})

    async def subscribe(
        self,
        topic: str,
        callback: Callable[[dict], Awaitable[None] | None],
    ) -> None:
        """Subscribe to `topic` and invoke `callback(msg)` for each publish."""
        first = topic not in self._subscriptions
        self._subscriptions.setdefault(topic, []).append(callback)
        if first:
            await self._send({"op": "subscribe", "topic": topic})

    def on_topic(
        self, topic: str
    ) -> Callable[[Callable[[dict], Awaitable[None] | None]], Callable[[dict], Awaitable[None] | None]]:
        """Decorator form of subscribe(). Note: the subscribe is scheduled via create_task."""

        def decorator(fn: Callable[[dict], Awaitable[None] | None]) -> Callable[[dict], Awaitable[None] | None]:
            asyncio.create_task(self.subscribe(topic, fn))
            return fn

        return decorator

    async def unsubscribe(self, topic: str) -> None:
        self._subscriptions.pop(topic, None)
        await self._send({"op": "unsubscribe", "topic": topic})

    async def call_service(
        self,
        service: str,
        args: Optional[dict] = None,
        *,
        timeout: Optional[float] = 10.0,
    ) -> dict:
        """
        Call `service` with `args` and return the response message.

        The returned dict is the full service_response, including 'values'.
        """
        sid = uuid.uuid4().hex
        fut: asyncio.Future[dict] = asyncio.get_running_loop().create_future()
        self._pending_services[sid] = fut

        await self._send({
            "op": "call_service",
            "id": sid,
            "service": service,
            "args": args or {},
        })

        try:
            return await asyncio.wait_for(fut, timeout=timeout)
        except asyncio.TimeoutError:
            self._pending_services.pop(sid, None)
            raise


# ---------------------------------------------------------------------------
# RobotTeleopController
# ---------------------------------------------------------------------------


class RobotTeleopController:
    """
    Safe teleop wrapper around RobotClient.

    Maintains motion by republishing the current velocity command every
    TELEOP_KEEPALIVE_INTERVAL seconds, since the chassis only holds a
    command for ~0.6s. On stop, sends exactly ONE zero-velocity command
    to avoid the chassis's manual-override lockout, which is triggered
    by *continuous* zero-velocity publishing.
    """

    def __init__(self, client: RobotClient) -> None:
        self._client = client
        self._lock = asyncio.Lock()
        self._current: Optional[tuple[float, float]] = None  # (linear, angular)
        self._keepalive_task: Optional[asyncio.Task[None]] = None
        self._advertised = False

    async def _ensure_advertised(self) -> None:
        if not self._advertised:
            await self._client.advertise(CMD_VEL_TOPIC, CMD_VEL_TYPE)
            self._advertised = True

    @staticmethod
    def _twist(linear: float, angular: float) -> dict:
        return {
            "linear": {"x": float(linear), "y": 0.0, "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": float(angular)},
        }

    async def _publish_current(self) -> None:
        if self._current is None:
            return
        linear, angular = self._current
        await self._client.publish(CMD_VEL_TOPIC, self._twist(linear, angular))

    async def _keepalive_loop(self) -> None:
        try:
            while True:
                await asyncio.sleep(TELEOP_KEEPALIVE_INTERVAL)
                async with self._lock:
                    if self._current is None:
                        return
                    await self._publish_current()
        except asyncio.CancelledError:
            return
        except Exception:
            logger.exception("Teleop keepalive loop crashed")

    async def set_velocity(self, linear: float, angular: float) -> None:
        """
        Set the current velocity command. Publishes it immediately and starts
        the keep-alive loop if not already running. Sending (0, 0) here is
        treated as an explicit stop.
        """
        if linear == 0.0 and angular == 0.0:
            await self.stop()
            return

        await self._ensure_advertised()
        async with self._lock:
            self._current = (linear, angular)
            await self._publish_current()
            if self._keepalive_task is None or self._keepalive_task.done():
                self._keepalive_task = asyncio.create_task(
                    self._keepalive_loop(), name="teleop-keepalive"
                )

    async def stop(self) -> None:
        """Send exactly one zero-velocity command and halt the keep-alive loop."""
        await self._ensure_advertised()
        async with self._lock:
            self._current = None
            task = self._keepalive_task
            self._keepalive_task = None

        # Cancel outside the lock to avoid self-deadlock if the task happens to
        # be waiting on it.
        if task is not None and not task.done():
            task.cancel()
            try:
                await task
            except (asyncio.CancelledError, Exception):
                pass

        # Exactly-once zero velocity.
        await self._client.publish(CMD_VEL_TOPIC, self._twist(0.0, 0.0))

    async def emergency_stop(self) -> None:
        """Alias for stop(). Provided for clarity at call sites."""
        await self.stop()


# ---------------------------------------------------------------------------
# RobotStateMonitor
# ---------------------------------------------------------------------------


class RobotStateMonitor:
    """
    Pre-built subscriber for /robot_pose and /robot_status.

    Exposes the latest values as plain attributes. All updates happen on the
    listen task, so attribute reads from a single asyncio thread are safe.
    """

    def __init__(self, client: RobotClient) -> None:
        self._client = client

        self.pose: Optional[dict] = None
        self.x: Optional[float] = None
        self.y: Optional[float] = None
        self.theta: Optional[float] = None  # not always provided by chassis

        self.battery: Optional[float] = None
        self.is_charging: Optional[bool] = None
        self.emergency_stop: Optional[bool] = None
        self.nav_status: Optional[int] = None
        self.raw_status: Optional[dict] = None

    async def start(self) -> None:
        await self._client.subscribe(ROBOT_POSE_TOPIC, self._on_pose)
        await self._client.subscribe(ROBOT_STATUS_TOPIC, self._on_status)

    def _on_pose(self, msg: dict) -> None:
        self.pose = msg
        pos = msg.get("position") or {}
        self.x = pos.get("x")
        self.y = pos.get("y")
        # Some chassis publish theta directly; others publish a quaternion.
        self.theta = msg.get("theta")

    def _on_status(self, msg: dict) -> None:
        self.raw_status = msg
        # Field names follow the documented chassis schema; fall back gracefully
        # if a particular field is missing.
        if "battery" in msg:
            self.battery = msg["battery"]
        if "charging" in msg:
            self.is_charging = bool(msg["charging"])
        if "emergency_stop" in msg:
            self.emergency_stop = bool(msg["emergency_stop"])
        if "nav_status" in msg:
            self.nav_status = msg["nav_status"]
