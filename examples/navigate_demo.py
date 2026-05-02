"""
Send a coordinate goal and wait for the chassis to report a terminal status.

Usage:
    export MOONKNIGHT_CHASSIS_URL=ws://192.168.1.100:9090
    python examples/navigate_demo.py
"""

import asyncio
import logging
import math
import os

from moonknight import (
    CoordinateNavigator,
    Goal,
    RobotClient,
    RobotStateMonitor,
)


async def main() -> None:
    logging.basicConfig(level=logging.INFO)

    url = os.environ.get("MOONKNIGHT_CHASSIS_URL", "ws://192.168.1.100:9090")
    client = RobotClient(url)
    await client.connect()
    await client.wait_connected(timeout=5)

    state = RobotStateMonitor(client)
    await state.start()

    nav = CoordinateNavigator(client)
    await nav.initialize()

    # Drive 1m forward of the map origin, facing east.
    goal = Goal(x=1.0, y=0.0, theta=math.pi / 2)
    print(f"Driving to {goal} ...")

    try:
        result = await nav.send_goal_and_wait(goal, timeout=120.0)
        print(f"Navigation finished with status {result}")
        print(f"Final pose: x={state.x} y={state.y} theta={state.theta}")
    except asyncio.TimeoutError:
        print("Navigation timed out -- cancelling")
        await nav.cancel()
    finally:
        await client.close()


if __name__ == "__main__":
    asyncio.run(main())
