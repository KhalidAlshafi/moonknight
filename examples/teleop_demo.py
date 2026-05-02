"""
Drive in a square using the teleop controller.

Usage:
    export MOONKNIGHT_CHASSIS_URL=ws://192.168.1.100:9090
    python examples/teleop_demo.py
"""

import asyncio
import logging
import os

from moonknight import RobotClient, RobotStateMonitor, RobotTeleopController


async def main() -> None:
    logging.basicConfig(level=logging.INFO)

    url = os.environ.get("MOONKNIGHT_CHASSIS_URL", "ws://192.168.1.100:9090")
    client = RobotClient(url)
    await client.connect()
    await client.wait_connected(timeout=5)

    state = RobotStateMonitor(client)
    await state.start()

    teleop = RobotTeleopController(client)

    try:
        for _ in range(4):
            # Forward 1.5s
            await teleop.set_velocity(0.2, 0.0)
            await asyncio.sleep(1.5)
            await teleop.stop()
            await asyncio.sleep(0.3)

            # Turn ~90 degrees
            await teleop.set_velocity(0.0, 0.5)
            await asyncio.sleep(3.14)  # ~pi seconds at 0.5 rad/s
            await teleop.stop()
            await asyncio.sleep(0.3)

        print("Pose at end:", state.x, state.y, state.theta)
        print("Battery:", state.battery)
    finally:
        await teleop.stop()
        await client.close()


if __name__ == "__main__":
    asyncio.run(main())
