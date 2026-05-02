# Moonknight

A humanoid manipulation robot built on a Yutong (宇通) wheeled service-robot chassis,
with a Raspberry Pi 5 brain and servo-driven arms. Final-year computer engineering
graduation project.

The end goal is autonomous **cup sorting**: the robot navigates to a table,
identifies cups, picks them up, and places them in the correct bin.

## Status

Early development. The chassis communication and navigation layers are written but
not yet hardware-tested. Upper-body work (servos, vision, manipulation) has not
started.

| Component                        | Status                       |
| -------------------------------- | ---------------------------- |
| Chassis WebSocket client         | Written, untested on hardware |
| Teleop controller                | Written, untested on hardware |
| State monitor                    | Written, untested on hardware |
| Coordinate-goal navigation       | Written, untested on hardware |
| POI navigation                   | Not started                  |
| Servo control (arms)             | Not started                  |
| Vision pipeline                  | Not started                  |
| Manipulation state machine       | Not started                  |
| Web frontend                     | Not started                  |

## Hardware

- **Base:** Yutong service-robot platform — differential-drive cylindrical chassis
  with built-in SLAM, localization, path planning, obstacle avoidance, and
  auto-recharging. Identified by its `yutong_assistance/*` ROS message types.
- **Compute:** Raspberry Pi 5 mounted on top of the chassis, talking to it over
  WebSocket.
- **Arms:** Servo-driven, 4–5 DoF per arm, with a parallel or soft gripper. Driven
  by a PCA9685 or smart-servo bus controller (TBD), powered separately from the Pi
  via a buck converter off the chassis battery.

The project was originally planned as a bipedal humanoid; switched to a wheeled
base due to funding.

## Software stack

- Python 3.11+ (no ROS 2 — keeping it simple)
- `websockets` for chassis communication
- `asyncio` throughout
- OpenCV for vision (classical CV first, possibly YOLO-nano later)

## Repository layout

```
moonknight/
├── src/moonknight/
│   ├── robot_client.py          # Async WebSocket client + teleop + state monitor
│   └── coordinate_navigation.py # x/y/θ goal navigation
├── docs/
│   └── chassis_protocol.md      # Yutong WebSocket protocol notes
├── examples/
│   └── teleop_demo.py           # Drive in a square
├── tests/                       # (empty for now)
├── requirements.txt
└── README.md
```

## Quickstart

```bash
git clone <this-repo>
cd moonknight
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# point at your chassis
export MOONKNIGHT_CHASSIS_URL=ws://192.168.1.100:9090

python examples/teleop_demo.py
```

## A note on the source files

The two main source files in this repo (`robot_client.py` and
`coordinate_navigation.py`) were re-generated from a project handoff document that
described their behavior in detail rather than showing the source. They faithfully
implement every documented feature and bug fix, but they are not necessarily
byte-identical to the originals. If you have the original files, prefer those.

## Open questions

- **Coordinate-goal topic and message type.** `coordinate_navigation.py` currently
  uses the rosbridge defaults (`/move_base_simple/goal` with
  `geometry_msgs/PoseStamped`). The Yutong docs only explicitly cover POI-name
  navigation. The topic and message-type constants are at the top of the file for
  easy swapping once the professor confirms the right values.
- **POI service field name.** The chassis docs may have a typo (`avaliable_list`
  instead of `available_list`). The current code accepts both.

## License

Not yet decided.
