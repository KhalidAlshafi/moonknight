# Yutong Chassis Protocol Notes

The Yutong (宇通) service-robot chassis exposes a JSON WebSocket protocol modeled
on rosbridge. This document captures everything currently known about the
protocol and its quirks.

## Identification

The chassis was identified by the `yutong_assistance/*` ROS message types
appearing in protocol traces.

## Operations (`op` field)

| op                  | Direction       | Purpose                                  |
| ------------------- | --------------- | ---------------------------------------- |
| `subscribe`         | client → robot  | Subscribe to a topic                     |
| `unsubscribe`       | client → robot  | Unsubscribe from a topic                 |
| `publish`           | both directions | Publish a message on a topic             |
| `advertise`         | client → robot  | Declare intent to publish a topic        |
| `unadvertise`       | client → robot  | Withdraw an advertise                    |
| `call_service`      | client → robot  | Invoke a service                         |
| `service_response`  | robot → client  | Service result, correlated by `id`       |
| `fragment`          | robot → client  | One chunk of a fragmented large message  |

## Key topics and services

| Name                          | Direction      | Purpose                          |
| ----------------------------- | -------------- | -------------------------------- |
| `/cmd_vel_mux/input/teleop`   | client → robot | Teleop velocity (`Twist`)        |
| `/robot_pose`                 | robot → client | Current pose                     |
| `/robot_status`               | robot → client | Battery, charging, e-stop, etc.  |
| `/laser_data`                 | robot → client | Lidar, **in robot frame**        |
| `/map`                        | robot → client | Occupancy map (PNG, fragmented)  |
| `/navi_status`                | robot → client | Navigation status code (600–604) |
| `/move_base/cancel`           | client → robot | Cancel active navigation goal    |
| `/poi`                        | service        | Named-waypoint navigation        |

## Navigation status codes

Published on `/navi_status`:

| Code | Meaning   |
| ---- | --------- |
| 600  | waiting   |
| 601  | running   |
| 602  | cancelled |
| 603  | success   |
| 604  | failed    |

Codes 602–604 are terminal.

## Quirks and gotchas

* **Velocity hold-time is ~0.6s.** A single Twist on `/cmd_vel_mux/input/teleop`
  will be honored for roughly 600 ms, then the chassis stops. To maintain
  motion, republish the same command at < 600 ms intervals. The teleop
  controller in this project republishes every 400 ms.
* **Continuous zero-velocity = manual-override lockout.** Streaming `(0, 0)`
  Twists puts the chassis into a manual-override mode that locks out further
  autonomous motion until cleared. To stop the robot, send **exactly one**
  zero-velocity command.
* **Lidar is in the robot frame**, not the map frame. Transform before any
  map-aligned processing.
* **`/map` arrives base64-PNG-encoded and may be fragmented** across multiple
  `op: fragment` packets. Each fragment carries `id`, `num`, `total`, and
  `data`. Reassemble in `num` order; the joined string is the JSON of the
  original `publish` message.
* **POI service field name typo.** The POI service response field for the list
  of available POIs may be spelled either `available_list` or `avaliable_list`
  depending on chassis firmware. Code should accept both.
* **Coordinate-goal topic is unconfirmed.** The chassis docs only explicitly
  cover POI-name navigation. We currently use the rosbridge defaults
  (`/move_base_simple/goal` with `geometry_msgs/PoseStamped`); confirm with
  the chassis vendor before trusting in production.
