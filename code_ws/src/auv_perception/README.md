# auv_perception (folder)

Organizational parent for two independently startable ROS packages:

| Package | Path | Start | YOLO? |
|---|---|---|---|
| `auv_perception` | `object_tracking/` | Object tracking (GUI Perception section) | Required |
| `auv_safety` | `safety/` | Safety keep-out | No |

Safety consumes raw FrontScan and publishes `/guidance/safety_ok`. The PID controller ANDs that with mission `/guidance/xy_enable`.
