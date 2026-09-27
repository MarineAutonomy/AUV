# waterlinked_ugps

ROS 2 driver for the [Water Linked Underwater GPS G2](https://docs.waterlinked.com/underwater-gps/integration/api/) HTTP API.

Default device IP on this vehicle LAN: **`192.168.194.94`**
(Web GUI: open `http://192.168.194.94` from a laptop on `192.168.194.x`.)

## Build

From a colcon workspace that includes `packages/` (e.g. `~/ros2_ws` in the dev container):

```bash
cd ~/ros2_ws
# ensure ugps_msgs and waterlinked_ugps are under src/
colcon build --packages-select ugps_msgs waterlinked_ugps --symlink-install
source install/setup.bash
```

Dependency: `python3-requests` (also listed in the repo root `requirements.txt`).

## Run

```bash
ros2 launch waterlinked_ugps ugps.launch.py
# or override IP
ros2 launch waterlinked_ugps ugps.launch.py ugps_ip:=192.168.194.94
```

Locator-A1 (needs external depth):

```bash
ros2 launch waterlinked_ugps ugps.launch.py \
  external_depth_enable:=true \
  external_depth_topic:=/auv/depth
```

## Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/ugps/acoustic/filtered` | `ugps_msgs/AcousticPosition` | Kalman-filtered acoustic x/y/z (m), `z` = depth (+down) |
| `/ugps/acoustic/raw` | `ugps_msgs/AcousticPosition` | Optional unfiltered acoustic (off by default) |
| `/ugps/pose` | `geometry_msgs/PoseWithCovarianceStamped` | Same fix as pose; `z` flipped if `pose_z_up:=true` |
| `/ugps/global` | `ugps_msgs/GlobalPosition` | Locator lat/lon + topside IMU/GNSS fields |
| `/ugps/fix` | `sensor_msgs/NavSatFix` | Locator global position |
| `/ugps/master` | `ugps_msgs/GlobalPosition` | Topside master GNSS |
| `/ugps/master/fix` | `sensor_msgs/NavSatFix` | Topside master GNSS |
| `/ugps/position_valid` | `std_msgs/Bool` | Acoustic fix validity flag |

## API endpoints used

- `GET /api/v1/about`
- `GET /api/v1/position/acoustic/filtered` (~4 Hz)
- `GET /api/v1/position/acoustic/raw` (optional)
- `GET /api/v1/position/global` (~4 Hz)
- `GET /api/v1/position/master` (~1 Hz)
- `PUT /api/v1/external/depth` (optional, Locator-A1)

Swagger: https://demo.waterlinked.com/swagger/

## Quick check

```bash
ros2 topic echo /ugps/acoustic/filtered --once
ros2 topic echo /ugps/fix --once
ros2 topic echo /ugps/position_valid
```

You can also hit the API directly from the laptop:

```bash
curl -s http://192.168.194.94/api/v1/position/acoustic/filtered | jq
curl -s http://192.168.194.94/api/v1/position/global | jq
```
