# Autonomy boot services

Ordered, fail-closed bring-up. Step 0 starts the always-on containers. Later steps use the vehicle agent `:9123`:

0. `00_containers` → `state/containers=ON`. Starts `sookshma`, `rosbridge`, `web_video_server`, and `vehicle_agent` (`auv`, `auv_rosbridge`, `auv_web_video_server`, `auv_vehicle_agent`) and waits until the agent is healthy. `foxglove_bridge` and `sim_bridge` stay out of this start.
1. `01_apply_udev` → `state/udev=APPLIED`
2. `02_sensors` → start **all** nav + perception devices, including the Uno light node, in parallel; record `state/nav_sensors=ON` and `state/perception_sensors=ON` separately as each subset is ready
3. `03_dvl_reset` → reset DVL dead reckoning and confirm the DVL reply plus a near-zero position → `state/dvl_reset=OK`. Requires `nav_sensors=ON`. Skipped when DVL is not in the navigation sensor list.
4. `04_navigation` → `state/navigation=ACTIVE` (requires `nav_sensors=ON` and, when DVL reset is enabled, `dvl_reset=OK`)
5. `05_nav_integrity` → wait until `/guidance/nav_ok` true (filter ready + healthy odom) → `state/nav_integrity=OK`
6. `06_perception_safety` → `state/perception_safety=OK` (requires `perception_sensors=ON` only). Currently disabled in `config/default.yaml` (`perception_safety.enabled: false`): the service script, agent endpoint, and `auv_safety` code stay in the repo, and autonomy leaves the safety node stopped.
7. `07_control3d` → `state/control3d=ACTIVE` (3D PID; requires nav_integrity OK. perception_safety OK is required only when step 6 is enabled)
8. `08_mission` → `state/mission=ACTIVE` and `state/mission_name=<name>`. Starts the mission named by `services.mission.name`. Each mission has its own file in `autonomy/missions/`. `mission.enabled` selects whether this step starts that file.

Step 4’s `/nav/start` also co-starts the integrity process. Step 5 is fail-closed: it does **not** mark OK until `navOk` is true (IMU/gyro bias, DVL lock, DR handshake, depth seed, then kinematic health). Default wait: 180s (`services.nav_integrity.timeout_s`). Step 7 starts the wet 3D controller after nav_ok. When safety is enabled, the controller also obeys `/guidance/safety_ok` at runtime. When safety is disabled, autonomy does not start that node. Step 8 requires the controller and live `navOk`, stops any earlier 3D mission, then starts the selected file.

To change the mission, edit `services.mission.name` in `config/default.yaml` and the matching file:

| name | file |
|------|------|
| `point_tracking_ilos` | `missions/point_tracking_ilos.yaml` |
| `point_tracking_los` | `missions/point_tracking_los.yaml` |
| `depth_control` | `missions/depth_control.yaml` |
| `station_keeping` | `missions/station_keeping.yaml` |
| `dwell` | `missions/dwell.yaml` |
| `circle` | `missions/circle.yaml` |

Waypoints, depths, and speeds for that run live in the mission file. Gate and object tracking are separate ROS nodes and are outside this start path.

| Topic | Meaning when false |
|-------|--------------------|
| `/guidance/nav_ok` | Not ready / bad odom → **neutral thrusters** |
| `/guidance/safety_ok` | Obstacle keep-out → controllers **hold XY** |

## Enable / run

```bash
touch autonomy/enabled
./autonomy/bin/run.sh
./autonomy/bin/stop.sh
```
