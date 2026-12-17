# Autonomy boot services

Ordered, fail-closed bring-up via vehicle agent `:9123`:

1. `01_apply_udev` → `state/udev=APPLIED`
2. `02_sensors` → start **all** nav + perception devices, including the Uno light node, in parallel; record `state/nav_sensors=ON` and `state/perception_sensors=ON` separately as each subset is ready
3. `03_navigation` → `state/navigation=ACTIVE` (requires `nav_sensors=ON` only)
4. `04_nav_integrity` → wait until `/guidance/nav_ok` true (filter ready + healthy odom) → `state/nav_integrity=OK`
5. `05_perception_safety` → `state/perception_safety=OK` (requires `perception_sensors=ON` only)
6. `06_control3d` → `state/control3d=ACTIVE` (3D PID; requires nav_integrity + perception_safety OK)

Step 3’s `/nav/start` also co-starts the integrity process. Step 4 is fail-closed: it does **not** mark OK until `navOk` is true (IMU/gyro bias, DVL lock, DR handshake, depth seed, then kinematic health). Default wait: 180s (`services.nav_integrity.timeout_s`). Step 6 starts the wet 3D controller only after nav_ok and safety are up; the controller itself still obeys those topics at runtime.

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
