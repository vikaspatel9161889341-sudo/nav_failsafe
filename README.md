# nav_failsafe

Navigation and Failsafe package for a GPS-denied autonomous quadcopter (Engineer 4 module).

Handles: arm → takeoff → Nav2-based navigation → 10Hz battery-failsafe supervisor →
data watchdogs (stale pose / stale costmap) → PX4 native RTL or emergency land.

## Architecture

```
/mission_commander/start (Trigger service)
        │
        ▼
   Arm (MAVROS) → Takeoff (MAVROS) → OFFBOARD mode
        │
        ▼
   Nav2 navigate_to_pose action ──► SmacPlannerHybrid planner
        │                          ► STVL costmap (fed by Engineer 3's octomap)
        │                          ► allow_unknown: false (will NOT plan through
        │                            unseen space — safe by default even when only
        │                            a few meters of the map are known)
        ▼
   10Hz watchdog loop, runs three independent checks every cycle:
        │
        ├─ Stale Pose Watchdog: if /mavros/local_position/pose hasn't updated
        │  in pose_timeout_ms (default 200ms) → drone is "blind" → cancel Nav2
        │  goal, EMERGENCY LAND immediately (does not attempt a guided RTL,
        │  since position data can't be trusted enough to navigate anywhere)
        │
        ├─ Stale Costmap Watchdog: if Engineer 3's octomap topic hasn't updated
        │  in costmap_timeout_ms (default 200ms), once it has been seen at least
        │  once → Nav2 may be flying on outdated obstacle data → EMERGENCY LAND
        │
        └─ Bingo Fuel Watchdog: E_required = (straight_line_to_A × return_path_
           multiplier × Pm) + S. The multiplier (default 3.0) accounts for the
           real Nav2 return path being longer than a straight line in an indoor/
           maze layout. If battery_pct ≤ E_required → cancel Nav2 goal, command
           PX4 native AUTO.RTL.
```

## Dependencies

```bash
sudo apt update
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup \
                 ros-humble-spatio-temporal-voxel-layer \
                 ros-humble-mavros ros-humble-mavros-extras -y

wget https://raw.githubusercontent.com/mavlink/mavros/master/mavros/scripts/install_geographiclib_datasets.sh
chmod +x install_geographiclib_datasets.sh
sudo ./install_geographiclib_datasets.sh
```

**Critical MAVROS config:** `local_position.tf.send` must be `true`, or Nav2's TF tree
will go stale (transform published once, never updated). Check:
```bash
ros2 param get /mavros/local_position tf.send
```
If `false`, edit `/opt/ros/humble/share/mavros/launch/px4_config.yaml`:
```yaml
local_position:
  ros__parameters:
    tf.send: true
```

## Build

```bash
cd ~/semantic_ws
colcon build --symlink-install --packages-select nav_failsafe
source install/setup.bash
```

## Run (5 terminals)

```bash
# Terminal 1: PX4 SITL
cd ~/PX4-Autopilot && make px4_sitl gz_x500

# Terminal 2: Micro-XRCE-DDS Agent
MicroXRCEAgent udp4 -p 8888

# Terminal 3: MAVROS
ros2 launch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14557"

# Terminal 4: Nav2
ros2 launch nav2_bringup navigation_launch.py \
  params_file:=$(ros2 pkg prefix nav_failsafe)/share/nav_failsafe/config/nav2_params.yaml

# Terminal 5: Mission Commander
ros2 run nav_failsafe mission_commander
```

Trigger the mission (any terminal):
```bash
ros2 service call /mission_commander/start std_srvs/srv/Trigger {}
```

## Verify before triggering

```bash
ros2 lifecycle get /controller_server   # should be active [3]
ros2 lifecycle get /planner_server      # should be active [3]
ros2 lifecycle get /bt_navigator        # should be active [3]
ros2 lifecycle get /behavior_server     # should be active [3]
```

## Parameters (`mission_commander` node)

| Parameter | Default | Notes |
|---|---|---|
| `takeoff_altitude` | 5.0 m | |
| `power_constant_Pm` | 1.2 | **Placeholder.** Must be bench-tested on the real airframe/battery before flight. % battery consumed per meter flown. |
| `safety_margin_pct` | 15.0 | Reserve battery % held back as margin (S in the equation). |
| `battery_check_hz` | 10.0 | Frequency of the combined watchdog loop (battery + stale-data checks). |
| `return_path_multiplier` | 3.0 | Multiplies the straight-line distance back to Point A to conservatively estimate the real Nav2 return path length through an indoor/maze layout. |
| `pose_timeout_ms` | 200 | If `/mavros/local_position/pose` is older than this, triggers emergency land. |
| `costmap_timeout_ms` | 200 | If Engineer 3's octomap topic is older than this (after first being seen), triggers emergency land. |

Point A (home) and Point B (target) are currently hardcoded in the constructor
(`(0,0)` and `(10,10)` respectively) at `takeoff_altitude` height, in the `map` frame.

### Verified in simulation (SITL)

- ✅ Stale Pose watchdog: detected within ~20-60ms of the configured timeout when
  MAVROS was suspended (`kill -STOP`), triggered a clean emergency land, drone
  physically landed and auto-disarmed.
- ✅ Bingo Fuel watchdog: confirmed the `×3` multiplier is applied correctly —
  example log: `battery 100.0% <= required 150.9% (straight-line=0.3m x
  multiplier=3.0 = est. return 0.8m, x Pm=1.20 + S=150.0%)`, followed by a
  successful PX4 `AUTO.RTL` engagement.
- ⏳ Stale Costmap watchdog: not yet testable — requires Engineer 3's
  `octomap_server` to be live first.

## Known limitations / not yet flight-ready

- **GPS coordinates are hardcoded** to PX4 SITL's default home (Zurich:
  `47.397971, 8.546164`). For real flight this must be replaced with the drone's
  actual GPS lock at arm time (read from `/mavros/global_position/global`).
- **`power_constant_Pm` is an unvalidated placeholder.** Calibrate from real
  flight-test battery discharge data before relying on the failsafe.
- **No octomap source connected yet.** Engineer 3's `octomap_server` must publish
  `/octomap_point_cloud_centers` for STVL to build a real costmap. Without it,
  Nav2 will reject goals beyond the trivially-known free space around the drone
  (`allow_unknown: false`) — this is intended safe behavior, not a bug.
- **GPS-denied / VIO integration not yet wired.** This package currently reads
  `/mavros/local_position/pose`, which in this test setup comes from SITL's GPS+EKF2.
  For the final GPS-denied design, Engineer 2's OpenVINS→PX4 bridge must publish to
  `/fmu/in/vehicle_visual_odometry` with `EKF2_EV_CTRL` configured to trust vision —
  the frame names and TF tree should be re-verified once that's live.
- **Obstacle avoidance is untested with real obstacle data** — only validated
  with an empty/default costmap so far.

## Troubleshooting notes from real testing

- If `/mavros/local_position/pose` or `/mavros/battery` never arrive in this node:
  check QoS. MAVROS publishes `BEST_EFFORT`; this node already subscribes with
  `rclcpp::SensorDataQoS()` to match — if you see "incompatible QoS" warnings,
  confirm this fix is present in your build.
- If `planner_server` throws `SmacPlanner3D ... does not exist`: ROS2 Humble's
  Nav2 does not ship `SmacPlanner3D`. Use `SmacPlannerHybrid` instead (already
  set in `config/nav2_params.yaml`).
- If costmap nodes stay stuck `inactive`: check `ros2 run tf2_ros tf2_monitor`
  for stale/high-delay transforms, and confirm `global_frame`/`robot_base_frame`
  in `nav2_params.yaml` match what MAVROS actually publishes on `/tf` (run
  `ros2 topic echo /tf` to see real frame names — they may differ from MAVROS's
  NED-suffixed static frames on `/tf_static`).
- If takeoff is accepted but the drone never climbs: check the `latitude`/
  `longitude` sent in the takeoff request match the drone's actual position —
  `(0, 0)` is a different location on Earth and can cause PX4 to silently stall
  the takeoff sequence. (This package hardcodes the correct SITL home coordinates
  in both the takeoff and emergency-land requests — verify both if you change them.)
- If the node crashes with `rclcpp_action::exceptions::UnknownGoalHandleError`
  during an emergency/failsafe: this happens if the Nav2 goal already reached a
  terminal state (succeeded/canceled/aborted) before the watchdog tried to cancel
  it. Fixed here via a `goal_active_` flag that's only true while a goal is truly
  outstanding — cancel is skipped if the goal has already finished.
- If an emergency-land or RTL trigger appears to "hang" (the log stops right
  after "Emergency land triggered" or before "RTL mode engaged" with nothing
  further, especially after a simulated link-loss test): do not use a blocking
  `wait_for_service()` inside these emergency callbacks. They run on the node's
  single-threaded executor, and a blocking call freezes everything — including
  the same watchdog timer — for the full timeout. Use the non-blocking
  `service_is_ready()` instead (already done throughout this codebase).
- This package was developed/tested on a 6.8GB RAM machine with no swap. Running
  Gazebo + PX4 SITL + MAVROS + full Nav2 stack + this node simultaneously can
  approach available memory limits and cause intermittent instability (MAVLink
  timesync resets, dropped connections, or full system hangs) that look like
  application bugs but are actually resource pressure. If you see unexplained
  "Connection to mission computer lost" messages or random hangs, check
  `free -h` before debugging further into the code.
