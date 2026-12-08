# ROSWeave <-> ROSWeave_Interface compatibility plan

Working notes for the next session. This file records the decisions made so
far, the current repo state, and the open questions that still need answers
before implementation.

Date: 2026-11-30 (updated 2026-12-07: hardware calibration, SLAM, Nav2,
frontier exploration; 2026-12-08: IMU fusion)

## Repo state at time of writing

| Repo | Branch | HEAD | Notes |
|---|---|---|---|
| `ROSWeave_Interface` | `adapter-development` | current | Hardware bridge calibrated; sim demo runs SLAM + Nav2 + `explore_lite`. |
| `ROSWeave` | `feedback-and-standard-messages` | `17a81d7` | Firmware already publishes standard ROS 2 messages. |

`startup.sh` modes:

| Mode | What it starts | Talks to the ESP32? |
|---|---|---|
| `preview` | URDF + `robot_state_publisher` + RViz | no |
| `sim` | Gazebo + bridge, no Nav2 | no |
| `agent` | micro-ROS agent only | yes (transport) |
| `demo` | Gazebo + RViz + Nav2 (static map) | no |
| `map` | Gazebo + RViz + SLAM + Nav2 (goal-driven) | no |
| `hardware` | robot model + hardware bridge + RViz, optional Nav2 | yes |

`demo` and `map` never talk to the ESP32; use `hardware` for the real car.
`map` is just `demo` with `slam:=true`: `slam_toolbox` builds the map and you
drive to a goal you set in RViz. It does **not** start a frontier explorer, so
it maps only the route you ask for. Full-map frontier exploration is the
optional `explore:=true` launch argument, not a mode.

## Goal

Make the simulation and the real ESP32 present the **same ROS interface**, and
let ROSWeave's configuration mode define the robot (components plus the robot
model definition). Nav2, RViz, and the adapter should not care whether the
actuators are servos, DC motors, BLDC, or steppers.

## Confirmed decisions

1. **Use a capability contract, not a servo/Ackermann-specific adapter.**
   Components declare what they consume and produce; the interface wires those
   capabilities into Nav2. Adding a motor type must not require changing Nav2.
2. **Ackermann is the current kinematic design**, but the final motors are not
   fixed. Ackermann is therefore one kinematics plugin, not the architecture.
3. **The adapter approach is accepted.** One adapter layer translates between
   Nav2's `/cmd_vel`, `/odom`, `/joint_states`, `/scan` contract and the
   firmware's per-component topics.
4. **The robot model will be defined in ROSWeave's configuration mode.**
   The config carries a `robot` block (kinematics, geometry, frames) and a
   robot model definition (URDF/xacro or generated from the config).
5. **Range-only navigation is supported for obstacles, not localization.**
   Nav2's `nav2_costmap_2d::RangeSensorLayer` consumes multiple
   `sensor_msgs/Range` topics. `nav2_amcl` and `slam_toolbox` only accept
   `sensor_msgs/LaserScan`.
6. **The simulation should use the Ackermann steering plugin**, not the
   current diff-drive plugin, so sim and hardware share the same kinematics.
7. **STL files live in a ROS description package on the host**, never in
   SPIFFS. Visuals use the STL; collision uses a simplified mesh or primitives.
8. **Sensor locations are data, not code.** Mount poses live in one file so
   they can be changed without touching code.
9. **The N10 lidar should run on ROSWeave (firmware) as the target.** The
   firmware parses the UART stream and publishes `sensor_msgs/LaserScan`. The
   host-side ROS 2 driver stays as the fallback and early bring-up path, and
   both must produce the same `/scan` contract.

## Current hardware baseline (2026-11-30)

- **Drive:** open loop. One `SG90_360` continuous-rotation servo on the rear
  axle. No encoders, so odometry is dead-reckoned from the commanded speed.
- **Steering:** one front steering servo; exact type still open (assume
  `SG90_180` semantics until confirmed). Mechanical Ackermann linkage.
- **Scanner:** LSLIDAR N10 2D lidar: 360 deg, 0.02-12 m at 70 % reflectivity
  (up to 15 m), 6/8/10/12 Hz, ~4500 pts/s, 5 V / 1 W, UART 230400 bps.
  **Target: run it on the ESP32 (ROSWeave) over UART.** The host-side ROS 2
  driver remains the fallback and the early bring-up path until the firmware
  parser and transport are validated. Either way the output is a real `/scan`,
  so `nav2_amcl` and `slam_toolbox` work.
- **Power/data:** tethered cable for now. Battery management is deferred.
- **Not yet present:** GPS, encoders. The IMU (MPU-9250 / GY-9250) is
  implemented on the firmware side; see "IMU and GPS" below.

## Target ROS contract

Both simulation and hardware must present:

| Direction | Topic | Type |
|---|---|---|
| in | `/cmd_vel` | `geometry_msgs/Twist` |
| out | `/odom` | `nav_msgs/Odometry` |
| out | TF `odom -> base_footprint` | `tf2` |
| out | `/joint_states` | `sensor_msgs/JointState` |
| out | `/scan` | `sensor_msgs/LaserScan` (N10, firmware or host) |
| out | `/imu/data` | `sensor_msgs/Imu` (firmware IMU, relayed; optional) |
| out | `/imu/mag` | `sensor_msgs/MagneticField` (firmware IMU, relayed; optional) |
| out | Range topics (optional) | `sensor_msgs/Range` (sonar/ToF) |

Frame tree: `map -> odom -> base_footprint -> base_link -> {laser_link,
imu_link, steer links, wheel links, sensor links}`.

## Capability contract

Each ROSWeave component declares `accepts` (commands) and `provides`
(feedback). The adapter selects plugins from these fields.

| Capability | Direction | Standard message | Typical device |
|---|---|---|---|
| `wheel_velocity` | command | `std_msgs/Float64` (rad/s) or `geometry_msgs/Twist` | DC/BLDC/stepper driver |
| `steer_angle` | command | `std_msgs/Float64` (rad) | servo |
| `joint_position` | command | `std_msgs/Float64` (rad) | servo/stepper |
| `joint_state` | feedback | `sensor_msgs/JointState` | encoder or motor |
| `range` | feedback | `sensor_msgs/Range` | HC-SR04 / ToF |
| `scan` | feedback | `sensor_msgs/LaserScan` | N10 lidar (firmware or host) |
| `imu` | feedback | `sensor_msgs/Imu` | IMU |
| `gnss` | feedback | `sensor_msgs/NavSatFix` | GPS |
| `odometry` | feedback | `nav_msgs/Odometry` | encoders or fusion |
| `battery` | feedback | `sensor_msgs/BatteryState` | ADC |

## Proposed config schema

Extend the existing ROSWeave config. `config.robot` is already preserved by
`data/app.js`; it just has no UI or consumer yet.

```json
"robot": {
  "name": "simple_pickup",
  "urdf_file": "robot.urdf",
  "kinematics": "ackermann",
  "geometry": {
    "wheelbase": 0.26,
    "track": 0.145,
    "wheel_radius": 0.03,
    "max_steer": 0.65
  },
  "frames": {
    "odom": "odom",
    "base": "base_footprint",
    "base_link": "base_link",
    "map": "map"
  }
},
"components": [
  {
    "name": "steer",
    "type": "Servo",
    "role": "steer",
    "accepts": ["steer_angle"],
    "provides": ["joint_state"],
    "config": {
      "jointName": "front_left_steer_joint",
      "frameId": "base_link",
      "type": "SG90_180"
    },
    "pose": { "xyz": [0.13, 0.07, 0.03], "rpy": [0, 0, 0] }
  },
  {
    "name": "drive",
    "type": "Servo",
    "role": "drive",
    "accepts": ["wheel_velocity"],
    "provides": ["joint_state"],
    "config": {
      "jointName": "rear_left_wheel_joint",
      "frameId": "base_link",
      "type": "SG90_360",
      "maxSpeed": 20.0
    },
    "pose": { "xyz": [-0.13, 0.0, 0.03], "rpy": [0, 0, 0] }
  }
]
```

IMU/GPS are added later as components with `provides: ["imu"]` / `["gnss"]`;
they are not part of the first hardware milestone.

The N10 is a component too when it runs on the firmware (Option A):

```json
{
  "name": "lidar",
  "type": "N10",
  "role": "scan",
  "provides": ["scan"],
  "config": {
    "baud": 230400, "txPin": 17, "rxPin": 18,
    "frameId": "laser_link", "topic": "/scan",
    "angleMin": -3.14159, "angleMax": 3.14159,
    "rangeMin": 0.02, "rangeMax": 12.0, "bins": 720
  },
  "pose": { "xyz": [0.0, 0.0, 0.10], "rpy": [0, 0, 0] }
}
```

When the host-side driver is used instead (Option B), remove this component
and let the host driver publish `/scan`.

Per-component `role` values: `steer`, `drive`, `scan`, and later `steer_left`,
`steer_right`, `drive_left`, `drive_right`, `range_front`, `range_left`,
`range_right`, etc. Per-component `pose` supplies the mount transform used by
the URDF/TF tree.

## Adapter design

Three layers, each a small plugin set:

1. **Kinematics plugins:** `ackermann`, `differential`, `skid`, `mecanum`,
   `omni`. Map `Twist` to abstract `wheel_velocity` / `steer_angle` commands.
2. **Actuator plugins:** turn an abstract command into a topic
   (`float64_velocity`, `float64_angle`, `twist`, `joint_position`). This is
   where servo vs DC vs BLDC vs stepper lives.
3. **Sensor adapters:** `imu -> /imu/data`, `gnss -> /gps/fix`,
   `range -> costmap` (or synthetic scan), `joint_state -> /joint_states`,
   `odometry -> /odom`.

The adapter reads `config.json` + `robot.urdf`, selects plugins by
`kinematics` and `accepts`/`provides`, and generates the node graph.

### Ackermann math (for the first kinematics plugin)

Given `v = linear.x`, `w = angular.z`, wheelbase `L`, track `W`, wheel radius
`r`:

- Curvature `k = w / v`; reference steer angle `d = atan(L * k)`, clamped to
  `max_steer`.
- One mechanical steering servo: command `pi/2 + d` (because `SG90_180`
  accepts only 0..pi radians).
- Two independent steering servos: `R = 1/k`,
  `d_left = atan(L / (R - W/2))`,
  `d_right = atan(L / (R + W/2))`.
- **Current hardware (single steer + single drive):** use the single-servo
  case (`pi/2 + d`) and a single drive target `v / r` rad/s. Ignore the
  left/right split until a second drive/steer servo exists.
- `v ~ 0, w != 0`: a true Ackermann car cannot spin in place. Decide whether
  to reject the command or command max steer + zero drive.

### Open-loop odometry

The rear `SG90_360` has no encoder, so `/odom` must integrate the **commanded**
speed:

- `v_cmd = wheel_rad_s * r`.
- Calibrate `maxSpeed` by measuring the car's linear speed at full command:
  `max_wheel_rad_s = v_max_measured / r`.
- Add an `odom_scale` factor for systematic error (belt/tyre slip, load,
  battery voltage).
- Expect drift. The N10 + AMCL corrects the pose in the `map` frame; `/odom`
  still drifts, so keep the `odom -> base_footprint` and `map -> odom` split.

### ROS 2 message quirks to remember

- `SG90_180` target is radians in `[0, pi]` and rejects anything outside that
  range. Steering must be center-relative.
- `SG90_360` target is rad/s, clamped to `maxSpeed`; it is the only motion
  source, so odometry must be dead-reckoned from it until encoders exist.
- The front steering servo type is not fixed. A 180-degree servo maps to
  `SG90_180` semantics. A 270-degree servo needs a configurable angle range in
  firmware; `SG90_180` would clamp or mis-map it.

## Simulation changes

The Ackermann plugin is implemented in
`nav2_ws/urdf_modle/target_car.xacro` (the old `simple_car.xacro` is kept
as a generic placeholder). It uses the measured geometry:

```xml
<plugin filename="gz-sim-ackermann-steering-system"
        name="gz::sim::systems::AckermannSteering">
  <left_joint>rear_left_wheel_joint</left_joint>
  <right_joint>rear_right_wheel_joint</right_joint>
  <left_steering_joint>front_left_steer_joint</left_steering_joint>
  <right_steering_joint>front_right_steer_joint</right_steering_joint>
  <wheel_base>0.26</wheel_base>
  <wheel_separation>0.1547</wheel_separation>
  <kingpin_width>0.1547</kingpin_width>
  <steering_limit>0.5236</steering_limit>
  <wheel_radius>0.035</wheel_radius>
  <topic>/cmd_vel</topic>
  <odom_topic>/odom</odom_topic>
  <frame_id>odom</frame_id>
  <child_frame_id>base_footprint</child_frame_id>
</plugin>
```

This actuates the front steering joints and publishes `/odom`, so
`odom_tf_publisher.py` keeps working. The sim then exercises the same
kinematics as the adapter. The real car has one steering servo and a
mechanical linkage; the sim keeps two steer joints and lets the plugin drive
both, which approximates that linkage. The sim's GPU lidar is the `/scan`
stand-in for the N10.

The body collision is split into a narrow lower chassis and a wide upper body.
The lower box is sized from the steering geometry so the front-wheel corners
cannot hit it at full lock; the upper box starts above the wheel tops. A single
box at the full 127.5 mm wheel gap collides with the steered wheels immediately.

The demo also loads `nav2_ws/config/nav2_ackermann.yaml`, a copy of the stock
Jazzy parameters with:

- `planner_server.GridBased.plugin: "nav2_smac_planner::SmacPlannerHybrid"`
  with `motion_model_for_search: "REEDS_SHEPP"` and
  `minimum_turning_radius: 0.53`. NavFn returns grid paths with instantaneous
  heading changes that an Ackermann car cannot follow; Hybrid-A* searches in
  `(x, y, yaw)` so every path is drivable. Reeds-Shepp (rather than Dubins)
  adds reverse primitives, so the car can back out of a corner or a small
  overshoot instead of driving further into the wall.
- `reverse_penalty: 1.5` (down from the default 2.0) and `change_penalty: 0.0`.
  The planner still prefers forward when two routes are equally good, but a
  tight three-point turn is no longer priced like a long forward loop, and a
  direction change at a cusp is free.
- `controller_server.FollowPath.motion_model: "Ackermann"`,
  `AckermannConstraints.min_turning_r: 0.53` (260 mm wheelbase / 30 deg lock),
  `vx_min: -0.4`, and `enforce_path_inversion: true` with
  `inversion_xy_tolerance: 0.20` / `inversion_yaw_tolerance: 0.40`. MPPI
  prunes the path at the first direction cusp and only hands over the reverse
  segment once the car has actually reached the cusp pose.
- `PathAngleCritic.mode: 1` (no directional preference). This is the single
  most important reverse setting: mode 0 (forward preference) penalises any
  trajectory whose heading points away from the path, which is exactly the
  pose a reverse cusp requires, so it fights every reversal. The remaining
  forward bias comes from `PreferForwardCritic` at a mild `cost_weight: 2.0`.
- the car footprint instead of `robot_radius: 0.22`, expressed relative to
  `base_link` (`-0.2042 m` rear to `+0.1866 m` front, `+/-0.091 m` wide).
  `base_link` sits on the wheelbase midpoint (the `base_footprint` joint has no
  x offset) while the body box is offset 8.8 mm rearward, so the polygon must
  be asymmetric. A symmetric `+/-0.1954 m` box put the nose 8.8 mm too far
  forward and the tail 8.8 mm too short, which matters when reversing into a
  tight spot.
- a 0.35 m inflation radius and a lighter 400-sample / 40-step MPPI rollout
  so the controller can actually hold 20 Hz on the simulation host,
- a custom behavior tree, `nav2_ws/config/navigate_to_pose_ackermann.xml`,
  that replaces the in-place `Spin` recovery with `BackUp` (a car cannot spin)
  and removes the `WouldA*RecoveryHelp` gates. In Jazzy those gates only accept
  `UNKNOWN` / `NO_VALID_PATH` / `TIMEOUT`; a planner failure reported as
  `START_OCCUPIED` makes them both false, so the stock tree aborts the goal
  without clearing the costmaps or trying to move. Recovery now always runs.

The demo map and world must describe the same obstacle cells or AMCL's
`map -> odom` estimate is biased. The map's central block is at
x `[1.0, 2.05]`, y `[0.95, 2.0]` (rows 40..60 of a 100 x 100 PGM whose row 0
is the top edge), and `demo_world.sdf` now places the physical block at
`(1.525, 1.475)` to match. It had been at `(1.525, 1.525)`, one cell too far
north. AMCL's `laser_max_range` was also changed from 100 m to 12 m to match
the simulated N10, and `update_min_d`/`update_min_a` were tightened to 0.10 so
odometry drift is corrected before it can put the estimated pose inside an
inflated obstacle. The controller's progress checker now allows 20 s to move
15 cm; the old 15 s / 25 cm pair declared a legitimate three-point turn
"Failed to make progress".

All four wheel joints also declare an explicit effort/velocity limit, so the
URDF-to-SDF conversion cannot give a driven joint a zero effort/velocity limit.

The steering joints use a 5.0 rad/s velocity limit and the Ackermann plugin
uses `<steer_p_gain>5.0</steer_p_gain>`. The default gain of 1.0 with a 1.0 rad/s
joint limit takes ~0.5 s to reach full lock, so at 0.5 m/s the car travels
~0.26 m before it starts turning. That lag made the car overshoot every corner;
by the time the wheels were at full lock, the turn arc it needed no longer fit
between the car and the wall, so Hybrid-A* reported `no valid path found` and
the recovery cycle could not get it back. The controller speed is also reduced
to `vx_max: 0.4` and the planner uses `cost_penalty: 3.0` so paths keep more
distance from walls.

The reverse behaviour was a second, independent failure. With Dubins and
`PathAngleCritic.mode: 0` the planner could only offer forward routes, and the
controller penalised any pose pointing away from the path. A car that
overshot a goal into a corner therefore had no legal route out: `BackUp`
moves straight back but cannot change heading, so the tree would clear the
costmaps, back up, replan, fail again, and finally report `Goal failed`.
Reeds-Shepp planning plus `PathAngleCritic.mode: 1` gives the planner and the
controller the same reverse primitives, so a three-point turn is now a normal
plan instead of a recovery loop. `max_planning_time` is raised to 5 s because
the reverse search space is larger than Dubins.

Gazebo's `AckermannSteering` also handles reverse correctly: a negative
`linear.x` produces negative wheel velocities, and `turningRadius =
linVel / angVel` keeps its sign, so the steering angles and the odometry yaw
are consistent in reverse. The plugin's `steering_limit` is interpreted as the
inner-wheel angle, so `wheelbase / sin(30 deg) = 0.52 m` is the true minimum
turning radius; the planner's 0.53 m stays just inside what the plugin can do.

## Robot description package and STL handling

Do not put meshes in SPIFFS. Proposed layout:

```
nav2_ws/src/ros_weave_description/
  package.xml
  CMakeLists.txt
  urdf/robot.urdf.xacro
  meshes/chassis.stl, wheel.stl, ...
  config/mounts.yaml
  launch/
```

- Reference meshes as `package://ros_weave_description/meshes/chassis.stl`.
- For Gazebo, set `GZ_SIM_RESOURCE_PATH` to
  `$(ros2 pkg prefix ros_weave_description)/share` (the share parent, not
  `share/<pkg>`) via `AppendEnvironmentVariable` in the launch file.
- Visual uses the STL; collision uses a convex hull, low-poly copy, or
  primitives. Raw 3D-printed STLs are usually too dense for stable physics.
- CAD STLs are often in mm with an arbitrary origin. Expect
  `<mesh scale="0.001 0.001 0.001">` and an `<origin>` offset. Verify the
  bounding box in RViz.
- STL has no color; add `<material>` or convert to `.dae`/`.obj` for textures.

## Sensor mounts

The N10 mount pose is measured and lives directly in
`nav2_ws/urdf_modle/target_car.xacro`. For additional sensors, start with
placeholder poses; do not hardcode them in the URDF.

- Every sensor gets its own frame/link (`sonar_front_link`, `sonar_left_link`,
  ...). The firmware `frameId` must point at that link, not the default
  `base_link`, otherwise all Range cones originate at the robot center.
- Mount poses live in `config/mounts.yaml`, consumed by both the URDF
  generator and the adapter:

```yaml
sonar_front: {parent: base_link, xyz: [0.18, 0.0, 0.05], rpy: [0, 0, 0]}
sonar_left:  {parent: base_link, xyz: [0.0, 0.10, 0.05], rpy: [0, 0, 1.5708]}
```

- Calibration: place the car at a measured distance from a wall, compare the
  Range reading with the TF-projected cone in RViz, adjust `xyz/rpy`. A few
  cm is fine for sonar.

## Range sensors and the N10 lidar

**The N10 is now the primary navigation sensor.** It publishes
`sensor_msgs/LaserScan` on `/scan` with `frame_id: laser_link`, so
`nav2_amcl`/`slam_toolbox` work normally. The Range layer is a supplement for
close obstacles, not a replacement for localization.

- **Obstacle avoidance (optional):** `nav2_costmap_2d::RangeSensorLayer`
  accepts a list of `sensor_msgs/Range` topics and models each as a cone using
  `frame_id`, `field_of_view`, `min_range`, and `max_range`. Multiple
  HC-SR04/ToF sensors work without an adapter.

  ```yaml
  range_layer:
    plugin: "nav2_costmap_2d::RangeSensorLayer"
    topics: [/sonar_front_info, /sonar_left_info, /sonar_right_info]
    input_sensor_type: VARIABLE
    phi: 1.2
    inflate_cone: 1.0
    clear_on_max_reading: true
    no_readings_timeout: 1.0
  ```

- **Localization:** with the N10, use `slam_toolbox` for mapping and
  `nav2_amcl` for localization against a saved map. `nav2_amcl` and
  `slam_toolbox` only accept `sensor_msgs/LaserScan`, which the N10 provides.
  The earlier options are only fallbacks if the lidar is unavailable:
  1. Synthesize `/scan` in the adapter from Range topics (fill `range_max`
     between beams). Sparse; works better with 8-16 ToF than 3-5 sonar.
  2. Run map-free: `global_frame: odom`, rolling global costmap, no
     AMCL/map_server. Good local navigation, odom drift accumulates.
- Practical HC-SR04 detail: multiple units firing on the same interval hear
  each other. Stagger intervals or add per-sensor phase offsets. ToF
  (VL53L1X) avoids crosstalk.

## LSLIDAR N10 integration

Two paths are kept. **Option A is the target; Option B is the fallback and the
early bring-up path.** Both must end in the same `/scan` contract, so the rest
of the stack does not change.

### Option A - N10 on ROSWeave (target)

The N10 connects directly to the ESP32 over UART and the firmware publishes
`sensor_msgs/LaserScan`. No host USB device or host driver is needed; the
tether is only power/USB for the ESP32.

- **UART:** 230400 bps, 3.3 V logic (verify the hardware revision; use a level
  shifter if it is 5 V). Use a free `HardwareSerial` (`Serial1`/`Serial2`) on
  spare GPIOs, not the USB monitor UART.
- **Power:** 5 V / 1 W (~200 mA). The ESP32-S3 devkit 5 V pin from USB is
  marginal once Wi-Fi peaks are added; use a powered hub or a separate 5 V
  regulator with decoupling. Motor noise on the same rail is the main risk.
- **Firmware component:** add an `N10` component type that:
  - owns the UART and parses the 58-byte packets. Layout (verified against the
    N10 datasheet/community driver):
    - `0-1`: magic `0xA5 0x5A`;
    - `2`: packet length byte (the data packet is 58 bytes total);
    - `5-6`: start angle, big-endian, degrees x 100;
    - `7-54`: 16 x 3-byte blocks (distance high/low + 1 unused), mm;
    - `55-56`: end angle, big-endian, degrees x 100;
    - `57`: CRC8 over bytes 0-56, polynomial `0x4D`.
  - assembles packets into a full revolution and detects the angle wrap;
  - publishes `sensor_msgs/LaserScan` with `frame_id: laser_link`, the
    configured angle/range limits, and a stamp from `rmw_uros_epoch_nanos()`;
  - runs in its own task (or non-blocking poll) so the existing
    `spin()`/`delay(SPINTIME_MS)` loop is not blocked.
- **Message size / transport:** a full 0.5-degree scan is ~720 floats
  (~2.9 KB). The default micro-ROS serial MTU is 512 B
  (`UCLIENT_SERIAL_TRANSPORT_MTU` -> `RMW_UXRCE_MAX_TRANSPORT_MTU`), so this
  will not fit without changes. Options:
  - raise the transport MTU and `RMW_UXRCE_STREAM_HISTORY`
    (`RMW_UXRCE_MAX_INPUT_BUFFER_SIZE = MTU * stream_history`) and check
    ESP32-S3 RAM;
  - publish a decimated scan (e.g. 360 bins at 5-10 Hz, ~1.4 KB);
  - publish less often and accept a shorter `time_increment`.
  Known ESP32 micro-ROS issue: `LaserScan` publishing can fail with agent
  deserialization errors at certain sizes, so test message sizes explicitly.
  This is the highest-risk part of Option A.
- **Entity budget:** +1 publisher for the scan. The 2-servo baseline is
  3 publishers total, still within `MAX_PUBLISHER 7`.
- **Config:** `role: scan`, `provides: ["scan"]`, `config: { baud: 230400,
  txPin, rxPin, frameId: "laser_link", topic: "/scan", angleMin, angleMax,
  rangeMin, rangeMax, bins }`.
- **Validation order:** capture raw packets with a USB-serial adapter on the
  host, unit-test the parser offline against the captured stream, then port it
  to the ESP32. Do not debug the protocol and micro-ROS transport at the same
  time.

### Option B - N10 on the host (fallback / early bring-up)

- **Driver:** `Lslidar_ROS2_driver` (packages `lslidar_driver` +
  `lslidar_msgs`). N10 support is on branch `N10_V1.0`; the upstream repo also
  references `LS-S1_V1.0`, so verify which branch contains N10 before cloning.
  It is tested upstream on Foxy/Humble; confirm it builds on Jazzy. Add it
  under `nav2_ws/src/` (or a separate colcon workspace) and build it in the
  image.
- **Interface:** use a USB-serial adapter (or the optional Ethernet module) and
  pass the device into the container with `--device /dev/ttyUSB0` (or
  `/dev/ttyACM0`).
- **Driver parameters:** `lidar_name: N10`, `interface_selection: serial`,
  `serial_port_: /dev/ttyUSB0`, `baud_rate: 230400`, `pubScan: true`,
  `scan_topic: /scan`, `frame_id: laser_link`, `min_range: 0.02`,
  `max_range: 12.0`.
- **Long cable:** USB/UART over a long cable is the weak point. 5 V drops and
  signal integrity degrade; use a powered hub or active USB extension, keep
  the cable as short as practical, and verify the scan rate stays at 6-12 Hz.
  The optional Ethernet adapter is the more robust path for a tethered robot.

### Shared

- **TF:** add a fixed `laser_link` joint to `base_link` in the URDF with the
  measured mount pose. The firmware/driver `frame_id` must match.
- **Sim:** the Gazebo GPU lidar remains the `/scan` stand-in; the adapter and
  Nav2 see the same topic on hardware.
- **Bring-up check:** `ros2 topic hz /scan`, `ros2 topic echo /scan --once`,
  and `ros2 run tf2_ros tf2_echo base_link laser_link`.

## IMU and GPS

The IMU is implemented on the interface side (2026-12-08); GPS stays in the
capability design for later.

- **IMU (done):** the firmware MPU-9250 component publishes raw
  `sensor_msgs/Imu` on `<name>_info` plus `sensor_msgs/MagneticField` on
  `<name>_mag`, with real diagonal covariances and
  `orientation_covariance[0] = -1` (no on-device fusion). The interface side:
  - `nav2_ws/urdf_modle/target_car.xacro` adds a fixed `imu_link` to
    `base_link` (mount pose is a placeholder until measured; the joint rpy
    must match the physical mounting because the EKF aligns the sensor
    through this TF).
  - `nav2_ws/imu_relay.py` forwards the firmware topics to the standard
    `/imu/data` and `/imu/mag`, so consumers survive a firmware rename.
    Launched by `hardware_launch.py imu:=true` with `imu_info_topic` /
    `imu_mag_topic` (defaults `/IMU_1_info`, `/IMU_1_mag`).
  - A `robot_localization` EKF (`nav2_ws/config/ekf.yaml`, node `ekf_filter`)
    fuses the bridge's open-loop `/odom` (pose x/y/yaw + twist vx/vyaw) with
    the IMU gyro z. It owns `odom -> base_footprint` while active - the bridge
    gets `publish_tf:=false` from the launch - and publishes
    `/odometry/filtered`, which the launch rewrites into the Nav2 odom topics
    (`controller_server`, `bt_navigator`, `velocity_smoother`).
  - Not fused yet: accelerometer (chassis vibration), magnetometer (needs
    hard/iron calibration), orientation (run `imu_filter_madgwick` on
    `/imu/data` if one is ever needed).
  - Covariances come from the firmware (`gyroNoiseDpsSqrtHz` /
    `accelNoiseUgSqrtHz` x DLPF bandwidth); zero covariance would make the EKF
    ignore the sensor or diverge. If yaw drifts while driving, raise
    `gyroNoiseDpsSqrtHz` so the EKF trusts the odometry model more.
  - Entity budget with the full sensor set: steer + drive + scan + imu + mag =
    5 publishers, 2 subscribers - inside `MAX_PUBLISHER 7` / `MAX_SUBSCRIBER 5`.
- **GPS:** `sensor_msgs/NavSatFix` on `<name>_info`; `navsat_transform_node`
  converts to map/odom and needs a datum plus a heading source. GPS is
  outdoor-only; do not let its absence block indoor navigation.
- **Fusion:** the local EKF (`odom` + `imu`) above is the first half of the
  standard `robot_localization` dual-EKF setup; a global EKF (`map` + GPS)
  would be the second.
- **Time:** micro-ROS time sync is already called in
  `MicroRosPublishers`. GPS time is separate; ensure the driver reports a
  valid stamp.

## Firmware constraints and known issues

1. **Entity capacity.** `include/main.h` has `MAX_PUBLISHER 7`,
   `MAX_SUBSCRIBER 5`, `MAX_SERVICES 1`. The **current baseline fits easily**:
   one steering servo + one drive servo + N10 scan = 3 publishers + 2
   subscribers. The budget becomes tight only when IMU, GPS, encoders, and
   multiple sonars are added (roughly 10 publishers and 4-8 subscribers). Then:
   - aggregate feedback into one `sensor_msgs/JointState` for all joints;
   - aggregate ranges into one `LaserScan` or custom array;
   - raise `RMW_UXRCE_MAX_*` and verify ESP32-S3 RAM/flash;
   - split across two ESP32 nodes.
   `MAX_SERVICES` is already capped by the prebuilt micro-ROS library, so
   raising limits may require rebuilding the micro-ROS libs.
2. **Agent port mismatch.** `startup.sh` defaults to `9999`;
   `ROSWeave/test/exampleConfig.json` uses `8888`. Set `wifi.port` to `9999`
   or run `startup.sh -p 8888`.
3. **Invalid example config.** `test/exampleConfig.json` uses `"SG_180"`;
   the firmware only accepts `SG90_180` or `SG90_360`.
4. **Custom interfaces are stale.** `mycontainer/src/custom_interfaces` is out
   of sync with `ROSWeave/extra_packages/custom_interfaces` (missing
   `GeoPoint.msg`) and is unused by the current standard-message firmware.
   Either sync or drop it.
5. **Joint/frame naming.** Firmware `jointName` defaults to the component
   name and `frameId` to `base_link`; the URDF expects names like
   `front_left_steer_joint`, `rear_left_wheel_joint`, and per-sensor links.
   Set these in the web UI/config.
6. **Large LaserScan messages.** A full N10 scan (~720 bins, ~2.9 KB) is much
   larger than the current servo/Range messages, and the default micro-ROS
   serial MTU is 512 B. Raise `RMW_UXRCE_MAX_TRANSPORT_MTU` +
   `RMW_UXRCE_STREAM_HISTORY` (and check ESP32-S3 RAM), rebuild the micro-ROS
   libs, or publish a decimated scan (e.g. 360 bins at 5-10 Hz, ~1.4 KB).
   ESP32 `LaserScan` publishing has known agent-deserialization failures at
   some sizes, so test the exact message size. This is the highest-risk part of
   running the N10 on the ESP32.

## ROSWeave changes required (firmware repo)

These are the changes needed in the `ROSWeave` repository, not the interface.
They are listed separately so the next session can work on either repo.

### Config schema and validation

- Add the `robot` block: `name`, `urdf_file` (or `urdf`), `kinematics`,
  `geometry`, and `frames`. `config.robot` is already preserved by
  `data/app.js`; it needs a schema, UI, and firmware consumer.
- Add per-component `accepts`, `provides`, `role`, and `pose`.
- Add the N10 component schema: `role: scan`, `provides: ["scan"]`,
  `config: { baud: 230400, txPin, rxPin, frameId: "laser_link",
  topic: "/scan", angleMin, angleMax, rangeMin, rangeMax, bins }`.
- Validate the complete document before connecting Wi-Fi or creating ROS
  entities:
  - role coverage matches `robot.kinematics` (e.g. Ackermann needs steer +
    drive roles; differential needs left/right drive);
  - every `jointName` and `frameId` resolves against the robot model;
  - the entity budget (`accepts`/`provides` counts) fits
    `MAX_PUBLISHER`/`MAX_SUBSCRIBER`;
  - servo type is supported (`SG90_180`/`SG90_360` today, plus a 270-degree
    mode if the front servo needs it);
  - range parameters are sane and HC-SR04 trigger/echo roles are distinct;
  - the scan component has valid UART pins/baud, `frameId`, and scan limits;
  - `wifi.port` matches the agent port;
  - component names are unique and ROS-safe.
- Default missing fields to current behaviour so old configs keep working.

### Web UI (`data/`)

- Add robot-model upload/edit (URDF/xacro file or a structured robot
  description) and include it in the saved config.
- Add UI fields for `robot.kinematics`, `geometry`, `frames`, and per-component
  `role`/`pose`.
- Add an N10 component type with UART pins/baud, `frameId`, and scan-limit
  fields.
- Add component types for IMU, GPS, and the chosen motor drivers as they are
  implemented. Hide or mark unimplemented types instead of advertising them.
- Keep `config.robot` when saving and reading (the read path already assigns
  `deviceDefinition = data.robot`).
- Validate client-side and show structured errors before `/api/save-config`.

### Firmware core

- Component factory: add IMU, GPS, and motor-driver components alongside Servo
  and HC-SR04. Each must publish/accept the standard messages for its declared
  capabilities.
- Add a shared capability/role registry so UI, validation, and factories use
  one source of truth.
- Aggregation to stay inside the entity budget:
  - one `sensor_msgs/JointState` for all joints instead of one per servo;
  - optionally one aggregated `LaserScan`/range message instead of one
    `Range` publisher per sonar.
- N10 component: own the UART, parse the 58-byte `0xA5 0x5A` packets with
  CRC8, assemble a full revolution, and publish `sensor_msgs/LaserScan` with
  `frame_id: laser_link` and a synced stamp. Run the parser in its own task
  (or non-blocking poll) so `spin()`/`delay(SPINTIME_MS)` is not blocked.
- Validate the N10 parser offline against packets captured with a USB-serial
  adapter before debugging it on the ESP32.
- Verify `RMW_UXRCE_MAX_TRANSPORT_MTU` and stream buffers for the ~2.9 KB
  scan. Decimate the scan or rebuild the micro-ROS libs if publishing fails.
- Power the N10 from a separate 5 V regulator or powered hub; USB current
  limits and motor noise on the 5 V rail are the main hardware risks.
- IMU: publish `sensor_msgs/Imu` with real covariances.
- GPS: publish `sensor_msgs/NavSatFix` with a valid timestamp.
- Motor drivers: publish encoder feedback as `JointState`/`Odometry` when
  encoders exist; otherwise document open-loop behaviour.
- Capacity: adjust `MAX_PUBLISHER`/`MAX_SUBSCRIBER`/`MAX_SERVICES` only after
  checking the prebuilt micro-ROS limits and ESP32-S3 RAM/flash.
- Time: `rmw_uros_sync_session` is already called in `MicroRosPublishers`;
  keep it and make sure IMU/GPS stamps use it.

### Storage and HTTP API

- Store `robot.urdf` (and optionally a backup) in SPIFFS next to
  `config.json`/`config.bak`.
- `POST /api/save-config` must accept and persist the `robot` block.
- Add an upload endpoint for the robot model (e.g. `POST /api/upload-robot`) and
  a download endpoint (`GET /robot.urdf`) so the interface can fetch it in
  config mode.
- Enforce a maximum body/file size, validate JSON and URDF before replacing
  active files, and keep the existing atomic swap behaviour.
- Do not log Wi-Fi credentials; the current code still prints the password.

### Docs and tests

- Fix `test/exampleConfig.json`: `SG_180` -> `SG90_180`, and add
  `jointName`, `frameId`, `role`, and a `robot` block.
- Update the README component/topic table with IMU, GPS, and motor drivers,
  and document the `robot` schema and the model-upload flow.
- Sync or remove `extra_packages/custom_interfaces` versus the interface's
  `mycontainer/src/custom_interfaces` (they differ by `GeoPoint.msg`).
- Add host-side tests for schema validation, role coverage, capacity budget,
  and factory success/failure.

### Sequencing

1. Freeze the schema and validation first, so the interface can consume a
   stable contract.
2. Add the UI upload and storage path.
3. N10: bring it up on the host first, capture raw packets, and unit-test the
   parser. Then port the parser to the ESP32 and publish `LaserScan` there.
4. Implement one motor type end-to-end (servo already exists), then IMU, then
   GPS.
5. Add aggregation only when the entity budget requires it.

## Phased plan

Repo tags: `[I]` = ROSWeave_Interface, `[F]` = ROSWeave firmware.

- **Phase 1 - contract `[I]+[F]`:** freeze `accepts`/`provides`,
  `robot.kinematics`, `role`, `pose`, and the capacity budget. Keep interface
  code free of servo/Ackermann specifics.
- **Phase 2 - sim first `[I]`:** switch the Gazebo model to
  `gz-sim-ackermann-steering-system`; build the kinematics + actuator plugin
  framework against the sim.
- **Phase 3 - hardware bringup `[I]`:** add `startup.sh -m hardware` with
  `robot_state_publisher`, the Ackermann adapter, and Nav2 using `/scan`
  (AMCL or `slam_toolbox`). Use the host-side N10 driver for early bring-up
  and as the fallback. Disable the sim `joint_state_publisher` on hardware.
  Keep map-free + `RangeSensorLayer` as a fallback if the lidar is not
  connected.
- **Phase 4 - model `[I]`:** create `ros_weave_description` with STL visuals
  and simplified collision; add `mounts.yaml`; calibrate the lidar and sensor
  poses.
- **Phase 5 - N10 on ROSWeave + localization `[I]+[F]`:** first validate the
  host driver (`/scan`, `laser_link`, scan rate). Then port the parser to the
  ESP32 (UART, packet assembly, `LaserScan`, MTU/buffer check), switch the
  interface to the firmware `/scan`, and map with `slam_toolbox` / localize
  with `nav2_amcl`.
- **Phase 6 - future sensors `[I]+[F]`:** IMU -> EKF and GPS ->
  `navsat_transform` (outdoor only), if the project needs them later.
- **Phase 7 - config upload `[I]+[F]`:** UI uploads `robot` block +
  `robot.urdf`; interface consumes them (host copy first,
  `/robot_description` topic later).

## Open questions for next session

1. **Front steering servo type:** 180-degree (fits `SG90_180`), 270-degree
   (needs a configurable angle range in firmware), or something else? This
   decides whether the firmware needs a new servo mode.
2. **N10 on the ESP32:** which free UART pins, is the unit 3.3 V or 5 V logic,
   and what powers it (ESP32 5 V pin vs separate regulator)? Do we keep the
   host-side driver as a permanent fallback?
3. **Scan budget:** how many bins and what rate can the firmware publish
   without MTU/buffer problems? 720 bins at 10 Hz is the default assumption;
   360 bins at 5-10 Hz is the safe fallback.
4. **Measured geometry:** resolved; the values are encoded in
   `nav2_ws/urdf_modle/target_car.xacro`.
5. **Open-loop calibration:** measured linear speed at full drive command
   and the real wheel radius, so `maxSpeed` and `odom_scale` can be set.
6. **Model source:** should the interface generate the URDF from the config
   (components + mounts), or accept an uploaded URDF maintained in CAD?
7. **Tether:** cable length and whether to use a powered hub or a separate 5 V
   supply for the ESP32 + N10.

## Validation checklist

1. `ros2 topic list` shows `/cmd_vel`, `/odom`, `/joint_states`, and `/scan`.
2. `ros2 topic hz /scan` shows 6-12 Hz from the N10, and
   `ros2 run tf2_ros tf2_echo base_link laser_link` resolves.
3. `ros2 topic echo /joint_states` shows names matching the URDF.
4. `ros2 run tf2_ros tf2_echo odom base_footprint` and `map odom` resolve.
5. Publishing `/cmd_vel` produces the expected servo targets (steer within
   `[0, pi]`, drive within `+/- maxSpeed`).
6. A Nav2 goal moves the car in sim and on hardware.
7. Reverse check: give a goal that is only reachable backwards (behind the car
   or past a wall) and confirm the planner reports `REEDS_SHEPP`, MPPI logs
   `PathAngleCritic ... Mode set to: No Directional Preference`, the car pauses
   at the cusp, then reverses and turns instead of looping forward. A second
   goal from the same pose must replan, not report `Failed to make progress`.
8. Near-obstacle check: drive past the central block, then aim at a goal just
   south of it (e.g. `(0.96, 0.69)` from the north). The car must not stop with
   its footprint inside the block; if the planner briefly reports
   `Start occupied`, the tree must clear the costmaps and back up, then replan.
   Confirm with `ros2 run tf2_ros tf2_echo map base_link` that the reported
   pose does not sit inside the map block.
9. Map/world alignment: in RViz the laser scan edges must lie on the map's
   block and wall cells. A one-cell offset means `demo_world.sdf` and
   `maps/map.pgm` disagree and AMCL will drift.
10. Goal-driven mapping: `./startup.sh -m map` shows `/map` growing, and
    `ros2 run tf2_tools view_frames` shows `map -> odom -> base_footprint`.
11. Goal navigation: use **2D Goal Pose** in RViz to click a free cell inside
    the current map. The car plans, drives, and the map grows along the route.
    It does not try to cover the whole room.
12. Hardware parity: the same `slam:=true` arguments behave the same on
    `-m hardware` once `/scan` exists.
13. IMU static: `ros2 topic echo /IMU_1_info --once` shows `az ~ 9.81` flat,
    `wz ~ 0`, non-zero covariances, `frame_id: imu_link`; the relayed
    `/imu/data` runs at ~50 Hz.
14. IMU TF: `ros2 run tf2_ros tf2_echo base_link imu_link` resolves.
15. IMU fusion: with `imu:=true`, `ros2 topic echo /odometry/filtered --once`
    carries pose + twist, `tf2_echo odom base_footprint` resolves (the EKF
    owns it, the bridge log says `publish_tf=false`), and a driven arc shows
    less yaw drift than the raw `/odom`.
16. IMU off: the default hardware launch still has the bridge publishing
    `odom -> base_footprint` and no EKF process.

## Relevant files

- `startup.sh` - modes, container launch, agent port.
- `nav2_ws/launch/simulation_launch.py` - Gazebo, bridge, odom TF.
- `nav2_ws/launch/nav2_demo_launch.py` - sim + RViz + Nav2; `slam:=true`
  swaps the static map for `slam_toolbox`, `explore:=true` adds full-map
  frontier exploration.
- `nav2_ws/launch/preview_launch.py` - robot_state_publisher, joint state
  publisher, RViz.
- `nav2_ws/launch/hardware_launch.py` - hardware bringup: model, bridge, RViz,
  optional Nav2, SLAM and frontier exploration.
- `nav2_ws/launch/robot_preview.rviz` - sim demo, fixed frame `map`.
- `nav2_ws/launch/robot_preview_mapping.rviz` - SLAM + Nav2 + frontiers, fixed
  frame `map`.
- `nav2_ws/launch/robot_preview_hardware.rviz` - hardware without a map, fixed
  frame `odom`.
- `nav2_ws/launch/robot_preview_static.rviz` - standalone preview, fixed frame
  `base_footprint`.
- `nav2_ws/hardware_bridge.py` - `/cmd_vel` <-> servo topics, `/odom`,
  `/joint_states`, odom TF (`publish_tf` parameter hands the TF over to the
  EKF when `imu:=true`).
- `nav2_ws/imu_relay.py` - firmware IMU topics -> `/imu/data`, `/imu/mag`.
- `nav2_ws/config/ekf.yaml` - robot_localization EKF (odom + IMU gyro).
- `nav2_ws/config/hardware_bridge.yaml` - bridge geometry, servo signs, topic
  and joint names.
- `nav2_ws/config/explore_lite.yaml` - frontier exploration tuning for this
  car.
- `nav2_ws/urdf_modle/target_car.xacro` - measured robot model, used as the
  default by the preview, simulation, and demo launches.
- `nav2_ws/config/nav2_ackermann.yaml` - Ackermann-tuned Nav2 parameters used
  by the demo, plus the `slam_toolbox` section used when `slam:=true`.
- `nav2_ws/config/navigate_to_pose_ackermann.xml` - behavior tree for the demo;
  `BackUp` instead of `Spin` recovery and no `WouldA*RecoveryHelp` gating, so
  `Start occupied` failures also trigger recovery.
- `nav2_ws/urdf_modle/simple_car.xacro` / `.sdf` - old generic placeholder,
  kept for reference.
- `nav2_ws/odom_tf_publisher.py` - `/odom` -> TF.
- `nav2_ws/publish_initial_pose.py` - default AMCL pose.
- `nav2_ws/src/lslidar_driver` - to add: host-side N10 driver (Option B
  fallback).
- `nav2_ws/src/ros_weave_description` - to add: STL meshes + URDF.
- `ROSWeave/src/Configuration.cpp` - component factory and config parsing.
- `ROSWeave/lib/Motor/src/ServoMotor.cpp` - servo topics and semantics.
- `ROSWeave/lib/RangeSensor/src/HC-SR04.cpp` - Range topic and defaults.
- `ROSWeave/lib/Lidar/src/N10.cpp` - to add: N10 UART parser + LaserScan
  publisher.
- `ROSWeave/include/main.h` - entity capacity limits.
- `ROSWeave/data/app.js` - config generation and preserved `robot` slot.

## Implementation status (2026-12-07)

On branch `adapter-development`. The real car drives and is calibrated; the
autonomy stack is validated in the Gazebo demo.

Done:

- `nav2_ws/hardware_bridge.py`: `/cmd_vel` -> `/steer_target` +
  `/drive_target`; `/steer_info` + `/drive_info` -> merged `/joint_states`;
  commanded-speed odometry -> `/odom` + `odom -> base_footprint`; a 0.5 s
  `/cmd_vel` timeout; mirrored joints for the single steer/drive servos.
- Steering table calibration (non-linear, asymmetric linkage) and
  `odom_scale: 0.865`; the `v=0.05, w=0.05` floor arc matched a 1.0 m radius
  quarter circle.
- All six movable joints are published (`front_*_steer_joint`,
  `front_*_wheel_joint`, `rear_*_wheel_joint`), so the TF tree is connected.
- Per-mode RViz configs (`map`, `odom`, `base_footprint`) and Transient Local
  for `/robot_description`, so the model no longer fails to load.
- `nav2_ws/config/hardware_bridge.yaml`: geometry, servo table, topic and
  joint names.
- `nav2_ws/launch/hardware_launch.py`: shared xacro + bridge + RViz, with
  optional Nav2, `slam:=true` and `explore:=true`.
- Online SLAM (`slam_toolbox` section in `nav2_ackermann.yaml`) and goal-driven
  Nav2 on the live map.
- `explore_lite` frontier exploration is available via `explore:=true`, but it
  is off by default because it maps the whole reachable area.
- `startup.sh -m map` runs the sim demo with SLAM + Nav2 and no explorer.
- `teleop_twist_keyboard` added to the image.
- IMU fusion (2026-12-08): `imu_link` in `target_car.xacro`, `imu_relay.py`
  (`/imu/data`, `/imu/mag`), `robot_localization` EKF (`config/ekf.yaml`),
  and `hardware_launch.py imu:=true` wiring (bridge `publish_tf:=false`,
  Nav2 odom topics rewritten to `/odometry/filtered`). Verified end-to-end in
  the container with a synthetic 50 Hz IMU + `/cmd_vel`: the EKF tracks the
  gyro yaw rate and publishes the fused TF. Default launch (no `imu:=true`)
  is unchanged.

Not done yet:

- firmware config for the two servos (no firmware code change is needed);
- IMU mount pose measurement (placeholder in `target_car.xacro`) and
  magnetometer hard/iron calibration;
- N10 `/scan` (host driver first);
- Nav2/SLAM on the real car (needs `/scan`);
- firmware command watchdog;
- the plugin/kinematics refactor, deliberately deferred.
