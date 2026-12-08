# ROSWeave Interface

Companion ROS 2 Jazzy environment for [ROSWeave](https://github.com/Joni0131/ROSWeave). It builds a Podman image containing the micro-ROS agent, the project interfaces, RViz, and Gazebo Harmonic integration.

## Requirements

- Linux host with Podman
- X11 display access for `preview` and `sim` modes
- An ESP32 running ROSWeave for hardware use

Allow the root user in the container to reach the current X server when required by your distribution:

```bash
xhost +si:localuser:root
```

## Run

The script resolves its files relative to its own location, so it can be invoked from any directory.

```bash
./startup.sh -m preview
./startup.sh -m sim
./startup.sh -m agent
./startup.sh -m demo
./startup.sh -m map
./startup.sh -m hardware
```

- `preview` starts the micro-ROS agent, robot state publishers, and RViz.
- `sim` starts the agent, Gazebo with the demo room, the simulated car, and bridges `/clock`, `/cmd_vel`, `/odom`, and `/scan`. The odometry is converted into the `odom -> base_footprint` transform.
- `agent` starts only the micro-ROS agent and follows its logs.
- `demo` starts the micro-ROS agent, Gazebo with the demo room, the simulated car, RViz, and the Nav2 navigation stack with a pre-built map.
- `map` is `demo` with SLAM instead of the pre-built map: `slam_toolbox` builds the map while Nav2 drives to the goal you set. It does not start a frontier explorer, so it maps only the route you ask for.
- `hardware` starts the agent, `robot_state_publisher` with the same `target_car.xacro`, the hardware bridge, and RViz. It talks to the real ESP32 and does not start Gazebo.

Any launch argument can be passed through with `-x`, for example
`./startup.sh -m hardware -x "nav2:=true"`.

Force an image rebuild after changing the Dockerfile:

```bash
./startup.sh -f -m sim
```

The agent listens on UDP port `9999` by default. Override it with `-p PORT` or inspect every option with `./startup.sh -h`.

## Navigation Demo

To run a full Nav2 navigation demo:

1. Start the demo mode:
   ```bash
   sudo DISPLAY=$DISPLAY XAUTHORITY=$XAUTHORITY ./startup.sh -m demo
   ```
2. The demo publishes a default AMCL initial pose at `(0, 0)` in the map frame. Replace it with the **2D Pose Estimate** tool if the simulated robot has moved or is at another location.
3. Wait until the local costmap becomes active and verify the transform chain `map -> odom -> base_footprint -> base_link`.
4. Use **Nav2 Goal** to click a destination on the map. Click to set the position, then drag to set the final heading.
5. Set RViz **Fixed Frame** to `map`, and enable **Map**, **RobotModel**, **LaserScan**, and **TF** if the display is incomplete.

## Goal-driven mapping

`map` mode is for "drive to this point and build the map along the way". It
starts Gazebo, SLAM, Nav2, and RViz, but no frontier explorer, so the car does
not try to cover the whole room.

```bash
./startup.sh -m map
```

1. Wait for `map -> odom -> base_footprint` in RViz.
2. Use **2D Goal Pose** to click a free cell inside the current map. The car
   plans, drives, and the map grows as the lidar sees more.
3. Keep clicking goals; stop when the map covers the route you care about.

The goal must be inside the current map bounds: Nav2's global costmap is sized
to the live SLAM map, so a point far outside the mapped area is rejected even
with `allow_unknown: true`. Goals near the edge work and extend the map as the
car drives.

On the real car, once `/scan` exists, the same stack is:

```bash
./startup.sh -m hardware -x "nav2:=true slam:=true \
  rvizconfig:=/root/nav2_ws/launch/robot_preview_mapping.rviz"
```

Full-map frontier exploration is a separate opt-in (`explore:=true`); it is
not part of `map` mode and starts driving as soon as Nav2 is active.

## Simulation smoke test

With simulation running, publish a forward velocity from another shell:

```bash
podman exec -it $(podman ps -q --filter ancestor=ros_weave:latest | head -n1) bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"'
```

Confirm odometry and TF are bridged:

```bash
podman exec -it $(podman ps -q --filter ancestor=ros_weave:latest | head -n1) bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 topic echo /odom --once'

podman exec -it $(podman ps -q --filter ancestor=ros_weave:latest | head -n1) bash -lc \
  'source /opt/ros/jazzy/setup.bash && timeout 5 ros2 run tf2_ros tf2_echo odom base_link'
```

## Hardware mode

`hardware` runs the real car with the same model, topics, and frames as the
demo. The bridge in `nav2_ws/hardware_bridge.py` turns `/cmd_vel` into the
ROSWeave servo topics and publishes `/odom`, `/joint_states`, and
`odom -> base_footprint`, so Nav2 and RViz do not need to change.

The firmware config needs two `Servo` components and must use agent port
`9999`:

| Component | `type` | `jointName` | Topics |
|---|---|---|---|
| `steer` | `SG90_180` | `front_left_steer_joint` | `/steer_target`, `/steer_info` |
| `drive` | `SG90_360` | `rear_left_wheel_joint` | `/drive_target`, `/drive_info` |

Geometry and servo signs are in `nav2_ws/config/hardware_bridge.yaml`; they
must match `urdf_modle/target_car.xacro`. If a servo is mounted mirrored, flip
`steer_sign` or `drive_sign`; if the steering is off-centre, adjust
`steer_center`; if the linkage is not 1:1, adjust `steer_ratio`.

First bring-up (teleop, no map or lidar needed):

```bash
./startup.sh -f -m hardware
```

`-f` rebuilds the image once, because the Dockerfile now installs
`teleop_twist_keyboard`. In another shell, publish a slow forward command:

```bash
podman exec -it $(podman ps -q --filter ancestor=ros_weave:latest | head -n1) bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"'
```

For manual driving, run `ros2 run teleop_twist_keyboard teleop_twist_keyboard`
inside the container. Check the contract:

```bash
podman exec -it $(podman ps -q --filter ancestor=ros_weave:latest | head -n1) bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 topic echo /joint_states --once'

podman exec -it $(podman ps -q --filter ancestor=ros_weave:latest | head -n1) bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 topic echo /odom --once'

podman exec -it $(podman ps -q --filter ancestor=ros_weave:latest | head -n1) bash -lc \
  'source /opt/ros/jazzy/setup.bash && timeout 5 ros2 run tf2_ros tf2_echo odom base_footprint'
```

The bridge stops the drive after `cmd_vel_timeout` (0.5 s) without a command.
It integrates the *commanded* speed, so odometry drifts; AMCL with the N10
corrects `map -> odom` once `/scan` exists.

Two calibrations matter for odometry: set the firmware `maxSpeed` to the wheel
speed reached at full PWM, and tune `odom_scale` by driving a measured
straight line. A wrong `maxSpeed` scales every distance.

### IMU fusion (optional)

The firmware `IMU` component (MPU-9250 / GY-9250 over I2C) publishes raw
`sensor_msgs/Imu` on `<name>_info` and `sensor_msgs/MagneticField` on
`<name>_mag` - no orientation estimate (`orientation_covariance[0] = -1`), so
the fusion runs on the PC. Set the component's `frameId` to `imu_link`; the
URDF now has that link, and the EKF aligns the IMU through its fixed joint.

`imu:=true` starts the fusion pipeline:

- `imu_relay.py` forwards the firmware topics to the standard `/imu/data` and
  `/imu/mag`.
- A `robot_localization` EKF fuses the bridge's open-loop `/odom` with the IMU
  gyro. It takes over the `odom -> base_footprint` TF (the bridge stops
  publishing it) and publishes the fused pose on `/odometry/filtered`, which
  Nav2 and the velocity smoother then consume instead of the raw `/odom`.

The firmware IMU component must exist in the ESP32 config (type `IMU`, two
I2C pins, `frameId: imu_link`). Pass the firmware topic names when they differ
from the defaults:

```bash
./startup.sh -m hardware -x "imu:=true imu_info_topic:=/IMU_1_info"
```

Verify the sensor before trusting the fusion:

```bash
ros2 topic hz /imu/data                        # ~50 Hz
ros2 topic echo /IMU_1_info --once             # az ~ 9.81 flat, wz ~ 0
ros2 run tf2_ros tf2_echo base_link imu_link
ros2 topic echo /odometry/filtered --once      # fused pose + twist
```

Drive a known arc and compare `/odom` with `/odometry/filtered`: the filtered
yaw should hold through wheel slip and command gaps. If yaw drifts while
driving, raise `gyroNoiseDpsSqrtHz` in the firmware config (the EKF then
trusts the odometry model more), or re-measure the IMU mounting pose and set
it in `target_car.xacro`. The magnetometer needs hard/iron calibration before
it can anchor yaw; accelerometer fusion is off until chassis vibration is
characterized. See `nav2_ws/config/ekf.yaml` for the tunables.

Nav2 is opt-in because it needs `/scan` and a map:

```bash
./startup.sh -m hardware -x "nav2:=true"
```

The full compatibility plan (capability contract, Ackermann kinematics,
robot-model upload, and N10 on the ESP32) is in
[`docs/README.md`](docs/README.md).
