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
```

- `preview` starts the micro-ROS agent, robot state publishers, and RViz.
- `sim` starts the agent, Gazebo with the demo room, the simulated car, and bridges `/clock`, `/cmd_vel`, `/odom`, and `/scan`. The odometry is converted into the `odom -> base_footprint` transform.
- `agent` starts only the micro-ROS agent and follows its logs.
- `demo` starts the micro-ROS agent, Gazebo with the demo room, the simulated car, RViz, and the Nav2 navigation stack with a pre-built map.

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

## Hardware integration

The simulation above is self-contained and never talks to the ESP32. The plan
for making it compatible with the ROSWeave firmware (capability contract,
Ackermann kinematics, robot-model upload, range-sensor navigation, and open
questions) is recorded in [`docs/README.md`](docs/README.md).
