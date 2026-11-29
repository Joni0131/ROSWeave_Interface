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
- `sim` starts the agent, Gazebo, the simulated car, and bridges `/clock`, `/cmd_vel`, `/odom`, and `/tf`.
- `agent` starts only the micro-ROS agent and follows its logs.
- `demo` starts the micro-ROS agent, Gazebo, the simulated car, RViz, and the Nav2 navigation stack with a pre-built map.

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
2. Once RViz and Gazebo are open, use the **"2D Pose Estimate"** button in RViz to tell Nav2 where the robot is on the map.
3. Use the **"Nav2 Goal"** button in RViz to click a destination on the map. The robot will plan a path and move to the target.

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
