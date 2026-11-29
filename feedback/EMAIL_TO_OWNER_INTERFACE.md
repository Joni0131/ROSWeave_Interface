Subject: ROSWeave_Interface: Gazebo/Podman fixes and tested patch

Hi Joni,

I reviewed `ROSWeave_Interface` at commit `6724a07dcfe4525cb1166cbda9845d5f4b49b827` as the companion environment for ROSWeave. The repository already contains a useful ROS 2 Jazzy image, micro-ROS Agent, custom interfaces, robot models, and an RViz preview, but the current startup path does not launch a working Gazebo simulation.

I have attached:

- `ROSWEAVE_INTERFACE_FIXES.patch`
- `ROSWEAVE_INTERFACE_PATCH_REPORT.md`

The report contains the full rationale, exact original file/line links pinned to the reviewed commit, proposed patch locations, validation details, and remaining test requirements.

The patch makes these changes:

1. Fixes `startup.sh` option parsing, including the argument handling for `-h` and `-f`.
2. Resolves workspace and Dockerfile paths relative to the script instead of the caller's current directory.
3. Adds explicit `preview`, `sim`, and `agent` modes.
4. Removes the unconditional privileged container mode and makes X11/Xauthority mounts conditional on GUI use.
5. Adds early dependency/argument validation and reliable container cleanup.
6. Reworks the RViz preview into a conventional ROS 2 launch file using the URDF/Xacro model.
7. Adds a Gazebo launch that expands the SDF Xacro, starts Gazebo, spawns the car, and bridges `/clock`, `/cmd_vel`, and `/odom` in explicit directions.
8. Moves chassis inertia from the virtual footprint to `base_link` and adds a differential-drive Gazebo plugin.
9. Makes required `ros_gz` package installation fail visibly instead of hiding errors with `|| true`.
10. Adds a README with requirements, launch commands, rebuild instructions, and simulation smoke tests, plus LF enforcement for shell scripts.

Key original locations:

- Startup and mode behavior:
  https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/startup.sh#L17-L120
- Preview launch semantics:
  https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/nav2_ws/launch/preview_launch.py#L21-L81
- Gazebo dependency handling:
  https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/mycontainer/Dockerfile#L35-L52
- SDF inertia and missing drive behavior:
  https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/nav2_ws/urdf_modle/simple_car.sdf#L165-L213

Apply it from the repository root with:

    git apply --check ROSWEAVE_INTERFACE_FIXES.patch
    git apply ROSWEAVE_INTERFACE_FIXES.patch
    ./startup.sh -f -m sim

I validated clean patch application, Bash syntax, Python launch syntax, XML parsing, and `git diff --check`. I could not build or run the image because Podman and Xacro are unavailable in my Windows review environment. The Gazebo GUI, model spawn, topic bridge, differential drive, X11 behavior, and ESP32 connection should therefore be smoke-tested on a Linux Podman host before merging.

The patch intentionally stays within the repository's current ROS 2 Jazzy, Podman, micro-ROS, Xacro/SDF, and Fast DDS approach. It does not attempt to add Nav2 bringup, sensors, steering geometry, or hardware/simulation topic adaptation beyond the existing differential-drive model.

Thanks for publishing both ROSWeave repositories. The attached changes should make the companion repository much easier to reproduce and give it a concrete simulation path rather than only an RViz preview.

Best regards,
