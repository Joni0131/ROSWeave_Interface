# ROSWeave_Interface patch report

Repository: https://github.com/Joni0131/ROSWeave_Interface  
Reviewed base commit: `6724a07dcfe4525cb1166cbda9845d5f4b49b827`  
Patch: `ROSWEAVE_INTERFACE_FIXES.patch`

## Scope

This patch turns the companion repository's existing micro-ROS/RViz proof of concept into three explicit workflows:

- `preview`: micro-ROS agent plus Xacro/URDF preview in RViz;
- `sim`: micro-ROS agent plus Gazebo, model spawning, differential drive, and ROS/Gazebo topic bridges;
- `agent`: headless micro-ROS agent only.

The changes preserve ROS 2 Jazzy, Podman, the UDP4 agent default, the existing custom interfaces, and the existing robot assets.

## Findings and changes

### 1. Command-line parsing makes documented flags unreliable

The original `getopts` string declares both `-h` and `-f` as options requiring arguments, although their handlers treat them as switches. Missing option arguments are also not handled.

Original locations:

- https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/startup.sh#L17-L53

Patch locations:

- `startup.sh:16-47`

Change: define `-h` and `-f` as switches, add `-m preview|sim|agent`, report missing/invalid arguments, validate the port and mode, and provide accurate help text.

### 2. Startup depends on the caller's current directory

The original defaults use `./nav2_ws` and `./mycontainer`, so invoking the script outside the repository root fails or mounts the wrong path.

Original locations:

- https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/startup.sh#L12-L15

Patch locations:

- `startup.sh:5-14`
- `startup.sh:49-56`

Change: resolve defaults relative to the script directory and fail early when Podman, the workspace, the Dockerfile, the port, or the mode is invalid.

### 3. Container startup assumes GUI state and excessive privileges

The original command always requires `DISPLAY` and `XAUTHORITY`, creates an X11 socket directory even when the host does not provide one, and runs the container with `--privileged`. This prevents agent-only use and grants broader access than this workflow needs.

Original locations:

- https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/startup.sh#L80-L101

Patch locations:

- `startup.sh:73-95`

Change: make X11 mounts conditional on GUI modes, mount Xauthority only when it exists, remove `--privileged`, retain host networking for UDP discovery/transport, and stop the container through an exit/signal trap.

### 4. Every run recreates a virtual environment and always chooses SDF preview

The original script creates a venv, installs requirements, defines two preview commands, and then unconditionally executes the SDF command. This makes startup slow and bypasses the Xacro/URDF preview path.

Original locations:

- https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/startup.sh#L105-L120

Patch locations:

- `startup.sh:97-112`

Change: use dependencies already installed in the image and select the ROS launch file from the requested mode. Agent mode follows the agent logs without requiring a display.

### 5. The preview launch mixes direct-script arguments with ROS launch semantics

The original launch function requires a Python-only `file_format` argument. Standard `ros2 launch` calls it without that value, which raises `ValueError`. The SDF option is also passed through Xacro into `robot_state_publisher`, which expects a URDF robot description rather than SDF.

Original locations:

- https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/nav2_ws/launch/preview_launch.py#L21-L41
- https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/nav2_ws/launch/preview_launch.py#L58-L81

Patch locations:

- `nav2_ws/launch/preview_launch.py:10-63`

Change: expose a conventional no-argument `generate_launch_description()`, use the Xacro/URDF model consistently, share one typed robot description between publishers, and retain configurable model, GUI, and RViz arguments.

### 6. Gazebo packages are present, but no simulation is launched

The repository contains an SDF asset, but startup only opens the preview script. There is no Gazebo launch, model spawn action, or ROS/Gazebo bridge.

Original locations:

- https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/startup.sh#L105-L120
- https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/nav2_ws/urdf_modle/simple_car.sdf#L200-L213

Patch locations:

- `nav2_ws/launch/simulation_launch.py:10-74` (new file)
- `startup.sh:102-112`

Change: expand the SDF Xacro, launch Gazebo Harmonic with an empty world, spawn `simple_pickup` after model generation, and bridge:

- `/clock`: Gazebo to ROS;
- `/cmd_vel`: ROS to Gazebo;
- `/odom`: Gazebo to ROS.

The bridge directions are explicit to avoid feedback loops.

### 7. Simulation mass is assigned to the virtual footprint instead of the chassis

The original SDF gives a mass/inertia block to `base_footprint`, while the colliding `base_link` chassis has no inertia. It also lacks a drive-system plugin, so publishing velocity cannot move the model.

Original locations:

- https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/nav2_ws/urdf_modle/simple_car.sdf#L165-L189
- https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/nav2_ws/urdf_modle/simple_car.sdf#L200-L213

Patch locations:

- `nav2_ws/urdf_modle/simple_car.sdf:175-189`
- `nav2_ws/urdf_modle/simple_car.sdf:212-221`

Change: assign the configured chassis mass and box inertia to `base_link`, leave `base_footprint` virtual, and add Gazebo's differential-drive system using the two rear wheel joints. The plugin consumes `/cmd_vel` and publishes `/odom` with `odom` and `base_link` frames.

### 8. The image can silently omit required Gazebo packages

The original Gazebo installation ends in `|| true`, allowing the image build to succeed when installation fails. The bridge and simulation packages are not named explicitly.

Original locations:

- https://github.com/Joni0131/ROSWeave_Interface/blob/6724a07dcfe4525cb1166cbda9845d5f4b49b827/mycontainer/Dockerfile#L35-L52

Patch locations:

- `mycontainer/Dockerfile:35-56`

Change: make rosdep initialization tolerant only of an absent old source file, remove the blanket package-install suppression, and explicitly install `ros-jazzy-ros-gz`, `ros-jazzy-ros-gz-bridge`, and `ros-jazzy-ros-gz-sim`.

### 9. The repository has no reproducible usage documentation

The original repository has no README explaining host requirements, X11 access, available workflows, rebuild behavior, ports, or a simulation smoke test.

Patch locations:

- `README.md:1-53` (new file)
- `.gitattributes:1` (new file)

Change: document Linux/Podman/X11 requirements, all three modes, force rebuilding, velocity/odometry smoke tests, and enforce LF line endings for shell scripts.

## Files changed

- `.gitattributes` (new)
- `README.md` (new)
- `mycontainer/Dockerfile`
- `nav2_ws/launch/preview_launch.py`
- `nav2_ws/launch/simulation_launch.py` (new)
- `nav2_ws/urdf_modle/simple_car.sdf`
- `startup.sh`

## Validation performed

The patch was generated against commit `6724a07dcfe4525cb1166cbda9845d5f4b49b827`, applied to a clean disposable checkout, and checked with:

```bash
git apply --check ROSWEAVE_INTERFACE_FIXES.patch
bash -n startup.sh
python -m py_compile nav2_ws/launch/preview_launch.py nav2_ws/launch/simulation_launch.py
git diff --check
```

The Xacro, SDF, and package XML sources were also parsed as XML.

Podman and Xacro are unavailable in the Windows review environment. Therefore, image construction, Gazebo startup, model spawning, GUI/X11 behavior, micro-ROS connectivity, and actual `/cmd_vel`/`/odom` traffic still require testing on a Linux host.

## Apply and test

From a clean checkout of the reviewed commit:

```bash
git apply --check ROSWEAVE_INTERFACE_FIXES.patch
git apply ROSWEAVE_INTERFACE_FIXES.patch
./startup.sh -f -m sim
```

Then run the two smoke-test commands documented in `README.md`. For hardware integration, also run `./startup.sh -m agent` and verify that the ESP32 creates the expected ROS entities over UDP port 9999.
