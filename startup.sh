#!/usr/bin/env bash

set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
force_rebuild=false
image_name="ros_weave"
tag_name="latest"
agent_port=9999
transport_layer="udp4"
local_workspace="$script_dir/nav2_ws"
temp_path="/tmp"
dockerfile_path="$script_dir/mycontainer"
mode="preview"

usage() {
    cat <<EOF
Usage: $0 [options]
  -h            Show this help message
  -f            Force rebuilding the image
  -i IMAGE      Image name (default: ros_weave)
  -t TAG        Image tag (default: latest)
  -p PORT       micro-ROS agent port (default: 9999)
  -l TRANSPORT  micro-ROS transport (default: udp4)
  -v PATH       Local ROS workspace (default: <script dir>/nav2_ws)
  -d PATH       Host temporary directory (default: /tmp)
  -b PATH       Container build context (default: <script dir>/mycontainer)
  -m MODE       preview, sim, agent, demo, map, or hardware (default: preview)
  -x ARGS       Extra ros2 launch arguments, e.g. -x "nav2:=true"
EOF
}

extra_args=""

while getopts ":hfi:t:p:l:v:d:b:m:x:" opt; do
    case "$opt" in
        h) usage; exit 0 ;;
        f) force_rebuild=true ;;
        i) image_name="$OPTARG" ;;
        t) tag_name="$OPTARG" ;;
        p) agent_port="$OPTARG" ;;
        l) transport_layer="$OPTARG" ;;
        v) local_workspace="$OPTARG" ;;
        d) temp_path="$OPTARG" ;;
        b) dockerfile_path="$OPTARG" ;;
        m) mode="$OPTARG" ;;
        x) extra_args="$OPTARG" ;;
        :) echo "Option -$OPTARG requires an argument" >&2; usage >&2; exit 2 ;;
        \?) echo "Invalid option: -$OPTARG" >&2; usage >&2; exit 2 ;;
    esac
done

command -v podman >/dev/null 2>&1 || { echo "podman is required" >&2; exit 1; }
[[ -d "$local_workspace" ]] || { echo "Workspace not found: $local_workspace" >&2; exit 1; }
[[ -f "$dockerfile_path/Dockerfile" ]] || { echo "Dockerfile not found: $dockerfile_path/Dockerfile" >&2; exit 1; }
[[ "$agent_port" =~ ^[0-9]+$ ]] || { echo "Port must be numeric: $agent_port" >&2; exit 2; }
case "$mode" in
    preview|sim|agent|demo|map|hardware) ;;
    *) echo "Mode must be preview, sim, agent, demo, map, or hardware" >&2; exit 2 ;;
esac

image="$image_name:$tag_name"
# podman ps -q prints one container id per line; keep them in an array so
# every id is passed as its own argument (unquoted string expansion would
# collapse newlines into a single word-split list).
readarray -t running_containers < <(podman ps -q --filter "ancestor=$image")
if ((${#running_containers[@]})); then
    echo "Stopping existing containers using $image"
    podman stop "${running_containers[@]}" >/dev/null
fi

if [[ "$force_rebuild" == true ]] && podman image exists "$image"; then
    podman rmi "$image"
fi
if ! podman image exists "$image"; then
    echo "Building $image"
    podman build -t "$image" -f "$dockerfile_path/Dockerfile" "$dockerfile_path"
fi

mkdir -p "$temp_path/.gazebo"
run_args=(
    run --detach --rm --net=host
    --volume "$local_workspace:/root/nav2_ws:rw"
    --volume "$temp_path/.gazebo:/root/.gazebo:rw"
    --device /dev/dri
    --shm-size=1g
)

if [[ "$mode" != "agent" ]]; then
    [[ -n "${DISPLAY:-}" ]] || { echo "DISPLAY must be set for $mode mode" >&2; exit 1; }
    [[ -d "$temp_path/.X11-unix" ]] || { echo "$temp_path/.X11-unix is not available" >&2; exit 1; }
    run_args+=(--env "DISPLAY=$DISPLAY" --volume "$temp_path/.X11-unix:/tmp/.X11-unix:rw")
    if [[ -n "${XAUTHORITY:-}" && -f "$XAUTHORITY" ]]; then
        run_args+=(--volume "$XAUTHORITY:/root/.Xauthority:ro" --env XAUTHORITY=/root/.Xauthority)
    fi
fi

container_id="$(podman "${run_args[@]}" "$image" "$transport_layer" -p "$agent_port")"
cleanup() {
    podman stop "$container_id" >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM
echo "micro-ROS agent container started: $container_id"

if [[ "$mode" == "agent" ]]; then
    podman logs --follow "$container_id"
    exit 0
fi

launch_file="preview_launch.py"
if [[ "$mode" == "sim" ]]; then
    launch_file="simulation_launch.py"
elif [[ "$mode" == "demo" ]]; then
    launch_file="nav2_demo_launch.py"
elif [[ "$mode" == "hardware" ]]; then
    launch_file="hardware_launch.py"
elif [[ "$mode" == "map" ]]; then
    # Goal-driven mapping: slam_toolbox builds the map, Nav2 drives to the
    # goal you click in RViz.  No frontier explorer, so it maps only the route
    # you ask for instead of trying to cover the whole room.
    launch_file="nav2_demo_launch.py"
    extra_args="${extra_args} slam:=true"
fi

# Keep launch arguments as separate array elements: string-concatenating them
# into one command line would split any argument containing spaces.
launch_args=(ros2 launch "/root/nav2_ws/launch/$launch_file")
if [[ -n "$extra_args" ]]; then
    read -r -a extra_launch_args <<< "$extra_args"
    launch_args+=("${extra_launch_args[@]}")
fi

exec_args=()
if [[ -t 0 && -t 1 ]]; then
    exec_args+=(--interactive --tty)
fi
# Do not use exec here: the EXIT trap must still run so the detached agent
# container is stopped when the launch process ends. The trailing `_` becomes
# $0 for `bash -lc`; the launch arguments arrive as "$@".
podman exec "${exec_args[@]}" "$container_id" bash -lc \
    'source /opt/ros/jazzy/setup.bash && source /root/uros_ws/install/setup.bash && "$@"' \
    _ "${launch_args[@]}"
