#!/bin/bash
# Smoke test of the robot image without hardware. The Robot container workflow runs it
# directly in the image and through compose.yaml. It can't show that the Teensy or lidar work.
# 1. Find the ROS packages.
# 2. Check that the hardware programs are executable.
# 3. Expand both robot models.
# 4. Check the component meshes named by Remo's default model.
# 5. Start roscore and wait for the parameter server.
# 6. Parse the launch files and check the lidar node's namespace.
# 7. Start Remo's bringup and check the controllers, odometry topic and robot description.
# 8. Stop the bringup and roscore.
# To run it from the repository's root:
#   docker run --rm -v "$PWD/.docker/robot/smoke_test.sh:/smoke_test.sh:ro" diffbot-robot:noetic bash /smoke_test.sh
set -euo pipefail

readonly ROSCORE_ATTEMPTS=30
readonly CONTROLLER_ATTEMPTS=60
readonly RETRY_DELAY_S=1

check_packages() {
    echo "== The packages are found"
    local package
    local -a packages
    read -r -a packages <<< "$DIFFBOT_PACKAGES"
    for package in "${packages[@]}" rosserial_python teleop_twist_keyboard; do
        rospack find "$package"
    done
}

check_executable() {
    # catkin_find looks up the program in its package as rosrun and roslaunch do.
    local path
    path=$(catkin_find --libexec --first-only "$1" "$2")
    test -x "$path"
    echo "$path"
}

check_hardware_programs() {
    echo "== The programs for the hardware exist and are executable"
    check_executable diffbot_base diffbot_base
    check_executable rplidar_ros rplidarNode
    check_executable rosserial_python serial_node.py
}

expand_models() {
    echo "== Both robot models expand"
    local model package_dir links
    for model in remo diffbot; do
        package_dir=$(rospack find "${model}_description")
        xacro "$package_dir/urdf/$model.urdf.xacro" > "/tmp/$model.urdf"
        links=$(grep -c '<link ' "/tmp/$model.urdf")
        echo "$model: $links links"
    done
}

check_component_meshes() {
    echo "== The meshes of Remo's purchased parts are in the image"
    # xacro writes the package URIs without opening the files. Both wheels use the same file.
    local uris package_dir uri path
    if ! uris=$(grep -o 'package://robot_component_models/[^"]*' "$1" | sort -u); then
        echo "No robot_component_models meshes found in $1" >&2
        return 1
    fi
    package_dir=$(rospack find robot_component_models)
    while IFS= read -r uri; do
        path="$package_dir/${uri#package://robot_component_models/}"
        if [[ ! -f "$path" || ! -s "$path" ]]; then
            echo "Expected a nonempty regular mesh file at $path" >&2
            return 1
        fi
        echo "$path"
    done <<< "$uris"
}

start_roscore() {
    echo "== roscore starts"
    roscore > /tmp/roscore.log 2>&1 &
    readonly ROSCORE_PID=$!
    local attempt
    for ((attempt = 0; attempt < ROSCORE_ATTEMPTS; attempt++)); do
        rosparam get /rosdistro > /dev/null 2>&1 && break
        sleep "$RETRY_DELAY_S"
    done
    rosparam get /rosdistro
}

check_bringup_launch_files() {
    echo "== The launch files parse"
    local model
    for model in remo diffbot; do
        roslaunch --nodes diffbot_bringup bringup.launch model:="$model"
    done
}

check_lidar_namespace() {
    # --nodes gives the full node name without starting the lidar driver.
    roslaunch --nodes diffbot_bringup lidar.launch | grep -x /diffbot/rplidarNode
}

check_launch_files() {
    check_bringup_launch_files
    check_lidar_namespace
}

start_bringup() {
    echo "== Remo's bringup starts without hardware: the model loads and both controllers run"
    roslaunch diffbot_bringup bringup.launch model:=remo > /tmp/bringup.log 2>&1 &
    readonly BRINGUP_PID=$!
}

wait_for_controllers() {
    # Without the Teensy, rosserial can't open its port and the hardware interface gets no
    # wheel feedback ("No measured joint states publishers"). The controllers start anyway.
    local attempt running
    for ((attempt = 0; attempt < CONTROLLER_ATTEMPTS; attempt++)); do
        running=$(rosservice call /diffbot/controller_manager/list_controllers 2>/dev/null |
            grep -c 'state: "running"' || true)
        [ "$running" -eq 2 ] && break
        sleep "$RETRY_DELAY_S"
    done
    echo "running controllers: $running"
    [ "$running" -eq 2 ] || { cat /tmp/bringup.log; return 1; }
}

check_odometry_topic() {
    rostopic list | grep -x /diffbot/mobile_base_controller/odom
}

check_robot_description() {
    rosparam get /diffbot/robot_description | grep -c '<link ' > /dev/null
}

start_and_check_bringup() {
    start_bringup
    wait_for_controllers
    check_odometry_topic
    check_robot_description
}

stop_bringup_and_roscore() {
    kill "$BRINGUP_PID" "$ROSCORE_PID"
}

main() {
    check_packages
    check_hardware_programs
    expand_models
    check_component_meshes /tmp/remo.urdf
    start_roscore
    check_launch_files
    start_and_check_bringup
    stop_bringup_and_roscore
    echo "Smoke test passed"
}

main "$@"
