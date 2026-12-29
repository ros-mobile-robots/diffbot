#!/usr/bin/env bash
# devcontainer.json runs this script once in each new dev container.
# 1. Load ROS Noetic and enter the catkin workspace.
# 2. Import missing repositories from diffbot_dev.repos.
# 3. Install dependencies added since the image was built.
# 4. Build the workspace on top of ROS Noetic.
# 5. Load the workspace in new interactive Bash shells.
# Omit -u because Noetic's setup.bash reads ROS_MASTER_URI even when it's unset.
set -eo pipefail

prepare_workspace() {
    # shellcheck source=/dev/null
    source /opt/ros/noetic/setup.bash
    cd ~/catkin_ws
}

import_repositories() {
    # The file lists rplidar_ros, remo_description and robot_component_models. Keep local
    # checkouts when setup runs again. CONTRIBUTING.md explains how to update them.
    vcs import --skip-existing < src/diffbot/diffbot_dev.repos
}

install_dependencies() {
    sudo apt-get update
    rosdep install --from-paths src --ignore-src --rosdistro noetic -y
}

build_workspace() {
    catkin config --extend /opt/ros/noetic
    catkin build
}

configure_bash() {
    # Match the whole line as plain text so repeated runs add it only once.
    local -r setup_line="source ~/catkin_ws/devel/setup.bash"
    grep -qxF "$setup_line" ~/.bashrc || echo "$setup_line" >> ~/.bashrc
}

main() {
    prepare_workspace
    import_repositories
    install_dependencies
    build_workspace
    configure_bash
}

main "$@"
