# DiffBot

[![CI](https://github.com/ros-mobile-robots/diffbot/actions/workflows/diffbot_ci_action.yml/badge.svg?branch=noetic-devel&event=push)](https://github.com/ros-mobile-robots/diffbot/actions/workflows/diffbot_ci_action.yml)
[![Firmware](https://github.com/ros-mobile-robots/diffbot/actions/workflows/firmware.yml/badge.svg?branch=noetic-devel&event=push)](https://github.com/ros-mobile-robots/diffbot/actions/workflows/firmware.yml)
[![Dev container](https://github.com/ros-mobile-robots/diffbot/actions/workflows/devcontainer.yml/badge.svg?branch=noetic-devel&event=push)](https://github.com/ros-mobile-robots/diffbot/actions/workflows/devcontainer.yml)
[![Robot container](https://github.com/ros-mobile-robots/diffbot/actions/workflows/robot_container.yml/badge.svg?branch=noetic-devel&event=push)](https://github.com/ros-mobile-robots/diffbot/actions/workflows/robot_container.yml)
[![Documentation CI](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io/actions/workflows/ci.yml/badge.svg)](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io/actions/workflows/ci.yml)

This repository holds the software of two differential drive robots, DiffBot and Remo. A differential drive robot steers with the speed difference between its two driven wheels. The [ROS 1 Noetic](https://wiki.ros.org/noetic) packages provide the drivers, the hardware interface, which connects ROS's controllers to the motors and encoders, and the configuration for simulation, mapping and navigation. The firmware runs on the robots' Teensy microcontroller and exchanges ROS messages with the Raspberry Pi over USB. [ros-mobile-robots.com](https://ros-mobile-robots.com) explains how the robots and their software work, and how to build them.

ROS Noetic is past its end of life. It runs on a current PC in a Docker container, as [Build](#build) shows, and [the port to ROS 2 is planned](#ros-2-and-what-comes-next).

**Where to start:** [build the workspace](#build), then [drive the robot in the simulation](#in-the-simulation) on your PC. For a real robot, continue with [Navigating and mapping on the real robot](#navigating-and-mapping-on-the-real-robot).

| DiffBot | Remo | Remo in Gazebo |
|:-------:|:----:|:--------------:|
| [<img src="https://raw.githubusercontent.com/ros-mobile-robots/ros-mobile-robots.github.io/main/docs/resources/diffbot/diffbot-front.png" width="300" alt="DiffBot from the front, with its RPLidar on the acrylic kit chassis">](https://fjp.at/projects/diffbot/) | [<img src="https://raw.githubusercontent.com/ros-mobile-robots/ros-mobile-robots.github.io/main/docs/resources/remo/remo_front_side.jpg" width="300" alt="Remo with its 3D printed frame, RPLidar, Raspberry Pi and camera">](https://ros-mobile-robots.com/hardware/) | [<img src="https://raw.githubusercontent.com/ros-mobile-robots/ros-mobile-robots.github.io/main/docs/resources/remo/remo-gazebo.png" width="300" alt="Remo in the Gazebo simulator">](https://ros-mobile-robots.com/diffbot_gazebo/) |

- **DiffBot:** built on the acrylic chassis of a robot kit, with a Grove I2C Motor Driver. The firmware has no motor controller for this driver yet, so DiffBot drives in the simulation only.
- **Remo:** a 3D printed, modular frame with mounts for several cameras and single board computers, with an Adafruit DC Motor + Stepper FeatherWing as its motor driver. The firmware drives this motor driver, so Remo is the robot to build. Its robot description is in [`remo_description`](https://github.com/ros-mobile-robots/remo_description), which this repository uses. That repository has empty placeholders for the printable 3D files (STL), and [3D Printing](https://ros-mobile-robots.com/hardware_setup/3D_print/) says how to get the files.

The pictured robots use a Raspberry Pi 4 B, a Teensy microcontroller, two DG01D-E gear motors with encoders, a SLAMTEC RPLidar A2M8 laser scanner (lidar) and a Bosch BNO055 inertial measurement unit (IMU). [Hardware](https://ros-mobile-robots.com/hardware/) describes the robots and their wiring.

**[Parts and where to buy them](https://ros-mobile-robots.com/components/):** the bill of materials (BOM) on ros-mobile-robots.com, with quantities, prices, stores and cheaper alternatives for some parts.

## Demonstration

Simultaneous localization and mapping (SLAM) and navigation, on the real robot and in the Gazebo simulator:

| Real robot: SLAM and navigation | Gazebo: SLAM | Gazebo: navigation |
|:-------------------------------:|:------------:|:------------------:|
| [<img src="https://img.youtube.com/vi/IcYkQyzUqik/hqdefault.jpg" width="250" alt="Video: mapping and navigating with the real robot">](https://youtu.be/IcYkQyzUqik) | [<img src="https://img.youtube.com/vi/gLlo5V-BZu0/hqdefault.jpg" width="250" alt="Video: mapping in Gazebo">](https://youtu.be/gLlo5V-BZu0) | [<img src="https://img.youtube.com/vi/2SwFTrJ1Ofg/hqdefault.jpg" width="250" alt="Video: navigation in Gazebo">](https://youtu.be/2SwFTrJ1Ofg) |

## Build

The quickest way is the dev container, a Docker image with ROS Noetic, the Gazebo simulator and everything the packages need. It works on Linux and on Windows with WSL 2. You need Docker and, on a Linux desktop, the package `xauth`, which lets the container's programs open windows on your screen. [Set Up Your PC](https://ros-mobile-robots.com/getting-started/set-up-your-pc/) shows how to install them. [Getting Started](https://ros-mobile-robots.com/getting-started/) takes you from a new PC to the simulated robot, and then to the real one.

Clone the repository, then open it in the container:

```console
git clone https://github.com/ros-mobile-robots/diffbot.git
cd diffbot
```

- **VS Code:** with the [Dev Containers extension](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-containers), open the folder and choose **Reopen in Container**.
- **Command line:** with the [Dev Container CLI](https://github.com/devcontainers/cli). The second line opens a shell in the container. For each further terminal, open a new terminal on the host and run that line again from the clone:

  ```console
  devcontainer up --workspace-folder . --config .devcontainer/noetic/devcontainer.json
  devcontainer exec --workspace-folder . --config .devcontainer/noetic/devcontainer.json bash
  ```

Creating the container clones [`rplidar_ros`](https://github.com/ros-mobile-robots/rplidar_ros/blob/0c474e311f925f81ffba97313745f80a2de02e68/README.md), [`remo_description`](https://ros-mobile-robots.com/packages/remo_description/) and [`robot_component_models`](https://github.com/ros-mobile-robots/robot_component_models/blob/1.0.0/README.md#parts). The setup script installs the packages' dependencies with [rosdep](https://ros-mobile-robots.com/processing_units/ros-setup/#dependencies-rosdep) and builds the workspace `~/catkin_ws` with [catkin](https://ros-mobile-robots.com/processing_units/ros-setup/#build-tool-catkin_tools). The first start takes a few minutes. Your clone is mounted at `~/catkin_ws/src/diffbot`.

If the list of repositories or their versions changes, [update the existing workspace](CONTRIBUTING.md#update-an-existing-workspace) before rebuilding. For changes to the code alone, build again in the container.

```console
cd ~/catkin_ws
catkin build
```

[Use the Dev Container](https://ros-mobile-robots.com/development/dev-container/) explains the container, its display access and its updates.

<details>
<summary><b>Without Docker, in a catkin workspace of your own</b></summary>

You need Ubuntu 20.04 with ROS Noetic Desktop-Full, which brings Gazebo and RViz, ROS's 3D viewer. ROS's [installation guide](https://wiki.ros.org/noetic/Installation/Ubuntu) installs it as the package `ros-noetic-desktop-full`. Then install these tools:

```console
sudo apt install python3-catkin-tools python3-vcstool python3-rosdep
sudo rosdep init   # once per computer
rosdep update --rosdistro noetic
source /opt/ros/noetic/setup.bash
```

Then make the workspace, import the other repositories listed in [`diffbot_dev.repos`](./diffbot_dev.repos), install the dependencies and build:

```console
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone https://github.com/ros-mobile-robots/diffbot.git
cd ~/catkin_ws
vcs import < src/diffbot/diffbot_dev.repos
rosdep install --from-paths src --ignore-src --rosdistro noetic -y
catkin build
source devel/setup.bash
```

A robot's Raspberry Pi gets its workspace as [Navigating and mapping on the real robot](#navigating-and-mapping-on-the-real-robot) describes. [Packages Setup](https://ros-mobile-robots.com/packages/packages-setup/) explains each step.

</details>

## Run

### In the simulation

Run one activity at a time: stop it with Ctrl+C in each of its terminals before you start the next one. Each terminal is a terminal of the dev container, or one where your own workspace is sourced. RViz, the 3D viewer of ROS, and Gazebo open on your PC's display. Each `roslaunch` command starts a launch file, which starts several ROS programs together.

- **Drive the robot:** start [`diffbot_control`](https://ros-mobile-robots.com/diffbot_control/)'s launch file. It opens Gazebo, RViz and a window with steering sliders. Move the sliders, and the robot drives in Gazebo.

  ```console
  roslaunch diffbot_control diffbot.launch
  ```

- **Navigate on a saved map:** the launch file of [`diffbot_navigation`](https://ros-mobile-robots.com/diffbot_navigation/) starts its own Gazebo with the world `db_world` and its map. In RViz, click **2D Nav Goal** and then a place on the map.

  ```console
  roslaunch diffbot_navigation diffbot.launch
  ```

- **Map a world:** this takes three terminals. In the first, start Gazebo with [`diffbot_gazebo`](https://ros-mobile-robots.com/diffbot_gazebo/):

  ```console
  roslaunch diffbot_gazebo diffbot.launch
  ```

  In the second, start the mapping of [`diffbot_slam`](https://ros-mobile-robots.com/diffbot_slam/):

  ```console
  roslaunch diffbot_slam diffbot_slam.launch slam_method:=gmapping
  ```

  Leave both running, and drive with the steering sliders. When the map is complete, save it from the third terminal:

  ```console
  rosrun map_server map_saver -f ~/map
  ```

The three `diffbot.launch` files above start Gazebo with DiffBot. Add `model:=remo` to them for Remo. With the public workspace, RViz and Gazebo show Remo's computer, breadboard, Teensy, laser scanner, both drive wheels and the Raspberry Pi camera if selected. The caster ball is a sphere. [Mesh Files in `remo_description`](https://github.com/ros-mobile-robots/remo_description/blob/bf28bd4107c2c9d0b3f9a49b6753ddf87bafcbc6/README.md#mesh-files) explains which shapes come from [`robot_component_models`](https://github.com/ros-mobile-robots/robot_component_models/blob/1.0.0/README.md#parts) and how to get the separate STL files for the chassis, OAK cameras and other parts.

The three files take another world with `world_name`, for example `world_name:='$(find diffbot_gazebo)/worlds/turtlebot3_world.world'`. That world needs the [`turtlebot3_world` model](https://github.com/ROBOTIS-GIT/turtlebot3_simulations/tree/master/turtlebot3_gazebo/models/turtlebot3_world) in `~/.gazebo/models/`. With the dev container, that folder is inside the container. Navigation in it needs its map too: add `map_file:='$(find diffbot_navigation)/maps/map.yaml'`.

### Navigating and mapping on the real robot

The following video shows DiffBot mapping a new environment and navigating in it:

[<img src="https://img.youtube.com/vi/IcYkQyzUqik/hqdefault.jpg" width="250" alt="Video: mapping and navigating with the real robot">](https://youtu.be/IcYkQyzUqik)

The commands are for Remo, because the firmware doesn't drive DiffBot's motor driver yet. The steps assume an assembled Remo. [Hardware](https://ros-mobile-robots.com/hardware/) leads through 3D printing, the electronics and the assembly.

1. **Set up the Raspberry Pi:** in one of two ways.
   - **Natively, on Ubuntu 20.04:** [Raspberry Pi Setup](https://ros-mobile-robots.com/processing_units/rpi-setup/) shows which image to flash and how to log in. The robots ran on Ubuntu MATE 20.04.1. The Ubuntu Server 20.04.5 image that the page names isn't tested with the robots' hardware yet. Then run [`raspi-setup.sh`](./raspi-setup.sh) on the Pi. It installs ROS Noetic and builds the workspace with [`remo_robot.repos`](./remo_robot.repos), as [ROS Setup](https://ros-mobile-robots.com/processing_units/ros-setup/) describes:

     ```console
     curl -O https://raw.githubusercontent.com/ros-mobile-robots/diffbot/noetic-devel/raspi-setup.sh
     bash raspi-setup.sh
     ```

     The script sets up Remo only. The robot's user also needs access to the Teensy and the lidar, as [USB Devices](https://ros-mobile-robots.com/processing_units/hardware-interfaces/#usb-devices) shows. After that, log out of the Pi and log in again. The new login has ROS, the workspace and the serial access. Use it for the network settings and the bringup.
   - **In the robot container, on Ubuntu Server 24.04:** the robot container is a Docker image with ROS Noetic and the robot's packages. [Robot Container](https://ros-mobile-robots.com/processing_units/robot-container/) sets up the Pi. Its settings file `.env` selects the robot with `ROBOT_MODEL=remo`, starts the lidar with `COMPOSE_PROFILES=lidar`, and holds the network settings of step 3, `ROS_MASTER_URI` and `ROS_IP`. CI builds and tests the image without hardware. On a stand, with the wheels off the ground, remote driving commands (teleop) turned Remo's wheels. Driving on the floor and the lidar's scans aren't tested yet.
2. **Flash the Teensy:** build the firmware for Remo's Teensy 4.0 on the PC and load it onto the board, as the README of [`diffbot_firmware`](./diffbot_firmware/README.md) describes.
3. **Connect the PC and the robot:** the PC runs the ROS master, the program through which ROS nodes find each other, and the robot uses it. Both machines need two settings. `ROS_MASTER_URI` is the address of the PC's ROS master with scheme and port, for example `http://192.168.1.10:11311`, and has the same value on both. `ROS_IP` is each machine's own address in your network. Set both in each terminal that runs ROS, on the PC and on a native Pi. With the robot container, they are in its `.env`. [ROS Network Setup](https://ros-mobile-robots.com/processing_units/ros-network-setup/) explains the network and how to test it. Without `ROS_MASTER_URI`, `roslaunch` starts a ROS master on the robot, and the PC sees none of the robot's topics. Start the ROS master on the PC first and keep it running. With the dev container, run `roscore` and the commands of steps 5 and 6 in terminals of that same container, so that navigation can read the map files that step 5 saves.

   ```console
   roscore
   ```

4. **Start the robot:** the bringup starts the serial link to the Teensy, the hardware interface and the lidar. [Hardware Bringup](https://ros-mobile-robots.com/diffbot_bringup/) describes the bringup package. With the robot container, run Docker Compose on the Pi as [Start, Check and Stop](https://ros-mobile-robots.com/processing_units/robot-container/usage/) shows. On a native Pi, run:

   ```console
   roslaunch diffbot_bringup bringup_with_laser.launch model:=remo
   ```

5. **Map the room:** in three more terminals on the PC, so that the ROS master of step 3 keeps running. In the first, start the mapping, which opens RViz:

   ```console
   roslaunch diffbot_slam diffbot_slam.launch slam_method:=gmapping
   ```

   In the second, start the keyboard driving, and drive the robot through the room:

   ```console
   roslaunch diffbot_bringup keyboard_teleop.launch
   ```

   When the map is complete, save it from the third terminal:

   ```console
   rosrun map_server map_saver -f ~/map
   ```

   Then stop the mapping and the keyboard driving with Ctrl+C.

6. **Navigate on the map:** on the PC. In RViz, first set the robot's position with **2D Pose Estimate**, then send a goal with **2D Nav Goal**.

   ```console
   roslaunch diffbot_navigation diffbot_hw.launch model:=remo map_file:="$HOME/map.yaml"
   ```

The `model` argument selects the robot's wheel geometry and its footprint, the outline that navigation keeps away from obstacles. It must therefore name the robot on the Pi and on the PC.

## Test

In the dev container, build the workspace and run all tests of the catkin packages, as CI's Dev container workflow does:

```console
cd ~/catkin_ws
catkin build --catkin-make-args run_tests
catkin_test_results build
```

The firmware's unit tests run on your PC in the firmware container, from the root of your clone:

```console
.docker/firmware/run.sh pio test -e native -e native_googletest
```

- [Testing and CI](https://ros-mobile-robots.com/development/ci/) lists what each workflow checks on a pull request.
- [Simulation Test](https://ros-mobile-robots.com/development/simulation-test/) drives both robots in Gazebo and checks where they went.
- [Firmware Unit Tests](https://ros-mobile-robots.com/development/firmware-unit-tests/) shows how to run one test and how to write a new one.

## Packages and development tools

| Folder | What it holds | Documentation |
|:-------|:--------------|:--------------|
| [`diffbot_base`](./diffbot_base) | The ros_control hardware interface for the real robots, with the `controller_manager` control loop. It talks to the Teensy | [Base Hardware Interface](https://ros-mobile-robots.com/packages/diffbot_base/) |
| [`diffbot_bringup`](./diffbot_bringup) | Launch files for the real robot: [`minimal.launch`](./diffbot_bringup/launch/minimal.launch) starts the serial link to the Teensy and the hardware interface, `bringup_with_laser.launch` adds the transforms of the robot model and the lidar driver, and `rpicamera.launch` starts the camera | [Hardware Bringup](https://ros-mobile-robots.com/diffbot_bringup/), [which launch file starts what](https://ros-mobile-robots.com/packages/imu/robot_localization/#which-launch-file-starts-what) |
| [`diffbot_control`](./diffbot_control) | The settings of `diff_drive_controller` for simulation and the real robots. An optional extended Kalman filter (EKF) of `robot_localization` fuses the wheel odometry with the IMU's yaw rate. It is off by default | [Control](https://ros-mobile-robots.com/diffbot_control/), [Localization](https://ros-mobile-robots.com/packages/imu/robot_localization/) |
| [`diffbot_description`](./diffbot_description) | DiffBot's model in the Unified Robot Description Format (URDF), with its sensors | [Robot Description](https://ros-mobile-robots.com/robot-description/) |
| [`diffbot_gazebo`](./diffbot_gazebo) | Launch files, worlds and the simulation test for Gazebo | [Gazebo Package](https://ros-mobile-robots.com/diffbot_gazebo/) |
| [`diffbot_gazebo_plugins`](./diffbot_gazebo_plugins) | The simulated IMU's Gazebo plugin | [The Robots' Own IMU Plugin](https://ros-mobile-robots.com/packages/imu/simulation/plugin/) |
| [`diffbot_msgs`](./diffbot_msgs) | Message definitions of the robots, for example for the encoders | [Messages](https://ros-mobile-robots.com/diffbot_msgs/) |
| [`diffbot_navigation`](./diffbot_navigation) | Navigation with `move_base` and `amcl`, with maps | [Navigation](https://ros-mobile-robots.com/diffbot_navigation/) |
| [`diffbot_mbf`](./diffbot_mbf) | Navigation with Move Base Flex | [Move Base Flex](https://ros-mobile-robots.com/diffbot_mbf/) |
| [`diffbot_slam`](./diffbot_slam) | Mapping with several SLAM methods, such as gmapping | [SLAM](https://ros-mobile-robots.com/diffbot_slam/) |
| [`diffbot_robot`](./diffbot_robot) | A metapackage that depends on the base, bringup, control, description, Gazebo and navigation packages | [Robot Package](https://ros-mobile-robots.com/diffbot_robot/) |
| [`diffbot_firmware`](./diffbot_firmware) | The Teensy's firmware: motors, encoders, IMU and the link to ROS. A PlatformIO project, not a catkin package. Its [README](./diffbot_firmware/README.md) lists the parts of the code | [Microcontroller](https://ros-mobile-robots.com/processing_units/teensy-mcu/) |
| [`.devcontainer/noetic`](./.devcontainer/noetic) | The dev container for your PC | [Use the Dev Container](https://ros-mobile-robots.com/development/dev-container/) |
| [`.docker/robot`](./.docker/robot) | The robot container for the Raspberry Pi | [Robot Container](https://ros-mobile-robots.com/processing_units/robot-container/) |
| [`.docker/firmware`](./.docker/firmware) | The container that builds and tests the firmware | [Firmware Container](https://ros-mobile-robots.com/development/firmware-container/) |
| [`diffbot_dev.repos`](./diffbot_dev.repos), [`remo_robot.repos`](./remo_robot.repos), [`diffbot_robot.repos`](./diffbot_robot.repos) | The other repositories that a workspace needs, on the PC, on Remo and on DiffBot, for `vcs import` | [Packages Setup](https://ros-mobile-robots.com/packages/packages-setup/) |

## ROS 2 and what comes next

ROS Noetic reached its end of life on 31 May 2025. The port to ROS 2 and the other planned work are on the [DiffBot & Remo roadmap](https://github.com/orgs/ros-mobile-robots/projects/3) and in the [issues](https://github.com/ros-mobile-robots/diffbot/issues).

## Contributing

Contributions are welcome: issues, pull requests that correct or add documentation, fixes and new features. Questions and help with your build go to [Discussions](https://github.com/ros-mobile-robots/diffbot/discussions/categories/q-a). [`CONTRIBUTING.md`](./CONTRIBUTING.md) describes the workflow and the checks, and [Contributing](https://ros-mobile-robots.com/development/) on ros-mobile-robots.com explains the development tools.

## Acknowledgment

- [Louis Morandy-Rapiné](https://louisrapine.com/) for his great work on the [Remo robot](https://github.com/ros-mobile-robots/remo_description) and designing it in [Fusion 360](https://www.autodesk.com/products/fusion-360/overview).
- [Lentin Joseph](https://lentinjoseph.com/) and the participants of the [ROS Developer Learning Path](https://web.archive.org/web/20220704110024/https://robocademy.com/2020/06/25/enroll-in-robot-operating-system-learning-path-by-lentin-joseph/).
- The configurable `diffbot_description` with YAML files is part of [`mobile_robot_description`](https://github.com/ros-mobile-robots/mobile_robot_description) from [@pxalcantara](https://github.com/pxalcantara). The [ROS Wiki on xacro](https://wiki.ros.org/xacro#YAML_support) describes the YAML support.
- Thanks to [@NestorDP](https://github.com/NestorDP) for help with the meshes, similar to [`littlebot`](https://github.com/NestorDP/littlebot). See also [issue #1](https://github.com/ros-mobile-robots/diffbot/issues/1).
- [`DFKI-NI/mir_robot`](https://github.com/DFKI-NI/mir_robot)
- [`eborghi10/my_ROS_mobile_robot`](https://github.com/eborghi10/my_ROS_mobile_robot)
- [`husky`](https://github.com/husky/husky)
- [turtlebot3](https://github.com/ROBOTIS-GIT/turtlebot3)
- [Linorobot](https://github.com/linorobot/linorobot)

## License

The diffbot repository is licensed under the [BSD 3-Clause](./LICENSE) license. Some files carry their own terms:

- **The wheel meshes:** GrabCAD's terms apply, see [the notice next to `wheel.stl`](diffbot_description/meshes/components/wheel.LICENSE.md).
- **`diffbot_gazebo_plugins`:** the Apache License 2.0, in [its own license file](diffbot_gazebo_plugins/LICENSE).
- **The Cartographer files of `diffbot_slam`:** [`diffbot_lds_2d.lua`](diffbot_slam/config/diffbot_lds_2d.lua), [`diffbot_lds_2d_gazebo.lua`](diffbot_slam/config/diffbot_lds_2d_gazebo.lua) and [`diffbot_cartographer.launch`](diffbot_slam/launch/diffbot_cartographer.launch) carry the Apache License 2.0 notice of The Cartographer Authors.

See also [open-source-license-acknowledgements-and-third-party-copyrights.md](open-source-license-acknowledgements-and-third-party-copyrights.md).
The [documentation](https://ros-mobile-robots.com/) is licensed differently, see its [license text](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io#license).
