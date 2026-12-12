# Robot container

ROS 1 Noetic and the robot's packages in a Docker image, for the robot's computer: a Raspberry Pi 4 B with a current host OS, such as Ubuntu Server 24.04, instead of a native Ubuntu 20.04 installation. The page [Robot Container](https://ros-mobile-robots.com/processing_units/robot-container/) explains the setup step by step; this is the short version.

**Experimental:** CI builds the image for arm64 and amd64 and tests it without hardware. On 2026-10-31, an image built on Remo's Raspberry Pi 4 B ran there. With Remo on a stand and its wheels off the ground, the bringup started and teleop turned the wheels forward, backward, left and right, as [the bench checks' results in #160](https://github.com/ros-mobile-robots/diffbot/issues/160#issuecomment-6550353204) record. The ROS master ran on the robot in that check, without `ROS_MASTER_URI`. No lidar was connected. Still open on a robot: the published image's download, the lidar's scans and a drive on the floor ([#109](https://github.com/ros-mobile-robots/diffbot/issues/109)).

| File | What it's for |
|:--|:--|
| [`Dockerfile`](Dockerfile) | The image: `ros:noetic-ros-base`, the packages that the bringup and the lidar need for both robots, built in `~/catkin_ws` |
| [`compose.yaml`](compose.yaml) | Runs the bringup, and with the `lidar` profile the lidar, with the host's network and the serial devices |
| [`compose.build.yaml`](compose.build.yaml) | Builds the image from your clone, as `diffbot-robot:local`, to run your own changes. It stands alone, without `compose.yaml` |
| [`env.example`](env.example) | The template for `.env`, the robot's settings, which `docker compose` reads from this folder |
| [`99-diffbot-robot.rules`](99-diffbot-robot.rules) | udev rules for the host: `/dev/teensy` and `/dev/rplidar` |
| [`entrypoint.sh`](entrypoint.sh) | Loads ROS and the workspace before each command |
| [`smoke_test.sh`](smoke_test.sh) | The test without hardware that [CI](../../.github/workflows/robot_container.yml) runs inside a container of the image |
| [`publish_image.sh`](publish_image.sh) | Publishes the tested images for both architectures, in CI on `noetic-devel` |
| [`test_publish_image.sh`](test_publish_image.sh) | Tests which tags `publish_image.sh` writes for each answer of the registry, without a registry. CI runs it before it builds the image |

## Prepare the robot's computer

Install Docker Engine with Compose and Buildx on the host and clone this repository to `~/diffbot`. Run these commands once. The ROS user in the container (UID 1000) needs write access to `~/robot-data` for logs and bags.

```bash
cd ~/diffbot/.docker/robot
sudo cp 99-diffbot-robot.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
mkdir -p ~/robot-data
```

If you don't have a `.env` file yet, create one in this folder. Repeating the copy overwrites your settings.

```bash
cp env.example .env
```

## Choose the ROS master and the image

Edit `.env` on the robot. Set `ROBOT_MODEL` to `remo` or `diffbot`, check the serial devices and choose where the ROS master runs.

- To run the master **on your PC**, set `ROS_MASTER_URI` and `ROS_IP` as on [ROS Network Setup](https://ros-mobile-robots.com/processing_units/ros-network-setup/) and start `roscore` on the PC first. Set `COMPOSE_PROFILES=lidar` to start the lidar too.
- To run the master **on the robot**, leave `ROS_MASTER_URI` and `COMPOSE_PROFILES` unset. Then `roslaunch` starts a ROS master in the bringup container. Starting the lidar container at the same time can start a second master and cause one container to stop. That happened in each of three starts without hardware.

Choose one image. [`compose.yaml`](compose.yaml) has no build step. If the download fails, Compose reports an error.

- For the **published image**, leave `ROBOT_IMAGE` unset. The default tag `noetic` points to the latest tested version that CI published from `noetic-devel` for arm64 and amd64 under [`ghcr.io/ros-mobile-robots/diffbot-robot`](https://github.com/orgs/ros-mobile-robots/packages/container/package/diffbot-robot). For a fixed version, set `ROBOT_IMAGE` to the full image name with the tag `noetic-<commit>`.
- For a **local build**, set `ROBOT_IMAGE=diffbot-robot:local`. Use this option for your own changes or if the published image is unavailable. Remove the line to switch back to the default image. Build from your clone with the following command.

  ```bash
  docker compose -f compose.build.yaml build
  ```

## Start the robot

Run one of the following commands from `~/diffbot/.docker/robot`.

For the published image, Compose downloads the image if needed and starts the containers in the background.

```bash
docker compose up -d
```

For the local build, start the image without a download.

```bash
docker compose up -d --pull never
```

## Follow the logs

Press Ctrl+C to stop following the output. The containers keep running.

```bash
docker compose logs -f
```

## Stop the containers

Keep the lidar profile enabled until after this command if you started the lidar.

```bash
docker compose down
```

## Update the published image (optional)

With the published image selected, this command updates the files, downloads the image and starts the containers again.

```bash
git pull && docker compose pull --policy always && docker compose up -d
```

## Hardware limits

If the Teensy is reset, reflashed or unplugged, [stop the containers](#stop-the-containers) and [start your chosen image again](#start-the-robot). A running container keeps the device it got at startup. The image doesn't include the Teensy's firmware. Flash the firmware from the PC as [Microcontroller](https://ros-mobile-robots.com/processing_units/teensy-mcu/#teensy-setup) describes.

Starting at boot and the camera are still unsupported. The Raspberry Pi camera driver needs the [legacy camera stack (#111)](https://github.com/ros-mobile-robots/diffbot/issues/111).
