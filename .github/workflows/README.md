# Workflows

The six workflows are independent: each runs on its own runner, they run in parallel, and none uses the result of another.

| Workflow | File | Runs on | What it checks |
|:---------|:-----|:--------|:---------------|
| CI | [`diffbot_ci_action.yml`](diffbot_ci_action.yml) | Every push and pull request | Builds and tests the ROS packages on Noetic with [industrial_ci](https://github.com/ros-industrial/industrial_ci), in an Ubuntu 20.04 container, in one job with Noetic's packages as they were at its end of life (`ROS_REPO: main`, the final snapshot) |
| Dev container | [`devcontainer.yml`](devcontainer.yml) | Pull requests and pushes to `noetic-devel` | Builds the [dev container](../../.devcontainer/noetic) image, creates the container (which builds the workspace) and runs the workspace's tests inside it. Also checks the recorder's file handling, shutdown and workflow commands without recording a drive |
| Firmware | [`firmware.yml`](firmware.yml) | Every push and pull request | Builds the Teensy firmware in [`diffbot_firmware`](../../diffbot_firmware) with PlatformIO, in the firmware's container ([`.docker/firmware`](../../.docker/firmware)), for Teensy 4.0 and Teensy 3.1/3.2, and runs its unit tests on the PC (`pio test -e native -e native_googletest`) in the same container. The unit test job also fails when no test case of one of the two environments passed. Each job also runs the include check, `diffbot_firmware/tools/check_includes.sh`, on fixed files, and the unit-test job the tests of its helper |
| PR description | [`pr_description.yml`](pr_description.yml) | Pull requests: opened, reopened, edited, and new commits | Checks that the description's `## Documentation` section, a placeholder in the [pull request template](../pull_request_template.md), names the docs pull request or a page on ros-mobile-robots.com, or says `None` |
| Robot container | [`robot_container.yml`](robot_container.yml) | Pushes and pull requests that change the robot image or its packages | Checks the settings template, builds the [robot image](../../.docker/robot) natively on GitHub's arm64 and amd64 runners and runs its smoke test, without hardware |
| Simulation video | [`sim_video.yml`](sim_video.yml) | Adding the `sim-video` label to a pull request or selecting **Run workflow** in Actions | After the workspace builds, [`record_drive_video.sh`](../../diffbot_gazebo/scripts/record_drive_video.sh) drives DiffBot in Gazebo using the simulation test's commands. The artifact contains the MP4, JSON file, wheel credit and logs for 14 days. A failed recording leaves any available logs and lets the job continue. Removing and reapplying the label requests another drive. A repeat request cancels the active run for that pull request or branch. |

[Wheel D65x25](https://grabcad.com/library/wheel-d65x25-1) by **KlimukVI**, published on GrabCAD on 2019-05-08 as "Wheel D65x25 for Arduino car project".

How they work, and how to run the checks locally: [Testing and CI](https://ros-mobile-robots.com/development/ci/).
