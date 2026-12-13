# Contributing to DiffBot

DiffBot and Remo are two differential drive robots for ROS 1 Noetic. This repository has their ROS packages, the Teensy firmware and the dev container. Remo's robot model is in [remo_description](https://github.com/ros-mobile-robots/remo_description), and the documentation is at [ros-mobile-robots.com](https://ros-mobile-robots.com), from [ros-mobile-robots.github.io](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io).

Ask questions and get help with your build in [Discussions](https://github.com/ros-mobile-robots/diffbot/discussions/categories/q-a), where the answers stay easy to find. Report bugs and request features as an issue in the repository they affect: [diffbot](https://github.com/ros-mobile-robots/diffbot/issues), [remo_description](https://github.com/ros-mobile-robots/remo_description/issues) for Remo's model, or [ros-mobile-robots.github.io](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io/issues) for the documentation. For a larger change, open an issue first, so the approach can be agreed before you write the code. This branch is ROS 1 Noetic; a move to ROS 2 is [future work](README.md#ros-2-and-what-comes-next), so please discuss it in an issue first.

The documentation's [Contributing](https://ros-mobile-robots.com/development/) section explains the repositories, the roadmap, the dev container and the automated checks in more detail.

## Set up

The quickest working setup is the dev container in [`.devcontainer/noetic`](.devcontainer/noetic): open your clone in VS Code and choose **Reopen in Container**. It has ROS Noetic, Gazebo 11 and everything the packages need, clones `remo_description`, `robot_component_models` and `rplidar_ros` at the versions in [`diffbot_dev.repos`](diffbot_dev.repos), and builds the workspace in `~/catkin_ws`. CI builds the same image. Without the container, follow the [installation steps](README.md#build) in the README.

### Update an existing workspace

Start with an updated `src/diffbot` clone. The dev container's setup and Remo's Raspberry Pi setup use `vcs import --skip-existing`. With the updated file they can add a missing repository, but they leave existing checkouts at their old versions. A build can succeed with the wrong model.

In the dev container or your own workspace, check for local changes before importing anything.

```bash
cd ~/catkin_ws && vcs status src
```

1. If you downloaded Remo's STL files, back up `src/remo_description/meshes/` and `src/remo_description/stl_download_config.yaml` outside Git and outside the container. Verify the backup. Never stage or commit the downloads or their configuration.
2. Once you have verified the backup, restore every tracked placeholder you replaced locally. The upgrade from 2.7.0 removes seven placeholders. Replacements for the placeholders that remain also count as local changes. For the wheel, for example, run `git -C src/remo_description restore --source=HEAD --staged --worktree -- meshes/components/wheel.stl`.
3. Save any code changes on a branch and check `vcs status src` again. Continue only with clean checkouts.

In `~/catkin_ws`, import [`diffbot_dev.repos`](diffbot_dev.repos) without `--skip-existing` to update existing checkouts too. On Remo's Raspberry Pi use [`remo_robot.repos`](remo_robot.repos) in the import command instead. The last two commands print the checked-out commits and their tags.

```bash
vcs import < src/diffbot/diffbot_dev.repos &&
    git -C src/remo_description log -1 --format='%H %D' &&
    git -C src/robot_component_models log -1 --format='%H %D'
```

Stop on any error. If vcstool reports `Path already exists and contains a different repository`, check the clone's remotes with `git -C src/<folder> remote -v`. Only if it's the same repository, add the manifest's exact URL as a second remote with `git -C src/<folder> remote add vcs <url>`. Keep the original remote and repeat the import.

Compare both commits or tags with the corresponding `version` entries in the file you imported. If either differs, stop and fix the checkout. Only when both match, install the dependencies, build and load the workspace.

```bash
rosdep install --from-paths src --ignore-src --rosdistro noetic -y &&
    catkin build &&
    source devel/setup.bash
```

After a successful build, copy back a saved STL file only if the updated `remo_description` still has a tracked placeholder at that path. Leave the seven removed paths out.

## Build and test

In `~/catkin_ws`:

```bash
catkin build                                        # build the workspace
source devel/setup.bash
catkin build --catkin-make-args run_tests           # build and run all tests
catkin_test_results build                           # Summary: … tests, 0 errors, 0 failures, 0 skipped
rostest diffbot_gazebo sim_drive_diffbot.test       # one robot's simulation test
```

The [simulation test](https://ros-mobile-robots.com/development/simulation-test/) drives DiffBot and Remo in Gazebo and checks where they went. Run it for any change to the robot models, the controllers or the simulation.

The Teensy firmware builds with [PlatformIO](https://platformio.org/), which isn't in the dev container. The firmware has a container of its own, [`.docker/firmware`](.docker/firmware), with PlatformIO 6.2.0 and a compiler, so Docker is all you need. Our script [`.docker/firmware/run.sh`](.docker/firmware/run.sh) runs a command in that container, here PlatformIO's `pio`. When you change the firmware, build both boards and run the unit tests, as CI does, because the change has to work on both boards. From the root folder of your diffbot clone on the PC:

```bash
.docker/firmware/run.sh pio run -e teensy31
.docker/firmware/run.sh pio run -e teensy40
.docker/firmware/run.sh pio test -e native -e native_googletest   # the unit tests that run on the PC
```

The script builds the image first. Later image builds took about 2 seconds on our test PC, because Docker reuses the cached image layers whose inputs haven't changed. They only show their output when they fail. The script runs the container as your user (`id -u` and `id -g`), so the files it writes belong to you. To use other IDs, set `LOCAL_UID` and `LOCAL_GID`, for example `LOCAL_UID=1001 LOCAL_GID=1001 .docker/firmware/run.sh pio run -e teensy40`. The first firmware build downloads the Teensy toolchain, which needs the internet and took about a minute on our test PC. The firmware files land in `diffbot_firmware/.pio/build/<board>/`, for example `firmware.hex`, which PJRC's [Teensy Loader](https://www.pjrc.com/teensy/loader.html) can flash. Don't build in the container and on the PC at the same time: both write to that `.pio` folder. CI builds and tests the same way.

Or install PlatformIO on your PC, outside the dev container, with its [installer script](https://docs.platformio.org/en/stable/core/installation/methods/installer-script.html) or in a virtual environment. Many Linux distributions don't allow `pip install` into the system Python. Then build from your diffbot clone on the PC:

```bash
python3 -m venv ~/.venvs/platformio && ~/.venvs/platformio/bin/pip install platformio   # once
cd diffbot_firmware
~/.venvs/platformio/bin/pio run -e teensy31 && ~/.venvs/platformio/bin/pio run -e teensy40
~/.venvs/platformio/bin/pio test -e native -e native_googletest   # the unit tests that run on the PC, which need gcc
```

CI runs on every pull request: [industrial_ci](https://github.com/ros-industrial/industrial_ci) builds and tests the workspace for Noetic, the firmware is built for both boards and its unit tests run, and the dev container image is built.

## Pull requests

- **One topic:** one feature or fix per pull request. Keep unrelated changes for another PR.
- **Branch:** `feat/…`, `fix/…`, `docs/…`, `chore/…`, `refactor/…` or `test/…`, with a short topic in kebab-case, such as `fix/encoder-ticks`.
- **Pull requests are squash-merged.** The PR title becomes the commit's subject, so write it as `Area: what changed`, for example `Simulation test: narrower turn checks`. Aim for 65 characters or fewer; GitHub adds the PR number. The whole description becomes the commit message, so start it with what changes and why.
- **Describe how you tested it:** what you ran, on which robot or in simulation, and what you saw.
- **Issues:** end the description with `Closes #N` when your pull request resolves issue N. If the issue stays open, name it without a closing keyword, for example `Part of #N`.
- **Signed commits:** sign your commits with GPG, `git commit -S`.
- **Code:** a function does one thing, and its name says what. Values that belong together travel as one type, a closed set of states is an `Enum`, and what two threads share has a lock. [AGENTS.md](AGENTS.md#code-and-tests) has the rules with examples, for Python, C++, launch files, shell scripts and workflows.
- **Comments:** they explain why the code is the way it is, not what changed or how it used to be. The history belongs in the commit and the PR. A flow of several steps is a numbered list.
- **Tests:** new code comes with a test that CI runs. A test's name says what the test checks, as a sentence: the subject, the result, then the condition, for example `test_bno055_startup_fails_at_the_reset_deadline_without_another_poll`. A test checks one behavior, and tests don't depend on their order.
- **Python and C++:** Python follows PEP 8 with the settings of ROS 2's `ament_flake8`, with PEP 257 docstrings and type hints on every function. `flake8 .` and `mypy .` check every `.py` file, with the settings in `setup.cfg` and the tools that `scripts/requirements-lint.txt` pins ([AGENTS.md](AGENTS.md#python)). C++ files include the header of every name they use. clang-tidy's check `misc-include-cleaner` finds what is missing, and [AGENTS.md](AGENTS.md#check-the-includes) has its commands for `diffbot_base` and `diffbot_gazebo_plugins` and the firmware's script. CI doesn't run these checks on your changes yet, so say in the pull request that the Python check passes and which C++ files you checked.
- **Documentation:** every feature also gets documentation on ros-mobile-robots.com, planned with the code. Open a pull request in [ros-mobile-robots.github.io](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io) and link it under `## Documentation` in the description, as `ros-mobile-robots/ros-mobile-robots.github.io#N`. Its pages say what the feature does, how the code works and how it is tested, with a walk through each test: what it sets up, what goes in, what happens, and what is checked with which tolerance, with a picture per test. If a page on ros-mobile-robots.com already explains the change, link that page instead. If nothing user-visible changes, write `None`. The PR description check fails until that section has one of the three. It runs again when you edit the description: look at that new run, because re-running the old one still sees the old text.
- Follow [REP 103](https://www.ros.org/reps/rep-0103.html) for units and coordinate frames.

## AI-assisted contributions

You're welcome to use AI tools. Whatever produced the code, you're its author and responsible for it:

- Understand every change and be able to explain it in review, in your own words.
- Build and test it as described above, and report what you actually ran. Don't claim tests that didn't run.
- Check that the APIs, parameters, files and links you use exist. Pull requests with invented ones are closed.
- Keep the PR description and your review replies short and specific: what changed, why, and how it was tested.

You don't need to say whether you used AI.

## License

By contributing, you agree that your contributions are licensed under this repository's [BSD 3-Clause License](LICENSE). Some files carry their own terms, which the README's [License](README.md#license) section lists. GrabCAD's terms apply to the wheel meshes `diffbot_description/meshes/components/wheel.stl`, `diffbot_description/meshes/diffbot/wheel_rim.stl` and `wheel_tire.stl`, and to files made from them. [The notice next to `wheel.stl`](diffbot_description/meshes/components/wheel.LICENSE.md) sets the terms out.
