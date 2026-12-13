#!/usr/bin/env python3
"""Drive the simulated robot with the simulation test's commands, for record_drive_video.sh.

The commands are those of test/test_drive.py, in the same order: 0.2 m/s forward for 3 s and a
stop, then 0.5 rad/s on the spot for 3 s and a stop. This script doesn't check where the robot
went. It's a new drive for the video, not the test.

1. Wait for simulation time to advance. From the first advance, 30 wall seconds without
   progress stop the node, including while waiting for the controller and camera.
2. Wait for odometry, a command listener and new camera frames.
3. Drive and mark each end of the drive with the simulation time, monotonic time and frame
   count. encode_drive_video.py reads those marks and the commands from the JSON file.

Usage: drive_for_video.py --frames DIR --pad SECONDS --output DRIVE_JSON
"""
import argparse
import os
import threading
import time
from typing import Callable

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rosgraph
from rosgraph_msgs.msg import Clock
import rospy
from video_drive import ClockWatch
from video_drive import Drive
from video_drive import FrameMark
from video_drive import Motion
from video_drive import STALL_TIMEOUT
from video_drive import write_drive

CMD_VEL_TOPIC = '/diffbot/mobile_base_controller/cmd_vel'
ODOM_TOPIC = '/diffbot/mobile_base_controller/odom'
CLOCK_TOPIC = '/clock'

# The simulation test's commands: DURATION, FORWARD_VELOCITY, TURN_VELOCITY and COMMAND_RATE in
# test/test_drive.py, plus STOP_TIME. test/test_drive_for_video.py observes the commands
# against those values so the simulation test stays independent of the recorder.
DURATION = 3.0  # s of simulation time
FORWARD_VELOCITY = 0.2  # m/s
TURN_VELOCITY = 0.5  # rad/s
COMMAND_RATE = 20  # Hz
STOP_TIME = 1.0  # s of simulation time

# Startup has a separate wall time limit for each step.
SIM_TIME_PARAMETER_TIMEOUT = 60.0  # s, for roslaunch to set /use_sim_time
CLOCK_TIMEOUT = 120.0  # s, for Gazebo to load the world and advance the simulation time
CONTROLLER_TIMEOUT = 120.0  # s, for the controller's odometry, as in test_drive.py
FRAMES_TIMEOUT = 60.0  # s, for the camera's first frames
POLL_INTERVAL = 0.1  # s of wall time between readiness and watchdog checks
# How many new frames show that the camera saves frames
FIRST_FRAMES = 3
# Simulation time that the drive waits after the trailing padding, so the video's last frame is
# never the one the camera may still be writing when the simulation stops
END_MARGIN = 0.5  # s

# test_forward and then test_turn, the order in which unittest runs them
MOTIONS = (
    Motion(linear_velocity=FORWARD_VELOCITY, angular_velocity=0.0, duration=DURATION),
    Motion(linear_velocity=0.0, angular_velocity=TURN_VELOCITY, duration=DURATION),
)


def start_watchdog(clock: ClockWatch) -> None:
    """Start a wall time watchdog so even a blocked simulation sleep can end."""
    def watch() -> None:
        """Stop the node if the clock falls silent or repeats the same stamp."""
        while not rospy.is_shutdown():
            if clock.stalled():
                rospy.logerr('Simulation time has not advanced for %.0f s', STALL_TIMEOUT)
                rospy.signal_shutdown('simulation time stands still')
                return
            time.sleep(POLL_INTERVAL)

    threading.Thread(target=watch, daemon=True).start()


def count_frames(frames_dir: str) -> int:
    """Return how many frames the camera has saved in frames_dir so far."""
    if not os.path.isdir(frames_dir):
        return 0
    return sum(1 for name in os.listdir(frames_dir) if name.endswith('.jpg'))


def wait_until(condition: Callable[[], bool], timeout: float, what: str) -> None:
    """Check condition() every 0.1 s of wall time until it's true.

    Raise TimeoutError, naming what was awaited, when timeout seconds of wall time pass first.
    """
    deadline = time.monotonic() + timeout
    while not condition():
        if rospy.is_shutdown():
            raise rospy.ROSInterruptException(f'stopped while waiting for {what}')
        if time.monotonic() > deadline:
            raise TimeoutError(f'no {what} within {timeout:.0f} s')
        time.sleep(POLL_INTERVAL)


def sim_time_is_set() -> bool:
    """Return whether the ROS master runs and /use_sim_time is true."""
    try:
        return rosgraph.Master('/drive_for_video').getParam('/use_sim_time') is True
    except (OSError, rosgraph.MasterException):
        # The master doesn't run yet, or roslaunch hasn't set the parameter yet
        return False


def mark(frames_dir: str) -> FrameMark:
    """Return the current simulation and wall time and the number of saved frames."""
    return FrameMark(rospy.get_time(), time.monotonic(), count_frames(frames_dir))


def drive(cmd_vel: rospy.Publisher, motion: Motion) -> None:
    """Send the motion's command for its duration, as the simulation test drives."""
    cmd = Twist()
    cmd.linear.x = motion.linear_velocity
    cmd.angular.z = motion.angular_velocity
    # The controller stops the robot when no command arrives for 0.5 s, so send it repeatedly
    rate = rospy.Rate(COMMAND_RATE)
    end_time = rospy.Time.now() + rospy.Duration(motion.duration)
    while rospy.Time.now() < end_time:
        cmd_vel.publish(cmd)
        rate.sleep()


def stop(cmd_vel: rospy.Publisher) -> None:
    """Send a zero velocity and wait for the robot to come to rest, as the simulation test."""
    cmd_vel.publish(Twist())
    rospy.sleep(STOP_TIME)


def parse_arguments() -> argparse.Namespace:
    """Return the command line arguments."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--frames', required=True, help="the camera's frames folder")
    parser.add_argument('--pad', type=float, required=True,
                        help='simulation time (s) to record before and after the drive')
    parser.add_argument('--output', required=True, help='where to write the JSON file')
    return parser.parse_args()


def start_node() -> None:
    """Start the driver in simulation time and arm the watchdog on clock progress."""
    # rospy reads /use_sim_time only when the node starts. Started before roslaunch has set it,
    # the node would time the commands in wall time
    wait_until(sim_time_is_set, SIM_TIME_PARAMETER_TIMEOUT, '/use_sim_time from roslaunch')
    rospy.init_node('drive_for_video')
    clock = ClockWatch()
    rospy.Subscriber(CLOCK_TOPIC, Clock, lambda msg: clock.record_stamp(msg.clock.to_sec()))
    wait_until(clock.advances, CLOCK_TIMEOUT, 'advancing simulation time on /clock')
    start_watchdog(clock)


def connect_controller() -> rospy.Publisher:
    """Wait for odometry and a controller that listens for commands."""
    cmd_vel = rospy.Publisher(CMD_VEL_TOPIC, Twist, queue_size=1)
    rospy.wait_for_message(ODOM_TOPIC, Odometry, timeout=CONTROLLER_TIMEOUT)
    wait_until(lambda: cmd_vel.get_num_connections() > 0, CONTROLLER_TIMEOUT,
               f'controller listening on {CMD_VEL_TOPIC}')
    return cmd_vel


def wait_for_camera(frames_dir: str) -> None:
    """Wait for new frames so an idle camera cannot satisfy readiness."""
    first_frames = count_frames(frames_dir) + FIRST_FRAMES
    wait_until(lambda: count_frames(frames_dir) >= first_frames, FRAMES_TIMEOUT,
               f'camera frames in {frames_dir}')


def drive_and_measure(cmd_vel: rospy.Publisher, frames_dir: str, pad: float) -> Drive:
    """Drive the test's motions and measure their times and frame counts."""
    # The robot at rest before the drive, for the video's leading padding
    rospy.sleep(pad)
    start = mark(frames_dir)
    for motion in MOTIONS:
        drive(cmd_vel, motion)
        stop(cmd_vel)
    end = mark(frames_dir)
    # The stepped-clock test waits for this measurement before advancing past the end mark.
    rospy.loginfo('Drove %.1f s of simulation time in %.1f s of wall time, the camera saved '
                  '%d frames', end.sim_time - start.sim_time, end.wall_time - start.wall_time,
                  end.frames - start.frames)
    rospy.sleep(pad + END_MARGIN)
    return Drive(CMD_VEL_TOPIC, COMMAND_RATE, MOTIONS, STOP_TIME, pad, start, end)


def main() -> None:
    """Wait until the simulation is ready, drive and write the measurements."""
    args = parse_arguments()
    start_node()
    cmd_vel = connect_controller()
    wait_for_camera(args.frames)
    result = drive_and_measure(cmd_vel, args.frames, args.pad)
    write_drive(args.output, result)


if __name__ == '__main__':
    try:
        main()
    except (TimeoutError, rospy.ROSException) as error:
        raise SystemExit(f'drive_for_video.py: {error}')
