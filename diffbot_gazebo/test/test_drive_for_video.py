#!/usr/bin/env python3
"""The recorder's ROS driver on a stepped clock, without Gazebo.

Each test starts a new driver. The command test follows a single drive because both stops
and the final frame mark belong to that drive. The stall test withholds controller readiness
so that a watchdog armed only after startup cannot pass.
"""
import json
from pathlib import Path
import queue
import subprocess
import sys
import tempfile
import time
import unittest

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
import rospy
import rostest
import test_drive

DRIVER = Path(__file__).resolve().parents[1] / 'scripts/drive_for_video.py'
COMMAND_PERIOD = rospy.Duration.from_sec(1.0 / test_drive.COMMAND_RATE)
COMMANDS_PER_MOTION = round(test_drive.DURATION * test_drive.COMMAND_RATE)
STARTUP_TIMEOUT = 15.0  # wall seconds for ROS connections and camera readiness
MESSAGE_TIMEOUT = 3.0  # wall seconds for a command after the clock advances
# Observe a stationary clock for a delivery interval to catch an extra command at that stamp.
DELIVERY = 0.02  # wall seconds, as in diffbot_control/test/test_ekf_synthetic.py
STALL_LIMIT = 30.0  # wall seconds without simulation progress
EXIT_TIMEOUT = 5.0  # wall seconds for ROS shutdown and process exit
END_MARGIN = 0.5  # s of simulation time after the last stop, with zero padding


class TestVideoDriver(unittest.TestCase):
    """The clock advances one command period only after the previous command arrives."""

    @classmethod
    def setUpClass(cls) -> None:
        """Join the master that drive_for_video.test started with simulation time."""
        rospy.init_node('test_drive_for_video')

    def setUp(self) -> None:
        """Start the driver, then advance time until its command publisher connects."""
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.frames = Path(folder.name)
        self.output = self.frames / 'drive.json'
        self.clock = rospy.Publisher('/clock', Clock, queue_size=10)
        self.addCleanup(self.clock.unregister)
        self.odom = rospy.Publisher(test_drive.ODOM_TOPIC, Odometry, queue_size=1, latch=True)
        self.addCleanup(self.odom.unregister)
        # Queue guards the commands passed from the subscriber thread to the test thread.
        self.commands: queue.Queue[Twist] = queue.Queue()
        subscriber = rospy.Subscriber(test_drive.CMD_VEL_TOPIC, Twist, self.commands.put)
        self.addCleanup(subscriber.unregister)
        self.process = subprocess.Popen([sys.executable, str(DRIVER), '--frames', folder.name,
                                         '--pad', '0', '--output', str(self.output)])
        self.addCleanup(self.stop_driver)
        self.stamp = rospy.Time.now() + rospy.Duration(1)
        deadline = time.monotonic() + STARTUP_TIMEOUT
        while subscriber.get_num_connections() == 0:
            if time.monotonic() >= deadline or self.process.poll() is not None:
                self.fail('driver did not connect to ' + test_drive.CMD_VEL_TOPIC)
            self.advance(COMMAND_PERIOD)
            time.sleep(DELIVERY)

    def stop_driver(self) -> None:
        """Reap the driver even if an assertion fails while the clock is stopped."""
        if self.process.poll() is None:
            self.process.kill()
        self.process.wait()

    def advance(self, step: rospy.Duration) -> None:
        """Advance the simulation by one step."""
        self.stamp += step
        self.clock.publish(Clock(self.stamp))

    def supply_controller_and_frames(self) -> None:
        """Publish odometry and add camera frame names until the driver starts moving."""
        self.odom.publish(Odometry())
        deadline = time.monotonic() + STARTUP_TIMEOUT
        number = 0
        while self.commands.empty():
            if time.monotonic() >= deadline or self.process.poll() is not None:
                self.fail('driver did not send the first command')
            (self.frames / f'camera-{number:04d}.jpg').touch()
            number += 1
            time.sleep(DELIVERY)

    def assert_command(self, expected: Twist, phase: str) -> None:
        """Check the command at this stamp and reject an extra command before the next."""
        try:
            actual = self.commands.get(timeout=MESSAGE_TIMEOUT)
        except queue.Empty:
            self.fail(f'{phase}: missing command at {self.stamp}')
        self.assertEqual(actual, expected, phase)
        with self.assertRaises(queue.Empty, msg=f'{phase}: extra command at {self.stamp}'):
            self.commands.get(timeout=DELIVERY)

    def check_motion(self, expected: Twist, phase: str) -> None:
        """Check one motion at the simulation test's rate, including the zero at its end."""
        for number in range(1, COMMANDS_PER_MOTION + 1):
            self.assert_command(expected, f'{phase} command {number}')
            self.advance(COMMAND_PERIOD)
        self.assert_command(Twist(), phase + ' stop')

    def check_stop(self, phase: str) -> None:
        """Check that the driver waits until the stop's final clock tick."""
        self.advance(rospy.Duration.from_sec(test_drive.STOP_TIME) - COMMAND_PERIOD)
        with self.assertRaises(queue.Empty, msg=phase + ' stopped too briefly'):
            self.commands.get(timeout=DELIVERY)
        self.advance(COMMAND_PERIOD)

    def test_driver_publishes_the_simulation_commands_and_both_stops_on_schedule(self) -> None:
        self.supply_controller_and_frames()
        forward = Twist()
        forward.linear.x = test_drive.FORWARD_VELOCITY
        turn = Twist()
        turn.angular.z = test_drive.TURN_VELOCITY
        self.check_motion(forward, 'forward')
        self.check_stop('forward')
        self.check_motion(turn, 'turn')
        self.check_stop('turn')
        # Give the driver a delivery interval to mark the end before the final margin.
        with self.assertRaises(queue.Empty, msg='command after the final stop'):
            self.commands.get(timeout=DELIVERY)
        self.advance(rospy.Duration.from_sec(END_MARGIN))
        self.assertEqual(self.process.wait(timeout=EXIT_TIMEOUT), 0)
        data = json.loads(self.output.read_text())
        duration = 2 * (test_drive.DURATION + test_drive.STOP_TIME)
        self.assertAlmostEqual(data['end']['sim_time'] - data['start']['sim_time'], duration,
                               places=6, msg='drive duration at microsecond precision')

    def test_driver_fails_before_controller_readiness_when_clock_stamps_repeat(self) -> None:
        start = time.monotonic()
        deadline = start + STALL_LIMIT + EXIT_TIMEOUT
        while self.process.poll() is None and time.monotonic() < deadline:
            self.clock.publish(Clock(self.stamp))
            time.sleep(DELIVERY)
        self.assertIsNotNone(self.process.poll(), 'driver kept waiting for odometry')
        # The watchdog starts before the subscriber connects. Allow for that handshake
        # and a watchdog poll within the same wall time budget as process shutdown.
        self.assertGreaterEqual(time.monotonic() - start, STALL_LIMIT - EXIT_TIMEOUT)
        self.assertNotEqual(self.process.returncode, 0)
        self.assertFalse(self.output.exists())


if __name__ == '__main__':
    rostest.rosrun('diffbot_gazebo', 'drive_for_video', TestVideoDriver)
