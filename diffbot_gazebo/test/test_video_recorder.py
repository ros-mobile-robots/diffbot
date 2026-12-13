"""Recorder checks that need neither a ROS master nor video tools."""
from fractions import Fraction
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
# Import the same modules that record_drive_video.sh runs from the scripts folder.
import encode_drive_video as encoder  # noqa: E402, I100
import make_video_world as world  # noqa: E402, I100
import video_drive as driver  # noqa: E402, I100

RATE = 30  # frames per second
PAD = 0.5  # s at each end
START = driver.FrameMark(sim_time=1.0, wall_time=100.0, frames=20)
END = driver.FrameMark(sim_time=9.0, wall_time=116.0, frames=260)
DRIVE = driver.Drive(topic='/cmd_vel', command_rate=20,
                     motions=(driver.Motion(0.2, 0.0, 3.0), driver.Motion(0.0, 0.5, 3.0)),
                     stop_time=1.0, pad=PAD, start=START, end=END)
CAMERA = encoder.RenderSettings(width=960, height=540, rate=RATE, shadows=False)
# The drive and both pads occupy frames 5 through 274. Frame 275 could be incomplete.
CLIP = encoder.Clip(first=5, length=270)
LAST_FRAME = CLIP.first + CLIP.length - 1
SAVED_FRAMES = LAST_FRAME + 2
VIDEO = encoder.VideoProbe(codec='h264', width=960, height=540, pixel_format='yuv420p',
                           frame_rate=Fraction(RATE), frames=270, duration=9.0)
STALL_LIMIT = 30.0  # wall seconds from the last advance
BEFORE_LIMIT = STALL_LIMIT - 0.1  # s, one watchdog poll before the deadline


class TestClockWatch(unittest.TestCase):
    """The wall time deadline depends on simulation progress, including during startup."""

    def setUp(self) -> None:
        """Start the clock with one stamp, before any progress."""
        self.clock = driver.ClockWatch()
        self.clock.record_stamp(START.sim_time)

    def test_clock_stays_unready_when_the_first_stamp_repeats(self) -> None:
        self.clock.record_stamp(START.sim_time)
        self.assertFalse(self.clock.advances())
        self.assertFalse(self.clock.stalled())

    def test_clock_stalls_at_the_deadline_when_messages_stop(self) -> None:
        with patch('time.monotonic', return_value=START.wall_time) as now:
            self.clock.record_stamp(END.sim_time)
            self.assertTrue(self.clock.advances())
            now.return_value += BEFORE_LIMIT
            self.assertFalse(self.clock.stalled())
            now.return_value = START.wall_time + STALL_LIMIT
            self.assertTrue(self.clock.stalled())

    def test_clock_stalls_at_the_same_deadline_when_the_last_stamp_repeats(self) -> None:
        with patch('time.monotonic', return_value=START.wall_time) as now:
            self.clock.record_stamp(END.sim_time)
            now.return_value += BEFORE_LIMIT
            self.clock.record_stamp(END.sim_time)
            now.return_value = START.wall_time + STALL_LIMIT
            self.assertTrue(self.clock.stalled())

    def test_clock_extends_the_deadline_when_simulation_time_advances(self) -> None:
        with patch('time.monotonic', return_value=START.wall_time) as now:
            self.clock.record_stamp(END.sim_time)
            now.return_value += BEFORE_LIMIT
            self.clock.record_stamp(END.sim_time + PAD)
            now.return_value = START.wall_time + STALL_LIMIT
            self.assertFalse(self.clock.stalled())


class TestRecordingInputs(unittest.TestCase):
    """The driver's file and the camera's world supply the encoder's settings."""

    def test_encoder_reads_the_commands_and_both_marks_written_by_the_driver(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            path = str(Path(folder) / 'drive.json')
            driver.write_drive(path, DRIVE)
            self.assertEqual(driver.read_drive(path), DRIVE)

    def test_camera_world_keeps_the_physics_of_the_simulation_test(self) -> None:
        document = world.read_world(str(PACKAGE / 'worlds/diffbot_empty.world'))
        physics = ET.tostring(document.findall('world/physics')[0])
        settings = world.CameraSettings(CAMERA.width, CAMERA.height, RATE)
        world.prepare_world(document, 'frames', settings)
        self.assertEqual(ET.tostring(document.findall('world/physics')[0]), physics)

    def test_grid_adds_only_visual_lines_to_the_camera_world(self) -> None:
        document = ET.fromstring('<sdf><world/></sdf>')
        settings = world.CameraSettings(CAMERA.width, CAMERA.height, RATE)
        world.prepare_world(document, 'frames', settings)
        grid = document.findall('world/model[@name="floor_grid"]/link')[0]
        # A line every 0.5 m from -3 to 3 m inclusive, along each axis.
        self.assertEqual(len(grid.findall('visual')), 26)
        self.assertEqual(grid.findall('collision'), [])

    def test_encoder_reads_the_camera_settings_from_the_recording_world(self) -> None:
        document = ET.fromstring('<sdf><world/></sdf>')
        settings = world.CameraSettings(CAMERA.width, CAMERA.height, RATE)
        world.prepare_world(document, 'frames', settings)
        with tempfile.TemporaryDirectory() as folder:
            path = str(Path(folder) / 'video.world')
            ET.ElementTree(document).write(path)
            self.assertEqual(encoder.read_render_settings(path), CAMERA)

    def test_camera_rejects_shell_metacharacters_in_the_frames_path(self) -> None:
        with self.assertRaises(SystemExit):
            world.check_frames_path('frames;echo')


class TestFrames(unittest.TestCase):
    """The selected frames must be continuous and complete, including both pads."""

    def test_clip_includes_both_pads_and_excludes_the_last_saved_frame(self) -> None:
        self.assertEqual(encoder.select_clip(DRIVE, RATE, SAVED_FRAMES), CLIP)

    def test_clip_fails_when_the_last_selected_frame_could_still_be_open(self) -> None:
        with self.assertRaisesRegex(ValueError, 'more than 275'):
            encoder.select_clip(DRIVE, RATE, SAVED_FRAMES - 1)

    def test_clip_fails_when_the_leading_pad_would_start_before_frame_zero(self) -> None:
        early = START._replace(frames=round(PAD * RATE) - 1)
        with self.assertRaisesRegex(ValueError, 'too early'):
            encoder.select_clip(DRIVE._replace(start=early), RATE, SAVED_FRAMES)

    def test_encoder_rejects_a_gap_between_numbered_frames(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            for number in (0, 2):
                (Path(folder) / f'video-{number:04d}.jpg').touch()
            with self.assertRaisesRegex(ValueError, 'missing'):
                encoder.find_frames(folder)

    def test_encoder_rejects_a_continuous_sequence_from_two_cameras(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            (Path(folder) / 'left-0000.jpg').touch()
            (Path(folder) / 'right-0001.jpg').touch()
            with self.assertRaisesRegex(ValueError, 'one camera'):
                encoder.find_frames(folder)

    def test_encoder_rejects_a_capture_rate_outside_three_percent(self) -> None:
        self.assertEqual(encoder.measure_frame_rate(DRIVE), RATE)
        # Seven dropped frames in eight seconds are inside 3%, eight are outside.
        for change in (-7, 7):
            end = END._replace(frames=END.frames + change)
            try:
                rate = encoder.measure_frame_rate(DRIVE._replace(end=end))
                encoder.check_frame_rate(rate, RATE)
            except ValueError as error:
                self.fail(f'{change:+d} frames: {error}')
        for change in (-8, 8):
            end = END._replace(frames=END.frames + change)
            with self.assertRaisesRegex(ValueError, 'lockstep', msg=f'{change} frames'):
                encoder.check_frame_rate(encoder.measure_frame_rate(DRIVE._replace(end=end)), RATE)


def write_partial_video(frames: encoder.SavedFrames, clip: encoder.Clip, rate: float,
                        video_path: str) -> None:
    """Leave a file where ffmpeg would have written its unchecked output."""
    Path(video_path).write_bytes(b'partial')


class TestVideo(unittest.TestCase):
    """The probe and full decode must both succeed before the encoder publishes a video."""

    def test_encoder_accepts_a_matching_stream_within_one_frame_of_duration(self) -> None:
        for offset in (-1, 0, 1):
            video = VIDEO._replace(duration=VIDEO.duration + offset / RATE)
            try:
                encoder.check_video(video, CAMERA, CLIP)
            except ValueError as error:
                self.fail(f'duration offset {offset:+d} frames: {error}')

    def test_encoder_rejects_each_wrong_stream_property(self) -> None:
        cases = (
            ('codec', VIDEO._replace(codec='mpeg4')),
            ('size', VIDEO._replace(width=VIDEO.width + 2)),
            ('size', VIDEO._replace(height=VIDEO.height + 2)),
            ('pixel format', VIDEO._replace(pixel_format='yuv444p')),
            ('frame rate', VIDEO._replace(frame_rate=Fraction(30000, 1001))),
            ('frames', VIDEO._replace(frames=VIDEO.frames - 1)),
            ('duration', VIDEO._replace(duration=VIDEO.duration + 2 / RATE)),
            ('duration', VIDEO._replace(duration=float('nan'))),
        )
        for problem, video in cases:
            with self.assertRaisesRegex(ValueError, problem, msg=str(video)):
                encoder.check_video(video, CAMERA, CLIP)

    def test_encoder_preserves_the_original_video_when_full_decoding_fails(self) -> None:
        frames = encoder.SavedFrames('camera-%04d.jpg', SAVED_FRAMES)
        error = subprocess.CalledProcessError(1, 'ffmpeg')
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'video.mp4'
            path.write_bytes(b'original')
            with patch.object(encoder, 'encode', side_effect=write_partial_video):
                with patch.object(encoder, 'probe', return_value=VIDEO):
                    with patch.object(encoder, 'check_decoding', side_effect=error):
                        with self.assertRaises(subprocess.CalledProcessError):
                            encoder.encode_and_check(frames, CLIP, CAMERA, str(path))
            self.assertEqual(path.read_bytes(), b'original')
            self.assertEqual(list(Path(folder).iterdir()), [path])


if __name__ == '__main__':
    unittest.main()
