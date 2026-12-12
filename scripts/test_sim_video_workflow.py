"""Dev container checks for the Simulation video workflow's shell commands.

Run the commands from the workflow in a temporary checkout. The recorder needs neither
a running ROS master nor Gazebo to test tool lookup and artifact selection.
"""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from typing import Set
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
WORKFLOW = ROOT / '.github/workflows/sim_video.yml'
NOTICE = Path('diffbot_description/meshes/components/wheel.LICENSE.md')
TOOLS = ('Xvfb', 'xauth', 'ffmpeg', 'ffprobe')
RECORD_JOB = yaml.safe_load(WORKFLOW.read_text())['jobs']['record']
STEPS = {step['id']: step for step in RECORD_JOB['steps'] if 'id' in step}

sys.path.insert(0, str(ROOT / 'diffbot_gazebo/scripts'))
# The encoder is a ROS script installed next to the recorder.
import encode_drive_video as encoder  # noqa: E402, I100


class TestBuild(unittest.TestCase):
    """Checks of the image's recording tools without a simulator."""

    def test_build_fails_for_each_missing_recording_tool(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            for tool in TOOLS:
                (Path(folder) / tool).symlink_to('/bin/true')
            subprocess.run(['/bin/bash', '-c', STEPS['build']['with']['runCmd']],
                           env={'PATH': folder}, check=True, capture_output=True)
            for missing in TOOLS:
                path = Path(folder) / missing
                path.unlink()
                result = subprocess.run(['/bin/bash', '-c', STEPS['build']['with']['runCmd']],
                                        env={'PATH': folder}, capture_output=True, text=True)
                self.assertNotEqual(result.returncode, 0, missing)
                self.assertIn(missing, result.stderr, missing)
                path.symlink_to('/bin/true')

    def test_encoder_produces_a_decodable_video_from_full_range_jpegs(self) -> None:
        # A few small grey frames exercise the image's actual ffmpeg and ffprobe.
        camera = encoder.RenderSettings(width=64, height=48, rate=30, shadows=False)
        clip = encoder.Clip(first=0, length=3)
        with tempfile.TemporaryDirectory() as folder:
            frames = encoder.SavedFrames(str(Path(folder) / 'grey-%04d.jpg'), clip.length)
            source = f'color=gray:size={camera.width}x{camera.height}:rate={camera.rate}'
            subprocess.run(['ffmpeg', '-v', 'error', '-f', 'lavfi', '-i', source,
                            '-frames:v', str(frames.total), '-threads', '1',
                            '-start_number', '0', frames.pattern], check=True)
            path = str(Path(folder) / 'checked.mp4')
            video = encoder.encode_and_check(frames, clip, camera, path)
            self.assertEqual(video.pixel_format, 'yuv420p')
            self.assertEqual(video.frames, clip.length)
            self.assertTrue(Path(path).is_file())


class TestArtifact(unittest.TestCase):
    """Each test starts with a stale output folder and reserves a new one as the runner does."""

    def setUp(self) -> None:
        """Reserve a destination beside a pre-existing recording in a temporary checkout."""
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.checkout = Path(folder.name)
        self.output = self.checkout / 'output'
        self.summary = self.checkout / 'summary'
        (self.checkout / NOTICE.parent).mkdir(parents=True)
        shutil.copyfile(ROOT / NOTICE, self.checkout / NOTICE)
        old = self.checkout / 'sim-video'
        old.mkdir()
        (old / 'diffbot_drive.mp4').write_text('stale')
        self.run_step('destination')
        self.directory = self.output.read_text().strip().split('=', 1)[1]
        self.recording = self.checkout / self.directory
        self.output.write_text('')

    def run_step(self, name: str, **values: str) -> None:
        """Run one Bash step with the runner's output files and supplied environment."""
        env = dict(os.environ, GITHUB_OUTPUT=str(self.output),
                   GITHUB_STEP_SUMMARY=str(self.summary), **values)
        subprocess.run(['bash', '-eo', 'pipefail', '-c', STEPS[name]['run']],
                       cwd=self.checkout, env=env, check=True)

    def select_files(self, outcome: str) -> Set[str]:
        """Run the selection step and return the paths offered for upload."""
        self.run_step('files', DIRECTORY=self.directory, OUTCOME=outcome)
        return set(self.output.read_text().partition('paths<<END\n')[2].splitlines()[:-1])

    def test_upload_excludes_the_previous_recording_when_nothing_was_written(self) -> None:
        self.assertEqual(self.select_files('failure'), set())
        self.run_step('summary', DIRECTORY=self.directory, VIDEO='', ARTIFACT_URL='',
                      PR_NUMBER='', GITHUB_REF_NAME='branch', GITHUB_SHA='revision')
        self.assertIn('No artifact was uploaded', self.summary.read_text())
        self.assertNotIn('Download', self.summary.read_text())

    def test_summary_offers_only_logs_after_failure_on_a_pull_request(self) -> None:
        (self.recording / 'record.log').write_text('failure')
        (self.recording / 'diffbot_drive.mp4').write_text('partial')
        self.assertEqual(self.select_files('failure'), {self.directory + '/record.log'})
        self.run_step('summary', DIRECTORY=self.directory, VIDEO='', ARTIFACT_URL='artifact',
                      PR_NUMBER='1', PR_HEAD_SHA='head', GITHUB_SHA='revision')
        summary = self.summary.read_text()
        self.assertIn('[the recording logs](artifact)', summary)
        self.assertIn('temporary', summary)
        self.assertNotIn('JSON', summary)

    def test_recording_offers_repeat_the_wheel_credit_from_the_notice(self) -> None:
        notice = (ROOT / NOTICE).read_text()
        credit = notice[notice.index('[Wheel '):notice.index(" It's the wheel")]
        for path in (WORKFLOW, ROOT / 'CONTRIBUTING.md', WORKFLOW.parent / 'README.md',
                     ROOT / 'diffbot_gazebo/scripts/record_drive_video.sh'):
            self.assertIn(credit, path.read_text(), str(path))

    def test_upload_includes_the_credit_and_only_the_recording_files_on_success(self) -> None:
        names = ('diffbot_drive.mp4', 'diffbot_drive.json', 'record.log', 'simulation.log',
                 'xvfb.log')
        for name in names + ('unrelated',):
            (self.recording / name).write_text('sample')
        shutil.copyfile(ROOT / NOTICE, self.recording / NOTICE.name)
        expected = {self.directory + '/' + name for name in names + (NOTICE.name,)}
        self.assertEqual(self.select_files('success'), expected)
        self.assertIn('video=true', self.output.read_text())

    def test_upload_withholds_the_video_when_the_notice_differs(self) -> None:
        for name in ('diffbot_drive.mp4', 'diffbot_drive.json', NOTICE.name, 'record.log'):
            (self.recording / name).write_text('sample')
        self.assertEqual(self.select_files('success'), {self.directory + '/record.log'})
        self.assertNotIn('video=true', self.output.read_text())


if __name__ == '__main__':
    unittest.main()
