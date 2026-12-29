"""Dev container checks for the Simulation video workflow's steps and their inputs.

Check the expressions in the workflow and run the Bash steps in a temporary checkout.
Only a hosted run can verify the upload itself.
"""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from typing import NamedTuple
from typing import Set
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
WORKFLOW = ROOT / '.github/workflows/sim_video.yml'
NOTICE = Path('diffbot_description/meshes/components/wheel.LICENSE.md')
TOOLS = ('Xvfb', 'xauth', 'ffmpeg', 'ffprobe')
LOGS = ('record.log', 'simulation.log', 'xvfb.log')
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


class TestStepInputs(unittest.TestCase):
    """Connections between steps that Bash alone cannot check."""

    def test_recorder_and_selector_use_the_reserved_directory(self) -> None:
        directory = '${{ steps.destination.outputs.directory }}'
        self.assertIn('~/catkin_ws/src/diffbot/' + directory, STEPS['record']['with']['runCmd'])
        self.assertEqual(STEPS['files']['env']['DIRECTORY'], directory)

    def test_selector_receives_the_recording_outcome_even_on_failure(self) -> None:
        self.assertEqual(STEPS['files']['if'],
                         "${{ !cancelled() && steps.record.outcome != 'skipped' }}")
        self.assertEqual(STEPS['files']['env']['OUTCOME'], '${{ steps.record.outcome }}')

    def test_upload_uses_only_selected_paths_and_skips_an_empty_selection(self) -> None:
        upload = STEPS['upload']
        self.assertTrue(upload['uses'].startswith('actions/upload-artifact@'))
        self.assertEqual(upload['if'], "${{ !cancelled() && steps.files.outputs.paths != '' }}")
        self.assertEqual(upload['with']['path'], '${{ steps.files.outputs.paths }}')

    def test_summary_receives_the_directory_video_flag_and_artifact_url(self) -> None:
        self.assertEqual(STEPS['summary']['if'],
                         "${{ !cancelled() && steps.record.outcome != 'skipped' }}")
        inputs = STEPS['summary']['env']
        self.assertEqual(inputs['DIRECTORY'], '${{ steps.destination.outputs.directory }}')
        self.assertEqual(inputs['VIDEO'], '${{ steps.files.outputs.video }}')
        self.assertEqual(inputs['ARTIFACT_URL'], '${{ steps.upload.outputs.artifact-url }}')


class Selection(NamedTuple):
    """The paths and video flag written to GITHUB_OUTPUT by the selection step."""

    paths: Set[str]
    video: str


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
        key, self.directory = self.output.read_text().strip().split('=', 1)
        self.assertEqual(key, 'directory')
        self.recording = self.checkout / self.directory
        self.assertEqual(list(self.recording.iterdir()), [], 'reserved recording directory')
        self.output.write_text('')

    def run_step(self, name: str, **values: str) -> None:
        """Run one Bash step with the runner's output files and supplied environment."""
        env = dict(os.environ, GITHUB_OUTPUT=str(self.output),
                   GITHUB_STEP_SUMMARY=str(self.summary), **values)
        subprocess.run(['bash', '-eo', 'pipefail', '-c', STEPS[name]['run']],
                       cwd=self.checkout, env=env, check=True)

    def write_recording(self) -> None:
        """Supply all six files, including the fields that the summary reads with jq."""
        for name in LOGS + ('diffbot_drive.mp4', 'unrelated'):
            (self.recording / name).write_text('sample')
        info = {'video': {'duration': 9.0, 'frames': 270, 'bytes': 1234},
                'drive': {'real_time_factor': 0.5}}
        (self.recording / 'diffbot_drive.json').write_text(json.dumps(info))
        shutil.copyfile(ROOT / NOTICE, self.recording / NOTICE.name)

    def select_files(self, outcome: str) -> Selection:
        """Return the selection step's multiline paths and optional video flag."""
        self.run_step('files', DIRECTORY=self.directory, OUTCOME=outcome)
        lines = self.output.read_text().splitlines()
        if not lines:
            return Selection(set(), '')
        paths = set(lines[lines.index('paths<<END') + 1:lines.index('END')])
        video = next((line.split('=', 1)[1] for line in lines if line.startswith('video=')), '')
        return Selection(paths, video)

    def run_summary(self, selection: Selection, pr_number: str = '') -> str:
        """Run the summary with the selected flag and a stand-in URL for nonempty uploads."""
        self.run_step('summary', DIRECTORY=self.directory, VIDEO=selection.video,
                      ARTIFACT_URL='artifact' if selection.paths else '', PR_NUMBER=pr_number,
                      PR_HEAD_SHA='head', GITHUB_REF_NAME='branch', GITHUB_SHA='revision')
        return self.summary.read_text()

    def test_selection_excludes_the_previous_recording_when_nothing_was_written(self) -> None:
        self.assertEqual(self.select_files('failure'), Selection(set(), ''))

    def test_summary_reports_no_artifact_when_nothing_was_selected(self) -> None:
        summary = self.run_summary(self.select_files('failure'))
        self.assertIn('No artifact was uploaded', summary)
        self.assertNotIn('Download', summary)

    def test_summary_offers_only_logs_after_failure_on_a_pull_request(self) -> None:
        (self.recording / 'record.log').write_text('failure')
        (self.recording / 'diffbot_drive.mp4').write_text('partial')
        selection = self.select_files('failure')
        self.assertEqual(selection.paths, {self.directory + '/record.log'})
        summary = self.run_summary(selection, pr_number='1')
        self.assertIn('[the recording logs](artifact)', summary)
        self.assertIn('temporary', summary)
        self.assertNotIn('JSON', summary)

    def test_summary_links_the_recording_and_reports_its_measurements_on_success(self) -> None:
        self.write_recording()
        summary = self.run_summary(self.select_files('success'))
        self.assertIn('[the video, JSON file, wheel credit and logs](artifact)', summary)
        # jq can print a whole number of seconds with or without the trailing decimal.
        self.assertRegex(summary, r'Video: 9(?:\.0)? s, 270 frames, 1234 bytes, '
                                  r'real-time factor while recording 0\.5\.')

    def test_recording_offers_repeat_the_wheel_credit_from_the_notice(self) -> None:
        notice = (ROOT / NOTICE).read_text()
        credit = notice[notice.index('[Wheel '):notice.index(" It's the wheel")]
        self.write_recording()
        self.assertIn(credit, self.run_summary(self.select_files('success')), 'run summary')
        for path in (ROOT / 'CONTRIBUTING.md', WORKFLOW.parent / 'README.md',
                     ROOT / 'diffbot_gazebo/scripts/record_drive_video.sh'):
            self.assertIn(credit, path.read_text(), str(path))

    def test_selection_includes_only_the_recording_credit_and_logs_on_success(self) -> None:
        self.write_recording()
        names = LOGS + ('diffbot_drive.mp4', 'diffbot_drive.json', NOTICE.name)
        expected = {self.directory + '/' + name for name in names}
        self.assertEqual(self.select_files('success'), Selection(expected, 'true'))

    def test_selection_keeps_only_logs_on_failure_even_with_all_recording_files(self) -> None:
        self.write_recording()
        logs = {self.directory + '/' + name for name in LOGS}
        self.assertEqual(self.select_files('failure'), Selection(logs, ''))

    def test_selection_withholds_the_video_when_the_notice_differs(self) -> None:
        for name in ('diffbot_drive.mp4', 'diffbot_drive.json', NOTICE.name, 'record.log'):
            (self.recording / name).write_text('sample')
        self.assertEqual(self.select_files('success'),
                         Selection({self.directory + '/record.log'}, ''))


if __name__ == '__main__':
    unittest.main()
