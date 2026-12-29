"""Agreement between the video launch file and the launch files of sim_drive.launch."""
from pathlib import Path
import shlex
import sys
import unittest

# Catkin runs each nose test file without adding its directory to the import path.
sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    from test_ekf_switch import LaunchConfiguration
    from test_ekf_switch import load
finally:
    sys.path.pop(0)

MODELS = ('diffbot', 'remo')


def load_video(model: str) -> LaunchConfiguration:
    """Load the recorder's launch file with a camera world and lockstep."""
    return load('diffbot_gazebo', 'sim_video.launch', model=model, world_name='video.world',
                gazebo_port='11362', extra_gazebo_args='--lockstep')


class TestVideoLaunch(unittest.TestCase):
    """Load both robot descriptions without starting Gazebo."""

    def test_video_loads_the_same_robot_description_as_the_simulation_test(self) -> None:
        for model in MODELS:
            view = load('diffbot_gazebo', 'diffbot_view.launch', model=model, gui='false')
            video = load_video(model)
            description = '/diffbot/robot_description'
            self.assertEqual(video.parameters[description], view.parameters[description], model)

    def test_video_spawns_the_same_model_at_the_same_pose_as_the_simulation_test(self) -> None:
        for model in MODELS:
            view = load('diffbot_gazebo', 'diffbot_view.launch', model=model, gui='false')
            video = load_video(model)
            self.assertEqual(shlex.split(video.nodes['/urdf_spawner'].args),
                             shlex.split(view.nodes['/urdf_spawner'].args), model)

    def test_video_loads_the_same_controller_parameters_as_the_simulation_test(self) -> None:
        for model in MODELS:
            control = load('diffbot_control', 'diffbot_control.launch', model=model,
                           rqt_robot_steering='false')
            video = load_video(model)
            for name, value in control.parameters.items():
                self.assertEqual(video.parameters[name], value, f'{model}: {name}')


if __name__ == '__main__':
    unittest.main()
