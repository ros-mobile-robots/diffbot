"""The development workspace and Remo must use the same model packages."""

from pathlib import Path
from typing import NamedTuple
import unittest

import yaml


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]


class ModelPin(NamedTuple):
    """The repository and revision that vcstool checks out for a model package."""

    url: str
    version: str


def read_model_pin(manifest: str, package: str) -> ModelPin:
    """Read the required URL and version for one package from a vcstool file."""
    with (REPOSITORY_ROOT / manifest).open() as stream:
        entry = yaml.safe_load(stream)['repositories']['src/' + package]
    return ModelPin(url=entry['url'], version=entry['version'])


class TestWorkspaceManifests(unittest.TestCase):
    """Both workspaces pin Remo's description and its component meshes together."""

    def assert_same_pin(self, package: str) -> None:
        """Check the two manifests for one shared model package."""
        self.assertEqual(read_model_pin('diffbot_dev.repos', package),
                         read_model_pin('remo_robot.repos', package),
                         f'{package} differs between diffbot_dev.repos and remo_robot.repos')

    def test_workspaces_use_the_same_remo_description_pin(self) -> None:
        self.assert_same_pin('remo_description')

    def test_workspaces_use_the_same_robot_component_models_pin(self) -> None:
        self.assert_same_pin('robot_component_models')


if __name__ == '__main__':
    unittest.main()
