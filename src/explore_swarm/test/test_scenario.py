"""Check the scenario config is valid and matches the Gazebo world it describes."""

import math
import os
import xml.etree.ElementTree as ET

from explore_swarm.scenario import load_scenario_file
import pytest

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_DIR = os.path.dirname(os.path.dirname(PKG_DIR))
CONFIG = os.path.join(PKG_DIR, 'config', 'house_garden.yaml')
VALID_CLASSES = {'enemy', 'medical'}


@pytest.fixture(scope='module')
def scenario():
    return load_scenario_file(CONFIG)


def _world_model_poses(world_file):
    """Return {model name: (x, y)} for top-level models in an SDF world."""
    root = ET.parse(world_file).getroot()
    poses = {}
    for model in root.find('world').findall('model'):
        pose = model.find('pose')
        if pose is not None and pose.text:
            x, y = (float(v) for v in pose.text.split()[:2])
            poses[model.get('name')] = (x, y)
    return poses


def test_targets_match_world_sdf(scenario):
    world_file = os.path.join(REPO_DIR, 'worlds', f'{scenario.world}.sdf')
    if not os.path.exists(world_file):
        pytest.skip(f'world file not found: {world_file}')
    poses = _world_model_poses(world_file)
    for t in scenario.targets:
        assert t.name in poses, f'{t.name} missing from {world_file}'
        wx, wy = poses[t.name]
        assert math.hypot(t.x - wx, t.y - wy) < 1e-3, (
            f'{t.name}: config ({t.x}, {t.y}) != world ({wx}, {wy})'
        )


def test_target_classes_valid(scenario):
    for t in scenario.targets:
        assert t.cls in VALID_CLASSES, f'{t.name} has unknown class {t.cls!r}'


def test_each_role_has_exactly_one_rover(scenario):
    roles = [r.role for r in scenario.rovers if r.role is not None]
    assert set(roles) <= VALID_CLASSES
    assert len(roles) == len(set(roles)), 'two rovers share a role'
    for cls in {t.cls for t in scenario.targets}:
        assert cls in roles, f'no rover handles {cls} targets'


def test_rover_models_exist(scenario):
    for r in scenario.rovers:
        sdf = os.path.join(REPO_DIR, 'models', 'mini_rover', f'model_{r.name}.sdf')
        assert os.path.exists(sdf), f'missing rover model {sdf}'


def test_drone_tour_inside_geofence(scenario):
    g = scenario.drone.geofence
    for x, y in scenario.drone.waypoints:
        assert g.x_min <= x <= g.x_max and g.y_min <= y <= g.y_max, (x, y)
    assert scenario.drone.cruise_altitude_m < g.max_alt_m
