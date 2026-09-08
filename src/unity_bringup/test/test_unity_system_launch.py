"""Keep the integration launch file in sync with the architecture inventory.

Does not start rclpy, a node or a ROS graph - only imports the launch
description module (plain Python + launch/launch_ros object construction)
and parses YAML, so this runs the same way as the rest of this package's
offline tests.
"""

import importlib.util
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


def _load_launch_module():
    path = ROOT / 'launch' / 'unity_system.launch.py'
    spec = importlib.util.spec_from_file_location('unity_system_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _implemented_nodes():
    skeleton = yaml.safe_load(
        (ROOT / 'config' / 'system_skeleton.yaml').read_text())
    return {(node['package'], node['executable'])
           for node in skeleton['nodes'] if node['implementation'] != 'planned'}


def test_launch_lists_every_implemented_node_exactly_once():
    module = _load_launch_module()
    launched = list(module.NODES)
    assert len(launched) == len(set(launched)), 'duplicate (package, executable)'
    assert set(launched) == _implemented_nodes()


def test_generate_launch_description_builds_one_action_per_node():
    module = _load_launch_module()
    description = module.generate_launch_description()
    # One DeclareLaunchArgument plus one Node action per entry in NODES.
    assert len(description.entities) == len(module.NODES) + 1


def test_packaged_template_has_a_section_for_every_node():
    module = _load_launch_module()
    template = yaml.safe_load(
        (ROOT / 'config' / 'unity_system_parameters.template.yaml').read_text())
    for _package, executable in module.NODES:
        assert executable in template, f'{executable} missing from template'
        assert 'ros__parameters' in template[executable]
