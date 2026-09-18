"""통합 런치의 설정 검사와 선택 실행을 실제 launch 객체로 검증한다."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from launch import LaunchContext
from launch.actions import GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch_ros.actions import Node

from unity_utils.prepare_runtime import prepare
from unity_utils.runtime_validation import validate_runtime


ROOT = Path(__file__).resolve().parents[1]


def load_module(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def settings(tmp_path):
    for name in ("liquid.engine", "yolo.engine", "voice.onnx", "voice.onnx.json"):
        (tmp_path / name).write_text("test fixture")
    return prepare(
        SimpleNamespace(
            template=str(ROOT / "config/unity_system_parameters.liquid_vision_filled.yaml"),
            runtime_root=str(tmp_path / "runtime"),
            output=str(tmp_path / "run.yaml"),
            liquid_model=str(tmp_path / "liquid.engine"),
            yolo_model=str(tmp_path / "yolo.engine"),
            tts_model=str(tmp_path / "voice.onnx"),
            home_waypoint=None,
            battery_topic="",
            legacy_credentials=None,
        )
    )


def context_for(settings, **overrides):
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "params_file": str(settings),
            "navigation": "false",
            "bringup_drivers": "false",
            "rear_display": "true",
            "rear_trajectory": "",
            "degree": "0.0",
            "rviz": "false",
            "show_cloud": "false",
            **overrides,
        }
    )
    return context


def test_full_launch_connects_two_displays_to_one_config(settings):
    module = load_module(ROOT / "launch/unity_full.launch.py")
    actions = module.setup(context_for(settings))
    context = LaunchContext()
    for action in actions:
        if isinstance(action, SetEnvironmentVariable):
            action.execute(context)
    assert context.environment["UNITY_RUNTIME_DIR"] == str(settings.parent / "runtime")
    assert context.environment["REAR_DEFAULT_TRAJECTORY"] == ""
    assert len([a for a in actions if isinstance(a, GroupAction)]) == 1
    assert len([a for a in actions if isinstance(a, Node)]) == 1


def test_rear_can_be_disabled_without_changing_system_nodes(settings):
    module = load_module(ROOT / "launch/unity_full.launch.py")
    actions = module.setup(context_for(settings, rear_display="false"))
    assert not any(isinstance(a, Node) for a in actions)
    assert len([a for a in actions if isinstance(a, GroupAction)]) == 1


def test_drivers_require_navigation(settings):
    module = load_module(ROOT / "launch/unity_full.launch.py")
    with pytest.raises(ValueError, match="navigation"):
        module.setup(context_for(settings, bringup_drivers="true"))


@pytest.mark.parametrize(
    "node,key,value",
    [
        ("unity_navigation_adapter", "runtime_root", "/different-store"),
        ("unity_event_manager", "source_session_id", "unset-override-at-launch"),
        ("unity_object_detector", "model_path", "/missing.engine"),
        ("yolo_detector", "model_path", "relative.engine"),
        ("dashboard_patrol_limo", "waypoint_file", "/missing.yaml"),
        ("limo_rear_display", "admin_token_file", "/missing.token"),
    ],
)
def test_invalid_connection_is_rejected_before_launch(settings, node, key, value):
    config = yaml.safe_load(settings.read_text())
    config[node]["ros__parameters"][key] = value
    settings.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError):
        validate_runtime(str(settings))


def test_unknown_rear_route_is_rejected(settings):
    with pytest.raises(ValueError, match="경로가 없습니다"):
        validate_runtime(str(settings), rear_trajectory="does-not-exist")
    assert validate_runtime(str(settings), rear_trajectory="전체순찰")


def test_insecure_token_is_rejected(settings):
    (settings.parent / "runtime/admin.token").chmod(0o644)
    with pytest.raises(ValueError, match="PRIVATE"):
        validate_runtime(str(settings))


def test_navigation_launch_generation_does_not_require_archived_packages(monkeypatch):
    nav = ROOT.parent / "unity_navigation/launch"
    for filename in ("limo_navigation.launch.py", "navigation_only_launch.filled.py"):
        module = load_module(nav / filename)
        requested = []

        def share(package):
            requested.append(package)
            assert package == "unity_navigation"
            return str(nav.parent)

        monkeypatch.setattr(module, "get_package_share_directory", share)
        assert module.generate_launch_description().entities
        assert requested == ["unity_navigation"]


def test_full_launch_generates_without_reading_models():
    module = load_module(ROOT / "launch/unity_full.launch.py")
    assert module.generate_launch_description().entities


def test_hardware_launch_does_not_inherit_system_parameter_file():
    module = load_module(ROOT.parent / "unity_navigation/launch/limo_navigation.launch.py")
    hardware = next(
        action
        for action in module.generate_launch_description().entities
        if isinstance(action, GroupAction) and action.condition is not None
    )
    context = LaunchContext()
    context.launch_configurations.update(params_file="/system.yaml", degree="0.2")
    before, after = [], []
    found_include = False
    for action in hardware.get_sub_entities():
        if isinstance(action, IncludeLaunchDescription):
            found_include = True
            continue
        (after if found_include else before).append(action)
    assert found_include
    for action in before:
        action.execute(context)
    assert "params_file" not in context.launch_configurations
    assert context.launch_configurations["degree"] == "0.2"
    for action in after:
        action.execute(context)
    assert context.launch_configurations["params_file"] == "/system.yaml"
