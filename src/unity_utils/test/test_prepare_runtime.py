"""실행 설정 생성과 기존 자료 보존을 검증한다."""

from types import SimpleNamespace
import json
from pathlib import Path
import pytest
import yaml
from unity_utils.prepare_runtime import prepare
from unity_utils.authorization import read_token


def args_fixture(tmp_path):
    for name in ("liquid.engine", "yolo.engine", "voice.onnx", "voice.onnx.json"):
        (tmp_path / name).write_bytes(b"fixture")
    return SimpleNamespace(
        template=None,
        runtime_root=str(tmp_path / "runtime"),
        output=str(tmp_path / "params.yaml"),
        liquid_model=str(tmp_path / "liquid.engine"),
        yolo_model=str(tmp_path / "yolo.engine"),
        tts_model=str(tmp_path / "voice.onnx"),
        home_waypoint=None,
        battery_topic="/calibrated_battery",
        legacy_credentials=None,
    )


def test_config_connects_models_storage_token_and_battery(tmp_path):
    args = args_fixture(tmp_path)
    output = prepare(args)
    data = yaml.safe_load(output.read_text())
    root = Path(args.runtime_root)
    secret = read_token(root / "admin.token")
    assert secret not in output.read_text()
    assert (
        data["unity_mission_manager"]["ros__parameters"]["battery_topic"] == "/calibrated_battery"
    )
    assert data["yolo_detector"]["ros__parameters"]["model_path"] == args.yolo_model
    assert data["unity_event_manager"]["ros__parameters"]["runtime_root"] == str(root)
    assert data["unity_safety_supervisor"]["ros__parameters"]["admin_token_file"] == str(
        root / "admin.token"
    )
    assert (root / "maps_3d").is_dir()
    with pytest.raises(ValueError):
        prepare(args)


def test_missing_model_does_not_create_runtime(tmp_path):
    args = args_fixture(tmp_path)
    Path(args.liquid_model).unlink()
    with pytest.raises(ValueError):
        prepare(args)
    assert not Path(args.runtime_root).exists()


def test_legacy_credentials_are_copied_without_exposing_password(tmp_path):
    args = args_fixture(tmp_path)
    old = tmp_path / "old.json"
    old.write_text(
        json.dumps({"users": {"admin": {"salt": "00", "hash": "hash", "role": "admin"}}})
    )
    args.legacy_credentials = str(old)
    before = old.read_bytes()
    prepare(args)
    new = Path(args.runtime_root) / "ui/config/credentials.json"
    assert old.read_bytes() == before and json.loads(new.read_text()) == json.loads(before)
    assert new.stat().st_mode & 0o077 == 0


def test_new_session_reuses_identical_home_waypoint_without_overwrite(tmp_path):
    args = args_fixture(tmp_path)
    args.home_waypoint = "강의실2"
    first = yaml.safe_load(prepare(args).read_text())
    waypoint = Path(args.runtime_root) / "waypoints.yaml"
    before = waypoint.read_bytes()
    args.output = str(tmp_path / "second.yaml")
    second = yaml.safe_load(prepare(args).read_text())
    assert waypoint.read_bytes() == before
    assert (
        first["unity_event_manager"]["ros__parameters"]["source_session_id"]
        != second["unity_event_manager"]["ros__parameters"]["source_session_id"]
    )
    args.home_waypoint = "강의실2-1"
    args.output = str(tmp_path / "third.yaml")
    with pytest.raises(ValueError, match="덮어쓰지"):
        prepare(args)
    assert waypoint.read_bytes() == before
