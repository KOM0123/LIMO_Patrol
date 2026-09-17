"""기존 현장 설정을 바탕으로 경로와 비밀 토큰을 분리한 실행 설정을 만든다."""

import argparse
import json
import os
from pathlib import Path
import secrets
from uuid import uuid4

import yaml
from ament_index_python.packages import get_package_share_directory
from unity_utils.authorization import read_token


def required_file(value):
    path = Path(value).expanduser().resolve()
    if not path.is_file() or not path.stat().st_size:
        raise ValueError(f"비어 있지 않은 파일이 필요합니다: {path}")
    return path


def prepare(args):
    liquid, yolo, tts = (
        required_file(value) for value in (args.liquid_model, args.yolo_model, args.tts_model)
    )
    required_file(str(tts) + ".json")
    template = (
        required_file(args.template)
        if args.template
        else (
            Path(get_package_share_directory("unity_bringup"))
            / "config"
            / "unity_system_parameters.liquid_vision_filled.yaml"
        )
    )
    config = yaml.safe_load(template.read_text())
    root = Path(args.runtime_root).expanduser().resolve()
    output = Path(args.output).expanduser().resolve()
    if output.exists():
        raise ValueError(f"기존 설정은 덮어쓰지 않습니다: {output}")
    waypoint = None
    if args.home_waypoint:
        nav = Path(get_package_share_directory("unity_navigation"))
        waypoint = yaml.safe_load((nav / "waypoints/waypoints.filled.yaml").read_text())
        if args.home_waypoint not in waypoint["waypoints"]:
            raise ValueError("지정한 복귀 지점이 웨이포인트 목록에 없습니다.")
        waypoint["home_waypoint"] = args.home_waypoint
        existing_waypoint = root / "waypoints.yaml"
        if existing_waypoint.exists() and yaml.safe_load(existing_waypoint.read_text()) != waypoint:
            raise ValueError("기존 waypoints.yaml이 요청한 설정과 다릅니다. 덮어쓰지 않습니다.")
    legacy = required_file(args.legacy_credentials) if args.legacy_credentials else None
    if legacy:
        record = json.loads(legacy.read_text())
        if not isinstance(record, dict) or not ("users" in record or "hash" in record):
            raise ValueError("기존 계정 파일의 형식이 올바르지 않습니다.")
        if (root / "ui/config/credentials.json").exists():
            raise ValueError("실행 경로에 계정 파일이 이미 있습니다.")
    root.mkdir(parents=True, exist_ok=True, mode=0o700)
    for name in ("maps_3d", "tts_cache", "ui/config"):
        (root / name).mkdir(parents=True, exist_ok=True, mode=0o700)
    token_file = root / "admin.token"
    if token_file.exists():
        read_token(token_file)
    else:
        with os.fdopen(
            os.open(token_file, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w"
        ) as stream:
            stream.write(secrets.token_urlsafe(48) + "\n")
    if legacy:
        destination = root / "ui/config/credentials.json"
        with os.fdopen(
            os.open(destination, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w"
        ) as stream:
            json.dump(record, stream)
    for node in config.values():
        params = node.get("ros__parameters", {})
        for key in ("runtime_root", "event_storage_path"):
            if key in params:
                params[key] = str(root)
    for name in (
        "unity_safety_supervisor",
        "unity_event_manager",
        "unity_navigation_adapter",
        "unity_control_client",
        "limo_rear_display",
    ):
        config.setdefault(name, {}).setdefault("ros__parameters", {})["admin_token_file"] = str(
            token_file
        )
    config["unity_object_detector"]["ros__parameters"]["model_path"] = str(liquid)
    config.setdefault("yolo_detector", {}).setdefault("ros__parameters", {})["model_path"] = str(
        yolo
    )
    audio = config["unity_audio_notifier"]["ros__parameters"]
    audio.update(tts_model_path=str(tts), tts_cache_dir=str(root / "tts_cache"))
    config["unity_event_manager"]["ros__parameters"]["source_session_id"] = uuid4().hex
    config["unity_mission_manager"]["ros__parameters"]["battery_topic"] = args.battery_topic
    if waypoint is not None:
        path = root / "waypoints.yaml"
        if not path.exists():
            with path.open("x") as stream:
                yaml.safe_dump(waypoint, stream, allow_unicode=True, sort_keys=False)
        for name in ("unity_mission_manager", "dashboard_patrol_limo"):
            config[name]["ros__parameters"]["waypoint_file"] = str(path)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x") as stream:
        stream.write("# 실행할 때마다 새 설정을 만들어 세션 식별자를 갱신하세요.\n")
        yaml.safe_dump(config, stream, allow_unicode=True, sort_keys=False)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--template")
    parser.add_argument("--runtime-root", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--liquid-model", required=True)
    parser.add_argument("--yolo-model", required=True)
    parser.add_argument("--tts-model", required=True)
    parser.add_argument("--home-waypoint")
    parser.add_argument("--battery-topic", default="")
    parser.add_argument("--legacy-credentials")
    args = parser.parse_args()
    try:
        output = prepare(args)
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
    print(f"설정 생성 완료: {output}")
    print(f"통합 실행: ros2 launch unity_bringup unity_full.launch.py params_file:={output}")
    print(
        "통합 런치가 두 화면의 공통 저장소를 설정합니다. 별도 실행 시 UNITY_RUNTIME_DIR을 지정하세요."
    )
    print("모델 파일의 존재만 검사했습니다. 실제 추론과 주행 검증은 별도로 필요합니다.")


if __name__ == "__main__":
    main()
