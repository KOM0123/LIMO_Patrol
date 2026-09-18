"""노드를 실행하기 전에 공통 저장소·모델·인증·임무 설정의 연결을 검사한다."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from unity_utils.authorization import read_token


def resource_file(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError("파일 경로가 비어 있습니다.")
    if value.startswith("package://"):
        package, relative = value[len("package://") :].split("/", 1)
        path = Path(get_package_share_directory(package)) / relative
    else:
        path = Path(value).expanduser()
        if not path.is_absolute():
            raise ValueError(f"절대 경로가 필요합니다: {value}")
    if not path.is_file() or path.stat().st_size == 0:
        raise ValueError(f"파일이 없거나 비어 있습니다: {path}")
    return path.resolve()


def validate_runtime(params_file, rear_display=True, rear_trajectory=""):
    path = resource_file(params_file)
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(config, dict):
        raise ValueError("ROS 파라미터 YAML의 최상위 값은 매핑이어야 합니다.")

    def params(name):
        entry = config.get(name)
        if not isinstance(entry, dict) or not isinstance(entry.get("ros__parameters"), dict):
            raise ValueError(f"노드 설정이 없습니다: {name}")
        return entry["ros__parameters"]

    event = params("unity_event_manager")
    root_value = event.get("runtime_root", "")
    if not isinstance(root_value, str) or not root_value or not Path(root_value).is_absolute():
        raise ValueError("unity_event_manager.runtime_root에 절대 경로를 지정하세요.")
    root = Path(root_value).resolve()
    if not root.is_dir():
        raise ValueError(f"실행 저장소가 없습니다: {root}")
    for name, key in (
        ("unity_navigation_adapter", "runtime_root"),
        ("unity_3d_mapper", "runtime_root"),
        ("unity_startup_monitor", "event_storage_path"),
    ):
        value = params(name).get(key, "")
        if not isinstance(value, str) or not value or Path(value).resolve() != root:
            raise ValueError(f"저장소 경로가 일치하지 않습니다: {name}.{key}")

    token_nodes = [
        "unity_safety_supervisor",
        "unity_event_manager",
        "unity_navigation_adapter",
        "unity_control_client",
    ]
    if rear_display:
        token_nodes.append("limo_rear_display")
    tokens = [resource_file(params(name).get("admin_token_file", "")) for name in token_nodes]
    if len(set(tokens)) != 1:
        raise ValueError("제어 노드의 admin_token_file 경로가 서로 다릅니다.")
    # 경로를 정규화하기 전에 원래 경로의 심볼릭 링크도 거부한다.
    read_token(params(token_nodes[0])["admin_token_file"])
    for name in token_nodes[1:]:
        read_token(params(name)["admin_token_file"])

    for name in ("unity_object_detector", "yolo_detector"):
        resource_file(params(name).get("model_path", ""))
    tts = resource_file(params("unity_audio_notifier").get("tts_model_path", ""))
    resource_file(str(tts) + ".json")
    session = event.get("source_session_id", "")
    if not isinstance(session, str) or not session or session.startswith(("unset", "TBD")):
        raise ValueError("새 실행 세션 식별자가 필요합니다. unity_prepare_runtime을 실행하세요.")
    mission = params("unity_mission_manager")
    waypoint = resource_file(mission.get("waypoint_file", ""))
    trajectory = resource_file(mission.get("trajectory_file", ""))
    dashboard = params("dashboard_patrol_limo")
    for key, expected in (("waypoint_file", waypoint), ("trajectory_file", trajectory)):
        if resource_file(dashboard.get(key, "")) != expected:
            raise ValueError(f"화면과 임무 관리자의 {key} 경로가 다릅니다.")
    if rear_trajectory:
        catalog = yaml.safe_load(trajectory.read_text(encoding="utf-8"))
        routes = catalog.get("trajectories", {}) if isinstance(catalog, dict) else {}
        if rear_trajectory not in routes:
            raise ValueError(f"후면 화면에서 사용할 경로가 없습니다: {rear_trajectory}")
    return {"params_file": str(path), "runtime_root": str(root)}
