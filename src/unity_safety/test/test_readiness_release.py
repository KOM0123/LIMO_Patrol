"""상태 어댑터 단절과 비상 정지 해제의 순환 의존성 회귀 검증."""

from types import MethodType, SimpleNamespace
from builtin_interfaces.msg import Time
from unity_interfaces.msg import Readiness, ComponentReadiness
from unity_interfaces.srv import ReleaseSafety, SetEstop
from unity_safety.safety_supervisor import SafetySupervisor
from unity_safety.safety_core import SafetyModel


def node_fixture(tmp_path):
    now = [0.0]
    model = SafetyModel(
        stop_distance=0.1,
        slow_distance=0.5,
        clear_distance=0.3,
        clear_seconds=1.0,
        observation_timeout=2.0,
        replan_timeout=5.0,
        linear_limit=0.2,
        angular_limit=0.4,
        slow_linear=0.1,
        slow_angular=0.2,
    )
    path = tmp_path / "admin.token"
    path.write_text("test-token-" * 4)
    path.chmod(0o600)
    node = SimpleNamespace(
        _now=lambda: now[0],
        _model=model,
        _limo_seen=0.0,
        _health_timeout=2.0,
        _readiness_seen=0.0,
        _self_check_ready=False,
        _admin_token_file=str(path),
        _publish_state=lambda: None,
        _latest_limo_status=SimpleNamespace(
            has_received=True, stale=False, raw=SimpleNamespace(motion_mode=0, error_code=0)
        ),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time())),
    )
    for name in ("_base_is_fresh", "_on_readiness", "_on_release", "_on_estop"):
        setattr(node, name, MethodType(getattr(SafetySupervisor, name), node))
    return node, now


def readiness(safety=False, camera=True):
    names = (
        "base",
        "lidar",
        "camera",
        "odometry",
        "tf",
        "assets",
        "navigation",
        "perception",
        "storage",
        "velocity_arbiter",
    )
    return Readiness(
        ready=safety and camera,
        components=[
            ComponentReadiness(component=name, ready=(camera if name == "camera" else True))
            for name in names
        ]
        + [ComponentReadiness(component="safety", ready=safety)],
    )


def test_cached_healthy_status_expires(tmp_path):
    node, now = node_fixture(tmp_path)
    assert node._base_is_fresh()
    now[0] = 2.0
    assert not node._base_is_fresh()


def test_other_components_allow_latched_safety_to_release(tmp_path):
    node, now = node_fixture(tmp_path)
    node._model.activate_estop(now=0.0)
    node._on_readiness(readiness(safety=False))
    assert node._self_check_ready
    node._model.observe(now=0.0, healthy=True, distance=1.0, motion_mode=0, self_check=True)
    result = node._on_release(
        ReleaseSafety.Request(acknowledgement=True, auth_token="test-token-" * 4),
        ReleaseSafety.Response(),
    )
    assert result.accepted and result.current_state == "NORMAL"


def test_new_failed_check_blocks_release_before_next_scan(tmp_path):
    node, _ = node_fixture(tmp_path)
    node._model.activate_estop(now=0.0)
    node._model.observe(now=0.0, healthy=True, distance=1.0, motion_mode=0, self_check=True)
    node._on_readiness(readiness(camera=False))
    result = node._on_release(
        ReleaseSafety.Request(acknowledgement=True, auth_token="test-token-" * 4),
        ReleaseSafety.Response(),
    )
    assert not result.accepted


def test_deactivation_cannot_bypass_release_authentication(tmp_path):
    node, _ = node_fixture(tmp_path)
    node._model.activate_estop(now=0.0)
    result = node._on_estop(SetEstop.Request(activate=False), SetEstop.Response())
    assert not result.accepted and node._model.decision(now=0.0).latched
