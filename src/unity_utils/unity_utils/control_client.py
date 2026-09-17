"""HTTP 화면에서 사용하는 ROS 제어 서비스와 안전 상태 브리지."""

import threading
import time
from uuid import uuid4
from rclpy.node import Node
from unity_interfaces.msg import SafetyState, MissionState
from unity_interfaces.srv import (
    SetEstop,
    ReleaseSafety,
    MissionCommand,
    SetEventStatus,
    RetryEventResponse,
)
from unity_utils.authorization import read_token, token_path


class ControlClient(Node):
    def __init__(self, name="unity_control_client"):
        super().__init__(name)
        self._lock = threading.Lock()
        self._safety = {"state": "UNKNOWN", "latched": True, "reason": "NOT_RECEIVED"}
        self._received = None
        self._mission = "UNKNOWN"
        self._token_file = self.declare_parameter("admin_token_file", token_path()).value
        self.estop_client = self.create_client(SetEstop, "/unity/safety/estop")
        self.release_client = self.create_client(ReleaseSafety, "/unity/safety/release")
        self.mission_client = self.create_client(MissionCommand, "/unity/mission/command")
        self.event_client = self.create_client(SetEventStatus, "/unity/events/set_status")
        self.retry_client = self.create_client(RetryEventResponse, "/unity/events/retry")
        self.create_subscription(SafetyState, "/unity/safety/state", self._on_safety, 10)
        self.create_subscription(MissionState, "/unity/mission/state", self._on_mission, 10)

    def _on_safety(self, message):
        with self._lock:
            self._safety = dict(
                state=message.state, latched=message.latched, reason=message.reason_code
            )
            self._received = time.monotonic()

    def _on_mission(self, message):
        with self._lock:
            self._mission = message.state

    def status(self):
        with self._lock:
            fresh = self._received is not None and time.monotonic() - self._received < 2.0
            return {
                **self._safety,
                "fresh": fresh,
                "blocked": not fresh
                or self._safety["latched"]
                or self._safety["state"] not in ("NORMAL", "SLOW", "RETURN_REQUIRED"),
                "mission_state": self._mission,
            }

    def _call(self, client, request):
        if not client.wait_for_service(timeout_sec=0.5):
            raise RuntimeError("제어 서비스를 사용할 수 없습니다.")
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(3.0):
            client.remove_pending_request(future)
            raise RuntimeError("제어 응답 시간 초과: 실제 상태를 다시 확인하세요.")
        response = future.result()
        if response is None or not response.accepted:
            raise RuntimeError(getattr(response, "result_code", "NO_RESPONSE"))
        return response

    def emergency(self, activate, acknowledgement=False):
        stamp = self.get_clock().now().to_msg()
        if activate:
            response = self._call(
                self.estop_client,
                SetEstop.Request(
                    command_id=str(uuid4()), actor="authenticated_ui", stamp=stamp, activate=True
                ),
            )
        else:
            if acknowledgement is not True:
                raise ValueError("해제 확인이 필요합니다.")
            response = self._call(
                self.release_client,
                ReleaseSafety.Request(
                    command_id=str(uuid4()),
                    actor="authenticated_ui",
                    stamp=stamp,
                    acknowledgement=True,
                    auth_token=read_token(self._token_file),
                ),
            )
        return {"accepted": True, "state": response.current_state}

    def mission(self, command, trajectory_id=""):
        return self._call(
            self.mission_client,
            MissionCommand.Request(
                command_id=str(uuid4()),
                command=command,
                trajectory_id=trajectory_id,
                actor="authenticated_ui",
                stamp=self.get_clock().now().to_msg(),
            ),
        )

    def event_status(self, data):
        request = SetEventStatus.Request(
            command_id=str(uuid4()),
            event_id=str(data["event_id"]),
            target_status=str(data["target_status"]),
            note=str(data.get("note", "")),
            actor="authenticated_ui",
            auth_token=read_token(self._token_file),
            stamp=self.get_clock().now().to_msg(),
        )
        return self._call(self.event_client, request).result_code

    def retry_event(self, event_id):
        return self._call(
            self.retry_client,
            RetryEventResponse.Request(
                event_id=str(event_id), auth_token=read_token(self._token_file)
            ),
        ).result_code
