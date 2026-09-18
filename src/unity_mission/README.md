# unity_mission — 순찰·검사·복귀와 Nav2 목표 관리

최신 반영: 2026-09-17. 실차 순찰 테스트로 `FAULT_NAVIGATION` 복구 경로를 넓혔다.

- `mission_core.py`: 상태/명령/목표/재시도 로직. `mission_manager.py`: ROS와 Nav2 연결.
- 준비 상태가 사라지면 READY를 취소한다. START/RESUME/RETURN은 현재 준비 상태를 확인한다.
- 비상 잠금 또는 UNKNOWN 안전 상태에서는 임무를 일시 정지한다. 해제만으로 목표를 재전송하지 않는다.
- 순찰 도착 후 `dwell_sec`가 지나면 다음 지점으로 진행한다. 별도의 검사 센서 작업 완료를 의미하지는 않는다.
- Nav2 서버 부재 시 목표 전송 표식을 해제하고 기존 횟수/간격 제한에 따라 재시도한다.
- RETURNING도 PAUSE/RESUME/CANCEL을 처리하며 복귀 재개 시 원래 복귀 목표를 사용한다.
- `battery_topic`은 선택 설정이다. 검증된 BatteryState.percentage(0~1)만 사용하고 설정된 입력의 만료도 검사한다.
- 복귀 지점 미설정은 명시적인 오류/거절로 처리한다. 임의의 원점이나 첫 웨이포인트로 복귀하지 않는다.
- `/unity/mission/command`는 신뢰된 ROS 통신 영역의 명령 API다. 웹 제어는 관리자 로그인으로 제한한다.
- **`START`는 이제 `READY`/`PAUSED`뿐 아니라 `FAULT_NAVIGATION`에서도 수락된다.** 재시도(`retry_count`)를
  다 써서 `OBSTACLE_BLOCKED` 등으로 굳어진 뒤에도, 원인이 해소되면 관리자가 다시 `START`를 보내
  같은/다른 경로로 순찰을 재개할 수 있다(웨이포인트 인덱스는 처음부터 다시 시작한다 — 중간 지점
  이어가기는 지원하지 않는다).

## 2026-09-17 실차 확인: `_detour.busy`가 CANCEL로 안 풀리는 경우

`unity_safety`의 정지 판정이 비전 hazard 기준으로 바뀌면서(safety README 참고), 정지→해제 흐름이
정상 동작하는 케이스도 확인했지만, `DetourRuntime`(`self._detour`)의 `busy` 플래그가 **관리자
`CANCEL`을 보내도 계속 `True`로 남아 `START`가 `DETOUR_BUSY_OR_RECOVERY_REQUIRED`로 거절되는
사례**가 실차에서 재현됐다. 이번엔 `unity_mission_manager` 프로세스 자체를 재시작해서 우회했다
(웨이포인트 진행 상태는 초기화됨). 근본 원인은 미조사 상태 — `_detour.fail()`이 실제로 `busy`를
`False`로 되돌리는 모든 경로를 재검토할 필요가 있다.

공통 빌드·배포 설정·실행 순서·검증 범위는 [프로젝트 README](../../README.md)를 따른다.

이번 오프라인 회귀 검증은 전체 자체 패키지 기준 623개 테스트 통과이며, 실제 로봇 주행이나 GPU/오디오 장치 검증은 포함하지 않는다.


Nav2 응답 예외 또는 목표 수락 응답 10초 초과 시 임무를 일시 정지하고 재개를 잠근다. 서버 목표 상태 확인 후 노드 재시작이 필요하다.
