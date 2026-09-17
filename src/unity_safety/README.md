# unity_safety — 안전 감독과 최종 속도 중재

최신 반영: 2026-09-17. 실차 주행 테스트 결과를 반영해 라이다/정지 판정 로직을 재설계했다.

- `safety_supervisor.py`: 장비·레이저·준비 상태 감시, 비상 정지/해제, 정지 완료 및 우회 허가.
- `velocity_arbiter.py`: 단조 시각의 watchdog과 안전 제한을 적용하는 최종 `/cmd_vel` 발행자.
- 정지 요청 `/unity/safety/estop`은 activate=true만 처리한다. false 요청은 해제 우회로로 사용하지 않는다.
- `/unity/safety/release`는 관리자 토큰, 운영자 확인, 최신 장비/자체 점검을 요구한다(ESTOP/FAULT 해제 전용).
- 해제 점검에서 안전 잠금 자체를 제외해 순환 의존성을 제거했다. 다른 필수 구성 요소는 모두 확인한다.
- 장비 상태 어댑터가 멈추면 캐시된 정상 상태도 만료된다. 센서 콜백이 없어도 타이머가 만료를 처리한다.
- 서비스 수락은 실제 정지 완료가 아니다. 정지 완료에는 연속된 신선한 오도메트리 확인이 필요하다.
- 임무의 명시적 재개는 `unity_mission`이 담당한다.

## 2026-09-17 재설계: 비전 탐지 조기 대응, 라이다는 감속만

실차 순찰 중 라이다 근접만으로 완전정지(`LIDAR_OBSTACLE`)가 걸리고, 해제에는 Nav2 재계획 확인이
필요한 구조라 실제로는 장애물이 사라진 뒤에도 데드락에 걸리는 문제가 확인됐다(`SYSTEM_NOT_READY`
루프). 이를 근거로 `SafetyModel`(`safety_core.py`)의 정지 판정 자체를 바꿨다.

- **라이다 거리는 더 이상 정지를 걸지 않는다.** `slow_distance_m` 이내로 가까워지면 `SLOW`(감속)만
  적용하고, 실제 회피/우회는 Nav2 로컬 플래너(costmap)에 맡긴다.
- **액체 첫 탐지는 `SLOW`, 서로 다른 두 번째 촬영 프레임이 2초 이내에 들어오면 `STOPPED`**를
  즉시 발행한다. 2초는 기다리는 시간이 아니라 같은 후보의 최대 관측 간격이다.
  `unity_safety_supervisor`가 `/unity/liquid_detections`를 구독해 위치 계산 및 사건 확정 이전에 적용한다.
  정상 빈 결과가 1초 이상 지속되면 임시 상태를 해제하고, 후보 탐지 중 스트림이 끊기면 정지한다.
  액체 사건 STOP이 수락되면 기존 사건 hold로 정지 소유권을 넘긴다. 원래 영상 영역과 겹치는
  탐지만 잠시 제외하며, 다른 영역의 액체는 다시 감속/정지한다.
- 확정된 YOLO/액체 사건은 기존 이벤트 STOP 스텝(`/unity/safety/execute_event_step`)으로
  `_hazard_active`를 세운다. 액체 조기 정지는 이 사건 hold와 별개다.
- **정지 해제는 관리자 인증 없이 자동**이다. `hazard_stop`이 `clear_seconds`(기본 3초) 동안 계속
  꺼져 있으면 다음 `decision()` 호출에서 자동으로 `NORMAL`/`SLOW`로 복귀한다. 기존의
  `confirm_replan`(재계획 확인) 메서드와 `_replan_at` 필드는 더 이상 decision()이 읽지 않는
  죽은 코드라 **완전히 제거했다**(`safety_supervisor._prepare_detour_release()`의 호출부도 함께
  제거). `REGISTER_KEEPOUT`/DETOUR 관리자 승인 우회 등록 메커니즘 자체는 그대로 살아있다
  (`_prepare_detour_release`가 `observe(hazard_stop=False)`로 직접 해제를 진행). 별개의
  액체 후보가 `SLOW`/`STOP` 상태라면 우회 해제를 차단한다.
- `stop_distance_m`/`clear_distance_m`/`replan_timeout_sec` 파라미터는 하위 설정 호환을 위해
  생성자에 남아있지만 정지/해제 판정에는 더 이상 쓰이지 않는다.
- `safety_core.py`의 `_obstacle` 기반 판정과 `safety_supervisor._publish_state()`의
  `_hazard_active` 오버라이드는 **의도적으로 중복**된다 — 전자는 `/scan` 콜백 타이밍에 종속되고
  `clear_seconds` 디바운스가 있는 "정식" 판정, 후자는 콜백 타이밍과 무관하게 매 publish 주기마다
  즉시 STOP을 강제하는 안전장치다. 코드에도 이 이유를 주석으로 남겼다.
- `unity_mission`의 `START` 커맨드가 `FAULT_NAVIGATION` 상태에서도 허용되도록 바뀌었다(아래
  [unity_mission README](../unity_mission/README.md) 참고) — 정지 해제 후 순찰을 재개하려면
  `unity_safety`뿐 아니라 `unity_mission` 쪽 상태도 함께 확인해야 한다.

**실차에서 확인된 한계**: 위 자동 해제 로직 자체는 정상 동작했지만, `unity_mission_manager`의
내부 `_detour.busy` 플래그가 `CANCEL`로도 완전히 안 풀리는 경우가 있었다(`DETOUR_BUSY_OR_
RECOVERY_REQUIRED`가 계속 반환됨) — 이번엔 해당 노드를 재시작해서 우회했다. 근본 원인은
`unity_mission` 쪽 `DetourRuntime` 상태 관리로 추정되며 아직 미해결이다.

액체 조기 감속/정지는 오프라인에서만 검증했다. 로봇 이동으로 기존 액체의 영상 박스가 크게
달라지면 새로운 후보로 재정지할 수 있다. 실제 제동거리·처리 지연·오탐률·우회 중 재탐지는
실차에서 확인해야 한다.

공통 빌드·배포 설정·실행 순서·검증 범위는 [프로젝트 README](../../README.md)를 따른다.

이번 오프라인 회귀 검증은 전체 자체 패키지 기준 623개 테스트 통과이며, 실제 로봇 주행이나 GPU/오디오 장치 검증은 포함하지 않는다.


PAUSED/READY/오류 상태의 Nav2 입력은 사용하지 않는다. 임무 메시지의 단조 시각 수신 만료도 검사한다.
