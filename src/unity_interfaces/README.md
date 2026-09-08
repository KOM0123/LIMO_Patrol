# Unity 공통 인터페이스

2026-09-04 기준 `docs/07_IS.md`의 핵심 상태, 사건과 요청 계약을 구현한다.
이 패키지는 자료형만 생성한다. 노드, 서비스 서버, 권한 검사와 상태 전이는
구현하지 않으며 메시지 생성만으로 실제 안전 동작이 보장되지 않는다.

## 매핑

| 인터페이스 | ROS 타입 |
|---|---|
| /unity/events | unity_interfaces/msg/EventArray (내부 Event 배열) |
| /unity/events/set_status | unity_interfaces/srv/SetEventStatus |
| /unity/mission/state | unity_interfaces/msg/MissionState |
| /unity/mission/command | unity_interfaces/srv/MissionCommand |
| /unity/system/readiness | unity_interfaces/msg/Readiness (내부 ComponentReadiness 배열) |
| /unity/safety/state | unity_interfaces/msg/SafetyState |
| /unity/safety/estop | unity_interfaces/srv/SetEstop |
| /unity/safety/release | unity_interfaces/srv/ReleaseSafety |
| /unity/limo_status | unity_interfaces/msg/LimoStatusSnapshot |
| /unity/liquid_masks | unity_interfaces/msg/LiquidMaskArray |
| /unity/localized_detections | unity_interfaces/msg/LocalizedDetectionArray |
| /unity/event_response/state | unity_interfaces/msg/EventResponseState |
| /unity/{safety,events,navigation,mission}/execute_event_step | unity_interfaces/srv/ExecuteEventStep (서버별 담당 단계 제한) |

인지 중간 결과와 사건 대응 계약을 추가해 현재 msg 13종, srv 5종이다.
속도 선택 상태, 네트워크와 오디오 custom 타입 및 3D 지도 출력은 후속 범위다.
이동 goal은 기존 `nav2_msgs/action/NavigateToPose`를 사용하며 custom action을
추가하지 않는다. 사람 전용 분류나 Arduino 센서 타입도 추가하지 않는다.

## 시간과 초기값

인지와 사건 연결의 상세 기준은 docs/13_PERCEPTION_EVENT_FLOW.md를 따른다.
DetectionReference는 원본 영상 header와 탐지 배열 인덱스의 관측 참조이며 전역 사건 ID가 아니다.
LiquidMask는 원본 크기 mono8 마스크, LocalizedDetection은 map 좌표와 위치 유효성을 전달한다.
Event에는 observations, scenario_id 및 임무 참조가 추가됐으므로 모든 소비자를 다시 빌드해야 한다.
ExecuteEventStep의 accepted와 EventResponseState의 실제 완료 상태는 구분한다.

- 시각 필드는 ROS time이며 같은 clock 기준으로 비교한다. 실제 날짜 기준 감사 기록은
  Event Manager가 별도로 저장한다. 시뮬레이션 ROS time을 실제 날짜로 해석하지 않는다.
- LimoStatusSnapshot의 `raw`는 vendor 메시지 전체를 보존한다. `received_at`은 어댑터 callback
  진입 시각, `stamp`는 해당 상태의 평가 시각, `age`는 평가 시점의 경과 시간이다.
- `has_received=false`, `stale=true`가 초기값이다. 수신 전에는 0인 전압과 motion_mode를
  정상 측정값으로 취급하지 않는다. `source_stamp_valid`는 진단용이며 원본 stamp는
  freshness 기준으로 사용하지 않는다.
- 소비자는 발행 당시의 stale 플래그만 믿지 않고 received_at과 자신의 현재 시각으로
  freshness를 다시 검사해야 한다. clock 역행이나 clock 기준 불일치는 정상으로
  취급하지 않는다. timeout과 전압 보정은 후속 노드의 YAML 파라미터로 관리한다.
- Readiness의 기본 ready는 false다. 누락된 필수 항목이나 빈 검사 결과를 준비 완료로
  판단하지 않는 책임은 Startup Monitor와 Mission Manager에 있다.
- SafetyState의 기본 상태는 UNKNOWN이며 두 속도 제한은 0이다. 제한 단위는
  linear.x의 m/s와 angular.z의 rad/s이고, 0은 무제한이 아니라 정지다.
  음수, 비유한 값, 알 수 없는 상태와 오래된 상태를 거부하는 로직은 Arbiter에서 구현한다.
- MissionState의 waypoint_index는 0부터 시작하고 -1은 선택 없음이다.
  completed_loops는 완료한 회차 수다. 상태 상수는 기존 설계의 이름을 표현할 뿐
  새로운 전이 규칙이나 자동 재개를 정의하지 않는다.

## 사건과 위치

- Event.status는 SR-010의 ACTIVE, ACKNOWLEDGED, IN_PROGRESS, CLEARED,
  FALSE_POSITIVE를 사용한다. 문자열 필드는 생성 코드가 열거값을 강제하지 않으므로
  서버가 검증해야 한다.
- event_type은 팀 클래스 매핑의 키다. 클래스 번호나 탐지 모델은 여기서 확정하지 않는다.
  사람은 기존 요구대로 일반 LiDAR 장애물로 취급한다.
- header.frame_id는 map이다. 지도 위치와 당시 로봇 pose의 유효성은 각각
  location_valid와 robot_pose_valid로 표현한다. false이면 기본 0 좌표를 지도에
  찍지 않는다. 위치 실패 시 사건은 유지하고 location_quality를 UNAVAILABLE로 둔다.
- first_seen, last_seen, cleared_at을 보존한다. cleared_at의 0은 미설정이며
  사건 상태를 이 필드만으로 추정하지 않는다. confidence 범위는 0에서 1이다.
- 이미지 필드는 LIMO 저장소의 참조다. 관제 PC의 로컬 경로로 바로 열 수 있다고
  가정하지 않는다. 파일 전송과 사건 로그 동기화는 후속 Event/UI 구현 범위다.
- EventArray는 사건 레코드 묶음이다. 배열에서 빠진 ID를 삭제나 해결로 처리하지 않고,
  event_id와 명시적인 status를 기준으로 반영한다.
- 1번부터 5번의 정지, 사진, 지도, 경고, 제한 구역과 우회 및 6번 열린 제어반의
  예외 처리는 후속 Event/Mission/Safety 로직에서 구현한다. 이번에 변경하지 않는다.

## 명령과 응답

모든 요청은 command_id, actor, 요청 생성 stamp를 포함한다.
응답은 accepted, command_id, result_code, message, current_state와 응답 stamp를
같은 구조로 제공한다. SetEventStatus에도 같은 응답 구조를 사용한다.

- MissionCommand는 START, PAUSE, RESUME, CANCEL, RETURN을 표현한다.
  trajectory_id 유효성과 현재 상태에서의 허용 여부는 Mission Manager가 검사한다.
- SetEstop.activate만으로 관리자 해제나 자체 점검을 우회할 수 없다. 특히 false 수신을
  자동 해제로 구현하지 않는다. 해제는 별도 ReleaseSafety와 기존 관리자 인증,
  위험 해소 및 자체 점검 조건을 거쳐야 한다.
- ReleaseSafety.acknowledgement는 운영자의 확인 의사일 뿐 인증 증명이 아니다.
  actor 문자열 역시 인증 수단이 아니다. 실제 권한 검사는 후속 서버/UI에서 구현한다.
- accepted는 요청 수락이지 이동 완료나 사건 저장 완료를 의미하지 않는다.
  current_state는 각 서버가 응답 시점에 관찰한 상태다.
- 동일 command_id 재요청은 재실행하지 않고 기존 결과를 반환해야 한다.
  같은 ID에 다른 payload가 오면 충돌로 거부해야 한다. 응답 timeout은 실패가 아니라
  응답 미확인으로 표시한다. 이 동작은 자료형이 아니라 후속 서버의 책임이다.
- result_code는 기존 COMPONENT_CATEGORY_DETAIL 규칙을 따르는 문자열이며,
  실제 서버 구현 시 코드 목록을 문서화한다.

## 검증

전체 검증:

```bash
bash /home/lyn/Teamproject2/scripts/check_unity_workspace.sh
```

생성된 타입 확인:

```bash
source /opt/ros/humble/setup.bash
source /home/lyn/Teamproject2/unity_ws/install/local_setup.bash
ros2 interface show unity_interfaces/msg/LimoStatusSnapshot
ros2 interface show unity_interfaces/srv/MissionCommand
```

테스트는 생성된 Python 타입 import, CDR 직렬화 왕복, 중첩 자료 보존, 필드 계약,
보수적 초기값과 설치된 정의를 검사한다. rclpy 노드나 DDS 통신을 시작하지 않는다.
실제 명령 승인, 중복 제거, 권한과 안전 정지는 후속 구현에서 별도로 시험한다.
