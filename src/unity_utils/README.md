# LIMO 상태 어댑터

실행 코드는 unity_utils/limo_status_adapter.py와 limo_status_model.py에 있고,
test/는 모의 입력과 시간으로 검증하는 자동 테스트 전용이다.

startup_monitor.py와 startup_core.py에는 출발 인터록 판정 및 ROS 연결 코드가 있다.
config/development_plan.yaml은 남은 실차 검증 체크리스트이고 ROS 파라미터가 아니다.
상태 어댑터의 실제 설정 파일 config/limo_status_adapter.yaml과 구분한다.

## Startup Monitor

필수 base, LiDAR, RGB/depth/camera info, EKF odometry, TF, 지도/모델 자산,
Nav2 lifecycle/action, 인지 출력, 이벤트 저장소, Safety와 Velocity Arbiter를 검사해
`/unity/system/readiness`에 전체 상태와 항목별 실패 이유를 발행한다. 모든 항목은
초기 실패 상태이고, 수신 시각은 단조 시계 timeout으로 다시 확인한다. 여러 카메라
입력 중 하나가 끊기면 최신 RGB 입력이 이를 숨기지 않는다. `/cmd_vel`은 설정한
Velocity Arbiter 한 노드만 발행하고 해당 상태 토픽도 최신일 때 통과한다.

Admin PC 연결과 3D 화면은 출발 조건에서 제외한다. 지도는 아직 작성 중이므로
실제 파라미터 파일과 launch 연결을 만들지 않았다. 필수 자산과 저장 경로가 명시되지
않은 상태에서 Startup Monitor를 실행하거나 READY로 간주하지 않는다. 자산 검사는
현재 읽을 수 있는 비어 있지 않은 일반 파일인지 확인하며, 최종 지도 YAML과 image의
상호 참조 및 버전 검증은 지도 완성 후 추가한다.

## 범위

- 입력: /limo_status, limo_msgs/msg/LimoStatus
- 출력: /unity/limo_status, unity_interfaces/msg/LimoStatusSnapshot
- 원본 전압, 오류 코드, 주행 모드와 header를 수정하지 않고 raw에 보존한다.
- callback 진입 시점의 ROS 시각을 received_at으로 기록한다.
- 수신 직후 및 주기적으로 최신 상태를 발행한다. QoS는 reliable, volatile, depth 1이다.
- 미수신 상태는 has_received=false 및 stale=true다.
- source_stamp_valid는 실차에서 확인한 vendor 결함을 반영해 항상 false다.
  수치상 정상처럼 보이는 원본 stamp도 신뢰하지 않는다.

이 노드는 속도 명령, 모드 변경, 배터리 잔량 환산이나 실제 정지를 수행하지 않는다.
error_code가 0이 아니거나 motion_mode가 0이 아니어도 원본 그대로 전달한다.
stale=false는 최근 수신했다는 뜻이지 정상 장치, 준비 완료나 주행 허가가 아니다.
출발 거부와 안전 정지는 후속 Safety Supervisor 및 Velocity Arbiter의 책임이다.
다른 노드의 주행 정지 latch를 해제하는 동작도 없다.

## 시간 처리

- age는 평가 시점 ROS 시각에서 received_at을 뺀 경과 시간이다.
- age가 stale_timeout_sec 이상이면 stale=true다. 정확히 경계값에 도달해도 만료다.
- ROS 시계가 정지한 경우를 놓치지 않도록 단조 시계 경과 시간도 확인한다.
  이 경우 age는 0이어도 stale=true일 수 있다. 발행 timer도 steady clock을 사용한다.
- 관찰한 시계가 역행하거나 timeout이 발생하면 새 입력을 받기 전까지 stale을 유지한다.
  시계를 다시 맞췄다는 이유만으로 오래된 상태가 정상으로 복구되지 않는다.
- 음수 age는 0, Duration 표현 범위를 넘는 age는 최댓값으로 표시하고 stale을 유지한다.
- 새 입력은 수신 기준점을 갱신하지만 실제 위험이나 안전정지 해제를 의미하지 않는다.
- 소비자는 어댑터 중단도 감지해야 하므로 이 플래그 외에 자신의 수신 timeout과
  received_at 기준 freshness를 함께 검사해야 한다.
- 수신 시각 방식은 센서 취득 시각이나 DDS 전송 지연을 보장하지 않는다.
  신뢰 가능한 vendor timestamp가 없는 현재의 한계다.

## 개발용 파라미터

config/limo_status_adapter.yaml:

- stale_timeout_sec: 1.5초. 기존 약 2Hz 상태 발행을 참고한 개발용 초깃값
- publish_rate_hz: 10.0Hz. timer 발행 주기이며 수신 직후 발행은 별도

두 값 모두 실차 안전 검증 전이다. 시작 시 유효성을 검사하고 실행 중 변경은
거부한다. 파일 수정 후 재시작한다. timeout은 양수의 유한 값, 발행률은
0보다 크고 1000Hz 이하인 유한 값이어야 한다. 상한은 입력 검사용이지 운용 권장값이 아니다.

## 수동 실행

아래 명령은 실제 노드를 시작하므로 현재 작업에서는 자동 실행하지 않는다.
bringup 자동 연결과 systemd 등록도 아직 하지 않는다.

```bash
source /opt/ros/humble/setup.bash
source /home/lyn/Teamproject2/unity_ws/install/local_setup.bash
ros2 run unity_utils unity_limo_status_adapter --ros-args \
  --params-file /home/lyn/Teamproject2/unity_ws/install/unity_utils/share/unity_utils/config/limo_status_adapter.yaml
```

토픽 변경은 표준 ROS remap을 사용한다. 기존 vendor 토픽은 변경하지 않는다.

## 리모 없이 검증

```bash
bash /home/lyn/Teamproject2/scripts/check_unity_workspace.sh
```

테스트는 생성된 ROS 메시지를 사용하지만 노드 경계를 모의 객체로 대체하며 DDS를
시작하지 않는다. 기본값, 정상 수신, 원본 오류와 모드 보존, timeout 경계,
ROS 시계 정지와 역행, 재수신, 데이터 복사, 파라미터, QoS와 종료 정리를 검사한다.
자동 테스트 통과는 실제 ROS 통신이나 실차 안전 검증 완료를 의미하지 않는다.

리모 확보 후 실제 /limo_status 수신과 발행률, QoS 호환성, 입력 중단,
노드 종료 및 downstream timeout을 별도로 확인한다. 주행 시험은 안전 제어 구현 후 진행한다.

2026-09-04 검증 결과: unity_utils 47개 테스트 통과(모델 30개, 모의 노드 경계 13개,
패키지와 설치 4개). 전체 workspace 빌드 11개 성공, colcon 집계 115 tests,
0 errors, 0 failures, 0 skipped. flake8과 설치된 실행 진입점 조회도 통과했다.
