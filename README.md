# LIMO PRO 자율 순찰 로봇 — 위험 요소 탐지 순찰 시스템

> [!NOTE]
> **개인 포트폴리오용 복사본** · 원본: `unitydt-ros2-class2-2026/unity_main_project_02` (교육과정 팀 조직 레포, 비공개)
> 브랜치·커밋 기록을 그대로 옮겨 왔습니다.
>
> - **팀**: 4인 · 2026.09 (2026.09.17 실차 순찰 주행 테스트)
> - **내 담당 (권오민)**: YOLO 객체 인식 — [`src/limo_yolo_detector`](src/limo_yolo_detector)
>   - YOLOv8n·YOLO11n 같은 조건 학습·비교, TensorRT(FP16) 엔진으로 Jetson 배포
>   - 같은 객체가 연속 3프레임 확인될 때만 발행하는 순간 오탐 억제 필터 (`confirmation_frames`)

최신 반영: 2026-09-17. 대상은 `unity_main_project_02-main_1`이다.
이 문서는 현재 소스와 이번 오프라인 검증 결과를 기준으로 작성했다.
기존의 “상태 어댑터만 구현”, “임무/안전 노드가 없음”, “SQL을 사용하지 않음” 설명을 대체한다.
2026-09-17에 로봇 실물로 실제 순찰 주행까지 검증했다 — 이 세션의 발견/수정 사항은
["2026-09-17 실차 운영 피드백"](#2026-09-17-실차-운영-피드백) 절 참고.

## 시연 영상 및 테스트 영상모음 링크
https://drive.google.com/drive/folders/1SFenpB2DByd7ZV2n-Ngq3g7Lh7tG88rI

## 현재 구조

| 폴더 | 역할 |
|---|---|
| `src/unity_interfaces` | ROS 메시지·서비스 정의, 관리자 토큰과 이벤트 재시도 인터페이스 |
| `src/unity_utils` | 장비 상태, 시작 준비 검사, 공유 인증, HTTP/ROS 제어, 실행 설정 생성 |
| `src/unity_safety` | 안전 상태, 실측 정지 확인, 우회 허가, 최종 속도 중재 |
| `src/unity_mission` | 순찰·체류 검사·복귀, Nav2 목표와 재시도 관리 |
| `src/unity_navigation` | 지도·경로 자산, 공통 Nav2 실행 구성, 접근 금지 구역 적용 |
| `src/unity_vision` | 액체 탐지, 두 탐지기의 병합, 깊이 위치 계산, 다중 프레임 확정, 3D 누적(`unity_3d_mapper`는 2026-09-17부터 기본 런치 NODES에서 제외) |
| `src/limo_yolo_detector` | YOLO 물체 탐지와 ROS 발행 |
| `src/unity_event` | 이벤트·이미지 증거·JSONL 이력·대응 단계 관리 |
| `src/unity_audio` | 중복/만료가 제한된 음성 큐와 비동기 합성 |
| `src/unity_ui` | 관리자/조회용 웹 화면, 수동 조작, SQLite 화면 기록 (2026-09-17부터 기본 런치 NODES에서 제외, 코드는 유지) |
| `src/unity_display_ui` | 인증된 후면 화면과 임무/안전 서비스 제어 |
| `src/unity_bringup` | 공통 실행과 설정 기준 파일 |
| `src/vendor/limo_ros2/limo_msgs` | 외부 LIMO 메시지 의존성 |
| `src/vendor/old_limo_ros2` | `COLCON_IGNORE`로 제외된 과거 외부 소스 |

자체 코드의 불필요한 주석·과거 작업 이력을 정리하고 필요한 안전 조건, 단위, 자료 연결 설명을 한국어로 남겼다.
모델 가중치, 지도 바이너리와 기존 웨이포인트 좌표는 보존했다.
비활성 외부 소스에서도 카메라 투영 행렬과 초기 회전값 오류를 수정했다. 외부 라이선스·저작권 안내는 보존했다.
루트 README와 각 패키지 README에 세부 동작과 검사 범위를 정리했다. 개별 파일별 README는 생성하지 않는다.

## 이번 변경의 핵심

- `unity_full.launch.py`에서 기존 운영 런치·프로젝트 Nav2·후면 화면을 연결한다. AMCL 실행과 RViz 설정의 `wego_2d_nav`/`wego` 필수 의존성을 제거했다. 장비 드라이버 선택 실행만 외부 WEGO를 사용한다.

- 후면 화면의 직접 `/cmd_vel` 발행을 제거했다. 최종 속도 발행자는 `unity_velocity_arbiter`이다.
- 두 화면의 비상 정지가 실제 안전 서비스에 연결된다. 해제는 관리자 인증·명시적 확인·최신 자체 점검이 필요하다.
- 비상 정지는 임무를 일시 정지한다. 비상 정지 해제만으로 기존 임무가 재개되지 않는다.
- 장비 어댑터와 Nav2 lifecycle 응답이 끊기면 마지막 정상 값을 무기한 신뢰하지 않는다.
- 준비 상태 상실 시 출발을 차단하고 진행 중 임무를 일시 정지한다. Nav2 서버 부재는 제한된 재시도로 처리한다.
- 웨이포인트의 `dwell_sec`가 지나면 검사 단계를 마치고 다음 지점으로 진행한다. 0이면 다음 타이머 평가에서 진행한다.
- 두 탐지기의 프레임별 배열을 병합해 탐지 인덱스 충돌과 다른 탐지기의 주석 이미지 저장을 방지한다.
- 같은 프레임의 중복 박스는 여러 차례의 관측으로 세지 않는다. 증거 이미지는 정확한 촬영 헤더로만 연결한다.
- 완료된 이벤트 흐름은 처리 용량에서 제거한다. 이력은 계속 보존한다.
- TTS는 큐 입장/중복 검사 뒤 작업 스레드에서 합성한다. 생성 WAV만 정리하며 카탈로그 음원은 보존한다.
- 실행 데이터·계정·토큰을 설치 디렉터리와 분리했다. 후면 화면도 ROS 패키지로 설치할 수 있다.

## 2026-09-17 실차 운영 피드백

로봇 실물(Jetson)에 SSH로 접속해 통합 런치를 여러 번 기동·주행시키며 나온 실제 문제와 수정 내역이다.
세부 내용은 각 패키지 README에도 나눠 적었다.

**안전 로직 재설계** (자세한 내용은 [unity_safety README](src/unity_safety/README.md)):
- 라이다 근접만으로 완전정지하던 것을 없애고, **라이다는 감속(SLOW)만, 완전정지(STOPPED)는
  YOLO/liquid 비전 위험 탐지(hazard)에서만** 발생하도록 바꿨다. 회피/우회는 Nav2 로컬 플래너에 맡긴다.
- 정지 해제도 관리자 인증 없이, hazard 신호가 일정 시간(기본 3초) 꺼지면 **자동으로 해제**된다.
- `unity_mission`의 `START`가 `FAULT_NAVIGATION` 상태에서도 허용되도록 바꿔서, 정지 원인이 풀리면
  관리자가 다시 `START`로 순찰을 재개할 수 있다([unity_mission README](src/unity_mission/README.md)).

**성능/CPU 최적화**:
- `unity_3d_mapper`(3D 포인트클라우드 누적, CPU 46%), `unity_ui`(관리자 웹 대시보드)를 기본 통합
  런치의 NODES 목록에서 제거했다. 둘 다 안전/이벤트 파이프라인과 무관하고 필요하면 언제든 다시
  넣을 수 있다.
- **로봇(Jetson)에서 VS Code/NoMachine 데스크톱 GUI를 켜놓은 채로 운영하면 GPU 메모리 부족(OOM)
  으로 YOLO 추론 노드가 세그폴트한다.** 실측 확인됨 — 운영 시 반드시 헤드리스(SSH 터미널만)로 실행.
  `polkitd`가 데스크톱 세션 전환 중 비정상적으로 CPU를 많이 쓰는 것도 같이 확인됨(로봇 소프트웨어와
  무관한 시스템 이슈).

**배포 버그 수정**:
- `limo_yolo_detector/scripts/yolo_detector`가 예전 워크스페이스(`/home/wego/ros2_ws`)를 하드코딩해서
  재source하고 있던 버그를 고쳤다. 이제 호출자가 이미 source한 워크스페이스를 그대로 신뢰한다
  (`python -m limo_yolo_detector.yolo_detector_node`).

**알려진 미해결 이슈**:
- `unity_mission_manager`의 `_detour.busy` 플래그가 `CANCEL`로도 안 풀리고
  `DETOUR_BUSY_OR_RECOVERY_REQUIRED`가 계속 반환되는 사례가 실차에서 재현됨 — 노드 재시작으로
  우회했으나 근본 원인 미조사.
- Nav2가 순찰 중 목표를 `ABORTED`(status 6)로 실패시키는 사례가 반복 확인됨(안전 상태는 정상) —
  경로/costmap 조사가 더 필요하다.
- `/initialpose` 토픽 발행으로 AMCL을 실시간 재초기화하는 게 이번 세션에서 계속 실패했다. 확실한
  방법은 `unity_navigation/config/diff_navigation_params.filled.yaml`의 `initial_pose`를 바꾸고
  전체 재런치하는 것뿐이었다.

**운영 절차 관련**:
- `bringup_drivers:=true`로 실행하려면 `source ~/wego_ws/install/setup.bash`를 ROS/unity_ws
  오버레이보다 먼저 해야 한다 — 안 하면 `package 'wego' not found`로 런치가 즉시 죽는다.
- `ros2 launch`에 SIGINT를 보내도 일부 자식 프로세스(특히 `unity_display_ui`,
  `joint_state_publisher`, `robot_state_publisher`)가 orphan으로 남는 경우가 실측됐다. 종료 후
  `ps aux`로 확인하고 남은 프로세스는 PID로 개별 종료할 것(`pkill -f`는 SSH 세션을 통째로 죽일 수
  있어 쓰지 않는다).
- `unity_safety`/`unity_mission`의 순수 로직 테스트(`safety_core.py`, `mission_core.py`)는
  `PYTHONPATH=src/<패키지> python3 -m pytest ...`로 colcon build/rclpy 없이도 바로 실행할 수 있다 —
  빠른 회귀 확인용으로 유용하다.

## 빌드와 테스트

ROS 2 Humble과 각 `package.xml`의 의존성이 필요하다. 실제 장비 실행에는 WEGO 장비 드라이버 또는 동등한 센서/TF 구성,
Nav2, 카메라 드라이버, TensorRT/CUDA, YOLO 실행 환경, Piper 및 `paplay`도 별도로 필요하다.
Python 가상환경을 바꾸면 ROS Python 패키지와 `cv_bridge`의 바이너리 호환성을 확인한다.

프로젝트 루트에서 실행한다. 외부 장비 작업공간이 있다면 그 환경을 먼저 source한다.

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  limo_msgs unity_interfaces unity_utils unity_safety unity_mission \
  unity_navigation unity_event unity_audio unity_vision limo_yolo_detector \
  unity_ui unity_display_ui unity_bringup
source install/setup.bash
python3 -m pytest -q src/unity_*/test
```

이번 환경에서는 `limo_msgs`, `unity_interfaces`, `unity_bringup`을 CMake로 빌드/설치하고
Python 패키지는 별도 검증 경로에 setuptools로 설치했다. 전체 colcon 빌드 성공으로 집계하지 않는다.
생성된 실제 ROS 타입과 설치 자산을 사용하는 자동 테스트 **623개가 통과**했다.
Python·JavaScript·셸·YAML·JSON·XML 문법과 Python 정적 검사도 통과했다.
통합 및 내비게이션 런치의 ROS CLI 인자 해석도 확인했다.
실제 LIMO 주행, GPU 추론, 스피커 재생, 센서/TF와 Nav2 전체 통합은 이번에 실행하지 않았다.

## 실행 설정 만들기

`*.template.yaml`은 설계/설정 템플릿이며 바로 출발할 수 있는 구성이라는 뜻이 아니다.
`unity_system_parameters.liquid_vision_filled.yaml`은 기존 현장 수치를 보존한 기준 파일이다.
장비별 모델/저장 경로는 비워 두었으므로 아래 도구로 실제 파일 경로를 지정한다.
엔진은 배포 대상 장비에 맞는 파일이어야 한다. 파일 존재 검사는 추론 검증을 대신하지 않는다.

```bash
export UNITY_RUNTIME_DIR="$HOME/.local/state/unity"
ros2 run unity_utils unity_prepare_runtime \
  --runtime-root "$UNITY_RUNTIME_DIR" \
  --output "$UNITY_RUNTIME_DIR/run-$(date +%Y%m%dT%H%M%S).yaml" \
  --liquid-model /실제경로/liquid.engine \
  --yolo-model /실제경로/yolo.engine \
  --tts-model /실제경로/voice.onnx
```

`voice.onnx.json`도 같은 위치에 있어야 한다. 생성기는 저장 폴더와 권한 0600의 `admin.token`을 만들고,
모델·토큰 경로와 새로운 세션 ID를 설정에 넣는다. 토큰 값은 YAML/로그에 출력하지 않는다.
기존 출력 설정은 덮어쓰지 않는다. 같은 복귀 지점과 내용의 `waypoints.yaml`은 새 세션에서도 재사용하며, 다른 내용은 덮어쓰지 않는다. 실행마다 새 설정 파일을 만들어 세션 ID를 구분한다.
기존 계정은 `--legacy-credentials /기존경로/credentials.json`으로 복사할 수 있으며 원본은 보존한다.

복귀 위치가 확정되면 `--home-waypoint '목록에 있는 지점명'`을 추가한다. 기존 지도 좌표는 변경하지 않는다.
기본 웨이포인트 파일의 `home_waypoint`는 아직 null이다. 미설정 시 수동 RETURN은 거절하고,
저배터리 복귀가 필요한 경우 목적지를 임의 생성하지 않고 오류 상태로 정지한다.

검증된 `sensor_msgs/msg/BatteryState` 발행원이 있다면 `--battery-topic /실제토픽`을 추가한다.
`percentage`는 0~1이어야 하며 연결된 입력이 만료되면 출발/재개를 차단한다.
토픽을 지정하지 않으면 자동 저배터리 복귀 입력은 비활성이다. 화면의 전압 기반 추정 백분율을 제어 입력으로 쓰지 않는다.

## 통합 실행

모델과 경로를 채운 설정을 사용하면 운영 노드 14개(2026-09-17부터 `unity_ui`/`unity_3d_mapper`
제외), Nav2, 후면 화면을 한 번에 실행한다.
실행 전 공통 저장소·토큰 권한·모델 파일·세션 ID·양쪽 화면의 경로 설정을 검사한다.
파일 존재 검사는 실제 추론이나 센서 연결 검증을 대신하지 않는다.

```bash
source /opt/ros/humble/setup.bash
source ~/wego_ws/install/setup.bash   # bringup_drivers:=true일 때 필수, ROS/unity_ws보다 먼저
source ~/unity_ws/install/setup.bash
export UNITY_RUNTIME_DIR=$HOME/.local/state/unity

ros2 launch unity_bringup unity_full.launch.py \
  params_file:=/실제경로/run.yaml \
  rear_trajectory:=전체순찰
```

**로봇(Jetson)에서 VS Code/NoMachine 같은 데스크톱 GUI 세션을 켜놓은 채로 실행하지 말 것** —
GPU 메모리 부족(OOM)으로 YOLO 추론 노드가 세그폴트하는 게 실측됐다. 항상 헤드리스(SSH 터미널만)로
실행한다.

- 기본값은 `navigation:=true`, `rear_display:=true`, `bringup_drivers:=false`이다.
- 장비 드라이버가 이미 실행 중이면 기본값을 사용한다. 드라이버를 함께 실행하려면 외부 WEGO overlay를 준비하고 `bringup_drivers:=true`를 지정한다.
- `navigation:=false`는 외부에서 Nav2까지 이미 실행 중인 경우에 사용한다. 센서·Nav2가 준비되지 않으면 안전 준비 검사가 출발을 차단한다.
- `rear_display:=false`로 후면 화면을 제외할 수 있다. `rear_trajectory`를 비우면 후면 START는 비활성이다.
- `map:=/절대경로/map.yaml`, `nav_params_file:=/절대경로/nav.yaml`로 기존 내비게이션 설정을 전달할 수 있다. 지도 변경 시 웨이포인트·이벤트의 지도 ID와 좌표도 함께 검증한다.
- `rviz:=true`, `show_cloud:=true`는 선택 사항이다. 통합 런치에서는 두 옵션의 기본값을 false로 둔다.
- `degree`는 이름과 달리 기존 WEGO가 pitch에 그대로 전달하는 라디안 값이다.
- 통합 런치는 YAML의 `runtime_root`를 두 화면의 `UNITY_RUNTIME_DIR`로 전달한다.

전면 관리자 화면은 `http://127.0.0.1:8080`, 읽기 전용 화면은 8081, 후면 화면은 8090이다.
`DASHBOARD_BIND_HOST`, `PUBLIC_DASHBOARD_BIND_HOST`, `REAR_DISPLAY_BIND_HOST`로 바인딩 주소를 지정한다.

기존 분리 실행도 유지한다. 아래 명령을 통합 런치와 동시에 실행하지 않는다.

```bash
ros2 launch unity_navigation limo_navigation.launch.py bringup_drivers:=false
ros2 launch unity_bringup unity_system.launch.py params_file:=/실제경로/run.yaml
ros2 run unity_display_ui unity_display_ui --ros-args --params-file /실제경로/run.yaml
```

분리 실행에서는 각 터미널의 `UNITY_RUNTIME_DIR`을 같은 저장소로 지정한다.
옛 `wego/navigation_diff_launch.py`와 옛 `wego_2d_nav/navigation_only_launch.py`는
안전 중재기를 거치지 않는 속도 출력 경로가 있으므로 현재 런치에 함께 포함하지 않는다.

두 제어 화면은 같은 계정 파일을 사용하지만 로그인 세션은 분리된다.
첫 실행 계정 안내는 `$UNITY_RUNTIME_DIR/ui/config/*initial-login.txt`에 생성된다.
원격 제어용 네트워크에 노출할 때의 TLS/ROS DDS 보안 설정은 이 저장소에서 자동 구성하지 않는다.
ROS 관리자 토큰은 공유 비밀이며 SROS2의 대체물이 아니다.

비상 정지 해제 후 임무를 다시 진행하려면 안전 상태와 준비 상태를 확인하고 `RESUME`을 별도로 요청한다.
임무 제어 서비스는 `/unity/mission/command`이며 `START`, `PAUSE`, `RESUME`, `CANCEL`, `RETURN`을 사용한다.

## 저장 위치와 남은 확인 사항

- ROS 이벤트와 증거: 생성된 설정의 `runtime_root` 아래 JSONL/이미지 경로.
- 화면 로그·계정·캡처: `$UNITY_RUNTIME_DIR/ui`, 후면 로그: `$UNITY_RUNTIME_DIR/rear_display`.
- 기본 `UNITY_RUNTIME_DIR`: `$HOME/.local/state/unity`. `UNITY_ADMIN_TOKEN_FILE`로 토큰 위치를 따로 지정할 수 있다.
- 기존 설치 폴더의 SQLite 기록·캡처는 자동으로 이동하지 않는다. 필요한 기존 이력은 별도 백업/이관한다.
- JSONL 이벤트 전체 이력의 웹 패널과 관리자 PC 동기화는 아직 계획 범위다. 현재 화면 SQLite 로그와 구분한다.
- 실패한 우회 단계는 인증된 `/unity/events/retry`로 재시도할 수 있다. 모든 저장/정지 실패를 자동 복구하는 기능은 아니다.
- 시나리오 5의 작업 구역 해제, 미구현 분할 모델 등 계획 기능은 `system_skeleton.yaml`과 패키지 문서에 남아 있다.
- 기존 안전 거리·속도·정지 시간, 오도메트리 좌표계, 깊이 정렬·유효 범위는 실제 장비에서 재검증해야 한다.
  **(2026-09-17) 정지 판정 로직은 실차에서 재검증·재설계했다** — 자세한 내용은 위
  ["2026-09-17 실차 운영 피드백"](#2026-09-17-실차-운영-피드백)과
  [unity_safety README](src/unity_safety/README.md) 참고. 다만 Nav2 목표 `ABORTED`(status 6)
  반복 발생, `_detour.busy` 미해제 사례는 여전히 미해결이다.
- 각 파일의 라이선스/배포 메타데이터 TODO는 임의로 확정하지 않았다.

`runtime_ready`는 계속 false다. 테스트 통과를 실기기 운행 검증 완료로 해석하지 않는다.
(2026-09-17) 다만 실제 순찰 주행(전체순찰/로비순찰 경로) 자체는 로봇 실물로 성공적으로 확인했다 —
`runtime_ready` 플래그 자체를 갱신하는 코드 작업은 이번 세션에서 하지 않았다.

## 전체 파일 재검사와 가독성 정리

재검사 시작 시 663개 파일(텍스트 594개, 바이너리 69개)을 전부 읽었다.
소스·설정은 문법과 구조를 분석하고, 모델·지도·이미지·라이브러리는 해당 형식으로 검사했다.
자동 형식 검사를 사람이 모든 줄의 동작을 실기기로 검증한 결과와 동일시하지 않는다.
파일 검사 기록은 검증 산출물에 보관하고, 사용 설명은 루트와 각 패키지 README에서 관리한다.

- 압축된 CSS 7개를 모두 여러 줄로 정리했다. JavaScript 7개, 자체 HTML 6개, Python 145개도 공통 서식을 적용했다.
- `layout.css`를 추가해 관리자 화면의 고정 좌표 배치를 반응형 그리드로 바꿨다. 1280px/390px 화면에서 가로 넘침을 확인했다.
- 로그 DOM의 무제한 증가를 500개로 제한하고 외부 문자열의 HTML 삽입을 제거했다.
- 금지 구역 표시·선택·미리보기를 서버의 원형 반경과 맞췄다.
- 인지 준비 상태는 액체/YOLO/병합 영상/위치 계산/확정 결과가 모두 최신이어야 한다. 빈 확정 배열은 처리 신호이며 사건 해제가 아니다.
- 동적 map→base_link TF가 오래되면 준비되지 않은 것으로 처리한다. 정적 센서 변환과 구분한다.
- PAUSED/READY/오류 상태의 자율주행 입력을 차단한다. 임무 수신이 끊기면 ROS 시계와 별개로 속도 입력을 무효화한다.
- Nav2 전송·결과 예외 및 목표 응답 10초 초과는 임무 일시 정지와 재개 잠금으로 처리한다. 서버 목표 상태를 점검하고 노드를 재시작하기 전 임의 재전송하지 않는다.
- 후면 출발/복귀 버튼을 실제 임무 서비스에 연결했다. 출발에는 `REAR_DEFAULT_TRAJECTORY`의 유효한 경로 ID가 필요하다. 미설정 시 출발 버튼은 비활성이다.
- 후면 관리자 호출은 연결된 통신 채널이 없으므로 비활성으로 표시한다. 센서 재시작만으로 비상 정지 표시를 해제하지 않는다.

## 포함 자산과 빠진 항목

| 항목 | 현재 확인 결과 | 실행 전 필요한 조치 |
|---|---|---|
| 액체 모델 | rev08/rev09 Keras 원본 2개 있음 | 대상 GPU/TensorRT와 호환되는 `.engine` 변환·추론 검증 |
| YOLO 모델 | `.engine`, `.pt`, `.onnx` 가중치 없음 | 실제 클래스와 맞는 가중치 제공 |
| 한국어 음성 | `ko_KR-kss-medium.onnx.json` 있음, ONNX 본체 없음 | 대응하는 Piper ONNX 모델 제공 |
| 지도/점군/경로 | PGM/PCD/PLY, 화면 점군, 43개 웨이포인트 있음 | 실제 초기 위치와 지도 좌표 검증 |
| 복귀 위치 | `home_waypoint: null` | 기존 지점 중 실제 복귀 위치 지정 |
| 장비 드라이버 | 구형 소스는 `COLCON_IGNORE`로 비활성 보관 | 실제 장비의 WEGO/카메라/LiDAR overlay 구성 |
| 과거 설계 문서 | 기존 문자열의 `docs/12`, `docs/13`, 대화기록 원문 등이 없음 | 현재 코드 기준 문서는 루트와 각 패키지 README 사용 |

액체 분할 모델, 시나리오 5 작업 구역 해제, 전체 JSONL 이벤트 웹 조회/PC 동기화는 구현 완료로 표시하지 않는다.
관리자 호출 채널, 모델 가중치, 실차 검증도 없이 전체 통합 완료라고 판단할 수 없다.

## 서식 유지

`.editorconfig`, `.prettierrc.json`, `pyproject.toml`에 자체 코드 서식을 정의했다.
검증에 사용한 버전은 Black 25.1.0, Prettier 3.6.2이다. 외부 소스와 생성 산출물은 일괄 포맷 대상에서 제외한다.

```bash
python3 -m black --check src/unity_* src/limo_yolo_detector
npx prettier@3.6.2 --check 'src/unity_ui/web/**/*.{css,js,html}' 'src/unity_display_ui/web/**/*.{css,js,html}'
```
