# unity_ui

Team Unity의 LIMO PRO 순찰 로봇용 웹 관제 UI와 ROS2 브리지 패키지입니다. 카메라 영상, 로봇 상태, 2D/3D 지도, 수동 조작, Waypoint/Trajectory 임무와 블랙박스 기록을 웹 브라우저에서 확인하고 제어합니다.

다음 두 가지 방식으로 사용합니다.

- **UI 단독 확인:** 센서와 Nav2 없이 화면 디자인과 메뉴만 확인합니다.
- **로봇 연결:** 센서와 Nav2/RViz는 LIMO PRO 또는 `unity_bringup`에서 실행하고 `unity_ui`는 UI 서버만 실행합니다.

## 디렉터리 구조

```text
unity_ui/
├── unity_ui/                       # ROS2 Python 패키지와 entry point
├── resource/unity_ui               # ament 패키지 인덱스 마커
├── test/                            # ROS2 패키지 테스트 위치
├── web/                             # 관제 웹 화면
│   ├── assets/                     # 모든 정적 리소스
│   │   ├── css/                    # 화면별 스타일시트
│   │   └── js/                     # 화면 동작과 ROS 웹 브리지
│   └── *.html                      # 대시보드, 로그인, 공개·블랙박스 화면
├── config/                          # Waypoint, Trajectory, Nav2 설정
├── robot/                           # 로봇 측 보조 스크립트
├── server.py                        # HTTP 서버와 ROS2 브리지
├── patrol_limo.py                   # Waypoint/Trajectory 실행기
├── keepout_manager.py               # 이동 금지 마스크 관리자
├── unity_ui_standalone.launch.py    # 이전 단독 시험 구성(기본 사용 안 함)
├── start.sh                         # UI 서버 실행
├── start_navigation.sh              # 이전 단독 시험 스크립트(기본 사용 안 함)
├── package.xml
├── setup.py
└── setup.cfg
```

`data/`, `logs/`, `blackbox/`, `config/credentials.json`은 로컬 실행 데이터이므로 Git에 올리지 않습니다.

## 요구 환경

- Ubuntu 22.04, ROS2 Humble, Python 3.10
- 빌드된 LIMO ROS2 workspace 또는 팀 통합 workspace
- `rclpy`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `nav2_msgs`, `tf2_ros`
- LIMO 환경의 `limo_msgs`, `wego`, `wego_2d_nav` 패키지

로봇과 UI PC를 분리하면 두 PC를 DDS 통신 가능한 네트워크에 연결하고 동일한 `ROS_DOMAIN_ID`를 사용해야 합니다.

## 1. 화면 디자인만 확인

센서와 Nav2 없이 다음 명령만 실행합니다.

```bash
cd <workspace>/src/unity_ui
bash start.sh
```

브라우저 주소:

```text
http://127.0.0.1:8080/
```

ROS2 토픽이 없으면 카메라, 위치, LiDAR, 배터리와 임무 상태가 `대기` 또는 `연결 안 됨`으로 표시됩니다. 화면 단독 확인에서는 정상입니다. 다른 PC에서는 `http://<UI-PC-IP>:8080/`로 접속합니다.

## 2. LIMO PRO에 연결하여 실행

센서, 카메라, Nav2와 RViz2는 LIMO PRO에서 기존에 검증된 방식으로 실행합니다. `unity_ui`는 해당 ROS2 토픽과 Action을 연결하는 UI 역할을 담당합니다.

실행 순서:

1. LIMO PRO에서 센서 활성화
2. LIMO PRO에서 Nav2 및 RViz2 실행
3. RViz의 `2D Pose Estimate`로 초기 위치 설정
4. UI PC에서 아래 명령 실행

```bash
cd <workspace>/src/unity_ui
bash start.sh
```

브라우저 주소:

```text
http://127.0.0.1:8080/
```

`start_navigation.sh`는 현재 기본 실행 절차에서 사용하지 않습니다. LIMO PRO의 센서 및 navigation launch와 동시에 실행하면 베이스, 카메라, LiDAR, TF와 Nav2 노드가 중복될 수 있습니다.

## 3. 팀 프로젝트 통합

팀 환경에서는 `unity_bringup`이 베이스, 센서, EKF와 Nav2를 실행하고 이 패키지는 UI 서버만 실행하는 구성을 권장합니다.

```bash
cd ~/unity_main_project_02
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select unity_ui
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run unity_ui unity_ui
```

소스에서 직접 실행할 수도 있습니다.

```bash
cd ~/unity_main_project_02/src/unity_ui
bash start.sh
```

팀 통합 중에도 `start_navigation.sh`를 실행하지 않습니다. 센서와 주행 노드는 `unity_bringup` 한 곳에서만 실행합니다.

## ROS2 인터페이스

팀 패키지는 아래 이름과 타입을 유지하거나 bringup에서 remap해야 합니다.

| 방향 | 이름 | 타입 | 용도 |
|---|---|---|---|
| 구독 | `/camera/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 실시간 카메라 |
| 구독 | `/scan` | `sensor_msgs/LaserScan` | 장애물 거리와 지도 표시 |
| 구독 | `/odom` | `nav_msgs/Odometry` | 속도와 누적 주행 거리 |
| 구독 | `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | 지도 기준 위치 |
| 구독 | `/map` | `nav_msgs/OccupancyGrid` | 2D 지도와 좌표 변환 |
| 구독 | `/limo_status` | `limo_msgs/LimoStatus` | 배터리 전압 |
| 발행 | `/cmd_vel` | `geometry_msgs/Twist` | 수동 주행 명령 |
| 발행 | `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 초기 위치 설정 |
| Action | `/navigate_to_pose` | `nav2_msgs/NavigateToPose` | Waypoint와 패트롤 |
| 발행 | `/keepout_filter_mask` | `nav_msgs/OccupancyGrid` | 이동 금지 마스크 |
| 발행 | `/costmap_filter_info` | `nav2_msgs/CostmapFilterInfo` | KeepoutFilter 정보 |

수동 조작을 시작하면 자동 임무를 취소합니다. 여러 노드가 `/cmd_vel`을 직접 발행하면 명령이 덮어써질 수 있으므로 팀 통합 시 `twist_mux` 같은 중재 노드를 권장합니다.

## Waypoint와 Trajectory

- `config/waypoints.yaml`: 이름별 `x`, `y`, `theta`
- `config/trajectories.yaml`: Waypoint 순서와 반복 여부

Waypoint는 한 번 이동합니다. `loop: true`인 Trajectory는 정지 또는 다른 수동 명령 전까지 반복합니다. 좌표가 `null`인 Waypoint는 실행 목록에서 제외됩니다.

현재 위치 확인:

```bash
cd <workspace>/src/unity_ui
python3 current_pose.py
```

Enter를 누르면 현재 `map → base_link` 좌표가 출력됩니다. `q` 입력 후 Enter를 누르면 종료됩니다. 먼저 AMCL 초기 위치를 설정해야 합니다.

## 이동 금지 구역

`이동 금지 구역 관리` 버튼을 누르면 2D 지도가 크게 열립니다. `구역 추가` 모드에서 지도 위치를 클릭하면 그 지점을 중심으로 40×40cm 구역을 만들며 여러 개를 계속 추가할 수 있습니다. `구역 삭제` 모드에서는 기존 빨간 구역을 클릭해 해당 구역만 삭제합니다. 원본 지도는 수정하지 않으며 모든 구역을 합친 마스크를 Nav2에 발행합니다.

2D·3D 지도 모두 노란색 내부와 빨간색 테두리로 표시합니다. 활성 목록은 `data/keepout_zones.json`에 저장됩니다. 팀의 `unity_navigation`이 별도 금지 구역 서비스를 제공하면 `/api/keepout`을 해당 서비스로 교체할 수 있습니다.

`/map`이 수신되면 편집 버튼을 사용할 수 있습니다. Nav2 KeepoutFilter가 연결되지 않은 상태에서도 구역 편집과 저장은 가능하지만 화면에만 반영됩니다. 실제 경로가 구역을 회피하려면 `/costmap_filter_info`와 `/keepout_filter_mask`를 구독하는 KeepoutFilter가 `unity_navigation`에 포함되어야 합니다.

## 웹 API

- `GET /api/status`: ROS, 지도, 센서, 임무 상태
- `GET /api/camera.jpg`: 최신 카메라 JPEG
- `POST /api/command`: 수동 속도 명령
- `POST /api/localization`: 초기 위치 발행
- `POST /api/mission`: Waypoint 또는 Trajectory 실행
- `POST /api/mission/cancel`: 임무 취소
- `POST /api/keepout`: 지도 좌표에 금지 구역 추가
- `DELETE /api/keepout`: ID로 금지 구역 하나 삭제
- `GET /api/logs`: 시스템 로그
- `GET /api/snapshots`: 블랙박스 사진 목록

제어 API는 로그인한 관리자와 동일 출처 JSON 요청만 허용합니다. 공개 읽기 전용 화면은 기본적으로 `127.0.0.1:8081`에서 실행됩니다.

## 계정과 데이터

첫 실행 시 계정 파일이 없으면 관리자와 조회 전용 계정을 만들고 초기 비밀번호 파일을 `config/`에 생성합니다. 해당 파일은 Git에 커밋하지 않습니다.

```bash
cd <workspace>/src/unity_ui
python3 change_password.py
```

저장 위치:

- 사진: `blackbox/*.jpg`
- 로그: `logs/system.log`
- 데이터베이스: `data/dashboard.db`
- 금지 구역 목록: `data/keepout_zones.json`

## 환경변수

| 변수 | 기본값 | 설명 |
|---|---|---|
| `ROS_DOMAIN_ID` | `0` | ROS2 DDS 도메인 |
| `ROS_LOCALHOST_ONLY` | `0` | 외부 장치와 DDS 통신 허용 |
| `LIMO_ROBOT_IP` | `192.168.210.200` | 상태 확인 대상 로봇 IP |
| `DASHBOARD_BIND_HOST` | `0.0.0.0` | 관리자 UI 주소 |
| `PUBLIC_DASHBOARD_BIND_HOST` | `127.0.0.1` | 읽기 전용 UI 주소 |
| `PUBLIC_DASHBOARD_PORT` | `8081` | 읽기 전용 UI 포트 |

```bash
ROS_DOMAIN_ID=7 LIMO_ROBOT_IP=100.87.242.19 bash start.sh
```

## 문제 해결

브라우저 접속 확인:

```bash
ss -ltnp | grep 8080
```

지도 기준 TF 확인:

```bash
ros2 run tf2_ros tf2_echo map base_link
```

Nav2와 주행 명령 확인:

```bash
ros2 action info /navigate_to_pose
ros2 topic echo /cmd_vel_nav
ros2 topic echo /cmd_vel
ros2 topic echo /odom
```

액션 서버가 0개면 Nav2가 실행되지 않은 상태입니다. `/cmd_vel`은 나오지만 `/odom`이 변하지 않으면 LIMO 베이스, 비상 정지, 배터리와 주행 모드를 확인합니다.

## Git에 올리기 전 확인

```bash
cd <workspace>/src/unity_ui
python3 -m py_compile server.py patrol_limo.py keepout_manager.py \
  current_pose.py unity_ui_standalone.launch.py unity_ui/main.py setup.py
git status --short
```

`config/credentials.json`, `data/`, `logs/`, `blackbox/`가 staged 파일에 포함되지 않았는지 확인합니다.
