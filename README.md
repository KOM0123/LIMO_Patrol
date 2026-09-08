# Unity ROS 2 workspace

> 최신 체크포인트(2026-09-08): 시스템 인벤토리는 16개 컴포넌트 중
> 13개가 코드화됐으며 3개는 계획 상태다. 전체 workspace 빌드와 통합 launch
> 배선이 확인됐고 오프라인 회귀 테스트 537개가 통과했다. 다만 실측 파라미터,
> 완성 지도, 실제 LIMO 전체 배포와 Nav2/센서 통합 시험이 남아 있어
> `runtime_ready=false`다. 세부 상태는
> `src/unity_bringup/config/system_skeleton.yaml`과 각 패키지 README를 따른다.
> 이 Git 저장소에는 상위 프로젝트의 `docs/`가 포함되지 않으므로 아래의
> `../docs/...` 링크는 원본 작업공간에서만 유효한 역사적 참조다.

## 현재 범위

2026-09-04 기준으로 패키지 기본 구성, 핵심 공통 인터페이스와 수신 시각 기반 상태 어댑터를 구현했다. LIMO 연결이나 주행 없이 빌드하고 모의 테스트할 수 있다.

| 유형 | 패키지 | 현재 구현 |
|---|---|---|
| ament_python | unity_audio, unity_event, unity_mission, unity_safety, unity_ui, unity_vision | Python 모듈, package.xml, setup.py, resource marker, 설치 테스트 |
| ament_python | unity_utils | 리모 상태 어댑터, 시간 판정 모델, 개발용 YAML과 모의 테스트 |
| ament_cmake | unity_bringup | CMake, package.xml, 설치 테스트 |
| ament_cmake + rosidl | unity_interfaces | 핵심 msg 13종, srv 5종, 생성 타입과 직렬화 테스트 |
| ament_cmake | unity_navigation | CMake, package.xml, 기존 EKF YAML 설치와 보존 검증 |
| 기존 vendor | limo_msgs | 기존 메시지 생성과 테스트 유지 |

전체 기능의 구현 위치로 13개 계획 모듈과 패키지별 README 및 개발 계획을 추가했다.
이 모듈들은 실행을 거부하며 실제 노드 구현으로 집계하지 않는다.
구성 목록은 unity_bringup/config/system_skeleton.yaml,
전체 안내는 [시스템 골격](../docs/12_SYSTEM_SKELETON.md)을 따른다.

실행 노드는 상태 어댑터만 구현했다. 서비스 서버, 임무 및 안전 제어 노드, `unity_system.launch.py`와 systemd 서비스는 아직 없다. 빌드 성공을 자율 순찰 기능 구현 완료로 해석하지 않는다.

[상태 어댑터 안내](src/unity_utils/README.md)에 수동 실행 방법과 개발용 파라미터, 모의 시험 및 실차 검증의 경계를 정리했다. 어댑터는 상태만 발행하며 속도나 주행 모드를 제어하지 않는다.

공통 타입의 범위와 의미는 [인터페이스 안내](src/unity_interfaces/README.md)를 참고한다. 3D, 속도 선택, 네트워크와 오디오의 나머지 타입은 후속 단계에서 정의하며 이동은 기존 Nav2 action을 사용한다.

기존 폴더 이름 `unity_vision`을 유지했다. bringup 계획의 `unity_perception`이라는 예시 이름과는 차이가 있으므로 통합 단계에서 명칭을 확인해야 한다.

## 빌드와 테스트

### 폴더별 역할

- 프로젝트 루트 scripts/: 빌드와 검증을 묶어 실행하는 개발 보조 스크립트
- src/unity_interfaces/msg/ 및 srv/: 통신 자료형 정의
- src/unity_utils/unity_utils/ 등 각 Python 패키지의 동명 내부 폴더: 실제 실행 노드와 공통 로직을 구현할 위치
- 각 패키지의 test/: 실행 코드가 아니라 자동 검증 코드
- 각 패키지의 launch/ 및 config/: 노드 실행 구성과 파라미터

config/development_plan.yaml과 system_skeleton.yaml은 설계 목록이며
ROS 파라미터 파일이 아니다. 미정 값은 null 또는 빈 목록으로 보존한다.

배포, 지도, WP, trajectory와 모델의 *.template.yaml도 비실행 템플릿이다.
unity_event/config/file_log_contract.yaml은 JSONL 파일 저장과 GUI 시작 시 재조회 계약이다.
SQL은 사용하지 않는다. FileLogStore와 HistoryLoader 라이브러리는 임시 파일로
검증했으며 Event Manager 노드와 Qt 화면 연결은 아직 없다.
경로 및 저장 규칙은 [저장 구조 안내](../docs/15_STORAGE_CONFIG.md)를 따른다.

실제 상태 어댑터는 test/가 아니라 unity_utils/unity_utils/에 구현되어 있다.

### 실행 방법

ROS 2 Humble, colcon, ament_cmake_pytest, python3-pytest, python3-yaml과 기존 limo_msgs 의존성이 설치된 PC에서 실행한다. 인터페이스 생성에는 rosidl_default_generators, builtin_interfaces, std_msgs, geometry_msgs와 limo_msgs가 필요하며 테스트에는 rclpy와 rosidl_runtime_py를 사용한다. 현재 PC에는 필요한 의존성이 이미 있었다. Nav2, 카메라 SDK, TensorRT와 GUI 런타임은 이번 단계에 설치하지 않았다.

프로젝트 위치에 관계없이 다음 스크립트를 bash로 실행할 수 있다.

```bash
bash /home/lyn/Teamproject2/scripts/check_unity_workspace.sh
```

직접 실행할 때는 다음과 같다.

```bash
cd /home/lyn/Teamproject2/unity_ws
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/local_setup.bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
```

개인 Python 경로에 있는 pytest 9.1.1은 Humble의 launch_testing과 충돌했다. 검증 스크립트는 `PYTHONNOUSERSITE=1`로 Ubuntu의 pytest 6.2.5를 사용하며, 개인 설치나 `.bashrc`는 변경하지 않는다. 직접 명령을 실행한 셸에서는 이 환경변수가 유지되므로, 다른 작업은 새 셸에서 실행하거나 필요에 따라 해제한다.

기존 vendor limo_msgs의 xmllint는 `http://download.ros.org/schema/package_format3.xsd`에 접근한다. 인터넷 또는 sandbox 제한으로 이 스키마를 읽지 못하면 XML 테스트가 실패할 수 있다. 이를 테스트 성공으로 무시하지 말고 네트워크가 허용된 환경에서 재검증한다.

## 원본 보존과 메타데이터

- `src/vendor/old_limo_ros2/COLCON_IGNORE`는 참고용 보관본의 중복 패키지 발견을 막는다. 내부 `limo_pro-main` 소스는 수정하지 않는다.
- 현재 최소 vendor 패키지 `src/vendor/limo_ros2/limo_msgs`는 계속 빌드한다.
- 새 Unity 패키지의 maintainer email은 `team-unity@example.invalid`, license는 `TODO`다. 실제 담당자와 배포 라이선스가 결정되기 전 임의의 배포 권한을 부여하지 않는다. 외부 배포 전에 확정해야 한다.
- unity_utils에는 unity_limo_status_adapter 실행 진입점이 있다. 나머지 Python 패키지는 실제 노드 구현 전이다.
- 실제 사용하지 않는 미래 런타임 의존성은 현재 manifest에 미리 추가하지 않았다.
- `unity_navigation/config/limo_ekf.yaml`은 수정 없이 package share 경로에 설치한다.

## 확인한 결과

- colcon 발견 및 빌드: Unity 10개와 limo_msgs 1개, 총 11개 성공
- Unity 기본 테스트: Python import 및 설치 메타데이터 14개, CMake 패키지 설치 메타데이터 3개, EKF 설치 및 내용 보존 1개
- 공통 인터페이스 계약 테스트: 59개 (생성 타입, 설치 정의, 직렬화, 초기값과 중첩 자료)
- 인지/사건 연결 예시 테스트 14개와 사건 대응 순서 계약 테스트 8개 추가
- UI 패널 필드와 요청 바인딩의 정적 계약 테스트 13개 추가. 실제 Qt 화면 및 통신 테스트가 아님
- unity_utils 테스트: 47개 (시간 모델 30개, 모의 노드 경계 13개, 패키지와 설정 4개). 기존 2개에서 45개 추가
- 저장 템플릿 6개 테스트와 JSONL 파일 로그/GUI 재조회 정적 계약 테스트 12개
- 파일 저장기 테스트 34개와 GUI 이력 조회 모델 테스트 8개 추가. 실제 임시 파일 I/O를 검증하며 Qt 화면을 실행하지 않는다.
- EventProcessor 테스트 29개와 v1/v2 GUI 이력 호환성 1개 추가. ROS 서비스나 Qt 화면을 실행하지 않는다.
- 전체 colcon 결과: 258 tests, 0 errors, 0 failures, 0 skipped.
- 인터페이스 테스트 Python 코드 flake8 통과, ros2 interface show로 설치된 상태와 명령 타입 확인
- 상태 어댑터 및 테스트 flake8 통과, ros2 pkg executables로 실행 진입점 확인
- 이 테스트는 ROS node를 실행하거나 `/cmd_vel`을 발행하지 않는다.
- 전체 검증 스크립트는 정적 골격 검사도 수행한다. 14개 구성요소 중 1개만 모의 검증된 구현이며 13개는 계획이다.
- 다음 작업: Safety Supervisor와 Velocity Arbiter의 모의 상태 판정 및 우선순위 구현. 어댑터의 실제 DDS 연결과 LIMO 입력 시험은 장치 확보 후 별도 수행
