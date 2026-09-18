# unity_ui — 관리자 웹 화면

최신 반영: 2026-09-17. **`unity_bringup/unity_system.launch.py`의 기본 NODES 목록에서 제거됨**
(실차 CPU 부하 완화 목적, 2026-09-17). 패키지/코드는 그대로 남아있고 `ros2 run`으로 수동 실행은
가능하다 — 필요하면 launch NODES 튜플에 `("unity_ui", "unity_ui")`를 되돌리면 된다.

- ROS 실행: `ros2 run unity_ui unity_ui`. (2026-09-17부터) 통합 bringup 기본 실행에는 포함되지 않는다.
- 관리자 포트 8080, 읽기 전용 화면 8081. 기본 바인딩은 모두 127.0.0.1이다.
- 내부 Drive/Patrol/Keepout/Control 노드 이름을 유지한다. 공통 params에서 순찰 목록 설정은 `dashboard_patrol_limo`에 적용한다.
- 수동 속도는 `/unity/cmd_vel_manual`로 보낸다. 최종 `/cmd_vel`은 안전 중재기가 소유한다.
- 비상 정지/해제는 `/api/safety/estop`, `/api/safety/release`에서 실제 안전 서비스에 연결된다.
- 이벤트 상태/우회 재시도는 `/api/events/status`, `/api/events/retry`의 관리자 JSON API다. 별도의 전체 이력 패널은 아직 없다.
- 관리자 로그인과 동일 출처 검사를 적용한다. 조회 계정은 제어할 수 없다. 취소 실패를 성공으로 표시하지 않는다.
- 계정·SQLite·캡처는 UNITY_RUNTIME_DIR/ui에 저장한다. 설치된 share 디렉터리에 쓰지 않는다.
- `auth.py`는 unity_utils의 공유 인증을 사용한다. 후면 화면과 계정은 같지만 쿠키/세션은 분리한다.
- `change_password.py`는 숨김 입력으로 비밀번호를 바꾼다. 변경 후 실행 중인 두 화면을 재시작한다.
- 소스 실행 스크립트는 이 프로젝트의 install/setup.bash를 읽는다. 경로가 다르면 UNITY_WS_SETUP을 지정한다.
- 화면 배터리 백분율은 전압 기반 추정이며 자동 복귀 입력으로 쓰지 않는다.

공통 빌드·배포 설정·실행 순서·검증 범위는 [프로젝트 README](../../README.md)를 따른다.

이번 오프라인 회귀 검증은 전체 자체 패키지 기준 623개 테스트 통과이며, 실제 로봇 주행이나 GPU/오디오 장치 검증은 포함하지 않는다.


웹 CSS·JavaScript·HTML을 여러 줄로 정리했다. `layout.css`는 고정 좌표 대신 반응형 배치를 적용하고, 로그 DOM은 최근 500개만 유지한다. 금지 구역 미리보기는 실제 원형 반경을 따른다.
