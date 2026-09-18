# unity_bringup — 운영 실행 통합

최신 반영: 2026-09-17. 실차 순찰 테스트로 기동 절차와 노드 구성을 갱신했다.

`unity_full.launch.py`가 통합 진입점이다. `unity_prepare_runtime`으로 만든 실행 설정을 전달한다.

```bash
source /opt/ros/humble/setup.bash
source ~/wego_ws/install/setup.bash   # bringup_drivers:=true면 필수 - 안 하면 "package 'wego' not found"로 즉시 죽음
source ~/unity_ws/install/setup.bash
export UNITY_RUNTIME_DIR=$HOME/.local/state/unity
ros2 launch unity_bringup unity_full.launch.py params_file:=/실제경로/run.yaml rear_trajectory:=전체순찰
```

기존 `unity_system.launch.py`의 운영 노드 **14개**를 그대로 포함하고, 프로젝트 내비게이션 런치와 후면 화면을 연결한다.
새 런치는 모델·토큰·저장 경로·세션·경로 설정을 노드 실행 전에 검사한다.

**2026-09-17 실차 확인 사항**:
- `unity_ui`(관리자/조회용 웹 대시보드)와 `unity_3d_mapper`(3D 포인트클라우드 누적)를 NODES 목록에서
  제거했다. 둘 다 안전/이벤트 파이프라인과 무관한 기능이고, 특히 `unity_3d_mapper`는 포인트별 순수
  Python 루프로 CPU를 46%까지 잡아먹어서 뺐다. 필요하면 `unity_system.launch.py`의 `NODES` 튜플에
  다시 추가하면 된다(패키지 자체는 삭제하지 않았다).
- **로봇(Jetson)에서 VS Code/NoMachine 같은 데스크톱 GUI 세션을 켜놓은 채로 이 런치를 돌리면 GPU
  메모리 부족(OOM)으로 `yolo_detector`가 세그폴트한다.** 실측 확인됨 — 운영 시엔 반드시 헤드리스
  (SSH 터미널만)로 실행한다.
- **AMCL 재초기화는 `/initialpose` 토픽 발행으로 실시간 반영이 안 될 수 있다**(이번 세션에서 반복
  실패). 확실한 방법은 `unity_navigation/config/diff_navigation_params.filled.yaml`의
  `amcl.initial_pose`를 실제 로봇 위치로 바꾸고 **전체 런치를 재시작**하는 것이다.
- `ros2 launch`에 SIGINT를 보내도 `unity_display_ui`/`joint_state_publisher`/`robot_state_publisher`
  등 일부 자식 프로세스가 orphan으로 남는 경우가 실측됨. 종료 후 `ps aux`로 확인하고 남은 게 있으면
  PID로 개별 `kill -9` 할 것 — `pkill -f`는 쓰지 말 것(SSH 세션 자체를 죽일 위험).

| 인자 | 기본값 | 의미 |
|---|---|---|
| params_file | 필수 | 생성한 실행 YAML 절대 경로 |
| navigation | true | 지도 서버·AMCL·Nav2 포함 |
| bringup_drivers | false | 외부 WEGO 장비 런치 포함. navigation=true 필요 |
| rear_display | true | 후면 화면 포함 |
| rear_trajectory | 빈 값 | 후면 START 경로. 미지정 시 START 비활성 |
| map | 프로젝트 mapping.yaml | 지도 메타데이터 |
| nav_params_file | 프로젝트 filled 설정 | Nav2 공통 설정 |
| rviz / show_cloud | false / false | 시각화 선택 실행 |
| degree | 0.0 | 기존 WEGO 카메라 pitch. 단위 라디안 |

통합 런치가 두 화면에 같은 UNITY_RUNTIME_DIR을 전달한다. 기존 개별 런치와 중복 실행하지 않는다.
`unity_system.launch.py` 단독 실행은 계속 지원한다. NODES는 system_skeleton.yaml의 구현 운영 노드와 일치한다.
템플릿 YAML과 system_skeleton.yaml은 준비가 완료된 실차 배포 설정이라는 뜻이 아니다.

623개 오프라인 테스트와 ROS CLI 런치 인자 해석을 확인했다. 실제 로봇·추론·음성 검증은 별도다.
[프로젝트 README](../../README.md)를 함께 참고한다.
