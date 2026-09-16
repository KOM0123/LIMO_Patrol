# unity_bringup

config/system_skeleton.yaml은 전체 구성요소의 역할과 구현 상태를 모은 목록이다.
launch 설정이나 ROS 파라미터가 아니며 runtime_ready=false를 유지한다.
현재 구현 상태와 남은 planned 모듈을 구분하며 검사 스크립트가 개수를 검증한다.

launch/에는 현재 구현된 팀 노드를 묶는 `unity_system.launch.py`가 있다.
자동 기동용 systemd 서비스는 아직 구현하지 않았으므로 설치 대상에 포함하지 않는다.
미구현 안전 노드를 생략한 채 vendor 주행을 연결하지 않는다.

이후 순서:

1. 상태 어댑터와 준비 상태 및 안전 제어의 개별 검증
2. IFPR 기반 navigation remap과 실차 정지 검증
3. 인지, 사건 저장과 임무를 순차 통합
4. Robot UI와 Admin UI 요청 및 모니터링 연결
5. 단일 launch, 종료 처리, Wi-Fi OFF와 systemd 시험

구성 목록의 inputs/outputs는 데이터 흐름의 요약이다. 정확한 ROS 타입은
docs/07_IS.md와 unity_interfaces 정의를 따른다. 아직 미정인 중간 입력은
통신 이름으로 확정하지 않고 설명으로 표시했다.

config/deployment.template.yaml은 경로와 저장 정책을 채울 배포 템플릿이다.
ROS 파라미터가 아니며 실제 경로가 null인 상태로는 운용할 수 없다.
docs/15_STORAGE_CONFIG.md에서 지도/경로/모델 목록과 저장 규칙을 확인한다.
