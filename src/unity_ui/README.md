# unity_ui

화면과 bridge는 골격 상태이며 history_loader.py에 파일 기반 이력 모델을 구현했다.
아래 모듈의 main()은 NotImplementedError로 실행을 거부하며 ROS 노드를 시작하지 않는다.
console entry point와 launch 연결은 실제 구현 및 검증 단계에서 추가한다.

| 구현 파일 (unity_ui/ 내부) | 실행 위치 | 책임 |
|---|---|---|
| ui_bridge.py | limo | UI 요청 검증과 상태 집계 및 연결 복구 동기화 |
| robot_ui.py | limo | 로봇의 상태 표시와 임무 및 긴급정지 요청 화면 |
| admin_ui.py | admin_pc | 관제 지도, 영상, 상태, 사건 이력과 임무 요청 화면 |

입출력은 unity_bringup/config/system_skeleton.yaml을 따른다.
config/development_plan.yaml은 구현 체크리스트이며 ROS 파라미터 파일이 아니다.
지도 좌표, 모델 경로, 임계값과 인증 정보는 임의로 채우지 않는다.
test/는 검증 전용이며 실제 로직은 위 모듈에 구현한다.
공통 메시지와 서비스는 unity_interfaces를 사용한다.

전체 기준과 구현 순서는 docs/12_SYSTEM_SKELETON.md를 참고한다.

화면 데이터와 버튼 요청은 config/ui_contract.yaml 및 docs/14_UI_CONTRACT.md에
정의했다. 이 파일은 ROS 파라미터가 아니며 UI를 실행하지 않는다.
기존 서비스/메시지의 필드와 바인딩을 정적으로 검사하지만 화면, 인증, 요청 추적기,
버튼 활성 조건과 실제 통신 동작은 여전히 미구현이다.

HistoryLoader.refresh()는 로컬 로그에서 latest/history/issues를 복원한다.
사진 누락과 손상을 표시할 정보를 반환하며 제어 명령은 실행하지 않는다.
실제 Qt 연결, 네트워크 캐시와 대용량 최적화는 아직 없다.
API와 검증 범위는 docs/17_FILE_LOG_IMPLEMENTATION.md를 참고한다.
