# unity_event

Event Manager 노드는 골격 상태이며 file_log.py에는 파일 저장/조회,
event_core.py에는 사건 등록/중복/상태 변경 라이브러리가 있다.
아래 모듈의 main()은 NotImplementedError로 실행을 거부하며 ROS 노드를 시작하지 않는다.
console entry point와 launch 연결은 실제 구현 및 검증 단계에서 추가한다.

| 구현 파일 (unity_event/ 내부) | 실행 위치 | 책임 |
|---|---|---|
| event_manager.py | limo | 사건 중복 제거, 사진과 JSONL 로그 저장 및 상태 변경 이력 관리 |

입출력은 unity_bringup/config/system_skeleton.yaml을 따른다.
config/development_plan.yaml은 구현 체크리스트이며 ROS 파라미터 파일이 아니다.
지도 좌표, 모델 경로, 임계값과 인증 정보는 임의로 채우지 않는다.
test/는 검증 전용이며 실제 로직은 위 모듈에 구현한다.
공통 메시지와 서비스는 unity_interfaces를 사용한다.

전체 기준과 구현 순서는 docs/12_SYSTEM_SKELETON.md를 참고한다.

인지 입력과 단계별 대응 연결은 docs/13_PERCEPTION_EVENT_FLOW.md에 정리했다.
config/event_response_contract.yaml은 1~5번과 열린 제어반 예외를 담은 비실행 계약이다.
ExecuteEventStep과 EventResponseState 자료형은 생성되지만 Event Manager 실행기는
아직 없다. 사진/로그 저장, 제한 구역 적용과 우회를 실제 수행한 것으로 해석하지 않는다.

config/file_log_contract.yaml은 JSONL 원본 추가 기록과 GUI 시작 시 재조회 계약이다.
GUI는 조회·검색용 SQLite DB를 별도로 사용할 수 있다. 사건 ID별 최신 상태와 이력을 복원하고
과거 제어 명령은 재실행하지 않는다. FileLogStore와 GUI용 HistoryLoader는
임시 파일로 검증했지만 Event Manager와 화면에 연결하지 않았다.
실제 저장 규칙과 남은 구현은 docs/15_STORAGE_CONFIG.md를 참고한다.

라이브러리 API, 잠금, 실패 경계와 한계는 docs/17_FILE_LOG_IMPLEMENTATION.md에
정리했다. 호출자가 준비한 사진 bytes를 저장하며 JPEG 디코딩은 하지 않는다.

EventProcessor의 입력, 사용자 확정 재활성화 정책, 상태 명령의 v2 로그 및
오류 전달 범위는 docs/18_EVENT_PROCESSOR.md를 참고한다. 실제 ROS 노드는 아니다.
