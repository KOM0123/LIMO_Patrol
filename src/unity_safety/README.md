# unity_safety

현재는 전체 구조를 위한 코드 자리와 개발 계획만 마련한 상태다.
아래 모듈의 main()은 NotImplementedError로 실행을 거부하며 ROS 노드를 시작하지 않는다.
console entry point와 launch 연결은 실제 구현 및 검증 단계에서 추가한다.

| 구현 파일 (unity_safety/ 내부) | 실행 위치 | 책임 |
|---|---|---|
| safety_supervisor.py | limo | LiDAR 장애물과 시스템 health 및 긴급정지로 안전 상태 판정 |
| velocity_arbiter.py | limo | 안전 조건 아래에서 유효 속도 입력 하나를 선택하는 유일한 최종 발행자 |

입출력은 unity_bringup/config/system_skeleton.yaml을 따른다.
config/development_plan.yaml은 구현 체크리스트이며 ROS 파라미터 파일이 아니다.
지도 좌표, 모델 경로, 임계값과 인증 정보는 임의로 채우지 않는다.
test/는 검증 전용이며 실제 로직은 위 모듈에 구현한다.
공통 메시지와 서비스는 unity_interfaces를 사용한다.

전체 기준과 구현 순서는 docs/12_SYSTEM_SKELETON.md를 참고한다.
