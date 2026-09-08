# unity_navigation

현재 동작에 사용할 수 있는 자료는 기존 limo_ekf.yaml 설정뿐이다.
Nav2와 IFPR 주행 예제의 LIMO 전환, 팀 지도, Waypoint와 trajectory는 구현 예정이다.
vendor 원본과 참고 예제는 수정하지 않는다.

config/development_plan.yaml은 계획 문서이며 ROS 파라미터로 로드하지 않는다.
실제 지도 좌표를 확인하기 전에는 빈 Waypoint와 trajectory를 유지한다.
20개 이상 Waypoint와 4개 이상 trajectory는 완료 목표이지 현재 보유 데이터가 아니다.

launch/는 향후 navigation include, maps/는 팀 지도, waypoints/와 trajectories/는
실측 경로, behavior_trees/는 주행 행동 구성, rviz/는 확인 화면 설정을 위한 위치다.
최종 /cmd_vel은 unity_safety의 속도 중재기만 발행한다.
3D 지도와 2D 주행 TF를 분리하며 차동구동 및 linear.x/angular.z만 사용한다.

maps/map_catalog.template.yaml, waypoints/waypoints.template.yaml과
trajectories/trajectories.template.yaml은 실제 자산을 등록할 빈 템플릿이다.
development_plan과 동일하게 ROS 파라미터가 아니며 출발 가능한 경로가 아니다.

2026-09-08 현재 navigation adapter는 Nav2 Keepout Filter용 mask/info를 발행하고
global costmap 반영을 확인한다. 제한구역 등록/해제는 SQL 없이 runtime root의
`logs/keepouts.jsonl`에 저장하며 같은 map ID/version에서 재시작 복원한다.
시나리오 1~4는 최신 `CLEARED` 사건에서 자동 해제하고, 5번은 인증된 관리자
해제가 구현될 때까지 유지한다. 실제 LIMO/Nav2 검증 전에는 runtime_ready=false다.
