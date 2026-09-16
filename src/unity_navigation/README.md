# unity_navigation

현재 `mapping_20260914` 지도의 2번째 개정판, 실측 Waypoint 43개와
`내부순찰`/`외부순찰` 경로를 보유한다. `내부순찰`은 강의실2 계열 16개
Waypoint를 순회하고 시작점으로 복귀하며, `외부순찰`은 나머지 27개를
Mapping 기록 순서대로 순회한다. Nav2 Keepout 설정은 벤더 원본을 수정하지 않고
`config/diff_navigation_params.filled.yaml`로 관리한다.

config/development_plan.yaml은 계획 문서이며 ROS 파라미터로 로드하지 않는다.
실행 자산은 `*.filled.yaml`, 빈 기준 형식은 `*.template.yaml`로 구분한다.
현재 실측 자산은 43개 Waypoint와 2개 trajectory로 최소 목표를 충족한다.

LIMO의 `/home/wego/Mapping/script`와 비교하면
`navigation_integrated.launch.py`는 새 지도/3D cloud를 간단히 띄우는 현장용
런처지만 기본 벤더 Nav2 파라미터를 사용해 프로젝트 Keepout 설정을 포함하지
않는다. `waypoint_patrol.py`는 `BasicNavigator.followWaypoints()`를 직접 호출해
Mission Manager와 안전 중재를 우회하므로 운영 경로에는 사용하지 않는다.
`waypoint_recorder.py`는 좌표 취득 참고 도구이며, 출력 목록에는 마지막
`강의실2`가 중복되어 있다. 프로젝트 카탈로그는 43개 고유 Waypoint만 저장하고
`내부순찰` trajectory에서 `강의실2`를 다시 참조해 같은 폐루프를 표현한다.

launch/는 향후 navigation include, maps/는 팀 지도, waypoints/와 trajectories/는
실측 경로, behavior_trees/는 주행 행동 구성, rviz/는 확인 화면 설정을 위한 위치다.
최종 /cmd_vel은 unity_safety의 속도 중재기만 발행한다.
3D 지도와 2D 주행 TF를 분리하며 차동구동 및 linear.x/angular.z만 사용한다.

maps/map_catalog.template.yaml, waypoints/waypoints.template.yaml과
trajectories/trajectories.template.yaml은 실제 자산을 등록할 빈 템플릿이다.
development_plan과 동일하게 ROS 파라미터가 아니며 출발 가능한 경로가 아니다.

navigation adapter는 Nav2 Keepout Filter용 mask/info를 발행하고
global costmap 반영을 확인한다. 제한구역 등록/해제의 안전 복구 원본은 runtime root의
`logs/keepouts.jsonl`에 저장하며 같은 map ID/version에서 재시작 복원한다.
GUI 조회용 SQLite DB는 이 원본을 대체하지 않는다.
시나리오 1~4는 최신 `CLEARED` 사건에서 자동 해제하고, 5번은 인증된 관리자
해제가 구현될 때까지 유지한다. 2026-09-16 실제 LIMO에서 Global/Local Keepout
Filter 로드, mask 구독과 동적 반경 마스크 발행을 확인했다. AMCL 초기 Pose 없이
수행한 비주행 시험이므로 최종 costmap 반영과 실제 우회는 현장 시험이 남아 있다.

## 자체 포함 실행 자산

LIMO의 홈 디렉터리에 따로 둔 Mapping/3D_Mapping 폴더 없이 다음 명령으로
프로젝트 지도와 Keepout 적용 Nav2 파라미터를 사용한다.

```bash
ros2 launch unity_navigation limo_navigation.launch.py
```

기본 지도는 `maps/mapping_20260914/Mapping.yaml`, 3D 표시는 같은 폴더의
`Mapping.pcd`, Nav2 설정은 `config/diff_navigation_params.filled.yaml`이다.
`show_cloud:=false` 또는 `rviz:=false`로 선택 기능을 끌 수 있다.

새 waypoint 기록은 프로젝트 스키마로 바로 저장한다. 기존 운영 카탈로그를
덮어쓰지 않도록 별도 출력 파일을 지정한 뒤 검토·병합한다.

```bash
ros2 run unity_navigation unity_waypoint_recorder \
  --output /안전한/작업경로/waypoints.candidate.yaml
```
