# 촬영 시각을 보존하고 위치 불명이어도 탐지를 삭제하지 않는다. frame_id는 map이다.
std_msgs/Header header
unity_interfaces/DetectionReference detection
string class_id
float32 confidence
geometry_msgs/Point map_position
bool location_valid false
string location_quality "UNAVAILABLE"
string reason_code
# 지도 평면 반경(m). 0은 계산 불가이므로 소비자의 기본 반경을 사용한다. location_valid가 참일 때만 유효하다.
float32 extent_radius_m 0.0
