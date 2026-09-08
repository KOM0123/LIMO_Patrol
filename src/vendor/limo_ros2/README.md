# LIMO vendor interface source

이 디렉터리는 현재 PC에서 실제 LIMO 메시지를 해석하기 위해 LIMO의 `/home/wego/wego_ws/src/limo_ros2`에서 가져온 최소 vendor 인터페이스를 보관한다.

## 포함 범위

- `limo_msgs`만 포함한다.
- base driver, description과 교육용 application은 복사하지 않는다.
- `Zone.Identifier` 보조 파일은 포함하지 않는다.

## 출처와 검증

- 원본 장비: `wego@192.168.210.200`
- 원본 경로: `/home/wego/wego_ws/src/limo_ros2/limo_msgs`
- 반입일: 2026-09-03
- package.xml 라이선스 선언: BSD
- 반입 직후 `CMakeLists.txt`, `package.xml`, `msg/LimoStatus.msg`의 SHA-256이 원본과 동일함을 확인했다.
- 반입 후 `CMakeLists.txt`의 lint 오류를 일으킨 줄 끝 공백 하나를 제거했다.
- 현재 PC의 ROS 2 package format 3 스키마 검사를 통과하도록 `package.xml`의 `member_of_group` 위치를 dependency 뒤로 이동하고, CMake에서 사용하는 `builtin_interfaces` 의존성을 명시했다. LIMO 원본은 변경하지 않았다.

원본 package.xml에는 BSD라는 선언만 있고 별도 라이선스 본문 파일은 없었다. 외부 배포 전에는 공식 원본 저장소와 정확한 저작권 고지 및 라이선스 본문을 추가로 확인한다.
