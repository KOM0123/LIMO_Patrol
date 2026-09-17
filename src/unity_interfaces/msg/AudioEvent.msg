# 음성 알림은 주행 허가나 정지 완료 신호가 아니다.
uint8 DANGER=1
uint8 ERROR=2
uint8 MISSION=3
uint8 INFO=4

builtin_interfaces/Time stamp
string source
string event_code
uint8 priority
string text
# 비어 있으면 text를 오프라인 TTS로 합성한다.
string sound_key
# 같은 키의 반복 알림은 제한한다. 빈 값은 중복 제한을 사용하지 않는다.
string dedup_key
