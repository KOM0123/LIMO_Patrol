# 관리자 heartbeat의 연결 상태이다. 연결 끊김이 로봇 내부 노드의 중단을 뜻하지 않는다.
string CONNECTED=CONNECTED
string DEGRADED=DEGRADED
string DISCONNECTED=DISCONNECTED

builtin_interfaces/Time stamp
string state "DISCONNECTED"
builtin_interfaces/Time last_admin_heartbeat
float32 heartbeat_age_sec
uint32 pending_sync_count
