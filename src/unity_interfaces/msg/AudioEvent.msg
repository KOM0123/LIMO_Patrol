# /unity/audio/event payload. Formalizes IF-117 (was custom/string status).
uint8 DANGER=1
uint8 ERROR=2
uint8 MISSION=3
uint8 INFO=4

builtin_interfaces/Time stamp
# Producer node id, e.g. unity_safety_supervisor, unity_event_manager.
string source
# Stable code for this notification kind, e.g. LIDAR_OBSTACLE, EVENT_ACTIVE.
string event_code
uint8 priority
# Human-readable text for UI display; not guaranteed to be spoken verbatim.
string text
# Key into the local sound asset catalog (a pre-recorded WAV); empty means
# speak `text` instead via local, offline TTS (2026-09-08).
string sound_key
# De-duplication key; repeats of the same key within the notifier's
# min_repeat_interval_sec are suppressed. Empty disables de-duplication.
string dedup_key
