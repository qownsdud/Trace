# GUARD 역할 로봇이 기준점 물품을 관찰하던 중 5초 넘게 보이지 않을 때 경보를 발행하는 토픽 메시지 (FC-07)
std_msgs/Header header                       # 경보 발생 시각(stamp) 및 좌표계 정보
string robot_id                              # 현재 GUARD(현장 관찰) 역할을 수행 중인 로봇 ID
string mission_id                            # 활성 분실물 미션 ID
bool is_missing                              # true: 5초 초과 미확인 경보 발생, false: 다시 확인되어 정상 복귀
float32 missing_duration_sec                 # 물품이 화면에서 보이지 않은 누적 시간(초)
string reason                                # 미확인 사유 코드 (예: "OCCLUDED_OR_NOT_DETECTED", 도난 단정 표현 금지)
