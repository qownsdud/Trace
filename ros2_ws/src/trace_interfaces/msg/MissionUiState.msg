# 중앙 미션 관제 노드(trace_coordinator)가 사용자·관제 UI 화면을 실시간 갱신하기 위해 발행하는 토픽 메시지
uint8 ROLE_IDLE = 0                          # 대기 상태 (할당 작업 없음)
uint8 ROLE_PATROL = 1                        # 1시간 주기 정기 순찰 수행 중 (FC-02)
uint8 ROLE_SEARCH = 2                        # 사용자 요청 분할 탐색 수행 중 (FC-04, FC-05)
uint8 ROLE_GUARD = 3                         # 물건 기준점 앞에서 현장 관찰 수행 중 (FC-07)
uint8 ROLE_GUIDE = 4                         # 사용자 픽업 및 안전 지점 길안내 수행 중 (FC-07)

uint8 RESULT_NONE = 0                        # 미션 진행 중 또는 대기 (결과 미확정)
uint8 RESULT_COMPLETED = 1                   # 안내 완료 (ARRIVED_HANDOFF, 화면 ⑥ 완료)
uint8 RESULT_NOT_FOUND = 2                   # 전체 탐색까지 미발견 (전화번호 입력 화면 ⑥)
uint8 RESULT_ABORTED = 3                     # 경로 차단 도크 복귀 실패 또는 직원 중단

std_msgs/Header header                       # 상태 갱신 시각(stamp)
string mission_id                            # 현재 단일 활성 분실물 미션 ID (없으면 "")
string fc_stage                              # 현재 진행 중인 기능 흐름도 단계 ("FC-01" ~ "FC-09")
uint8 robot1_role                            # 1호기 현재 역할 (ROLE_* 상수 사용)
uint8 robot2_role                            # 2호기 현재 역할 (ROLE_* 상수 사용)
geometry_msgs/PoseStamped robot1_pose        # 1호기 현재 공항 지도(map) 좌표
geometry_msgs/PoseStamped robot2_pose        # 2호기 현재 공항 지도(map) 좌표

bool has_pending_candidate                   # true일 때 사용자 UI에 [맞아요 / 아니요] 확인 팝업 표시 (FC-06)
trace_interfaces/DetectionEvent pending_candidate # 사용자 확인 대기 중인 후보 사진(JPEG) 및 기준점 정보

bool waiting_departure_confirm               # true일 때 GUIDE 도착 후 [출발 확인] 버튼 활성화 (FC-07)
bool guard_missing                           # true일 때 GUARD 5초 초과 미확인 알림 배너 표시 (안내는 유지, FC-07)
uint8 mission_result                         # 최종 미션 결과 코드 (RESULT_* 상수 사용, 화면 ⑥ 분기용)
uint8 blocked_retry_count                    # 길 막힘 도크 복귀 후 [다시 찾기] 누적 횟수 (최대 3회 제한 UI 표시용)
string status_message                        # 사용자·관제 화면에 표시할 현재 진행·복귀 안내 문구
