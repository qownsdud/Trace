# 상태·장애 감시 노드(trace_monitor)가 시스템 준비 상태(READY) 및 상시 장애 등급을 전파하는 토픽 메시지 (FC-01, FC-09)
# 토픽명: /system/health_status
#
# [발행 규칙]
# 1. 로봇별("robot1", "robot2") 및 시스템 전체("")로 각각 발행하며, 전체 시스템 준비 여부(is_ready)는 robot_id == "" 메시지의 값을 사용한다.
# 2. 한 로봇에 장애가 여러 개 동시에 발생하면 가장 심각한 장애(severity 기준) 1건을 대표로 게시한다.
# 3. 정상 신호가 일정 시간 이상 유지되면 SEVERITY_OK로 복귀한다. (실제 미션 재개 여부는 Coordinator가 판단한다.)
# 4. 상태 변경 시 즉시 발행하며, 변경이 없어도 주기적으로 발행한다. (주기 및 타임아웃 임계값은 실측 후 확정한다.)
# 5. message 필드는 화면 표시용이며, Coordinator의 자동 판단은 반드시 severity와 error_code를 기준으로 수행한다.

uint8 SEVERITY_OK = 0                        # 모든 필수 모듈 정상 동작 상태
uint8 SEVERITY_WARN = 1                      # 경고 수준 이상 (모니터링 및 담당자 주의 필요)
uint8 SEVERITY_CRITICAL = 2                  # 중대 장애 발생 (즉시 안전 정지 조치 필요, FC-09)
uint8 SEVERITY_UNKNOWN = 3                   # 상태 미수신 (초기 기동 직후 또는 수신 이력 없음)

std_msgs/Header header                       # 상태 점검 및 발행 시각(stamp)
string robot_id                              # 대상 식별자: "robot1" / "robot2" / "" (시스템 전체)
bool is_ready                                # FC-01 전체 구성요소 준비 완료 여부 (robot_id == "" 메시지 기준 사용)
uint8 severity                               # 현재 장애 심각도 등급 (SEVERITY_* 상수 사용)
string fault_module                          # 이상 모듈 (통일값: "comm" / "localization" / "nav" / "camera" / "ai" / "ui", 정상 시 "")
string error_code                            # 원인 코드 (정상 시 "", ERR_COMM_LOST / ERR_LOCALIZATION_LOST / ERR_NAV_FAILED / ERR_CAMERA_LOST / ERR_DETECTOR_FAILURE)
builtin_interfaces/Time fault_since          # 장애 최초 감지 시각 (정상 시 sec=0, nanosec=0)
float32 last_seen_sec                        # 마지막 정상 신호 수신 후 경과 시간(초), robot_id == ""이면 -1.0
bool recoverable                             # 자동 또는 수동 복구 후 작업 재개 가능 여부
string message                               # 담당자 UI 화면 표시용 안내 문구 (Coordinator 자동 판단에 사용 금지)
