# 상태·장애 감시 노드(trace_monitor)가 시스템 준비 상태(READY) 및 상시 장애 등급을 전파하는 토픽 메시지 (FC-01, FC-09)
uint8 SEVERITY_OK = 0                        # 모든 필수 모듈 정상 동작 상태
uint8 SEVERITY_WARN = 1                      # 경고 수준 이상 (모니터링 및 담당자 주의 필요)
uint8 SEVERITY_CRITICAL = 2                  # 중대 장애 발생 (즉시 안전 정지 조치 필요, FC-09)

std_msgs/Header header                       # 상태 점검 시각(stamp)
bool is_ready                                # FC-01 기동 시 통신·AMCL·Nav2·카메라·AI·UI 모두 준비 완료 여부
uint8 severity                               # 현재 장애 심각도 등급 (SEVERITY_* 상수 사용)
string fault_module                          # 이상이 발생한 모듈명 (정상 시 "", 예: "robot1_camera", "robot2_nav2")
bool recoverable                             # 자동 또는 수동 복구 후 작업 재개 가능 여부
string message                               # 담당자 UI 표시용 상세 상태·장애 안내 문구
