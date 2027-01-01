# 제안 계약. 로봇별 /robotX/guide_tracking/status에서 후방 추적 상태를 주기적으로 발행한다.
std_msgs/Header header                   # 상태 발행 시각 (관제와 동기화된 ROS 시계)
string robot_id                          # 토픽 네임스페이스와 일치하는 로봇
string mission_id                        # 관제가 발행한 현재 미션
string session_id                        # 미션 내 논리 추적 세션. SSH 재접속과 별개다.
uint64 sequence                          # 같은 세션에서 상태 발행마다 증가
bool active                              # 후방 추적 활성 여부
bool stream_ok                           # 카메라 및 영상 수신 정상 여부
bool inference_ok                        # 추론 파이프라인 정상 여부
bool subject_selected                    # 최초 지정 가능한 대상이 확정됐는지
string subject_token                     # Vision이 관리하는 불투명 대상 식별자
bool subject_visible                     # 현재 대상 관찰 여부
bool same_subject                        # Vision이 기존 지정 대상과의 동일성을 확인했는지
builtin_interfaces/Time capture_stamp    # 사용한 원본 영상 촬영 시각
builtin_interfaces/Time inference_stamp  # 해당 영상의 추론 완료 시각
string fault_reason                      # 진단용 상세 사유. 제어 판정은 위 필드를 사용한다.
