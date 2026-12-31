# AI 비전 인식 노드(Part 2)가 로봇별로 1Hz 주기로 발행하는 비전 생존·추론 상태 토픽 메시지
# 토픽명: /robot1/perception/status, /robot2/perception/status
# 목적: 탐지 결과가 없을 때 "후보 없음(정상)"과 "AI 추론 멈춤/카메라 단절(장애)"을 모니터링 노드가 명확히 구분하기 위함
std_msgs/Header header                       # 상태 발행 시각(stamp)
string robot_id                              # 대상 로봇 식별자 ("robot1" 또는 "robot2")
uint8 mode                                   # 현재 비전 동작 모드 (SetPerceptionMode.srv의 MODE_* 상수 참조)
builtin_interfaces/Time last_frame_stamp     # 마지막으로 정상 수신한 전방 RGB-D 카메라 프레임 시각
builtin_interfaces/Time last_infer_stamp     # 마지막으로 정상 완료한 YOLOE 추론 시각
string error_code                            # 정상 시 "", 이상 시 원인 코드 (예: ERR_CAMERA_LOST, ERR_DETECTOR_FAILURE)
