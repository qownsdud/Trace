# AI 비전 인식 노드(Part 2)가 6중 후보 검증을 통과한 탐지 결과를 중앙 미션 관제 노드(Part 3)로 보고하는 토픽 메시지
std_msgs/Header header                       # 촬영 시각(stamp)과 기준 좌표계(frame_id: "map")
string robot_id                              # 물품을 발견한 로봇 식별자 ("robot1" 또는 "robot2")
string mission_id                            # 정기 순찰 기록 시 "", 사용자 탐색 중이면 활성 미션 ID
string candidate_id                          # 후보 고유 식별자 (FC-06 UI 중복·만료 응답 검증용)
uint8 mode                                   # 탐지 당시 비전 모드 (SetPerceptionMode.srv의 MODE_* 상수 참조)
string label                                 # 매칭된 영문 물품명 (예: "black bag")
float32 confidence                           # YOLOE 탐지 신뢰도 점수 (0.0 ~ 1.0)
geometry_msgs/Point object_pose              # 공항 공통 지도(map) 기준 물건 기준점 좌표 (X, Y, Z)
string zone_id                               # 물품이 위치한 공항 구역 ID (예: "ZONE_A")
sensor_msgs/CompressedImage snapshot_jpeg    # 가장 선명하게 촬영된 후보 사진 1장 (JPEG 압축 데이터)
