# 주행 제어 노드(Part 1)가 TF(map -> base_link, AMCL 보정 + 실시간 Odom 결합)를 읽어
# 로봇이 가만히 있을 때도 10~20Hz로 끊김 없이 발행하는 로봇별 공통 지도 위치 토픽 메시지
# 토픽명: /robot1/robot_pose, /robot2/robot_pose
std_msgs/Header header                       # 좌표 측정 시각(stamp) 및 기준 프레임(frame_id: "map")
string robot_id                              # 로봇 식별자 ("robot1" 또는 "robot2", 1·2호기 구분용)
geometry_msgs/PoseStamped map_pose           # 공항 공통 지도(map) 기준 실시간 로봇 위치·방향 (TF map->base_link)
string zone_id                               # 현재 로봇이 위치한 공항 구역 ID (예: "ZONE_A")
bool is_localized                            # AMCL 초기 위치 수렴 완료 여부 (FC-01 READY 판정용)
float32 position_covariance                  # AMCL 위치 추정 오차 분산값 (FC-09 위치 틀어짐 감시용)
