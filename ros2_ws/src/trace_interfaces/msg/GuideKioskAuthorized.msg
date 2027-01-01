# 제안 계약. 인증 성공만 전달하며 PIN이나 QR 정보는 싣지 않는다.
std_msgs/Header header  # Gateway가 키오스크에서 인증 성공을 확정한 시각
string mission_id       # 원래 신고 키오스크 및 요청자를 확인한 현재 미션
