# 전역 inflation 시험용 설정 준비와 1↔3 주행 (`/robot2`)

- **담당:** 파트 1 (angry-cat55) / 2026-12-30 14:23 ~ 14:56 KST / 저장소 `44bfd84` (미커밋)
- **내용:** `simulate_paths.py`로 inflation 값을 비교(지도 계산, 결과 `simulate_paths.txt`)하고 시험용 `nav2.yaml`을 만들었다.
- **주행 기록 `results.csv`:** 14:40~14:44의 3건은 팀 설정(0.2)으로 실행했다(`NOTE.txt`). 14:54~14:55의 4건은 시험용 설정(0.45)으로 켜도록 안내한 뒤의 기록이지만 적용값은 확인·저장하지 않았다.
- `stuck_1to3_team_config.png`: 팀 설정에서 문 모서리에 멈춘 RViz 화면
- `check_waypoints.py`: 번호를 입력하면 그 지점으로 가고 결과를 CSV에 남긴다(1~9는 테이프 번호, 10·11은 도킹 전 위치).
