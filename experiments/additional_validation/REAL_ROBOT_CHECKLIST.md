# 월요일 실물 시험 순서

전체 항목은 [실물 인수 체크리스트](../../docs/REAL_ROBOT_ACCEPTANCE.md), 터미널별 실행은 [통합 실행 안내](../../docs/05_integration_guide.md)를 따른다. 이 문서는 **순서와 중단 기준**만 정한다.

## 0. 출발 전 (데스크톱)

```bash
cd ~/trace-ai/final-integration
git rev-parse HEAD && git status --short
cd ros2_ws && colcon build && cd ..
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
python3 tools/integration/preflight.py --mode hybrid --monitor on
```

- [ ] 로봇마다 즉시 멈출 수 있는 담당자 1명
- [ ] 정지 명령을 미리 입력해 둔 터미널 2개
  `ros2 service call /robot1/nav_control trace_interfaces/srv/NavControl "{command: 2, reason: 'estop'}"` (robot2도)
- [ ] 실험 폴더 생성: `python3 experiments/tools/create_experiment.py ...` ([방법](../README.md))

## 1. 순서

| 순서 | 시험 | 합격 | 실패하면 |
|---|---|---|---|
| 1 | 로봇별 위치 추정·Nav2, 초기 위치 | 겹침 확인, `/odom` 수신 | 중단 |
| 2 | 주행 노드 2대, 그래프 확인(`--check-graph`) | `execute_route` 서버 로봇당 1개, fake 주행 0 | 중단 |
| 3 | 저속 단일 로봇 STOP 실측 | 명령→실제 정지 시간·거리 기록, odom 확인 | 중단 |
| 4 | PAUSE 중 주행 노드 Ctrl+C | 종료 여부 확인(FAKE에서는 멈춤) | `pgrep` 확인 후 해당 PID 종료 |
| 5 | Hybrid 정상 미션(가짜 비전, `detect_after_sec` 60 이상) | 신고→도착→종료 | 로그 보존 후 반복 |
| 6 | 후보 거절, 1구역 미발견(ROS 직접 신고) | 재개, 확대 탐색 | |
| 7 | 위치 끊김·Wi-Fi 끊김 | 3.5초 안 **물리** 정지, 재개는 수동 | 중단 |
| 8 | 길 막힘과 도크 앞 순차 복귀 | 두 로봇 간격 유지, 한 대씩 | 중단 |
| 9 | 순찰 중 신고, 현장 재확인 | | |
| 10 | 웹 신고 전체(AdminView 재개·종료) | 막힌 미션 종료는 API 사용 | |
| 11 | 실제 비전(검색어 합의 뒤) | 탐지·거절 억제·지킴이 알림 | Hybrid로 후퇴 |

## 2. FAKE로 확인한 것과 실물에서만 확인되는 것

| FAKE에서 확인 | 실물에서 확인해야 함 |
|---|---|
| STOP 확인 전 새 Goal 없음 | 실제 정지 시간·거리, odom 기반 정지 판정 |
| 위치·비전 신호 끊김 감지 약 3초 | 무선 지연·손실에서의 감지와 오탐 |
| 재개 조건(3초, Monitor 켬 약 5초) | 지터가 있는 망에서의 안정화 |
| 도크 앞 좌표 도착, 순차 전송 | 충돌·교차·좁은 통로, 실제 도킹 |
| 후보 흐름(합성 사진) | 카메라, YOLOE 탐지·오탐, 지도 좌표 오차 |
| CPU·RSS(가짜 노드) | 영상·Nav2가 켜진 부하와 통신량 |

## 3. 중단 기준

STOP 뒤에도 움직임, 정지 확인 실패 표시 중 이동, 위치 추정 붕괴, 사람·장애물 접근. 하나라도 생기면 물리 정지 후 로그와 영상을 보존한다.
