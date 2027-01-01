# TRACE 실행 매뉴얼 (test / fake / hybrid / real)

저장소 최상위에서 실행한다. 실물 로봇 절차는 **이번 검증에서 실행하지 않았다.** 결과 근거는 [검증 기록](../experiments/final_integration_verification/20270101-133938-05a9/README.md)에 있다.

## 0. 공통: 빌드

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build && source install/setup.bash && cd ..
```

웹 Gateway에는 `fastapi`, `uvicorn`이 필요하다. 시스템에 없으면 가상환경을 만든다.

```bash
python3 -m venv --system-site-packages ~/trace-venv
~/trace-venv/bin/pip install -r ros2_ws/src/trace_ui/backend/requirements.txt httpx
export PATH=~/trace-venv/bin:$PATH
```

## 1. test: 자동 시험

```bash
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1
cd ros2_ws
for p in trace_coordinator trace_fakes trace_monitor trace_storage trace_ui trace_navigation trace_perception; do
  python3 -m pytest -q src/$p/test
done
```

기대 결과(`55f5df6`): 230 / 34 / 9 / 14 / 83 / 67 / 15, 합계 452개 통과. coordinator는 약 5분 걸린다.

## 2. fake: 로봇 없이 전체 흐름

```bash
export ROS_DOMAIN_ID=94 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # 두 터미널 모두
bash tools/integration/run_mode.sh --mode fake --monitor on --domain-id 94 --execute
```

다른 터미널에서 웹을 켠다.

```bash
cd ros2_ws/src/trace_ui
ROS_MODE=real python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3106
```

- `robot1_finds`는 검출이 5초 뒤라서 구역을 3개 이상 신고해야 후보가 나온다(2개면 robot1 경로가 먼저 끝난다).
- 그래프 확인: `python3 tools/integration/preflight.py --mode fake --monitor on --check-graph`

## 3. hybrid: 실제 주행 노드 + 가짜 비전

**관제가 명령을 보내면 실물 로봇이 움직인다.** 안전 담당자가 있을 때만 실행한다.

```bash
bash tools/integration/run_mode.sh --mode hybrid --monitor on      # 명령만 출력한다
```

출력된 명령을 터미널별로 실행한다. 래퍼는 hybrid/real의 `--execute`를 거부한다. 관제를 켜기 전에 액션·서비스 서버가 각 1개인지 확인한다(`trace_fakes/README.md`).

## 4. real: 실제 주행 + 실제 비전

1. [실물 인수 시험 체크리스트](REAL_ROBOT_ACCEPTANCE.md)를 먼저 수행한다.
2. `python3 tools/integration/preflight.py --mode real --monitor on`이 `FAIL=0`이어야 한다. 검증 PC는 `torch`, `ultralytics`가 없어 `FAIL=2`였다.
3. `bash tools/integration/run_mode.sh --mode real --monitor on`이 출력하는 명령을 실행한다.

## 5. 알아 둘 점

- GUIDE 사용자 추적은 기본 꺼짐(`guide_tracking_enabled: false`)이다. 실제 Vision 생산자와 키오스크 인증 없이 켜면 안내가 시작되지 않는다.
- 웹에서 구역 1개만 골라도 Gateway가 전 구역을 관제에 보내 확대 탐색(FC-05)이 생략된다(`ISS-B01`).
- 도크 복귀까지 실패하면 웹 버튼으로 종료할 수 없다. 관리자 토큰의 `/api/missions/{id}/control` `FINISH`는 동작한다(FAKE에서 API만 확인, `ISS-B02`).
- 반복 시험 뒤 `fake_navigation_node`가 남을 수 있다. `pgrep -af fake_navigation_node`로 확인하고 자기가 띄운 것만 종료한다.
- 두 UI 문제의 수정안은 [팀 인수인계](TEAM_HANDOFF.md)에 있다.
