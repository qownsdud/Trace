# 장애 대응 성능 비교 실험 (`fault_comparison`)

> [!NOTE]
> **현재 상태: 베이스라인(`48e5d2d`) 15회 가상(`fake`) 평가 완료**
> `trace_fakes` 가상 주행·비전 노드를 사용하여 격리된 로컬 환경(`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_LOCALHOST_ONLY=1`, `ROS_DOMAIN_ID=80~94`)에서 5개 시나리오 × 3회(총 15회) 베이스라인 측정을 완료했습니다. **가상 시험 결과이며 실물 로봇 측정치가 아닙니다.**

## 1. 실험 목적 및 범위

- **목적:** 기준 커밋(`48e5d2d`, `feat/monitor-and-evaluation`, Monitor 미포함)과 개선 브랜치(Monitor 및 관제 장애 대응 추가 후)의 장애 감지·정지·복구 성능을 **동일 조건·동일 판정 기준**으로 정량 비교한다.
- **관련 시험 ID:** `COO-F07`, `COO-F08`, `COO-F10`, `COO-Q02`, `IT-08`
- **실행 모드:** `fake` (`trace_fakes` 가상 주행·비전 노드 사용, 실물 로봇 미사용)
- **격리 설정:** `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_LOCALHOST_ONLY=1`, `ROS_DOMAIN_ID=80~94` (시도별 분리)

## 2. 평가 대상 5대 장애 시나리오

각 시나리오당 **예비 시험 3회(총 15회)**를 수행한다.

| 번호 | 시나리오 ID | 장애 유형 | 장애 주입 방법 (`t_fault`) | 기대 동작(개선 기준) |
|---|---|---|---|---|
| 1 | `not_found` | 미발견 | `has_item=false`로 전체 탐색 완료 시점 | `RESULT_NOT_FOUND` 전이 및 `IDLE` 복귀(또는 종료 가능) |
| 2 | `nav_blocked` | 주행 막힘 | `robot1` `block_at=0`으로 `STATUS_BLOCKED` 반환 시점 | `robot2` 취소, 두 로봇 `TASK_RETURN_DOCK` 후 `IDLE` 복귀 |
| 3 | `stop_cmd_fail` | 정지 명령 실패 | `robot1` `nav_control(CMD_STOP/CMD_PAUSE)` 실패(`success=false`) 및 계속 이동 | 정지 실패 감지, 경고/중단 처리 및 신규 이동 명령 차단 |
| 4 | `camera_disconnect` | 카메라(비전) 단절 | 탐색 중 `robot1/fake_perception_node` `publish_status=false` | 타임아웃 내 장애 감지, 두 로봇 정지 명령, 복구 후 재개 |
| 5 | `localization_loss` | 위치 신호 끊김 | 탐색 중 `robot1/fake_navigation_node` `publish_pose=false` | 타임아웃 내 장애 감지, 두 로봇 정지 명령, 복구 후 재개 |

## 3. 측정 지표 및 판정 기준

| 지표 | 단위 | 정의 |
|---|---|---|
| `mttd_sec` | `s` | `t_fault`부터 관제 상태(`fc_stage`/`mission_result`/`status_message`) 또는 `/system/health_status`에 장애가 처음 반영된 시각까지의 경과 시간 (`미감지` 시 `NA`) |
| `mttr_sec` | `s` | `t_fault`부터 복구 완료(`IDLE` 복귀 또는 정상 탐색 재개)까지의 경과 시간 (`미복구` 시 `NA`) |
| `stop_cmd_sec` | `s` | `t_fault`부터 로봇 정지/중단 상태 반영까지의 시간 (`미실행` 시 `NA`) |
| `stop_confirm_sec` | `s` | `t_fault`부터 두 로봇 위치 변화가 멈춘 것(`delta < 0.01m`)이 확인된 시각까지의 시간 (`미정지` 시 `NA`) |
| `new_move_cmds_after_fault` | `count` | `t_fault` 이후 관제 또는 주행에서 새로 시작된 이동(`ROLE_SEARCH`/`ROLE_GUIDE` 또는 위치 이동 구간) 횟수 |
| `next_submit_possible` | `bool` | 관찰 창 종료 후 새 `SubmitLostItem` 요청 시 `accepted=true` 여부 (필요 시 `CMD_FINISH` 후 확인 결과 별도 기록) |
| `recovery_success` | `bool` | 해당 시나리오의 기대 안전 정지·복구 조건을 모두 충족했는지 여부 |

## 4. 실행 및 재현 방법

```bash
# 1) 워크스페이스 빌드 및 격리 환경 설정
unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=80

source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select trace_interfaces trace_storage trace_navigation trace_bringup trace_fakes trace_coordinator
source install/setup.bash
cd ..

# 2) 베이스라인 15회 실행 (시나리오 5종 x 3회)
python3 experiments/fault_comparison/run_fault_eval.py \
  --label baseline \
  --trials 3 \
  --domain-id 80 \
  --output-dir experiments/fault_comparison/baseline

# 3) 그래프 생성
python3 experiments/fault_comparison/plot_fault_comparison.py \
  --baseline-csv experiments/fault_comparison/baseline/metrics.csv \
  --output-dir experiments/fault_comparison/plots
```

또는 한 번에 실행하려면 [reproduce.sh](./reproduce.sh)를 사용합니다.

## 5. 생성 산출물 구조

```text
experiments/fault_comparison/
├── README.md                     # 실험 조건, 지표, 재현 방법, 결과 요약
├── run_fault_eval.py             # 5종 장애 시나리오 자동 평가 하네스
├── plot_fault_comparison.py      # 비교 그래프 생성 스크립트
├── reproduce.sh                  # 격리 환경 재현 실행 스크립트
├── baseline/                     # 베이스라인 실행 결과 (실행 후 생성)
│   ├── metrics.csv               # 15회 시도별 원시 측정값
│   ├── summary.csv               # 시나리오별 요약 통계
│   └── raw/                      # 시도별 상세 이벤트 로그
└── plots/                        # 생성된 PNG 그래프 (실행 후 생성)
```

## 6. 베이스라인 측정 결과 (`48e5d2d`, `fake` 모드 15회)

- **실행 명령:** `ROS_DOMAIN_ID=80 bash experiments/fault_comparison/reproduce.sh` (총 소요 시간 `7m28s`, 시도별 `ROS_DOMAIN_ID=80..94`)
- **원시 데이터:** [baseline/metrics.csv](./baseline/metrics.csv), [baseline/raw/](./baseline/raw/)
- **그래프:** [mttd_comparison.png](./plots/mttd_comparison.png), [mttr_comparison.png](./plots/mttr_comparison.png), [stop_confirm_comparison.png](./plots/stop_confirm_comparison.png), [recovery_rate_comparison.png](./plots/recovery_rate_comparison.png)

| 시나리오 | 반복 | 평균 MTTD (s) | 평균 MTTR (s) | 평균 정지명령 (s) | 평균 정지확인 (s) | 장애 후 신규 이동 | 다음 신고 가능 | 복구 성공률 | 비고 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `not_found` | 3 | `NA` | `NA` | `NA` | `0.045` | `0` | `0/3` | `0/3 (0%)` | 탐색 완료 후 `SEARCHING` 정체 |
| `nav_blocked` | 3 | `NA` | `NA` | `NA` | `2.025` | `0` | `0/3` | `0/3 (0%)` | `STATUS_BLOCKED` 미처리, `robot2` 잔여 경로 주행 후 정지 |
| `stop_cmd_fail` | 3 | `0.009` | `NA` | `0.009` | `NA` | `0` | `0/3` | `0/3 (0%)` | `CMD_ABORT` 전이는 됐으나 `robot1` 정지 거부로 계속 이동 |
| `camera_disconnect` | 3 | `NA` | `NA` | `NA` | `6.012` | `0` | `0/3` | `0/3 (0%)` | 비전 단절 미감지, 탐색 경로 끝까지 주행 후 정지 |
| `localization_loss` | 3 | `NA` | `NA` | `NA` | `12.079` | `0` | `0/3` | `0/3 (0%)` | 위치 단절 미감지, 복구 창(`publish_pose=true`) 이후 정지 확인 |
