# 추가 검증 (2027-01-01, FAKE)

## 목적

실물 로봇 없이 할 수 있는 남은 검증을 마치고, 현장에서는 실물 통합과 인수 시험에 집중할 수 있게 한다. **모든 결과는 FAKE이며 실물 통과가 아니다.**

## 문서

| 파일 | 내용 |
|---|---|
| [FINAL_VALIDATION_REPORT.md](FINAL_VALIDATION_REPORT.md) | 전체 결과, 정량 지표, 남은 문제, 준비 상태 |
| [TEST_MATRIX.md](TEST_MATRIX.md) | 시험 항목별 합격 조건, 판정, 증거 |
| [COMPATIBILITY_REPORT.md](COMPATIBILITY_REPORT.md) | 최신 `main`, 최신 UI 브랜치, 탐색 순서 계약 |
| [REAL_ROBOT_CHECKLIST.md](REAL_ROBOT_CHECKLIST.md) | 월요일 실물 시험 순서와 명령 |
| [PORTFOLIO_SUMMARY.md](PORTFOLIO_SUMMARY.md) | 포트폴리오용 요약 |

## 환경과 소스

- 작업 PC 1대(Intel i5-9400F 6코어, RAM 31 GiB, Linux 6.8, ROS 2 Jazzy, `rmw_fastrtps_cpp`), `ROS_LOCALHOST_ONLY=1`
- 시험 시작 HEAD `e6d44e5`. 제품 코드는 `55f5df6`과 같다(그 뒤 `ros2_ws` 변경은 README 1줄). 이번 검증에서 **제품 코드를 바꾸지 않았다.**
- 비교 기준 `origin/main` `48e5d2d`, 최신 UI 브랜치 `origin/test-trace-mock-verification` `dddf449`
- 실행 시각, 도메인, 명령, 장애 조건, 판정 기준: [raw/environment.json](raw/environment.json)
- 설정 사본: [config/](config/). 관제 덮어쓰기: `patrol_interval_sec=0`(순찰 시험만 5 또는 10), Monitor 시험은 `use_health_monitor=true`

## 재현

저장소 루트에서 실행한다. `<OUT>`은 새 폴더를 쓴다(기존 원본을 덮어쓰지 않는다).

```bash
cd ros2_ws && colcon build && cd ..
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
S=experiments/additional_validation/scripts
LOCK="flock -w 30 -x $HOME/trace-ai/night.lock"

$LOCK python3 $S/scenarios.py <OUT>                       # P0-03, P1-01~03 전체(약 10분 이상)
$LOCK python3 $S/endurance.py <OUT> 30                    # P1-04
$LOCK python3 $S/shutdown.py <OUT>                        # P1-05
$LOCK python3 $S/p2.py <OUT> hangdump sensitivity overhead # P2
$LOCK python3 $S/uicompat.py <OUT> ui_main .              # UI 연동. fastapi·uvicorn·httpx 필요
python3 $S/summarize.py                                    # raw/에서 CSV와 그래프를 다시 생성
```

최신 UI 브랜치는 저장소 밖에 사본을 만들어 시험한다.

```bash
git archive origin/test-trace-mock-verification ros2_ws/src/trace_ui | tar -x -C <DIR>
git archive HEAD ros2_ws/src/trace_bringup | tar -x -C <DIR>
$LOCK python3 $S/uicompat.py <OUT> ui_branch <DIR>
```

## 산출 자료

- `test_results.csv`: 조건별 최종 판정과 실행 이력(`FAIL>PASS`는 앞 실행이 실패)
- `metrics.csv`: 시간, 자원, 통신 지표
- `plots/`: 개선 전후 성공률, Monitor 민감도, 30회 메모리, 부분 장애 시간. B/C 지연 그래프는 [이전 검증](../final_integration_verification/20270101-133938-05a9/)에 있어 다시 만들지 않았다.
- `raw/`: 원본 사건 기록, 로그, JSON, CSV
