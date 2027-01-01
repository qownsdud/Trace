# ui_request_time

- 실행 ID: 20261231-125613-990d
- 시험 ID / 기준 버전: UIG-Q01 / v0.3
- 구분: 예비 시험
- 담당 파트 / 담당자: ui_gateway / LeoJang0
- 시험 종류 / 실행 환경: UT / fake
- 폴더 생성 시각: 2026-12-31T12:56:13+09:00
- 실제 시험 시각: 2026-12-31 12:57~12:59 KST
- Git: test-trace-mock-verification / 509ab7f6ae41a48d2d5f25b70a79daba41926f89 / 미커밋 변경 있음
- 참고: 폴더를 만들 때 기준 문서는 `v0.2`였다. `v0.3`에서 `UIG-Q01`, `UIG-Q02`의 합격 기준은 바뀌지 않았다

## 목적과 조건
- 목적: 실제 관제 노드(`trace_coordinator`)와 ROS 통신을 거친 응답 시간을 확인한다
- 장비·소프트웨어: 노트북 1대(Intel Core Ultra 5 125H), Python 3.12, ROS 2 Jazzy, `trace_coordinator`(main `cf8f6c5`), `trace_fakes`의 가짜 주행·비전
- 설정값: `ROS_MODE=real`, 통신은 이 PC 안으로만 제한(`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`)
- 시험 조건: `stop`: 신고, 중단, 종료를 30번. `find`: 신고, 맞아요, 출발 확인, 종료를 60초 동안 반복해 7번. 두 시험을 서로 다른 도메인에서 동시에 실행

## 실행 방법
저장소 최상위 폴더에서 실행한다.

```bash
# 1. 실제 로봇과 분리한 터미널에서 관제와 가짜 로봇을 켠다 (stop은 not_found, find는 robot1_finds)
ros2 launch trace_bringup central_system.launch.py use_coordinator:=true use_fake_navigation:=true use_fake_perception:=true scenario:=not_found
# 2. 시험 계정(tester / test-pw, 관리자)을 임시 DB에 만들고 ros2_ws/src/trace_ui에서 ./run_real.sh 3271
# 3. 측정
ros2_ws/src/trace_ui/.venv/bin/python experiments/ui_request_time/20261231-125613-990d/measure.py 3271 stop 30 60
```

## 결과
| 요청 | 시험 | 성공 | 평균 ms | P95 ms | 최대 ms | 판정 |
|---|---|---|---|---|---|---|
| 신고 | stop | 30/30회 | 46.4 | 56.4 | 71.9 | 판정 보류 |
| 중단 | stop | 30/30회 | 19.3 | 22.9 | 23.3 | 판정 보류 |
| 종료 | stop | 30/30회 | 8.3 | 13.7 | 16.0 | 판정 보류 |
| 신고 | find | 7/7회 | 53.3 | 79.0 | 79.0 | 판정 보류 |
| 후보 응답 | find | 7/7회 | 8.2 | 10.7 | 10.7 | 판정 보류 |
| 출발 확인 | find | 7/7회 | 7.2 | 8.5 | 8.5 | 판정 보류 |
| 종료 | find | 7/7회 | 34.7 | 43.1 | 43.1 | 판정 보류 |

- 요약: 관제와 ROS 통신을 거쳐도 요청 기준(P95 1,000 ms)보다 작았다. `find`는 7회뿐이라 P95가 최대값과 같다

## 문제와 다음 조치
- 정식 시험에서는 `find`도 30번 채운다. 한 번에 약 8초가 걸린다.

## 원본 데이터
- 파일: `requests_stop.csv`, `requests_find.csv`, `measure.py`
- 공유 상태: Git 포함

## 확인하지 못한 것
- 실제 로봇, 무선망, 비전 노드가 켜진 상태의 응답 시간
- 미발견, 길 막힘 결과: 현재 관제가 보내지 않는다
