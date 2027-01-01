# final_integration_verification

- 실행 ID: 20270101-133938-05a9
- 시험 ID / 기준 버전: SYS-Q01 / v0.1
- 구분: 예비 시험 (FAKE, SYS-Q01 합격 기준 미정)
- 담당 파트 / 담당자: integration / CHOI-510
- 시험 종류 / 실행 환경: IT / fake
- 폴더 생성 시각: 2027-01-01T13:39:38+09:00
- 실제 시험 시각: 2027-01-01 12:46 ~ 13:39 KST
- Git: integration/eunjeong-trace-robustness / 8fbe13625d537aa48796ba699643f082ed771305 / 미커밋 변경 없음

## 목적과 조건
- 목적: 통합 후보의 회귀, 통합 시나리오 S01~S17, Monitor 끔(B)/켬(C) 장애 대응 비교
- 장비·소프트웨어: 데스크톱 1대, Ubuntu 24.04, ROS 2 Jazzy, Python 3.12. 실물 로봇·카메라 미사용
- 설정값: `config/` 사본. B/C 밖의 동적 시험 일부는 시험용 값(순찰 주기 15초, 재확인 관찰 2초, 이동 시간 20~60초)을 임시로 덮어씀
- 시험 조건: localhost 격리, ROS_DOMAIN_ID 80~97. 회귀와 B/C 측정의 코드는 `55f5df6`(이후 커밋은 문서만 변경)

## 실행 방법
`scripts/`는 실행 당시 사본이다(개인 경로는 `~`로 바꿈). `run_dynamic_s01_s17.py`, `run_dynamic_extra.py`, `run_b_vs_c.sh` 순서로 실행했다.

## 결과
- 자동 시험: 452 통과 / 0 실패 (coordinator 230, fakes 34, monitor 9, storage 14, ui 83, navigation 67, perception 15)
- 통합 시나리오: S01~S17의 핵심 흐름 통과(FAKE). 단 S17-D(막힌 미션의 웹 종료)는 미통과이며 UI 수정이 필요하다. 시험 계획의 모든 합격 조건을 판정한 것은 아니다([시나리오별 범위](reports/system-integration.md))
- B/C 장애 대응: 각 15회, 시험 오류 0회. 판정은 `judge_v3.py`

| 장애 | 지표 | B (Monitor 끔) | C (Monitor 켬) |
|---|---|---|---|
| not_found | detect_success | 3/3 | 3/3 |
| not_found | stop_success | NA | NA |
| not_found | recovery_success | 3/3 | 3/3 |
| not_found | fault_to_detect_sec 평균 | 0.000s (n=3) | 0.000s (n=3) |
| not_found | fault_to_stop_sec 평균 | NA | NA |
| not_found | total_recover_sec 평균 | 0.005s (n=3) | 0.004s (n=3) |
| nav_blocked | detect_success | 3/3 | 3/3 |
| nav_blocked | stop_success | 3/3 | 3/3 |
| nav_blocked | recovery_success | 3/3 | 3/3 |
| nav_blocked | fault_to_detect_sec 평균 | 0.000s (n=3) | 0.000s (n=3) |
| nav_blocked | fault_to_stop_sec 평균 | 0.002s (n=3) | 0.001s (n=3) |
| nav_blocked | total_recover_sec 평균 | 4.042s (n=3) | 4.038s (n=3) |
| stop_cmd_fail | detect_success | 3/3 | 3/3 |
| stop_cmd_fail | stop_success | 3/3 | 3/3 |
| stop_cmd_fail | recovery_success | 3/3 | 3/3 |
| stop_cmd_fail | fault_to_detect_sec 평균 | 0.009s (n=3) | 0.009s (n=3) |
| stop_cmd_fail | fault_to_stop_sec 평균 | 12.000s (n=3) | 11.986s (n=3) |
| stop_cmd_fail | total_recover_sec 평균 | 0.004s (n=3) | 0.004s (n=3) |
| camera_disconnect | detect_success | 3/3 | 3/3 |
| camera_disconnect | stop_success | 3/3 | 3/3 |
| camera_disconnect | recovery_success | 3/3 | 3/3 |
| camera_disconnect | fault_to_detect_sec 평균 | 2.986s (n=3) | 2.981s (n=3) |
| camera_disconnect | fault_to_stop_sec 평균 | 3.013s (n=3) | 3.010s (n=3) |
| camera_disconnect | total_recover_sec 평균 | 4.203s (n=3) | 6.284s (n=3) |
| localization_loss | detect_success | 3/3 | 3/3 |
| localization_loss | stop_success | 3/3 | 3/3 |
| localization_loss | recovery_success | 3/3 | 3/3 |
| localization_loss | fault_to_detect_sec 평균 | 2.970s (n=3) | 2.967s (n=3) |
| localization_loss | fault_to_stop_sec 평균 | 2.993s (n=3) | 2.989s (n=3) |
| localization_loss | total_recover_sec 평균 | 3.936s (n=3) | 5.617s (n=3) |
| 전체 | detect_success | 15/15 | 15/15 |
| 전체 | stop_success | 12/12 | 12/12 |
| 전체 | recovery_success | 15/15 | 15/15 |

![B/C 지연 시간](b_vs_c_latency.png)

- 실행 시간: 전체 회귀 약 8분, B/C 약 19분
- 요약: B와 C의 감지·정지·복구 성공 횟수는 같다. 카메라·위치 장애의 평균 복구 시간은 C가 약 1.7~2.1초 길다. 이 시험에서 Monitor의 추가 효과는 확인되지 않았다([A/B/C 비교](reports/benchmark.md)).
- `metrics.csv`(v2 판정)의 `nav_blocked` recovery_success=False는 관제가 도크 복귀 뒤 스스로 IDLE이 되어 `CMD_FINISH`가 거절되기 때문이다. v3는 이를 복구로 인정한다.

## 문제와 다음 조치
- 회귀 1건(`final_regression_273.log`, 272 통과 1 실패)은 `55f5df6`에서 수정.
- `run_dynamic_extra.py` 1차 실행은 스크립트의 술어 버그로 실패, 2차는 5건이 조건 문제(검출 5초 > 경로 4초, 직원 전용 API, 노드 기동 전 파라미터 설정)로 실패. 조건만 고쳐 재실행했다. 기록은 `raw/logs/`.
- 보충 시험 뒤 `fake_navigation_node` 5개가 종료 중 멈춘 채 남아 강제 종료했다. ROS 그래프에는 없었다. 원인은 조사하지 않았다.
- 알려진 UI 문제: 확대 탐색 생략(ISS-B01), 도크 복귀 실패 미션의 웹 종료 불가(ISS-B02).

## 원본 데이터
- 보고서: [기능 추적표](reports/feature-verification.md), [통합 시험](reports/system-integration.md), [A/B/C 비교](reports/benchmark.md)
- 파일: `raw/b_vs_c/`, `raw/condition_a/`, `raw/v3_scores/`, `raw/preflight/`, `raw/logs/`
- 공유 상태: Git 포함. 개발 중간본 `ec747ab`의 시도별 원본은 저장소에 없고 시험 PC에만 있다

## 확인하지 못한 것
- 실물 로봇 주행·정지·복귀, 실제 비전 추론(`torch`/`ultralytics` 미설치), 무선 DDS.
