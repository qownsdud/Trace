# 장애 대응 정량 비교 (A / B / C)

모두 **FAKE 시험**이며 실물 수치가 아니다. 장애 5종 × 3회로 조건당 15회다. 표본이 작아 통계적 유의성은 판단하지 않는다.

## 1. 시험 조건

| 항목 | A: 개선 전 | B: 최종, Monitor 끔 | C: 최종, Monitor 켬 |
|---|---|---|---|
| 코드 | `48e5d2d` (`main`) | `55f5df6` | `55f5df6` |
| Monitor 노드 | 코드에 없음 | 실행 안 함 | 실행 |
| 관제의 Monitor 구독 | 없음 | 꺼짐 | 켜짐 |
| 측정 시점 | 2027-01-01 12:04 이전, 별도 측정 | 같은 날 13:19~13:29 | B 직후 13:29~13:39 |
| 측정 도구와 판정 | `run_fault_eval_v2.py`, `judge_v3.py` | 같음 | 같음 |

- **A와 B의 차이는 관제 01~09와 설정·launch·가짜 노드 변경을 모두 합친 것이다.** 어느 기능 하나의 효과로 나눌 수 없다.
- **B와 C의 차이는 Monitor 실행과 관제의 구독 여부다.** Monitor 효과는 이 비교로만 본다.
- B를 모두 마친 뒤 C를 측정했다. 순서를 섞지 않았다.
- A 이후 개발 중간본 `ec747ab`도 15회 측정했다. Monitor 노드는 켜졌지만 launch가 관제에 구독 설정을 전달하지 않아 C로 볼 수 없으므로 이 비교에서 뺐다. 채점 결과만 `../raw/v3_scores/`에 남긴다.

## 2. 성공 횟수

| 조건 | 감지 | 정지 | 복구 |
|---|---|---|---|
| A | 3/15 | 0/12 | 0/15 |
| B | 15/15 | 12/12 | 15/15 |
| C | 15/15 | 12/12 | 15/15 |

정지는 `not_found`를 뺀 12회만 판정한다.

**판정기에 따라 값이 달라진다.** 위 표는 v3 기준이다. 기존 v2로는 A가 감지 3/15, 정지 3/12, 복구 3/15이고, B와 C가 감지 15/15, 정지 12/12, 복구 12/15다.

- v2는 A가 정지 거부를 알아채지 못한 `stop_cmd_fail` 3회도 성공으로 셌다. v3는 실패로 본다.
- v2는 길 막힘 뒤 관제가 스스로 IDLE이 된 B, C의 `nav_blocked` 3회를 복구 실패로 셌다. v3는 성공으로 본다.
- v3는 A와 중간본의 결과를 본 뒤에 만들었다. 두 결과를 함께 읽어야 한다.

## 3. B와 C의 시간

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

![B/C 지연 시간](../b_vs_c_latency.png)

## 4. 해석

- **감지와 정지:** 이 5종에서는 Monitor를 켜도 나아지지 않았다. 성공 횟수가 같고 평균 시간 차이는 0.02초 이내다. 관제도 같은 신호를 직접 감시한다.
- **복구:** C가 느렸다. 카메라는 B 4.20~4.21초, C 6.20~6.35초이고, 위치는 B 3.30~4.31초, C 5.30~6.20초다. Monitor의 안정화 시간(`recovery_stabilization_sec` 2.0초)이 관제의 안정화 시간에 더해진 것으로 추정하지만 따로 재지 않았다.
- **복구 시간의 해상도:** 측정 도구가 신호 복구 2초 뒤부터 약 1초 간격으로 재개를 요청하므로, 1초 안팎의 차이는 요청 시점의 영향을 받는다.
- **`stop_cmd_fail`의 정지 약 12초:** 도구가 12초를 관찰한 뒤 종료 명령을 보내는 구조에서 나온 값이다. 로봇의 제동 성능이 아니다.
- **Monitor의 추가 효과:** 이 비교에서는 확인되지 않았다. 관제가 직접 보지 않는 AMCL 공분산과 멈춘 영상·추론 시각을 Monitor가 감시하지만 단위 시험만 했다. 동적 시험 S16에서도 관제의 직접 감시가 같은 장애를 함께 잡았다.
- **켰을 때의 부담:** Monitor가 멈추면 약 6초 뒤(`health_timeout_sec`) 미션이 일시 중단된다. Monitor 강제 종료 시험에서 동작을 확인했다.

## 5. 원본

- A: `../raw/condition_a/` (시도별 JSON, v2 CSV, 실행 정보)
- B, C: `../raw/b_vs_c/`
- v3 채점: `../raw/v3_scores/`, `../raw/b_vs_c/*_v3.csv`
- 판정기: `../scripts/judge_v3.py`. 단위 시험 `test_judge_v3.py`의 7번은 저장소에 없는 로컬 원본을 읽으므로 그대로는 재현되지 않는다.
