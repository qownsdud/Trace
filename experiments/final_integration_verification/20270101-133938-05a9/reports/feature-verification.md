# 관제 01~09 기능 검증 추적표

- 대상 코드: `55f5df6` (`integration/eunjeong-trace-robustness`)
- 판정 범위: **단위 시험 + FAKE 통합 시험**. 실물 로봇 통과가 아니다.
- 구현 파일: `ros2_ws/src/trace_coordinator/trace_coordinator/coordinator_node.py`. 시험 파일은 `ros2_ws/src/trace_coordinator/test/`.
- 동적 시험: `../scripts/run_dynamic_s01_s17.py`, `../scripts/run_dynamic_extra.py` (결과 `../raw/logs/`). 시나리오별 확인 범위는 [통합 시험 보고서](system-integration.md)를 본다.

| 관제 | 기능 | 주요 함수 | 단위·통합 시험 | 동적 시나리오 |
|---|---|---|---|---|
| 01 | 정지 확인 뒤 IDLE·픽업 | `_begin_stop_locked`, `_on_stop_reply`, `_expire_stop_locked`, `_complete_stop_locked` | `test_stop_confirmation.py`, `test_route_terminal.py` | S02, S07 |
| 02 | 후보 구역 판정 | `_on_detection`, `detection_zone.resolve_detection_zone` | `test_detection_zone.py` | S02, S04 |
| 03 | 길 막힘·주행 실패 처리 | 경로 결과 콜백, `_srv_control_mission` | `test_route_terminal.py` | S06, S17-D(API 종료만) |
| 04 | 신고 전 준비 확인 | `_ready_signal_issues_locked`, `_ready_server_issues`, `_check_ready_locked` | `test_readiness.py` | S01, Hybrid 안전 거절 |
| 05 | 장애 정지와 재개 | `_evaluate_faults_locked`, `_pause_for_fault_locked`, `_resume_from_fault_locked` | `test_fault_recovery.py`, `test_fault_injection_integration.py` | S08, S09, S15, S16, S17-B |
| 06 | 미발견·확대 탐색 | `_check_search_complete_locked`, `_expand_search_locked` | `test_expanded_search*.py` | S03, S04, S05 |
| 07 | 도크 앞 순차 복귀와 선점 | `_start_return_locked`, `_check_return_locked`, `_begin_handover_stop_locked` | `test_return_dock*.py` | S06, S11, S12 |
| 08 | 과거 기록 현장 재확인 | `_plan_spot_check_locked`, `_start_spot_check_locked`, `_fallback_to_search_locked` | `test_spot_verify*.py` | S10 (성공 A, 폴백 B) |
| 09 | 정기 순찰과 신고 선점 | `_patrol_tick_locked`, `_stop_patrol_locked`, `_record_patrol_detection_locked` | `test_periodic_patrol*.py` | S13, S14 |
| Monitor | heartbeat 단절·오래된 캐시 방어 | `_monitor_stale_locked`, `_on_system_health` | `test_fault_recovery.py`, `trace_monitor/test` | S16(관제 직접 감시와 동시 감지), Monitor 강제 종료 |

## 이번에 고친 결함 (`55f5df6`)

- 증상: `test_rejected_source_record_is_kept` 실패(272 passed, 1 failed).
- 원인: `09f0024`가 추가한 0.6 m 거절 반경 가드가, 현장 재확인에서 거절한 좌표까지 일반 탐색 후보를 막았다.
- 수정: 재확인 거절 좌표는 관제 가드에서만 뺀다. 비전에 보내는 `rejected_points`에는 그대로 남는다.
- 근거: 재확인의 늦은 중복은 `mode` 검사가 이미 버린다.
- 시험은 지우거나 완화하지 않았다. 반경 억제 시험과 기존 재확인 시험이 모두 통과한다.
- 남는 제한: 재확인에서 거절한 좌표를 일반 탐색에서 억제하는 책임은 비전에만 있다.

## 확인하지 않은 것

- Monitor만 감시하는 항목(AMCL 공분산, 멈춘 영상·추론 시각)의 통합 동작. 단위 시험만 했다.
- 실물 로봇의 정지·복귀·주행, 실제 비전 추론(`torch`/`ultralytics` 미설치).
- `NAV-F05`(좌표 보정), `ADR-04`(직원 승인)는 구현되어 있지 않다.
