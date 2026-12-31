# 길 막힘 뒤 다시 찾기·그만 찾기 Mock 시험

- **실행 ID:** `20261230-151205` (한국 시각, 기록 저장 시점)
- **담당:** 파트 3 웹·DB
- **목적:** 길이 막혀 로봇이 돌아왔을 때 이용객이 재탐색 여부를 정할 수 있는지 확인
- **기준:** 브랜치 `feat/ui-mock-integration`, 커밋 `e804223`에 이 기록과 함께 커밋한 변경을 더한 상태
- **설계 근거:** `docs/fault-dock-return-and-monitor-opt` 브랜치의 `04_detailed_design.md` Phase 4 (main 병합 전)
- **조건:** 길 막힘 시험은 `TRACE_FAKE_BLOCKED=1`, 가상 단계 간격 1초(API 단위테스트는 0.05초)

## 결과

| 시험 | 결과 | 기록 |
| --- | --- | --- |
| 다시 찾기·그만 찾기 화면 | 통과 | [retry.log](retry.log), [화면](screenshots/8_user_retry.png) |
| 순찰·미해결 DB 단위테스트 | 13개 중 13개 통과 | [storage.log](storage.log) |
| Gateway API 단위테스트 | 29개 중 29개 통과 | [gateway.log](gateway.log) |
| 기존 전체 흐름·화면 | 통과 | [roundtrip.log](roundtrip.log), [old_view.log](old_view.log), [views.log](views.log) |
| ROS2 Fake: 길 막힘 → 재개 → 후보 수신 | 통과 | 화면 출력만 확인, 로그 파일은 남기지 않음 |

재현: `cd ros2_ws/src/trace_ui && ./check_mock.sh`

로봇 위치와 길 막힘은 합성값입니다. 실제 주행, 도크 복귀, Coordinator는 시험하지 않았습니다. 로그의 개인 PC 경로는 상대 경로로 바꿨습니다.
