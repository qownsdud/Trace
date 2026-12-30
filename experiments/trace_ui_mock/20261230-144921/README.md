# 이용객·직원 화면과 순찰 DB Mock 시험

- **실행 ID:** `20261230-144921` (한국 시각)
- **담당:** 파트 3 웹·DB
- **목적:** ROS와 로봇 없이 UserView, StaffView, Gateway, `trace_storage`가 함께 동작하는지 확인
- **기준:** 브랜치 `feat/ui-mock-integration`, 커밋 `f59161a`에 미커밋 변경을 더한 상태
- **환경:** Ubuntu 24.04.5 LTS, Python 3.12.3, Google Chrome 159.0.8154.58
- **조건:** `TRACE_FAKE_FAULT=1`, 가상 단계 간격 1초(API 단위테스트는 0.05초), 시험마다 새 임시 DB

## 결과

| 시험 | 결과 | 기록 |
| --- | --- | --- |
| 순찰·미해결 DB 단위테스트 | 13개 중 13개 통과 | [storage.log](storage.log) |
| Gateway API 단위테스트 | 26개 중 26개 통과 | [gateway.log](gateway.log) |
| Gateway 전체 흐름 | 통과 | [roundtrip.log](roundtrip.log) |
| 기존 검증 화면 | 통과 | [old_view.log](old_view.log) |
| 이용객·직원 화면 조작 | 통과 | [views.log](views.log), [화면](screenshots/) |

## 재현

```bash
cd ros2_ws/src/trace_ui && ./check_mock.sh
```

## 범위와 한계

로봇 위치, 순찰 기록, 후보, 장애는 모두 합성값이고 사진은 저장소의 물품 시험 사진입니다. 실제 Coordinator, 주행, 물품 탐지는 시험하지 않았습니다. 응답 시간은 측정하지 않았습니다. 임시 DB와 서버 로그는 공유하지 않았습니다.

`gateway.log`의 개인 PC 경로는 공개 전에 저장소 기준 상대 경로로 바꿨습니다.
