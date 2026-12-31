# trace_ui_contract

- 실행 ID: 20261231-003218-8a80
- 시험 ID / 기준 버전: UIG-F07(결과 화면·전화번호), UIG-F08(물품 미확인 알림) 관련 / v0.2
- 구분: 예비 시험. 합격 기준 합의 전이며 기능 동작만 확인
- 담당 파트 / 담당자: ui_gateway / LeoJang0
- 시험 종류 / 실행 환경: UT / fake
- 폴더 생성 시각: 2026-12-31T00:32:18+09:00
- 실제 시험 시각: 2026-12-31 00:32~00:34
- Git: feat/ui-mock-integration / e6b0ba890f89af0c315019f62c1611115f65d68e / 이 기록과 함께 커밋한 변경을 더한 상태

## 목적과 조건
- 목적: 화면과 Gateway가 main에 확정된 `MissionUiState`, `SubmitLostItem`(#16) 기준으로 동작하는지 확인
- 장비·소프트웨어: 개발용 노트북 1대, ROS 2 Jazzy, Chrome
- 설정값: 가상 관제 단계 간격 1초, 임시 DB, 시험용 계정·인증코드·전화번호
- 시험 조건: 로봇 위치, 탐지, 길 막힘은 모두 가상 값. ROS 시험은 같은 PC 안에서 별도 도메인 두 개로 실행

## 실행 방법
```bash
cd ros2_ws/src/trace_ui
./check_mock.sh
# ROS 시험: trace_interfaces를 빌드하고 불러온 터미널에서 Gateway는 ROS_MODE=real로 실행
python3 -m backend.fake_ros --fault --guard
python3 test/verify_gateway.py http://127.0.0.1:3201 --transport real --fault --guard
python3 -m backend.fake_ros --blocked 4
python3 test/verify_gateway.py http://127.0.0.1:3202 --transport real --blocked
```

## 결과
| 확인한 것 | 결과 | 기록 |
|---|---|---|
| 순찰·미해결 DB 단위테스트 | 14개 통과 | `storage.log` |
| Gateway 단위테스트 | 75개 통과 | `gateway.log` |
| Mock 전체 흐름, 길 막힘 4회 | 통과 | `roundtrip.log`, `blocked.log` |
| 브라우저: 기존 화면, 이용객·직원 화면, 길 막힘·알림 | 통과 | `old_view.log`, `views.log`, `retry.log` |
| 실제 ROS 메시지: `mission_result`, `guard_missing`, `blocked_retry_count` 수신 | 통과 | `ros_*_verify.log` |
| 실제 ROS 메시지: `report_id`가 DB에 저장한 값과 일치 | 6건 모두 일치 | `ros_*_fake.log` |

- 요약: 안내 문구를 바꾸거나 비워도 화면 구분이 같았고, 세 번 다시 찾은 뒤 네 번째 길 막힘에서 연락처를 저장했습니다.
- 화면: [다시 찾기](screenshots/8_user_retry.png), [횟수 초과](screenshots/15_user_retry_limit.png), [물건 확인 불가](screenshots/16_user_guard.png), [유실물 현황](screenshots/14_staff_items.png)

## 문제와 다음 조치
- 앞선 실행에서 미션이 끝난 뒤 저장한 연락처가 직원 목록에 바로 나오지 않는 문제를 찾아 고쳤습니다.
- 중단 원인 구분과 다시 찾기 횟수 기준은 임시 처리이며 관제 담당과 합의가 필요합니다.

## 원본 데이터
- 파일: 이 폴더의 `*.log`, `screenshots/`. 로그의 개인 PC 경로는 상대 경로로 바꿨습니다.
- 공유 상태: Git 포함

## 확인하지 못한 것
실제 Coordinator, 로봇 주행과 도크 복귀, 물품 탐지, 관제 PC와 다른 PC 사이의 통신
