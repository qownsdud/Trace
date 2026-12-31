# trace_ui_roles

- 실행 ID: 20261231-004248-09dd
- 시험 ID / 기준 버전: UIG-F07 / v0.2
- 구분: 예비 시험. 기능 동작만 확인
- 담당 파트 / 담당자: ui_gateway / LeoJang0
- 시험 종류 / 실행 환경: UT / fake
- 폴더 생성 시각: 2026-12-31T00:42:48+09:00
- 실제 시험 시각: 폴더 생성 직전
- Git: feat/ui-mock-integration / 1a8759fcf2bee831f021347872622f91dbc627c7 / 이 기록과 함께 커밋한 변경을 더한 상태

## 목적과 조건
- 목적: 공항 직원 화면(`/staff`)과 로봇 유지보수 관리자 화면(`/admin`)을 나눈 뒤 서로의 기능이 막히고 전체 흐름이 그대로 동작하는지 확인
- 시험 조건: 개발용 노트북 1대, ROS 2 Jazzy, Chrome, 임시 DB, 시험용 계정·인증코드·전화번호. 로봇 위치와 탐지는 가상 값

## 실행 방법
`ros2_ws/src/trace_ui/check_mock.sh`, ROS 시험은 `fake_ros.py`와 `test/verify_gateway.py --transport real`

## 결과
| 확인한 것 | 결과 | 기록 |
|---|---|---|
| Gateway 83개, 순찰·미해결 DB 14개 단위테스트 | 통과 | `gateway.log`, `storage.log` |
| 직원은 로봇 정보·제어 불가, 관리자는 신고·연락처·습득물 불가 (서버에서 `403`) | 통과 | `gateway.log` |
| 브라우저에서 세 화면 분리, 상대 역할의 계정·인증코드 거절, 직원의 요청 마치기 | 통과 | `views.log`, `retry.log` |
| 실제 ROS 메시지 왕복(전체 흐름, 길 막힘 4회) | 통과 | `ros_*_verify.log` |

- 화면: [직원](screenshots/17_staff_ending.png), [관리자](screenshots/2_admin_fault.png)

## 문제와 다음 조치
첫 ROS 시험에서 신고 ID 수가 달랐는데, 이전 시험의 임시 DB가 남아 있던 탓이었습니다. 비운 뒤 다시 실행해 6건 모두 일치했습니다.

## 원본 데이터
- 파일: 이 폴더의 `*.log`, `screenshots/`. 개인 PC 경로는 상대 경로로 바꿨습니다.
- 공유 상태: Git 포함

## 확인하지 못한 것
실제 Coordinator, 로봇 주행, 물품 탐지, 여러 PC 사이 통신
