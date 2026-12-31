# 방문 구역 판정과 탐색 순서 Mock 시험

- **담당:** 파트 3 웹·DB
- **목적:** 지도에서 누른 좌표를 구역으로 바꾸고, 계산한 탐색 순서가 관제 요청과 직원 지도에 같게 나오는지 확인
- **기준:** 커밋 `aaa530c`에 이 기록과 함께 커밋한 변경을 더한 상태
- **조건:** `./check_mock.sh` 기본값. 구역 범위와 구역 D는 지도를 보고 정한 임시값, 벽 여유 0.2 m, 로봇 위치와 탐지는 합성값
- **결과:** 여섯 시험 모두 통과. A → B 방문 시 `(A, B, D, C)`, 예상 이동거리 15.9 m. [직원 화면](screenshots/2_staff_fault.png), [이용객 화면](screenshots/1_user_report.png)
- **ROS 2 Fake:** Jazzy의 `/ui/submit_request`에서도 배열 순서가 유지됨([ros_fake.log](ros_fake.log)). 실제 ROS 모드에는 임시 구역 D가 들어가지 않아 세 구역만 전달됨

실제 Coordinator의 로봇별 배정, `ExecuteRoute` 변환, Nav2 주행은 시험하지 않았습니다. 로그의 개인 PC 경로는 상대 경로로 바꿨습니다.
