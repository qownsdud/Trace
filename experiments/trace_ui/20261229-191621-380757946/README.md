# 팀원 C · 파트 3 Mock Gateway 검증

고객 좌표 및 직원 사진 표시 변경 후 8건 통과. sqlite.log에서 초기 DB 무결성 확인. bind.log에 로컬 소켓 생성 EPERM을 기록했다. 앞선 첫 실행도 같은 바인딩 오류로 중단됐다.

실행 ID는 20261229-191621-380757946이다. 시각, Python 버전, 브랜치, 커밋과 미커밋 대상은 같은 폴더의 results.log에 기록했다.
개발 PC의 Linux 제한 환경에서 ros2_ws/src/trace_ui 경로를 사용했다. 코드와 로그는 로컬 미커밋 상태이며 외부 업로드하지 않았다.

목적은 실제 ROS 없이 모의 로봇 2대와 REST, WS, SQLite 간 흐름을 확인하는 것이다.
.venv/bin/python -m unittest -v test_gateway 실행 후 frontend의 각 js 파일에 node --check를 실행했다.
판정 기준은 모든 assert 성공 및 구문 오류 없음이다. 통신은 ASGI 인프로세스이며 각 테스트의 DB는 임시 파일이다.
공통 설정은 해당 커밋 trace_bringup/config 기준이다. 테스트에서 승인 필수 분기를 활성화하고 응답 제한을 0.2초로 줄여 2초 지연을 재현했다.
robot2 감지 및 경비, robot1 안내, 출발 확인 및 인계와 별도 robot1 통신 장애 및 복구를 검사한다.
거절 반경은 설정의 0.6 m를 사용한다. 모의 시간과 위치로 실물 성능을 판단하지 않는다.
브라우저 조작, 실제 네트워크, ROS 장비 시험은 미실시 상태다. 실행 방법과 수치 근거는 trace_ui/README.md를 참조한다.
