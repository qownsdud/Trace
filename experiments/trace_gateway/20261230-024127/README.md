# TRACE Gateway 독립 검증과 Fake DDS 연동

실행 ID `20261230-024127`은 Cloud 실행 환경의 UTC 시계를 기준으로 붙였습니다. 담당 범위는 관제 팀원 C의 Gateway·UserView·StaffView 및 신고 저장·조회 연결입니다. 기준 브랜치는 `test/trace-mock-verification`이며, 검증 대상 구현 커밋은 `43b6604`입니다. 기준 공통 ROS 계약과 지도는 `main`의 `646bc0a`를 사용했습니다.

## 실행 환경 및 조건

- 독립 Mock은 Debian 13 Cloud 작업공간의 Python 3.12.14에서 포트 `3105`로 실행했습니다.
- ROS2 Fake 연동은 `ros:jazzy-ros-core` 이미지 digest `sha256:885b17f20c86b1217a9d4f4caee65069828fa0141d8d64e1bb3b85fa8af61765`에서 `trace_interfaces`를 빌드하고 포트 `3106`에서 실행했습니다. 빌드 로그에 기록된 패키지 빌드 시간은 1분 43초입니다.
- ROS 도메인 `66`의 동일 격리 컨테이너에서 Fast DDS Discovery Server와 웹 Gateway, 가상 Coordinator·Monitor를 실행했습니다. Discovery Server는 컨테이너 루프백의 UDP 11811을 사용했습니다.
- 두 모드에서 예시 지도, 합성 로봇 위치와 장애·복구, 저장소의 예시 후보 이미지, 독립된 SQLite 검증 DB를 사용했습니다. 실제 로봇·센서와 팀 Coordinator 정책의 실행 결과는 이 시험에 포함되지 않습니다.

## 검증 결과

| 시험 | 판정 기준 | 결과와 증거 |
| --- | --- | --- |
| 독립 Mock API | 잘못된 구역·후보 ID와 중복 후보 응답을 거르고, 신고가 SQLite에 남으며, 재연결 첫 응답이 현재 후보를 포함 | 통과. [Mock API 로그](mock-api.log) |
| DDS API | 같은 검증이 ROS의 네 서비스와 두 상태 토픽을 경유해 통과하며, 복구 전 재개를 거부하고 복구 뒤 직원 요청으로 재개 | 통과. [DDS API 로그](dds-api.log) |
| DDS 서비스 타임아웃 | 가상 노드를 실행하기 전 `POST /api/missions`가 504를 반환하며, 접수된 신고는 미션 미연결 상태로 조회 가능 | 통과. [요청 타임아웃 로그](dds-timeout.log) |
| Chromium 고객·직원 화면 | 별도 화면에서 지도점 선택·후보 사진·직원 재개·고객 출발 확인 및 종료 전파가 동작하며 390px에서 가로 넘침 없음 | 두 모드 통과. [Mock 브라우저 로그](mock-browser.log) · [DDS 브라우저 로그](dds-browser.log) |

초기 `ros:jazzy-ros-base` 방식은 컨테이너 파일시스템 용량 부족으로 실행되지 않았습니다. 이 시험에서 생성한 이미지와 빌드 캐시를 정리한 후 `ros:jazzy-ros-core` 컨테이너에 빌드 도구만 설치해 재실행했습니다. Discovery 명령 인자는 컨테이너에 설치된 CLI 도움말에 따라 `fastdds discovery -i 0 -l 127.0.0.1 -p 11811`로 수정했습니다. [Discovery 기동 로그](discovery.log)

## 재현

[Gateway README](../../../ros2_ws/src/trace_ui/README.md)의 실행 명령을 사용합니다. Fake 노드는 `--fault`를 지정했고, 독립 검증에는 `TRACE_FAKE_FAULT=1`을 적용했습니다. 두 모드에서 `test/verify_gateway.py`와 `test/verify_browser.py`를 실행했습니다. 실행 당시의 [독립 Mock 화면](mock-userview.png)과 [DDS 화면](dds-userview.png)을 함께 보관합니다. 검증 DB와 중간 빌드 출력은 실행 작업공간에 보관했습니다.
