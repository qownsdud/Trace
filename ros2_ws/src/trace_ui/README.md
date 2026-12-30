# `trace_ui`

- **담당 파트:** 파트 3 (3명)
  - `backend/`: `/trace_gateway_node` (`MOD-01` Stateless REST/WS ↔ ROS 2 브리지 & 스냅샷 정적 서빙)
  - `frontend/`: `UserView`(이용객 화면), `StaffView`(직원 관제·오류·승인 확장 화면)
- **웹 엔드포인트 계약:** `GET /api/zones`, `POST /api/prompts/normalize`, `POST /api/missions`, `POST /api/candidates/{id}/decision`, `POST /api/missions/{id}/departure`, `POST /api/missions/{id}/control`, `GET /snapshots/{mission_id}/{filename}`, `WS /ws/status`
- **담당자 자율 영역:**
  - 백엔드: FastAPI / aiohttp 등 웹 서버 프레임워크, 정적 서빙 구성
  - 프론트엔드: React / Vue / Vanilla 등 프레임워크, 상태 관리, 디자인 시스템 (Mock JSON으로 ROS 없이 병렬 개발 가능)
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md#6-2-웹-게이트웨이-rest--websocket-엔드포인트-명세)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)

## Gateway 독립 검증

이 브랜치의 검증 화면은 관제 담당 C의 REST·WebSocket·SQLite 연결을 확인하는 용도입니다. `webUI` 브랜치의 스키마와 분류 사전을 초기 데이터로 사용합니다. 신고와 관제가 발급한 미션 ID를 검증 DB에 기록하며, 미션 상태는 `MissionUiState`를 표시합니다.

`ros2_ws/src/trace_ui`에서 Python 3.11 이상의 프로젝트 가상환경으로 실행합니다.

```bash
python3 -m pip install -r backend/requirements.txt
ROS_MODE=mock TRACE_FAKE_FAULT=1 python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3105
```

같은 PC의 브라우저에서 `http://127.0.0.1:3105`를 엽니다. 고객 화면에서 구역 선택과 탐색 요청, 직원 화면에서 상태와 재개·중단·종료를 확인합니다. `TRACE_FAKE_FAULT=1`을 사용하면 탐색 중 가상 장애와 복구가 한 번 발생하고 직원의 재개 명령을 기다립니다. 검증 DB와 후보 사진은 기본적으로 `runtime/logs/trace-ui-verification/`에 저장됩니다. `TRACE_UI_DATA`로 별도의 테스트 경로를 지정할 수 있습니다.

## ROS2 Fake 연동

Jazzy를 불러온 후 `ros2_ws`에서 `colcon build --packages-select trace_interfaces`를 실행합니다. 두 터미널에서 같은 빌드의 `install/setup.bash`를 불러오고 `ros2_ws/src/trace_ui`로 이동합니다. Fake 테스트에는 실물 시험과 별도의 ROS 도메인과 Discovery 설정을 사용합니다.

```bash
# 터미널 1 · 같은 도메인에 가상 관제와 Monitor 발행
python3 -m backend.fake_ros --fault

# 터미널 2 · 같은 도메인의 실제 ROS 토픽과 서비스에 연결
ROS_MODE=real python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3106
```

두 모드 모두 REST 명령에 대한 응답을 보여주고, 화면 전환은 WebSocket에서 받은 관제 상태를 표시합니다. `MissionUiState`의 후보 JPEG는 검증 폴더에 저장하고 브라우저에는 스냅샷 URL을 보냅니다. `/api/map`은 정적 지도 메타데이터를 제공하고 `/api/reports`는 검증 DB를 조회합니다. 물품 확인 불가와 미발견·안내 완료를 구분하는 정식 상태 필드는 팀 인터페이스 합의 대상입니다.

## 재현 시험

활성 미션을 비운 테스트 인스턴스에서 실행합니다. API 스크립트에는 `httpx`, 브라우저 스크립트에는 `playwright`와 Chromium이 추가로 필요합니다.

```bash
python3 test/verify_gateway.py http://127.0.0.1:3105 --transport mock --fault
python3 test/verify_gateway.py http://127.0.0.1:3106 --transport real --fault
python3 test/verify_browser.py http://127.0.0.1:3105 --fault
```

이 검증에서 사용하는 두 로봇의 좌표와 시나리오 시간은 합성값입니다. 실제 AMR 주행, 비전 탐지, 팀 Coordinator의 구역 배정·미션 전이 정책은 해당 노드의 통합 시험에서 검증합니다.
