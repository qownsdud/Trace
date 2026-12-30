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

## Mock으로 바로 실행하기

ROS와 로봇 없이 이용객·직원 화면을 확인합니다. 처음 한 번은 가상환경을 만들고 패키지를 받습니다.

```bash
cd ros2_ws/src/trace_ui
./run_mock.sh            # http://127.0.0.1:3105, 직원 화면은 /staff
./run_mock.sh --fault    # 탐색 중 가상 통신 장애를 한 번 발생시킴
./run_mock.sh --blocked  # 탐색과 안내 중 길 막힘을 한 번씩 발생시킴
./check_mock.sh          # 단위테스트, 전체 흐름, 브라우저 시험을 모두 실행
```

실행 데이터는 `runtime/logs/trace-ui-verification/`에 저장됩니다. 화면 조작 시험에는 Chrome 또는 Chromium이 필요합니다.

## 관리자 계정

직원 화면은 열거나 새로고침할 때마다 로그인해야 합니다. 계정은 로그인 팝업의 `회원가입`에서 인증코드를 넣어 만들거나, 서버 PC에서 아래 명령으로 추가합니다. 명령에서 비밀번호는 입력해도 화면에 보이지 않습니다.

```bash
python3 -m backend.accounts add 아이디     # 추가, 이미 있으면 비밀번호 변경
python3 -m backend.accounts list
python3 -m backend.accounts remove 아이디
```

- 계정 DB는 `runtime/logs/trace-ui-admin.sqlite3`이며 Git에 올라가지 않습니다. 위치는 `TRACE_ADMIN_DB`로 바꿀 수 있습니다. 비밀번호는 scrypt 해시로 저장합니다.
- 회원가입 인증코드는 `backend/accounts.py`의 `SIGNUP_CODE`에 고정되어 있습니다. 저장소를 볼 수 있으면 누구나 알 수 있으므로 외부 접속을 열기 전에 바꿔야 합니다. 이미 있는 아이디로는 가입할 수 없습니다.
- 로그인하면 받는 임시 표는 화면의 메모리에만 있고 12시간 뒤 만료됩니다. Gateway를 다시 켜도 다시 로그인합니다.
- 로그인하지 않으면 신고·관측·미해결 조회와 직원 제어는 `401`이고, WebSocket에는 로봇 위치·역할, 장애, 탐색 순서가 오지 않습니다. 이용객은 다시 찾기, 도착, 미발견 질문에 대한 답만 제어 주소로 보낼 수 있습니다.
- HTTPS와 비밀번호 반복 시도 제한이 없습니다. 다른 기기의 접속을 열기 전에 추가해야 합니다.

## 화면 설계

두 화면은 관제가 보낸 `MissionUiState`를 표시하고 명령을 전달하기만 합니다. 다음 단계를 스스로 정하지 않습니다.

| 관제 상태 | 이용객 화면 `/` | 직원 화면 `/staff` |
| --- | --- | --- |
| 대기 `FC-01` | 물건·구역·지도 지점·시각·대기 장소 입력 | 로봇 위치·역할, 순찰 관측, 미해결 요청, 최근 신고 |
| 탐색 `FC-04` | 접수번호, 상태 문구 | 같은 상태와 재개·중단·종료 버튼 |
| 후보 확인 `FC-06` | 사진과 `맞아요` / `아니요` | 상태 문구 |
| 안내 `FC-07` | `waiting_departure_confirm`일 때 `출발 확인`, 도착하면 `물건을 찾았어요`(`FINISH`) / `물건이 없어요`(`ABORT`) | 현장 관찰·안내 역할 |
| 미발견 `FC-08` | 연락처 팝업: `연락처 남기기` / `남기지 않고 마치기`(둘 다 `FINISH`) | 미해결 요청에 추가하고 연락처 표시, `종료` |
| 길 막힘 `FC-09` | 로봇이 돌아온 뒤 `다시 찾기`(`RESUME`) / `그만 찾기`(`ABORT`) | 상태 문구, `재개` / `중단` |
| 장애 `FC-09` | 정지 문구 | 로봇별 오류 코드, `재개` / `중단` |

- 다른 이용객이 요청 중이면 그 사람의 사진과 문구를 보여 주지 않습니다.
- 이용객 화면에는 로봇 위치를 표시하지 않습니다. 지도는 분실 지점을 고를 때만 씁니다.
- `처음 화면으로`를 눌러도 진행 중인 미션은 계속되며, `진행 중인 내 요청 보기`로 돌아올 수 있습니다. 새 신고는 이전 미션이 끝난 뒤 가능합니다.
- 이용객이 `물건을 찾았어요`를 누르거나 도착 후 직원이 `종료`하면 관측 DB에서 그 물품을 삭제하고 바로 새 신고를 받습니다. `물건이 없어요`는 물품 기록을 남기고 미해결 요청에 추가합니다.
- 연락처는 국가번호를 고르고 숫자만 입력하면 `-`가 붙습니다(한국, 미국·캐나다). `+`로 시작하는 국제번호를 붙여 넣어도 됩니다. 번호는 `contacts.sqlite3`에, 참조값과 만료 시각은 `report_contacts`에 저장합니다. 30일이 지난 번호는 Gateway가 다음에 신고 목록을 읽을 때 지웁니다. 보관 기간은 임시값이며 `backend/store.py`의 `CONTACT_DAYS`와 화면 문구를 함께 바꿔야 합니다.
- 도착 상태는 `안내를 완료했습니다.` 문구로 구분합니다. Gateway가 `outcome`으로 바꿔 보냅니다.
- 연결이 끊기면 버튼을 잠그고 다시 연결한 뒤 최신 상태를 받습니다.
- 길 막힘은 상태 문구의 `다시 찾아보시겠습니까?`로 구분합니다. `MissionUiState`에 `ERR_PATH_BLOCKED`를 담을 필드가 없기 때문입니다. Gateway가 이를 `can_retry`로 바꿔 보내며, 문구가 다르면 이용객 버튼은 나오지 않고 직원만 재개할 수 있습니다.
- 가상 관제는 가방·지갑·노트북·텀블러만 찾습니다. DB에 있는 물품을 먼저 보여 주고, 다른 물건은 미발견으로 끝납니다.
- 화면 문구는 한국어만 지원합니다. `trace-demo`의 6개 언어와 직원 습득물 등록은 저장·API 합의가 필요해 옮기지 않았습니다.

### 방문 구역과 탐색 순서

1. 지도에서 누른 좌표를 [`config/zone_areas.yaml`](config/zone_areas.yaml)의 범위로 구역에 넣습니다. 체크한 구역과 합쳐 처음 고른 순서를 방문 순서로 봅니다.
2. 방문한 구역을 그 순서대로 먼저 둡니다. 나머지 구역은 가능한 순서를 모두 비교해 이동거리가 가장 짧은 것을 뒤에 붙입니다. 거리는 `map.pgm`에서 벽과 0.2 m 이상 떨어진 길로 잽니다([`backend/route.py`](backend/route.py)).
3. 전체 순서를 `/ui/submit_request`의 `selected_zones`에 담아 보냅니다. **배열 순서가 탐색 순서**이며 IDL은 바꾸지 않았습니다. 관제가 이 순서로 `ExecuteRoute`의 `waypoints`와 `zone_ids`를 만들고 두 로봇에 나눕니다.
4. 같은 순서를 `WS /ws/status`의 `route`로 보내 직원 지도에 `(A, B, D, C)`와 번호, 예상 경로로 표시합니다.

구역 범위와 구역 D는 지도 그림을 보고 정한 임시값입니다. D는 `zones.yaml`에 없어서 Mock에서만 쓰며, 파트 1이 `zones.yaml`에 넣으면 실제 모드에도 적용됩니다. `zones.yaml`의 구역에 `area`를 넣으면 그 값을 먼저 씁니다.

### REST / WebSocket

| 주소 | 용도 | 연결 대상 |
| --- | --- | --- |
| `GET /api/zones`, `GET /api/map` | 구역·지도 | `zones.yaml`, `map.yaml` |
| `POST /api/missions` | 신고 | `/ui/submit_request` |
| `POST /api/candidates/{id}/decision` | 후보 응답 | `/ui/confirm_candidate` |
| `POST /api/missions/{id}/departure` | 출발 확인 | `/ui/confirm_departure` |
| `POST /api/missions/{id}/control` | 재개·중단·종료 | `/ui/control_mission` |
| `POST /api/missions/{id}/contact` | 미발견 이용객 연락처 | Gateway 신고 DB |
| `POST /api/login` | 직원 로그인 | 관리자 계정 DB |
| `POST /api/signup` | 인증코드로 직원 가입 | 관리자 계정 DB |
| `GET /api/reports` | 신고 조회 (직원) | Gateway 신고 DB |
| `GET /api/observations?words=&zone_id=` | 순찰 관측 조회 (직원) | [`trace_storage`](../trace_storage/README.md) 읽기 전용 |
| `GET /api/unresolved` | 미해결 요청 조회 (직원) | `trace_storage` 읽기 전용 |
| `WS /ws/status` | 상태 수신 | `/mission/ui_state`, `/system/health_status` |

실제 연동 때는 Coordinator가 쓰는 DB 경로를 `TRACE_PATROL_DB`로 Gateway에 전달합니다. 관측·미해결 조회 주소와 미발견을 `FC-08`로 표시하는 방식은 새로 정한 것이라 팀 확인이 필요합니다.

## Gateway 독립 검증

이 브랜치의 검증 화면은 관제 담당 C의 REST·WebSocket·SQLite 연결을 확인하는 용도입니다. `webUI` 브랜치의 스키마와 분류 사전을 초기 데이터로 사용합니다. 신고와 관제가 발급한 미션 ID를 검증 DB에 기록하며, 미션 상태는 `MissionUiState`를 표시합니다.

`ros2_ws/src/trace_ui`에서 Python 3.11 이상의 프로젝트 가상환경으로 실행합니다.

```bash
python3 -m pip install -r backend/requirements.txt
ROS_MODE=mock TRACE_FAKE_FAULT=1 python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3105
```

같은 PC의 브라우저에서 `http://127.0.0.1:3105/verify`를 엽니다. 고객 화면에서 구역 선택과 탐색 요청, 직원 화면에서 상태와 재개·중단·종료를 확인합니다. `TRACE_FAKE_FAULT=1`을 사용하면 탐색 중 가상 장애와 복구가 한 번 발생하고 직원의 재개 명령을 기다립니다. 검증 DB와 후보 사진은 기본적으로 `runtime/logs/trace-ui-verification/`에 저장됩니다. `TRACE_UI_DATA`로 별도의 테스트 경로를 지정할 수 있습니다.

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
# 시험 계정이 필요하다. 시험용 TRACE_ADMIN_DB를 서버와 같게 정하고 추가한다.
echo test-pw | python3 -m backend.accounts add tester
python3 test/verify_gateway.py http://127.0.0.1:3105 --transport mock --fault
python3 test/verify_gateway.py http://127.0.0.1:3106 --transport real --fault
python3 test/verify_browser.py http://127.0.0.1:3105 --fault
```

이 검증에서 사용하는 두 로봇의 좌표와 시나리오 시간은 합성값입니다. 실제 AMR 주행, 비전 탐지, 팀 Coordinator의 구역 배정·미션 전이 정책은 해당 노드의 통합 시험에서 검증합니다.
