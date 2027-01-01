# `trace_ui`

- **담당 파트:** 파트 3 (3명)
  - `backend/`: `/trace_gateway_node` (`MOD-01` Stateless REST/WS ↔ ROS 2 브리지 & 스냅샷 정적 서빙)
  - `frontend/`: `UserView`(이용객 화면), `StaffView`(공항 직원 화면), `AdminView`(로봇 유지보수 관리자 화면)
- **웹 엔드포인트 계약:** `GET /api/zones`, `POST /api/prompts/normalize`, `POST /api/missions`, `POST /api/candidates/{id}/decision`, `POST /api/missions/{id}/departure`, `POST /api/missions/{id}/control`, `GET /snapshots/{mission_id}/{filename}`, `WS /ws/status`
- **담당자 자율 영역:**
  - 백엔드: FastAPI / aiohttp 등 웹 서버 프레임워크, 정적 서빙 구성
  - 프론트엔드: React / Vue / Vanilla 등 프레임워크, 상태 관리, 디자인 시스템 (Mock JSON으로 ROS 없이 병렬 개발 가능)
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md#6-2-웹-게이트웨이-rest--websocket-엔드포인트-명세)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)

## Mock으로 바로 실행하기

ROS와 로봇 없이 이용객·직원·관리자 화면을 확인합니다. 처음 한 번은 가상환경을 만들고 패키지를 받습니다.

```bash
cd ros2_ws/src/trace_ui
./run_mock.sh            # http://127.0.0.1:3105, 직원은 /staff, 관리자는 /admin
./run_mock.sh --fault    # 탐색 중 가상 통신 장애를 한 번 발생시킴
./run_mock.sh --blocked  # 첫 신고에서 길이 막힘. --blocked=4면 다시 찾기 제한까지 확인
./run_mock.sh --guard    # 안내 로봇이 오는 동안 물건 확인 불가 알림을 켰다가 끔
./check_mock.sh          # 단위테스트, 전체 흐름, 브라우저 시험을 모두 실행
```

실행 데이터는 `runtime/logs/trace-ui-verification/`에 저장됩니다. 화면 조작 시험에는 Chrome 또는 Chromium이 필요합니다.

## 직원·관리자 계정

| 역할 | 화면 | 사용하는 사람 | 할 수 있는 일 |
| --- | --- | --- | --- |
| 직원 `staff` | `/staff` | 공항 직원 | 습득물 등록, 유실물 현황, 미해결 요청·신고·연락처, 답 없이 끝난 요청 마치기 |
| 관리자 `admin` | `/admin` | 로봇 유지보수 담당자 | 로봇별 임무·구역·경로·카메라·장애, 탐색 순서, 재개·중단·종료, 순찰 관측 기록 |

두 화면 모두 열거나 새로고침할 때마다 로그인해야 합니다. 계정은 역할마다 따로이며 상대 화면에는 로그인할 수 없습니다. 로그인 팝업의 `회원가입`에서 역할별 인증코드를 넣어 만들거나, 서버 PC에서 아래 명령으로 추가합니다. 비밀번호는 입력해도 화면에 보이지 않습니다.

```bash
python3 -m backend.accounts add 아이디 --role staff    # 추가, 이미 있으면 비밀번호 변경
python3 -m backend.accounts add 아이디 --role admin
python3 -m backend.accounts list
python3 -m backend.accounts code --role staff          # 인증코드를 잊어버렸을 때 새로 정하기
python3 -m backend.accounts remove 아이디 --role staff
```

- 계정 DB는 `runtime/logs/trace-ui-admin.sqlite3`이며 Git에 올라가지 않습니다. 위치는 `TRACE_ADMIN_DB`로 바꿀 수 있습니다. 비밀번호는 scrypt 해시로 저장합니다. 역할을 나누기 전에 만든 계정은 서버를 켤 때 관리자 계정으로 바뀝니다.
- 회원가입 인증코드는 관리자 화면의 `회원가입 인증코드`에서 직원용과 관리자용을 따로 바꿉니다. **현재 코드를 맞게 넣어야** 바뀌고, 틀리면 바꿀 수 없다는 팝업이 나옵니다. 아직 정한 코드가 없으면 현재 코드 칸은 잠겨 있고, 처음 한 번은 새 코드만 정합니다. 6자 이상이고 두 코드는 서로 달라야 합니다. 바로 적용되며 서버를 다시 켜도 남습니다. 이미 만든 계정에는 영향이 없습니다.
- 바꾼 코드는 계정 DB의 `signup_codes`에 해시로만 저장합니다. 원문을 볼 수 없으니 잊어버리면 서버 PC에서 위의 `code` 명령으로 새로 정합니다. 계정 DB는 PC마다 따로입니다.
- 화면에서 바꾼 적이 없으면 서버를 켤 때의 환경변수 `TRACE_SIGNUP_CODE`(직원), `TRACE_ADMIN_SIGNUP_CODE`(관리자)를 씁니다. 둘 다 없으면 그 역할의 회원가입을 막습니다. 첫 관리자 계정은 위 명령으로 만듭니다. 값은 커밋하지 않습니다. 예전에 코드에 있던 값은 Git 기록에 남아 있으므로 다시 쓰면 안 됩니다.
- 로그인하면 받는 임시 표는 화면의 메모리에만 있고 12시간 뒤 만료됩니다. Gateway를 다시 켜도 다시 로그인합니다.
- 권한은 서버에서도 확인합니다. 로그인하지 않으면 `401`, 다른 역할이면 `403`입니다. WebSocket은 로봇 위치·역할, 장애, 탐색 순서를 관리자에게만 보냅니다.
- 이용객은 도착, 미발견 질문에 대한 답만 제어 주소로 보낼 수 있습니다. 이용객이 답하지 않고 떠나면 직원이 `FINISH`로 마칠 수 있습니다. `RESUME`과 진행 중인 미션의 `ABORT`는 관리자만 보낼 수 있습니다.
- HTTPS와 비밀번호 반복 시도 제한이 없습니다. 다른 기기의 접속을 열기 전에 추가해야 합니다.

## 화면 설계

세 화면은 관제가 보낸 `MissionUiState`를 표시하고 명령을 전달하기만 합니다. 다음 단계를 스스로 정하지 않습니다.

| 관제 상태 | 이용객 화면 `/` | 직원 화면 `/staff` | 관리자 화면 `/admin` |
| --- | --- | --- | --- |
| 대기 `FC-01` | 물건·구역·지도 지점·시각·대기 장소 입력 | 유실물 현황, 습득물 등록, 미해결 요청, 최근 신고 | 로봇 위치·역할, 순찰 관측 기록 |
| 탐색 `FC-04` | 접수번호, 상태 문구 | `진행 중`, 상태 문구 | 탐색 순서와 예상 경로, `중단` |
| 후보 확인 `FC-06` | 사진과 `맞아요` / `아니요` | 상태 문구 | 상태 문구, `중단` |
| 안내 `FC-07` | `waiting_departure_confirm`일 때 `출발 확인`, `guard_missing`이면 물건 확인 불가 알림, 도착(`mission_result=1`)하면 `물건을 찾았어요`(`FINISH`) / `물건이 없어요`(`ABORT` 후 `FINISH`) | 도착하면 `요청 마치기` | 현장 관찰·안내 역할, 물건 확인 불가 알림 |
| 미발견 `mission_result=2` | 연락처 팝업: `연락처 남기기` / `남기지 않고 마치기`(둘 다 `FINISH`) | 미해결 요청에 추가하고 연락처 표시, `요청 마치기` | `종료` |
| 길 막힘 `mission_result=3` | 로봇이 돌아온 뒤 `다시 찾기`(같은 내용으로 `POST /api/missions`) / `그만 찾기`(명령 없이 처음 화면). 3번을 넘으면 연락처 팝업과 직원 문의 안내 | 상태 문구, 연락처 표시 | 상태 문구. 관제가 자동으로 대기로 돌아가므로 버튼 비활성 |
| 관리자 중단 `mission_result=3` | `요청이 종료되었습니다.` | 미해결 요청에 추가 | `종료` |
| 장애 `FC-09` | 정지 문구 | `로봇 점검 중` | 로봇별 오류 코드, `재개` / `중단` / `종료`. `SystemHealth`가 없으면 `정보 없음` |

- 다른 이용객이 요청 중이면 그 사람의 사진과 문구를 보여 주지 않습니다.
- 이용객 화면에는 로봇 위치를 표시하지 않습니다. 지도는 분실 지점을 고를 때만 씁니다.
- `처음 화면으로`를 눌러도 진행 중인 미션은 계속되며, `진행 중인 내 요청 보기`로 돌아올 수 있습니다. 새 신고는 이전 미션이 끝난 뒤 가능합니다.
- 이용객이 `물건을 찾았어요`를 누르거나 답 없이 떠나 직원이나 관리자가 끝내면 관측 DB에서 그 물품을 삭제하고 바로 새 신고를 받습니다. `물건이 없어요`는 물품 기록을 남기고 미해결 요청에 추가합니다.
- 연락처는 국가번호를 고르고 숫자만 입력하면 `-`가 붙습니다(한국, 미국·캐나다). `+`로 시작하는 국제번호를 붙여 넣어도 됩니다. 번호는 `contacts.sqlite3`에, 참조값과 만료 시각은 `report_contacts`에 저장합니다. 30일이 지난 번호는 Gateway가 다음에 신고 목록을 읽을 때 지웁니다. 보관 기간은 임시값이며 `backend/store.py`의 `CONTACT_DAYS`와 화면 문구를 함께 바꿔야 합니다.
- 결과 화면은 `mission_result`로만 구분합니다. `status_message`는 보여 주기만 하므로 문구가 바뀌어도 동작이 같습니다.
- 연결이 끊기면 버튼을 잠그고 다시 연결한 뒤 최신 상태를 받습니다.
- Gateway는 끝난 미션의 결과를 미션 ID별로 최근 20건까지 기억해 `/ws/status`의 `result`로 보냅니다. 관제가 대기로 돌아가며 값을 비워도 화면이 결과를 놓치지 않습니다. 단, 결과가 담긴 상태를 관제가 한 번은 발행해야 하고, Gateway를 다시 켜면 기억한 결과는 사라집니다.
- 관제와 정하기 전의 임시 처리입니다.
  - `mission_result=3`이 길 막힘인지 관리자 중단인지는 이 Gateway로 `ABORT`를 보냈는지로 나눕니다. 다른 경로로 중단하면 길 막힘으로 보입니다.
  - `blocked_retry_count`가 3보다 작으면 `다시 찾기`를 보여 줍니다. 즉 다시 찾기는 세 번까지입니다. 횟수는 관제가 보낸 값을 그대로 쓰며, 같은 이용객인지 판단하는 방법은 아직 없습니다. 가상 관제만 같은 물건 설명이면 이어서 셉니다.
- 가상 관제는 가방·지갑·노트북·텀블러만 찾습니다. DB에 있는 물품을 먼저 보여 주고, 다른 물건은 미발견으로 끝납니다.
- 화면 문구는 한국어만 지원합니다.

### 방문 구역과 탐색 순서

1. 지도에서 누른 좌표를 [`config/zone_areas.yaml`](config/zone_areas.yaml)의 범위로 구역에 넣습니다. 체크한 구역과 합쳐 처음 고른 순서를 방문 순서로 봅니다.
2. 방문한 구역을 그 순서대로 먼저 둡니다. 나머지 구역은 가능한 순서를 모두 비교해 이동거리가 가장 짧은 것을 뒤에 붙입니다. 거리는 `map.pgm`에서 벽과 0.2 m 이상 떨어진 길로 잽니다([`backend/route.py`](backend/route.py)).
3. 전체 순서를 `/ui/submit_request`의 `selected_zones`에 담아 보냅니다. **배열 순서가 탐색 순서**이며 IDL은 바꾸지 않았습니다. 관제가 이 순서로 `ExecuteRoute`의 `waypoints`와 `zone_ids`를 만들고 두 로봇에 나눕니다.
4. 관제가 신고를 받으면 AMR 파트가 요청한 딕셔너리를 `/ui/zone_order`(`std_msgs/String`, JSON 글자)로 한 번 보냅니다. 예: `{"zone_a": 1, "zone_b": 2, "zone_c": 3}`. 키는 구역 ID, 값은 찾는 순서입니다. 나중에 켜진 노드에는 다시 보내지 않습니다. **토픽 이름은 AMR 파트와 확정하기 전의 임시값**입니다.
5. 같은 순서를 `WS /ws/status`의 `route`로 보내 관리자 지도에 `(A, B, C)`와 번호, 예상 경로로 표시합니다.

구역은 `zones.yaml`의 A·B·C만 씁니다. 가운데 넓은 공간(광장)은 구역이 아니라서 고객이 고르거나 누를 수 없습니다. 구역 범위는 지도 그림을 보고 정한 임시값이며, `zones.yaml`의 구역에 `area`를 넣으면 그 값을 먼저 씁니다.

### 지도 그림

`/map.png`는 원본 `map.pgm`이 아니라 화면용으로 다듬은 그림입니다([`backend/map_image.py`](backend/map_image.py)). 방이 모두 직사각형이라고 보고 [`config/map_layout.yaml`](config/map_layout.yaml)의 벽을 가로·세로로만 그립니다. 벽 위치는 `map.pgm`을 보고 맞춘 값이라 원본과 최대 0.25 m쯤 다르며(A 방의 오목한 모서리는 0.5 m쯤), 거리를 재는 데 쓰지 않습니다. 로봇과 물품은 받은 좌표 그대로 표시하므로 벽 가까이에서는 벽에 겹쳐 보일 수 있습니다. `map.pgm`이 바뀌면 이 파일도 다시 맞춰야 합니다. 세 화면 모두 이 그림을 오른쪽으로 90도 돌려 가로로 보여 줍니다. 탐색 순서 계산과 주행은 원본 지도를 씁니다.

### 직원 보관 물품과 비교

직원 화면이 신고 목록을 읽을 때 신고한 말과 직원이 적은 설명을 단어장의 비슷한 말(`class_synonyms`)로 비교합니다. **종류가 같고 색상이 겹치면** `최근 신고`에 비슷한 보관 물품으로 나옵니다. 한쪽에 색상이 없으면 종류만 봅니다. 결과를 따로 저장하지 않으므로 전에 받은 신고와 나중에 등록한 물품도 비교됩니다.

백팩과 가방은 같은 `bag`이라 서로 맞습니다. 특징에 적은 물품(`흰 키링`)도 함께 비교하므로 다른 물건이 나올 수 있습니다. 같은 물건인지는 직원이 확인해야 합니다.

### 로봇 상태 보기 (관리자)

관리자 화면은 아래 토픽을 **구독만** 합니다. 로봇이나 관제에 명령을 보내지 않고 IDL도 바꾸지 않았습니다. 관제 노드가 꺼져 있어도 받은 항목은 표시합니다.

| 화면 항목 | 토픽 (`{ns}`는 `robot1`, `robot2`) | 형식 |
| --- | --- | --- |
| 임무(역할) | `/mission/ui_state` | `MissionUiState` |
| 현재 구역, 좌표, 방향, 위치 추정 | `/{ns}/robot_pose` | `RobotPose` |
| 주행 목적 구역, 지점 순서, 완료율 | `/{ns}/execute_route/_action/feedback`, `.../status` | `ExecuteRoute` 액션이 스스로 발행 |
| 경로 계획과 남은 거리 | `/{ns}/plan` | `nav_msgs/Path` (Nav2 `planner_server`) |
| 도킹 여부 (`Docked`) | `/{ns}/dock_status` | `irobot_create_msgs/DockStatus` (로봇 본체) |
| 비전 모드, 카메라 수신 | `/{ns}/perception/status` | `PerceptionStatus` |
| 카메라 화면 | `trace_params.yaml`의 `camera_topic_template` | `sensor_msgs/CompressedImage` (JPEG, PNG) |
| 장애 감시 | `/system/health_status` | `SystemHealth` (선택) |

- 0.5초마다 `/ws/status`의 `robots`로 관리자에게만 보냅니다. 3초 동안 새 값이 없으면 지우고 `연결 끊김`이나 `정보 없음`으로 표시합니다. 3초는 `heartbeat_timeout_sec`와 맞춘 임시값입니다.
- 도킹 중이면 위치가 오지 않아도 `연결 끊김` 대신 `Docked`로 표시합니다. 도크에서 나온 뒤에도 위치가 없으면, 위치가 없는 시간은 도킹된 때가 아니라 **도크에서 나온 때부터** 셉니다. 도크에서 나온 신호를 받지 못했으면 마지막으로 도킹을 확인한 때부터 셉니다. 10초(임시값) 동안 도킹 상태가 오지 않으면 모르는 것으로 봅니다. 관제 PC에 메시지가 없으면 `sudo apt install ros-jazzy-irobot-create-msgs`로 설치합니다. 없어도 다른 항목은 나옵니다.
- 구역은 로봇이 보낸 `zone_id`를 쓰고, 비어 있으면 `zone_areas.yaml`의 범위로 정합니다.
- 경로는 평활화하기 전의 전역 경로라 실제 움직임과 조금 다를 수 있습니다. `ValidatePath`가 계산한 경로도 같은 토픽에 나오므로 주행 중일 때만 그립니다.
- `로봇 1·2 작업 기록`은 임무, 주행, 비전, 위치 신호, 장애가 바뀐 때를 Gateway가 받은 시각으로 남깁니다. 관리자 화면이 닫혀 있어도 쌓이지만, 메모리에만 두므로 Gateway를 다시 켜면 비워집니다. 로봇 안의 ROS 로그(`/rosout`)를 옮긴 것은 아닙니다.
- 액션의 목표(`task_type`)는 토픽으로 나오지 않아 임무는 관제가 보낸 역할로 표시합니다.
- 카메라는 `카메라 보기`를 켠 동안만 구독하고, 화면이 5초 동안 요청하지 않으면 구독을 끊습니다. 화면은 약 0.4초마다 바뀝니다. 마지막 한 장만 메모리에 두고 저장하지 않습니다.
- 카메라 토픽 이름은 설계(`/{ns}/camera/rgb/compressed`)와 지금 설정(`/{ns}/camera/image_raw/compressed`)이 다르고 실물 이름은 확인 전입니다. `ros2 topic list | grep compressed`로 확인하고 다르면 Gateway를 켤 때 정합니다.

```bash
export TRACE_CAMERA_TOPIC='/{ns}/확인한/토픽/compressed'
```

Mock의 위치·경로·카메라는 모두 합성값입니다. 카메라는 시험 사진에 `MOCK`과 시각을 적은 화면입니다.

### REST / WebSocket

| 주소 | 용도 | 연결 대상 |
| --- | --- | --- |
| `GET /api/zones`, `GET /api/map` | 구역·지도 | `zones.yaml`, `map.yaml` |
| `POST /api/missions` | 신고 | `/ui/submit_request` |
| `POST /api/candidates/{id}/decision` | 후보 응답 | `/ui/confirm_candidate` |
| `POST /api/missions/{id}/departure` | 출발 확인 | `/ui/confirm_departure` |
| `POST /api/missions/{id}/control` | 재개·중단·종료 | `/ui/control_mission` |
| `POST /api/missions/{id}/contact` | 미발견, 길 막힘 횟수 초과 이용객 연락처 | Gateway 신고 DB |
| `POST /api/login` | 직원·관리자 로그인 (`role`) | 계정 DB |
| `POST /api/signup` | 역할별 인증코드로 가입 (`role`) | 계정 DB |
| `GET /api/signup-code` | 역할별 회원가입 가능 여부 (관리자) | 계정 DB |
| `POST /api/signup-code` | 인증코드 변경 `{role, current, code}` (관리자). 현재 코드가 틀리면 `403` | 계정 DB `signup_codes` |
| `GET /api/robot-logs` | 로봇별 최근 작업 기록 200건 (관리자) | Gateway 메모리 |
| `GET /api/reports` | 신고와 비슷한 보관 물품 `similar` 조회 (직원) | Gateway 신고 DB |
| `POST /api/items` | 습득물 등록 (직원) | Gateway 신고 DB `found_items` |
| `GET /api/items?source=&words=` | 유실물 현황 (직원) | `found_items`와 `trace_storage` 읽기 |
| `GET /api/observations?words=&zone_id=` | 순찰 관측 조회 (관리자) | [`trace_storage`](../trace_storage/README.md) 읽기 전용 |
| `GET /api/robots/{robot_id}/camera` | 로봇 카메라 최근 화면 (관리자). 없으면 `204` | 카메라 토픽 |
| `GET /api/unresolved` | 미해결 요청 조회 (직원) | `trace_storage` 읽기 전용 |
| `WS /ws/status` | 상태 수신 | `/mission/ui_state`, `/system/health_status`, 관리자는 로봇별 토픽 |

#### `/api/items`

`docs/03`에 아직 없는 주소라 여기에 형식을 적습니다. 두 주소 모두 로그인한 직원만 쓸 수 있습니다. 로그인하지 않으면 `401`, 관리자면 `403`입니다.

`POST /api/items` 요청:

```json
{"description": "검정 우산", "found_place": "2번 출구 앞", "found_at": "2026-12-29T10:30:00+09:00",
 "staff_team": "안내팀", "pickup_place": "유실물관리소", "photo": ""}
```

- `description`은 100자, 나머지 글자는 50자까지이며 `photo`만 생략할 수 있습니다. `found_at`은 시간대가 있어야 하고 현재보다 늦을 수 없습니다. 잘못된 값은 `422`입니다.
- `photo`는 5 MB 이하 JPEG·PNG 파일의 base64 글자입니다. 서버가 긴 변 1280픽셀 이하의 JPEG로 다시 저장하고 촬영 위치 같은 부가 정보를 지웁니다.
- 응답은 저장한 한 건이며 형식은 아래와 같습니다. `source`는 서버가 항상 `STAFF`로 정합니다.

`GET /api/items` 응답은 발견 시각이 최근인 순서로 최대 100건입니다. `source`(`STAFF`, `ROBOT`)와 `words`(설명·장소)로 거를 수 있습니다.

```json
[{"item_id": "...", "source": "STAFF", "description": "검정 우산", "found_place": "2번 출구 앞",
  "found_at": "2026-12-29T01:30:00+00:00", "staff_team": "안내팀", "pickup_place": "유실물관리소",
  "photo_uri": "/snapshots/items/....jpg"},
 {"item_id": "...", "source": "ROBOT", "description": "laptop", "found_place": "탐색 구역 C",
  "found_at": "...", "staff_team": null, "pickup_place": null, "photo_uri": "/snapshots/patrol/....jpg",
  "x": 0.0, "y": 0.0, "seen_count": 1, "robot_id": "robot1"}]
```

`ROBOT` 물품은 순찰 관측 DB(`observations`)에서 읽습니다. 관제가 `found_items`에 직접 쓰기로 정하면 그 행도 함께 나옵니다. 사진 주소도 직원만 열 수 있습니다.

실제 연동 때는 Coordinator가 쓰는 DB 경로를 `TRACE_PATROL_DB`로 Gateway에 전달합니다. 관측·미해결 조회 주소와 미발견을 `FC-08`로 표시하는 방식은 새로 정한 것이라 팀 확인이 필요합니다.

## Gateway 독립 검증

이 브랜치의 검증 화면은 관제 담당 C의 REST·WebSocket·SQLite 연결을 확인하는 용도입니다. `webUI` 브랜치의 스키마와 분류 사전을 초기 데이터로 사용합니다. 신고와 관제가 발급한 미션 ID를 검증 DB에 기록하며, 미션 상태는 `MissionUiState`를 표시합니다.

`ros2_ws/src/trace_ui`에서 Python 3.11 이상의 프로젝트 가상환경으로 실행합니다.

```bash
python3 -m pip install -r backend/requirements.txt
ROS_MODE=mock TRACE_FAKE_FAULT=1 python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3105
```

같은 PC의 브라우저에서 `http://127.0.0.1:3105/verify`를 엽니다. 고객 화면에서 구역 선택과 탐색 요청, 직원 화면에서 상태와 재개·중단·종료를 확인합니다. 두 역할의 기능이 한곳에 있어 직원, 관리자 순서로 두 번 로그인합니다. `TRACE_FAKE_FAULT=1`을 사용하면 탐색 중 가상 장애와 복구가 한 번 발생하고 직원의 재개 명령을 기다립니다. 검증 DB와 후보 사진은 기본적으로 `runtime/logs/trace-ui-verification/`에 저장됩니다. `TRACE_UI_DATA`로 별도의 테스트 경로를 지정할 수 있습니다.

## 실제 로봇 연결

로봇 토픽이 보이는 터미널(도메인, Discovery 서버를 설정한 곳)에서 실행합니다.

```bash
./run_real.sh --check    # 어떤 토픽이 오는지만 확인
./run_real.sh            # 확인한 뒤 화면 실행 (기본 포트 3105)
```

- 메시지가 없거나 예전 것이면 `trace_interfaces`를 빌드합니다.
- 카메라는 `trace_params.yaml`의 이름을 먼저 찾고, 없으면 로봇이 보내는 RGB 압축 이미지 토픽을 씁니다. 다르면 `TRACE_CAMERA_TOPIC`으로 정합니다. 켠 뒤에는 바뀌지 않으므로 카메라를 먼저 켭니다.
- 신고 기록은 `runtime/logs/trace-ui-real/`에 Mock과 따로 저장합니다. 계정과 인증코드는 같이 씁니다.
- 순찰 DB는 관제가 쓰는 파일을 자동으로 찾아 같이 읽습니다. **관제 노드를 먼저 켜고** 화면을 켭니다. 관제가 없을 때 나오는 `export TRACE_PATROL_DB=...`를 관제 터미널에서 먼저 실행하면 가상 데이터와 섞이지 않는 파일을 함께 씁니다.
- 관제 노드가 없어도 위치·경로·카메라는 보입니다. **관제 노드가 켜져 있을 때 이용객 화면에서 신고하면 실제 로봇이 움직일 수 있습니다.**
- `trace_coordinator`와 `trace_fakes`를 켠 격리 환경에서 신고, 후보, 안내, 종료, 거절, 중단과 DB 공유를 확인했습니다. 실제 로봇과의 전체 흐름은 시험하지 않았습니다.
- 현재 관제 노드는 미발견·길 막힘 결과와 재개를 아직 보내지 않습니다. 해당 화면은 Mock에서만 확인했습니다.

### 6개 언어 물품 단어장

`config/item_words.csv`에 물품 80종, 색상 9종, 의자까지 모두 90개 말의 한국어, 영어, 중국어, 일본어, 프랑스어, 스페인어 이름과 비슷한 말이 있습니다. 비전 파트의 물품 75종(`classes.yaml`)이 모두 들어 있고 `class_key`가 같습니다. 서버를 켤 때마다 `item_classes`, `class_translations`, `class_synonyms` 표를 이 파일과 똑같이 맞추므로, 단어는 DB가 아니라 파일에서 고칩니다. 칸마다 첫 번째가 화면에 쓰는 이름이고 `/` 뒤는 비슷한 말입니다.

- **표시:** 비전은 물품명을 영문으로 보내고 관제도 그대로 전달합니다. 이용객 화면은 고른 언어로, 직원과 관리자 화면은 한국어로 바꿔 보여 줍니다(예: `black bag` → `검정 가방`, `Bolsa (negro)`). 단어장에 없는 단어가 섞이면 원문을 그대로 둡니다.
- **검색:** 직원과 관리자는 여섯 언어 어느 말로도 찾을 수 있습니다.
- **신고:** 이용객 화면이 `POST /api/missions`에 `locale`을 함께 보냅니다. Gateway는 여섯 언어 모두 단어장에서 찾아 **비전의 영문 클래스명**과 영문 색상으로 바꾼 뒤 관제로 보냅니다(예: `mochila negra`, `검은 가방` → `item_type: bag`, `color: black`).
  - 비전 목록에 없는 말은 가까운 클래스로 보냅니다. 백팩·핸드백은 `bag`, 장지갑은 `wallet`, 무선 이어폰은 `earbuds`, 파우치는 `travel_pouch`입니다.
  - 물품이 여러 개면 중심이 되는 말 하나를 보냅니다(`노트북 가방` → `bag`).
  - 관제는 받은 값을 `raw_query_ko`와 `text_prompts`에 넣습니다. 이름과 달리 `raw_query_ko`에 영문이 들어가므로 비전 파트가 한→영 번역을 건너뛰어도 되는지 확인이 필요합니다.
  - 신고 DB에는 이용객이 쓴 말과 언어를 그대로 남기고, 직원 화면은 한국어 물품명을 함께 보여 줍니다.
  - 특징은 문장이라 바꾸지 않고 원문을 보냅니다. 단어장에 없는 물품명도 원문을 보내고 `translated: false`로 알려, 화면이 직원에게 보여 달라고 안내합니다.
- **화면 문구:** `frontend/src/api/messages.js`에 있습니다. 관제가 보내는 진행 문구는 한국어이므로 다른 언어에서는 단계 번호에 맞는 문구를 대신 보여 줍니다.
- **입력 제안:** `GET /api/words?locale=en`이 언어별 물품과 색상 이름을 줍니다.
- 번역은 원어민 검수를 받지 않았습니다.

## ROS2 Fake 연동

Jazzy를 불러온 후 `ros2_ws`에서 `colcon build --packages-select trace_interfaces`를 실행합니다. 두 터미널에서 같은 빌드의 `install/setup.bash`를 불러오고 `ros2_ws/src/trace_ui`로 이동합니다. Fake 테스트에는 실물 시험과 별도의 ROS 도메인과 Discovery 설정을 사용합니다.

```bash
# 터미널 1 · 같은 도메인에 가상 관제와 Monitor 발행
python3 -m backend.fake_ros --fault    # --guard, --blocked 4도 가능

# 터미널 2 · 같은 도메인의 실제 ROS 토픽과 서비스에 연결
ROS_MODE=real python3 -m uvicorn backend.main:app --host 127.0.0.1 --port 3106
```

두 모드 모두 REST 명령에 대한 응답을 보여주고, 화면 전환은 WebSocket에서 받은 관제 상태를 표시합니다. `MissionUiState`의 후보 JPEG는 검증 폴더에 저장하고 브라우저에는 스냅샷 URL을 보냅니다. `/api/map`은 정적 지도 메타데이터를 제공하고 `/api/reports`는 검증 DB를 조회합니다.

## 재현 시험

활성 미션을 비운 테스트 인스턴스에서 실행합니다. API 스크립트에는 `httpx`, 브라우저 스크립트에는 `playwright`와 Chromium이 추가로 필요합니다.

```bash
# 시험 계정이 필요하다. 시험용 TRACE_ADMIN_DB를 서버와 같게 정하고 추가한다.
echo test-pw | python3 -m backend.accounts add tester --role staff
echo test-pw | python3 -m backend.accounts add tester --role admin
python3 test/verify_gateway.py http://127.0.0.1:3105 --transport mock --fault
python3 test/verify_gateway.py http://127.0.0.1:3106 --transport real --fault
python3 test/verify_browser.py http://127.0.0.1:3105 --fault
```

이 검증에서 사용하는 두 로봇의 좌표와 시나리오 시간은 합성값입니다. 실제 AMR 주행, 비전 탐지, 팀 Coordinator의 구역 배정·미션 전이 정책은 해당 노드의 통합 시험에서 검증합니다.
