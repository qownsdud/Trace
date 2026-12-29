# `trace_ui`

- **담당 파트:** 파트 3 (3명)
  - `backend/`: `/trace_gateway_node` (`MOD-01` Stateless REST/WS ↔ ROS 2 브리지 & 스냅샷 정적 서빙)
  - `frontend/`: `UserView`(이용객 화면), `StaffView`(직원 관제·오류·승인 확장 화면)
- **웹 엔드포인트 계약:** `GET /api/zones`, `POST /api/prompts/normalize`, `POST /api/missions`, `POST /api/candidates/{id}/decision`, `POST /api/missions/{id}/control`, `GET /snapshots/{mission_id}/{filename}`, `WS /ws/status`
- **담당자 자율 영역:**
  - 백엔드: FastAPI / aiohttp 등 웹 서버 프레임워크, 정적 서빙 구성
  - 프론트엔드: React / Vue / Vanilla 등 프레임워크, 상태 관리, 디자인 시스템 (Mock JSON으로 ROS 없이 병렬 개발 가능)
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md#6-2-웹-게이트웨이-rest--websocket-엔드포인트-명세)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)

## 로컬 Mock Gateway 실행

이 폴더에서 Python 3.12로 실행한다. 현재 개발 PC에는 가상환경이 준비되어 있다.
다른 PC에서 처음 설치할 때는 다음 명령을 사용한다.

```bash
cd ~/Trace/ros2_ws/src/trace_ui
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
./run.sh
```

이후에는 `./run.sh`로 실행하고 Ctrl+C로 종료한다. 기본 주소는 http://127.0.0.1:8000 이다.
포트를 바꾸려면 `PORT=8010 ./run.sh`를 사용한다. 정적 파일과 설정 파일을 고친 뒤에는 재시작한다.
서버는 루프백 전용 단일 프로세스다. 현재 모든 탭이 한 키오스크의 미션을 공유한다.
직원 인증과 사용자별 세션 분리는 미구현이다. 외부에 노출하거나 실제 개인정보를 입력하지 않는다.

### 시연 순서

1. 같은 브라우저에서 [/dev](http://127.0.0.1:8000/dev), [/user](http://127.0.0.1:8000/user), [/staff](http://127.0.0.1:8000/staff)를 연다.
2. 고객 화면에 검은색 지갑과 분실 장소를 입력한다. 기존 후보가 없으면 탐색 중으로 표시된다.
3. 개발 화면에서 wallet, black으로 감지를 전송한다. 사진 미선택 시 MOCK 글자가 있는 JPEG가 생성된다. 실시간 카메라나 모델은 쓰지 않는다.
4. 고객이 거절하면 같은 미션에서 해당 물품과 거절 반경 안의 로봇 후보는 제외된다. 다음 위치를 누르거나 다른 로봇으로 다시 감지한다.
5. 수락 후 개발 화면에서 대기 지점 도착, 고객 화면에서 출발 확인, 개발 화면에서 안내 완료를 누른다. 고객의 다시 시작 또는 직원의 CLOSE로 종료한다.
6. 직원 수동 등록도 시작 전과 탐색 중에 조회한다. 직원 보관 물품을 수락하면 수령처를 보여준다. 안내 완료된 물품은 이후 검색에서 제외한다.
7. 장애 발생 후에는 개발 화면의 복구와 직원 화면의 RESUME이 모두 필요하다. 종료하려면 ABORT 후 CLOSE를 누른다. 미발견 종료는 탐색 중에만 가능하다.

직원 승인 필수 여부는 ../trace_bringup/config/trace_params.yaml의 require_staff_approval을 따른다.
기본값은 false다. true이면 고객 수락 후 직원이 STAFF_APPROVE를 눌러야 한다.
지도는 ../trace_bringup/maps/map.yaml과 map.pgm을 사용한다. 원점 회전 0 기준이다.
현재 x 범위는 약 -3.243~0.407 m라 zones.yaml의 x=1.2 및 2.5 m 예시 좌표는 밖에 표시된다.
표시 좌표는 모의 값이며 실제 경로나 주행 안전을 검증한 결과가 아니다.

### 데이터와 교체 경계

- /docs에서 REST 요청 형식을 볼 수 있다. /ws/status는 연결 즉시 최신 상태를 전달하고 이후 변경 시 갱신한다.
- /api/items는 직원 조회와 수동 등록, /api/classes는 언어별 검색 목록, /api/mock/events는 개발용 이벤트다. /api/map과 /map.png는 지도 표시용이다.
- backend/store.py는 .runtime/trace.sqlite3에 기존 8개 업무 테이블과 photos, observations, mock_state를 만든다. 사진은 SQLite BLOB으로 저장한다. 고객 연락처는 선택 사항으로 .runtime/contact.key로 암호화하며 HTTP 요청 때 만료된 행을 삭제한다. 30일은 시연용 임시 보관 설정이다. 문자 발송 기능은 없다. DB와 키를 Git에 올리지 않는다.
- 21개 예시 클래스에 설계 문서의 일반 가방을 추가했다. 시설물 chair를 제외한 21종 검색이 가능하다. 사전 미등록 감지 라벨은 원문 보존만 한다. 모델 전체 어휘와 실시간 번역은 지원하지 않는다. 색상은 제한된 사전으로 검사한다. 브랜드와 시간, 장소는 자동 판정하지 않는다.
- backend/app.py의 create_app(factory=...)에서 backend/mock.py의 MockBridge를 교체한다. 생성 인자는 store, zones, config, publish다. 초기 상태 s와 비동기 call(service, data)를 제공하고 ROS 콜백은 asyncio 루프에서 publish하도록 연결한다. normalize_prompt, start_mission, submit_decision, control_mission은 각각 /trace/ 아래 동일 이름의 서비스에 매핑한다. register_item은 로컬 SQLite 작업으로 유지한다. 실제 어댑터에서는 신고와 미션 기록, 인식 이벤트 저장, 스냅샷 URI 매핑, 구독 해제도 연결해야 한다. 모의 상태 전이 규칙은 이식하지 않는다.
- ROS_DOMAIN_ID 기본값은 6이다. 현재 ROS 통신은 없으며 TRACE_MODE=ros로 실행하면 오류로 중단한다. 실제 메시지와 서비스 타입이 준비되면 enum 변환, 미션/후보 ID 대응, 상태 및 건전성 구독을 확인한다.
- 서비스 제한 시간 3초, WS 재시도 1.5초는 로컬 시연용 초기값이다. 업로드는 기존 UI의 10 MiB와 디코딩 메모리를 고려한 1600만 픽셀로 제한한다. 거절 반경은 공통 파라미터를 사용한다. 개발 이벤트는 이미 확정된 탐지를 의미하며 프레임 단위 필터는 수행하지 않는다.

### 검증

```bash
.venv/bin/python -m unittest -v test_gateway
for file in frontend/*.js; do node --check "$file"; done
```

임시 SQLite와 인프로세스 ASGI 요청을 사용한다. 별도 서버나 ROS 없이 실행할 수 있다.
