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
