# `trace_perception`

- **담당 파트:** 파트 2 (3명)
- **대응 노드 / 모듈:** `/trace_perception_node` (`MOD-03`)
- **역할:** OPUS-MT 한→영 검색어 변환, `YOLOE-26n / 26s` 기반 물품 탐지 및 6중 후보 검증(5장 중 3장, 0.7~3.0m, 50cm 일치, 폭 10~80cm, 벽 너머·타 로봇·거절 위치 제외), 가장 선명한 JPEG 1장 전송, GUARD 5초 미확인 경보, 1Hz 비전 생존 상태 발행, 과거 순찰 DB 재조회
- **ROS 2 인터페이스:**
  - Subscribe: `/robot{1,2}/camera/rgb/compressed`, `/robot{1,2}/camera/depth`, `/robot{1,2}/robot_pose` (`RobotPose.msg`), `/map`
  - Publish: `/robot{1,2}/perception/detections` (`DetectionEvent.msg`), `/robot{1,2}/perception/guard_alert` (`GuardAlert.msg`), `/robot{1,2}/perception/status` (`PerceptionStatus.msg`, 1Hz)
  - Service Server: `/robot{1,2}/set_perception_mode` (`SetPerceptionMode.srv`)
  - Action Server: `/perception/search_db` (`SearchDb.action`)
- **담당자 자율 영역:** OPUS-MT·단어표 변환 튜닝, `YOLOE-26n`/`26s` 비교 및 조건부 파인튜닝(2m 탐지 80% 목표), Depth 중앙값 3D 역투영 방식
- **주의:** `weights/` 내부 가중치 파일은 `.gitignore` 처리되어 있습니다.
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)
