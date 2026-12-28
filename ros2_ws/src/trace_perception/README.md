# `trace_perception`

- **담당 파트:** 파트 2 (3명)
- **대응 노드 / 모듈:** `/trace_perception_node` (`MOD-03`)
- **역할:** 한→영 프롬프트 정규화, `Grounding DINO (Swin-T)` 기반 후보 탐지, 연속 프레임 `K/N` 안정화·거절 좌표 반경 억제, Write-once 스냅샷 저장(`runtime/snapshots/{mission_id}/{candidate_id}.jpg`), 현장 대기 중 가림 감시(도난 단정 금지)
- **ROS 2 인터페이스:**
  - Subscribe: `/robot{1,2}/camera/image_raw/compressed`, `/robot{1,2}/amcl_pose` (선택: Depth/CameraInfo)
  - Publish: `/trace/candidate_event` (`trace_interfaces/msg/CandidateEvent`)
  - Service Server: `/trace/set_detection_mode`, `/trace/normalize_prompt`
- **담당자 자율 영역:** 한→영 변환 수단(오프라인 사전/경량 모델/API), `Grounding DINO` 로더(`Transformers`/`MMDetection`), 부분 파인튜닝(`MM-Grounding-DINO` / `Open-GroundingDINO` / LoRA), Depth 3D 역투영 여부
- **주의:** `weights/` 내부 가중치 파일은 `.gitignore` 처리되어 있습니다.
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)
