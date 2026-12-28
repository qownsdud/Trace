# `trace_bringup`

- **담당 파트:**
  - 파트 1: `maps/`, `config/zones.yaml`, `launch/robots_bringup.launch.py`
  - 파트 3: `config/trace_params.yaml`, `launch/central_system.launch.py`
- **역할:** 공통 SLAM 지도(`map.yaml`), 구역 정의(`zones.yaml`), 전체 노드 파라미터(`trace_params.yaml`)의 **SSOT** 및 시스템 실행 런치 관리
- **현재 포함 파일:**
  - `config/zones.yaml`: 사전 등록 구역·웨이포인트·안전 도착점·이용객 대기 지점 템플릿
  - `config/trace_params.yaml`: 중앙 PC 5개 노드 공통/개별 파라미터 템플릿 (`# TBD` 자리값은 PoC·실장비 시험 후 확정)
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md#4-ssot-single-source-of-truth-및-데이터-소유권-규약)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md#7-설정-파라미터-스키마-trace_paramsyaml-및-오류-코드-표)
