# TRACE 다이어그램 안내

## 파트 1 최신 시스템 설계도 (공식 기준)

단일 캔버스(`PC > Node > Module/Branch > File`)로 정리한 최신 시스템 설계도입니다.

| 파일 | 용도 |
| --- | --- |
| [trace_master_system_architecture.html](./trace_master_system_architecture.html) | 인터랙티브 뷰어 (줌·팬·검색·경로 강조) |
| [trace_master_system_architecture.png](./trace_master_system_architecture.png) | 전체 PNG (`3280 × 2516`) |
| [trace_master_system_architecture.svg](./trace_master_system_architecture.svg) | 벡터 SVG 원본 |
| [trace_master_system_architecture.drawio](./trace_master_system_architecture.drawio) | 편집용 Draw.io 원본 |

## 보고서 첨부 그림 (유지)

기존 마크다운 보고서에서 직접 참조하는 측정 그래프·캡처·설명 이미지입니다.

- `01_nav2_composition_comparison.png` → `docs/nav2_composition_report.md`
- `02_localization_composition_comparison.png` → `docs/localization_composition_report.md`
- `03_nav_q01_q03_metrics.png` ~ `07_rviz_q03_coverage_timelapse.png` → `docs/part1_real_test_report_20270102.md`
- `delta_01` ~ `delta_03_*.png` → `docs/part1_delta_verification_plan.md`
- `migration_01` ~ `migration_02_*.png` → `docs/part1_optimization_migration_guide.md`
- `structure_01` ~ `structure_02_*.png` → `docs/trace_workspace_structure_and_flow_report.md`
- `study_01_part1_study_map.png` → `docs/part1_code_study_report.md`

## 구버전 설계도 보관함 (`archive/`)

문제가 생겼을 때 이전 구조와 비교하기 위해 남겨 둔 구버전 설계도·플로우차트입니다. 평소 작업에서는 위 **최신 시스템 설계도**만 참고합니다.

- `TRACE_통합_상세_플로우차트4.pdf`, `TRACE_통합_상세_플로우차트7.pdf`
- `part1_system_architecture.{drawio,pdf}`
- `trace_part1_system_architecture_v2.{drawio,png}`
- `trace_rqt_computation_graph.{dot,png,svg}`
- `trace_system_architecture_v3.{drawio,html}`, `trace_system_architecture_v3_4tier.png`
- `trace_system_design_4step.{drawio,pdf}`, `trace_system_design_4step_p-1~4.png`
