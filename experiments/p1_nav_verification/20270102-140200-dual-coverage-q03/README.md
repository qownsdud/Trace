# 2대 협업 동적 커버리지 탐색 실물 검증 (`NAV-Q03`)

- 실행 ID: `20270102-140200-dual-coverage-q03`
- 환경: 실물 `robot1`·`robot2` (`localization_container` + `nav2_container` 컨테이너 각 2개, `RewrittenYaml` 적용, 스캔 정합 보정 적용) + `trace_navigation/coverage_search_node`
- 원본: `nav_q03_coverage_result.json`, `coverage_status_history.jsonl`, `coverage_node.log`, `nav2.yaml`, `zones.yaml`

## 결과 요약

| 지표 | 실측값 | 합격 기준 (`01_navigation.md`) | 판정 |
|---|---:|---|---|
| 전체 바닥 커버리지율 | **`97.1%`** (`0.9705`) | 평균 `≥ 85.0%` | **통과** |
| `zone_lobby` 커버리지율 | **`99.2%`** (`263/265`) | 로비 `≥ 80.0%` | **통과** |
| 완료 시간 (`completed: true`) | **`~170.1 s`** (37개 목표 완료) | `≤ 300.0 s` | **통과** |
| 2대 최소 이격 (AMCL, 26,661표본) | **`0.513 m`** (`t=59.0 s`) | `≥ 0.60 m` | **기준 미달** (0.087 m 부족, 충돌 없음 확인 필요) |
| 재도킹 (`robot1` / `robot2`) | `true` / `true` | 정상 복귀·도킹 | **통과** |

## 구역별 커버리지

| 구역 | `visible_cells` | `seen_cells` | 비율 | `allow_multi_robot` |
|---|---:|---:|---:|---|
| `zone_a` | 42 | 35 | `83.3%` | `false` |
| `zone_b` | 33 | 33 | **`100.0%`** | `false` |
| `zone_c` | 33 | 31 | `93.9%` | `false` |
| `zone_lobby` | 265 | 263 | **`99.2%`** | `true` |

*비고:* 측정 스크립트가 종료 키로 `all_done` 대신 `completed`를 확인하지 않아 `240.0 s`까지 대기했으며, 실제 탐색 수치 정체·완료 시점은 **`170.1 s`** (`37`개 목표)다.
