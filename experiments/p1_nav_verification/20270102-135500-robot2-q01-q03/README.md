# `robot2` 단독 + 2대 동시 주행 검증 (`NAV-Q01`, `NAV-Q03`)

- 실행 ID: `20270102-135500-robot2-q01-q03`
- 환경: 실물 `robot1`·`robot2` (`localization_container` + `nav2_container` 컨테이너 2개씩, `RewrittenYaml` 적용, 스캔 정합 자동 보정 적용)
- 설정 사본: `nav2.yaml`, `zones.yaml`

## 1. `NAV-Q01` 목표점 도착 정확도 (`robot2` 3/3 성공, 충돌 0건)

원본: `nav_q01_goal_accuracy.csv`, `zone_b_wp1.json`, `zone_b_safe.json`, `dock_robot2.json`

| 회차 | 목표 | 결과 | 소요(s) | 거리 오차 TF(m) | 각도 오차 TF(deg) | 최고 속도(m/s) | 줄자 실측 |
|---|---|---|---:|---:|---:|---:|---|
| 1 | `zone_b_wp1` | `SUCCEEDED` | 27.02 | 0.1477 | -7.09 | 0.298 | 미측정 |
| 2 | `zone_b_safe` | `SUCCEEDED` | 13.32 | 0.1779 | -1.08 | 0.280 | 미측정 |
| 3 | `dock_robot2` | `SUCCEEDED` | 14.38 | 0.1036 | +1.65 | 0.307 | 미측정 |

- `robot2` 평균 거리 오차(TF): **0.143 m**
- `robot1`+`robot2` 전체 **6/6 성공**, 전체 평균 거리 오차 **0.162 m** (모두 `0.25 m` 이내), 충돌 **0/6건**

## 2. `NAV-Q03` 2대 동시 주행 최소 이격 (통과)

원본: `nav_q03_dual_separation.json`

- `robot1` → `zone_a_safe`: `SUCCEEDED` (`15.97 s`)
- `robot2` → `zone_b_safe`: `SUCCEEDED` (`18.30 s`)
- 최소 이격 거리(AMCL, 3,476표본): **`1.192 m`** (기준 `≥ 0.60 m` 통과)
- 충돌·교착: **0건**
