# Localization 단일 컨테이너(`use_composition=True`) 비교

노드 3개를 삭제하거나 기능을 바꾸는 것이 아니라, **동일한 순정 Localization 노드 3개(`map_server`, `amcl`, `lifecycle_manager_localization`)를 별도 프로세스 3개로 띄울지, 공식 컨테이너(`component_container_isolated`) 1개 안에 담을지**의 차이입니다.

![Localization 개별 프로세스 3개와 단일 컨테이너 1개의 통신 경로 비교](diagrams/02_localization_composition_comparison.png)
*출처: 2027-01-02 `robot1` 실물 브링업 측정 로그.*

## 핵심 차이

| 항목 | 기존 (`use_composition=False`) | 변경 (`use_composition=True`) |
|---|---|---|
| 실행 프로세스 수 | OS 프로세스 3개 | `localization_container` 1개 |
| 노드·토픽·액션 | 순정 Localization 3개 동일 | 순정 Localization 3개 동일 (타 파트 수정 0개) |
| `lifecycle_manager` ↔ `map_server`·`amcl` 통신 | 별도 프로세스 간 매칭 (원격 Discovery 경유) | 동일 프로세스 내부 처리 |
| 실물 `robot1` 결과 | `map_server change_state` 2회 연속 실패 (기동 중단) | **`0.36 s active`**, 오류 0건 |
| 전체 스택 (Localization + Nav2) | 총 14개 별도 프로세스 | **컨테이너 총 2개**, `32.6 s Nav2 active` |

## 실물 검증 요약 (`robot1`, 2027-01-02)
- `localization_container`: `map_server` · `amcl` · `lifecycle_manager_localization` 로드 후 **`0.36 s`** 만에 `Managed nodes are active`
- 스캔 정합 자동 보정: **`score=0.94`** (`x: -0.15 → -0.10 m`, `y: -0.01 → 0.02 m`, `yaw: -163.9° → 179.1°`)
- `TF map→base_link` / `amcl_pose`: `(-0.1288, 0.0196, 3.1328)` / `(-0.1287, 0.0196, 3.1323)` (`0.1 mm` 일치)
- `StaticLayer` 오류 `0`건, 종료 코드 `0`, 재도킹 `is_docked: true`
- 단위 테스트 `pytest` **12/12 통과**, `colcon build` **2.35 s**, `scan_slop` **0건**
