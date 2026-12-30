# 실험 기록 안내

## 1. 5분 안에 시작하기

1. 아래 표에서 내 기준 문서를 찾습니다.
2. 정량 시험 2개의 `TBD`를 채웁니다. 아직 정할 수 없으면 `예비 시험`으로 시작합니다.
3. **시험 전에** 스크립트로 실험 폴더를 만듭니다.
4. 시험합니다.
5. 만들어진 폴더의 `README.md`에 결과를 적습니다. 실패와 중단도 남깁니다.
6. PR에 실험 폴더 링크를 넣습니다.

## 2. 파트별 기준 문서

| 파트 | 문서 | 정량 시험 | `--part` 값 |
|---|---|---|---|
| 전체 | [공통 규칙](criteria/00_common.md) | - | - |
| 파트 1 | [주행](criteria/01_navigation.md) | `NAV-Q01`, `NAV-Q02` | `navigation` |
| 파트 2 | [비전](criteria/02_perception.md) | `PER-Q01`, `PER-Q02` | `perception` |
| 파트 3 관제 | [관제](criteria/03_coordinator.md) | `COO-Q01`, `COO-Q02` | `coordinator` |
| 파트 3 웹 | [웹 화면·Gateway](criteria/04_ui_gateway.md) | `UIG-Q01`, `UIG-Q02` | `ui_gateway` |
| 통합 | [통합 시험](criteria/05_system_integration.md) | `SYS-Q01`, `SYS-Q02` | `integration` |

요구사항과 시험의 연결은 [추적표](traceability.md)에 있습니다. 새 시험을 추가할 때는 [시험 기준 양식](templates/test_criterion.md)을 복사합니다.

## 3. 실험 폴더 만들기

`your-github-id`를 자기 GitHub ID로 바꿔 실행합니다.

```bash
python3 experiments/tools/create_experiment.py \
  --name nav_goal_accuracy \
  --part navigation \
  --author your-github-id \
  --test-id NAV-Q01 \
  --type UT \
  --mode real \
  --criteria-version v0.1 \
  --config ros2_ws/src/trace_bringup/config/nav2.yaml
```

- `--type`은 `UT`, `IT`, `--mode`는 `fake`, `hybrid`, `real` 중 하나입니다.
- `--config`는 저장소 루트 기준 경로로 적고, 여러 번 쓸 수 있습니다. 필요 없으면 뺍니다.
- 스크립트는 폴더와 기본 기록만 만듭니다. 측정이나 업로드는 하지 않습니다.

## 4. 폴더 구성

```text
experiments/<실험명>/<실행ID>/
├── README.md       필수. 조건과 결과
├── metadata.json   필수. 스크립트가 만든 실행 정보
├── metrics.csv     필요할 때. 측정값
├── raw/            필요할 때. 원본 로그와 출력
├── config/         필요할 때. 시험에 쓴 설정 사본
└── plots/          필요할 때. 그래프와 그래프를 만든 코드
```

`metrics.csv`, `raw/`, `plots/`는 필요한 사람이 직접 추가합니다. `metrics.csv`의 권장 열은 `trial,robot_id,metric,value,unit,note`입니다. 파트에서 쓰던 CSV 형식이 있으면 그대로 써도 됩니다.

## 5. PR에 적을 것

- 관련 시험 ID
- 결과 요약
- 실험 폴더 경로
- 확인하지 못한 것

## 6. 알아 둘 것

- 대용량 영상, rosbag, 모델 파일은 Git에 넣지 않습니다. 보관 위치와 업로드 상태를 결과 문서에 적습니다.
- 공개 저장소입니다. IP, Wi-Fi 이름, 비밀번호, 이메일, 개인 PC 경로가 없는지 확인하고 올립니다.
- 시험이 끝난 뒤 폴더를 만들었다면 `실제 시험 시각`을 따로 적습니다. 이때 기록된 Git 정보는 폴더를 만든 시점의 값이므로, 시험 때와 다르면 함께 적습니다.
- 이미 쓰던 측정 코드와 기존 기록은 그대로 둡니다. 새 양식으로 옮길 필요가 없습니다.
