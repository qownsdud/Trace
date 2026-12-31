# 실험 기록 안내

## 1. 각 파트가 할 일

1. 아래 표에서 자기 문서를 열어 `TBD`(반복 횟수와 합격 기준)를 채웁니다. 아직 정할 수 없으면 `예비 시험`으로 시작합니다.
2. **시험 전에** 3절의 스크립트로 실험 폴더를 만듭니다.
3. 시험한 뒤 그 폴더의 `README.md`에 결과를 적습니다. 실패와 중단도 남깁니다.
4. PR에 실험 폴더 링크를 넣습니다.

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

### 통합 시험 녹화하기

`record_run.py`는 실험 폴더를 만들고 통합 시험에 필요한 토픽을 녹화합니다. 끝나면 표와 단계별 시간을 만듭니다. **합격 여부는 판정하지 않습니다.**

`ros2_ws`를 빌드하고 두 `setup.bash`를 불러온 터미널에서, 미션을 시작하기 **전에** 실행합니다. 가짜 노드로 시험할 때는 [안전 설정](../ros2_ws/src/trace_fakes/README.md)을 먼저 적용합니다.

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
python3 experiments/tools/record_run.py record \
  --name system_scenario --part integration --author your-github-id \
  --test-id SYS-Q01 --type IT --mode fake --criteria-version v0.1
```

시험이 끝나면 `Ctrl+C`를 한 번 누릅니다. 옵션은 위의 `create_experiment.py`와 같습니다. 표를 다시 만들 때는 아래 명령을 씁니다. 이미 있는 표는 `--force`를 붙일 때만 바뀝니다.

```bash
python3 experiments/tools/record_run.py export --name system_scenario --run-id <실행ID>
```

| 결과 | 위치 |
|---|---|
| 녹화 원본(bag) | `runtime/logs/experiments/<실험명>/<실행ID>/bag`. **후보 사진이 들어 있어 Git에 올리지 않습니다** |
| 로봇 위치, 미션 상태, 후보, 비전 상태, 알림·장애 | 실험 폴더의 `raw/*.csv`. 받은 메시지가 없으면 만들지 않습니다 |
| 단계별 시간, 거절 횟수, 이동 거리, 위치 수신 간격 | 실험 폴더의 `metrics.csv` |

- 녹화하는 토픽은 `/mission/ui_state`, `/system/health_status`와 두 로봇의 `robot_pose`, `perception/status`, `perception/detections`, `perception/guard_alert`입니다. 늦게 켜진 토픽도 녹화하지만, 켜지자마자 보낸 첫 메시지는 놓칠 수 있습니다. 카메라 영상은 녹화하지 않습니다.
- 단계별 시간(T0~T6)은 **상태 메시지로 본 근사값**입니다. T0, T2, T5는 버튼을 누른 시각이 아니며, 수락과 출발은 뒤에 이어진 역할로 추정합니다. T2와 T3가 같은 메시지에서 바뀌면 0초로 나올 수 있습니다. 정확한 값에는 관제의 명령·응답 로그가 필요합니다.
- 이유를 알 수 없는 구간은 값을 비우고 `note`에 `측정 불가`와 이유를 적습니다.
- `received_at`은 녹화 PC가 받은 시각, `message_stamp`는 보낸 쪽의 시각입니다. PC마다 시계가 다를 수 있으므로 서로 빼서 지연 시간으로 쓰지 않습니다.
- 남은 디스크가 2GB보다 적으면 시작하지 않습니다. 위치가 0.5m 넘게 튄 횟수도 셉니다. 두 값은 임시 기준입니다.
- 녹화가 비정상 종료되면 기록을 지우지 않고 복구 방법을 알려 줍니다. 마지막 몇 개의 메시지는 빠질 수 있습니다.
- 결과와 판정, 실제 시험 시각과 조건은 결과 문서에 직접 적습니다.

계산 규칙은 `python3 experiments/tools/test_record_run.py`로 시험합니다. ROS 2가 없어도 됩니다.

### RViz 없이 초기 위치 맞추기

`fix_pose.py`는 라이다를 지도에 맞춰 로봇의 위치를 찾습니다. 로봇을 움직이지 않으며, `--apply`를 붙일 때만 AMCL에 초기 위치를 보냅니다. 확실하지 않으면 적용하지 않습니다. 쓰는 방법은 [통합 실행 안내](../docs/05_integration_guide.md#6-초기-위치-맞추기)에 있습니다.

```bash
python3 experiments/tools/fix_pose.py robot1            # 확인만
python3 experiments/tools/fix_pose.py robot1 --apply    # 적용
python3 experiments/tools/test_fix_pose.py              # 계산 시험, ROS 2가 없어도 됨
```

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
