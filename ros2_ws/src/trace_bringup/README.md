# `trace_bringup`

- **담당 파트:**
  - 파트 1: `maps/`, `config/zones.yaml`, `launch/robots_bringup.launch.py`
  - 파트 3: `config/trace_params.yaml`, `launch/central_system.launch.py`
- **실행 위치:** 공용 브링업(`trace_bringup`, `central_system.launch.py` 등)은 **관제 PC(Central PC)**에서 실행하며, 각 로봇의 AMCL·Nav2 및 `/robot{1,2}/trace_navigation_node`는 파트 1 **PC A(`/robot1`) · PC B(`/robot2`)**에서 분산 실행
- **역할:** 공통 SLAM 지도(`map.yaml`), 구역 정의(`zones.yaml`), 전체 노드 파라미터(`trace_params.yaml`)의 **SSOT** 및 시스템 실행 런치 관리
- **현재 포함 파일:**
  - `config/zones.yaml`: 사전 등록 구역·웨이포인트·안전 도착점·이용객 대기 지점 템플릿
  - `config/trace_params.yaml`: 관제 PC 4개 노드 및 PC A/B 분산 주행 노드 공통/개별 파라미터 템플릿 (`# TBD` 자리값은 PoC·실장비 시험 후 확정)
  - `config/nav2.yaml`: 두 로봇이 함께 쓰는 Nav2 설정
  - `config/replan_2hz_smooth.xml`: `nav2.yaml`이 쓰는 행동 트리
  - `maps/`: 공통 지도 `map.yaml`, `map.pgm`
  - `launch/central_system.launch.py`: 관제 PC의 노드를 옵션으로 골라 켜는 통합 launch
  - `launch/robots_bringup.launch.py`: 로봇별 주행 노드를 켜는 launch. 실행 방법은 [trace_navigation README](../trace_navigation/README.md)에 있음
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md#4-ssot-single-source-of-truth-및-데이터-소유권-규약)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md#7-설정-파라미터-스키마-trace_paramsyaml-및-오류-코드-표)

## 실행 방법

### 빌드

저장소 최상위 폴더에서 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select trace_interfaces trace_navigation trace_bringup
source install/setup.bash
```

### 관제 PC

```bash
# 옵션 목록 보기
ros2 launch trace_bringup central_system.launch.py --show-args

# 관제 노드 켜기 (trace_coordinator 패키지가 main에 들어온 뒤 사용)
ros2 launch trace_bringup central_system.launch.py use_coordinator:=true
```

| 옵션 | 기본값 | 하는 일 |
|---|---|---|
| `use_coordinator` | `false` | 관제 노드 `/trace_coordinator_node`를 켠다 |
| `use_perception` | `false` | 비전 노드 `/trace_perception_node`를 켠다 |
| `use_health_monitor` | `false` | 선택 기능인 Monitor 노드 `/trace_health_monitor_node`를 켠다 |
| `use_fake_navigation` | `false` | 시험용: 두 로봇의 가짜 주행 노드를 켠다 |
| `use_fake_perception` | `false` | 시험용: 두 로봇의 가짜 비전 노드를 켠다. `use_perception`과 함께 쓸 수 없다 |
| `scenario` | `not_found` | 시험용: 가짜 노드의 상황. `not_found`, `robot1_finds`, `robot2_finds`, `robot1_blocked`, `robot2_blocked` |
| `params_file` | `config/trace_params.yaml` | 켠 노드에 전달할 설정값 파일 |
| `zones_file` | `config/zones.yaml` | 켠 노드에 전달할 구역 좌표 파일. `params_file`에 적힌 `zones_file`보다 우선한다 |

- 옵션 없이 실행하면 켤 노드가 없다고 안내하고 끝납니다.
- 켠 노드의 패키지나 실행 파일, 설정 파일이 없으면 이유를 알려 주고 노드를 하나도 켜지 않습니다.
- `config/`의 파일을 고친 뒤에는 다시 빌드해야 기본값에 반영됩니다.

### 로봇 없이 시험할 때

가짜 노드를 쓰기 전에 [trace_fakes README](../trace_fakes/README.md)의 안전 설정을 먼저 적용합니다. 시나리오와 실제 노드를 섞어 쓰는 방법도 그 문서에 있습니다.

### 비전을 별도 PC에서 켤 때

관제 PC에서는 `use_perception`을 끈 채로 두고, 비전 PC에서 같은 launch를 실행합니다. 두 PC 모두 이 패키지를 빌드해야 합니다.

```bash
# 비전 PC (trace_perception 패키지가 main에 들어온 뒤 사용)
ros2 launch trace_bringup central_system.launch.py use_perception:=true
```

### 아직 연결하지 않은 것

- 관제, 비전, Monitor는 아직 ROS 패키지가 아니어서 켜면 오류가 납니다. 실행 파일 이름 `coordinator_node`, `perception_node`, `health_monitor_node`는 제안이며, 다르면 launch 파일의 `CENTRAL_NODES`만 고칩니다.
- 웹 Gateway는 이 launch에 없습니다. PR #15가 병합된 뒤 후속 작업으로 연결합니다.
- Nav2, 위치 추정, 주행 노드는 주행 PC에서 켜므로 이 launch에 넣지 않습니다.
