# 03. High Level Design (HLD) — TRACE

> `[기준 아키텍처 초안 — 파트 간 공통 계약 기준선; 내부 구현 기술은 각 담당자 자율]`  
> **문서 성격:** V-모델 3단계(High Level Design) 기준 문서 — 대응 검증 단계: **Integration Testing (`IT-01` ~ `IT-08`)**  
> **상위 문서:** [02_system_requirements.md](./02_system_requirements.md)  
> **짝 문서:** [04_detailed_design.md](./04_detailed_design.md) (폴더구조·커스텀 IDL·코드 흐름·FSM·파라미터)

> **구현과의 차이 (2027-01-01):** 이 문서는 목표 설계다. 현재 코드의 구성, 상태 전이, 시퀀스, 인터페이스는 [04 상세 설계 5-4절](./04_detailed_design.md#5-4-관제-노드-구현-상태), 함께 켜는 방법은 [05 통합 실행 안내](./05_integration_guide.md)를 본다. 재탐색(`FC-08`), 직원 승인, GUIDE 중 사용자 추적은 아직 구현하지 않았다.

---

## 1. 주요 아키텍처 결정 (`ADR-01` ~ `ADR-05`)

| ID | 결정 내용 | 근거 및 제약 |
| --- | --- | --- |
| `ADR-01` | **TurtleBot 4 멀티로봇 네임스페이스 분리:** `/robot1`, `/robot2`로 ROS 2 네임스페이스를 분리하고, 사전 제작된 공통 지도(`map` 프레임) 위에서 개별 AMCL·Nav2를 운용한다. | TurtleBot 4 공식 다중 로봇 구성 가이드 참고. 공통 좌표계를 유지해야 구역 분할·후보 좌표 억제·안전 도착점 안내가 가능하다. |
| `ADR-02` | **비전 추론 중앙 PC 오프로딩:** 객체 탐지 추론을 로봇 보드가 아닌 중앙 PC(노트북/워크스테이션)에서 수행한다. | 사전 학습 대형 모델(1안) 실행 자원을 확보하기 위함. 무선 네트워크의 압축 영상 전송 대역폭과 지연은 실장비 PoC로 검증한다(`SR-NFR-01`). |
| `ADR-03` | **`Detector Adapter` 추상 경계 도입:** `Perception Service` 내부에 어댑터 계층을 두고 앞단에 **OPUS-MT 한→영 검색어 변환기(단어표 병용)**를 배치한다. 기준 모델은 **`YOLOE-26n / 26s`**로 확정하며, 2m 거리 탐지 목표(80%) 미달 시 도메인 조건부 파인튜닝 체크포인트를 동일 인터페이스로 교체한다. | 추론 가중치나 백엔드를 교체하더라도 상위 코디네이터·UI·내비게이션 계약을 변경하지 않도록 격리한다. |
| `ADR-04` | **직원 승인 게이트 확장성 확보:** 교육장 모형 시연에서는 이용객 `맞아요` 확인 후 역할 전환으로 바로 진입하되, 실제 공항 확장 시 확인과 역할 전환 사이에 직원 승인 게이트(`require_staff_approval`)를 켤 수 있는 흐름으로 설계한다. | 실제 공항에서는 방치 가방 보안 확인 및 이동 허가가 이용객 화면 확인보다 우선한다는 운영 제약을 구조적으로 반영한다. |
| `ADR-05` | **파트 간 프로세스 격리 및 코디네이터 단일 SSOT 구조:** 주행(`trace_navigation`), 비전(`trace_perception`), 코디네이터(`trace_coordinator`), 건전성 감시(`trace_monitor`), 웹 게이트웨이(`trace_ui/backend`)를 독립 ROS 2 노드로 분리한다. 관제 PC(Central PC)에는 중앙 4개 노드 및 공용 `trace_bringup`만 실행하고, 주행 노드(`/robot{1,2}/trace_navigation_node`)는 파트 1 PC A·PC B에 대칭 분산 배치하되 `trace_interfaces` 14종 계약은 동일하게 유지한다. 런타임 미션 상태는 오직 `/trace_coordinator_node`만 갱신(Single Writer)한다. | 3개 파트가 CLI/Mock 기반으로 서로 블로킹 없이 개발·단위 테스트할 수 있게 하고, 관제 PC와 파트 1 주행 PC 간 책임을 분리하며 다중 노드 간 상태 불일치를 구조적으로 차단한다. |

---

## 2. 노드 구조 (ROS 2 Node & Process Architecture)

```mermaid
flowchart TD
    subgraph ClientLayer["Browser Client (웹 브라우저)"]
        UserUI["UserView (이용객: 요청, 후보 확인, 상태)"]
        StaffUI["StaffView (직원: 관제, 오류, 승인 확장)"]
    end

    subgraph CentralPC["Central PC (관제 PC — 중앙 4개 노드 + trace_bringup 실행)"]
        Bringup["trace_bringup (관제 PC 공용 브링업 실행)"]
        GW["/trace_gateway_node (MOD-01 REST/WS 브리지)"]
        Coord["/trace_coordinator_node (MOD-02 FSM 단일 SSOT)"]
        Percep["/trace_perception_node (MOD-03 OPUS-MT·YOLOE·6중 검증·가림 감시)"]
        Mon["/trace_health_monitor_node (MOD-05 건전성·타임아웃)"]
    end

    subgraph PCA["Part 1 PC A (/robot1 전담 — 주행 노드·AMCL·Nav2)"]
        NavR1["/robot1/trace_navigation_node (MOD-04 · enable_path_validator=true)"]
        R1Nav["/robot1/navigate_to_pose (Nav2) · /robot1/amcl_pose · /tf"]
    end

    subgraph PCB["Part 1 PC B (/robot2 전담 — 주행 노드·AMCL·Nav2)"]
        NavR2["/robot2/trace_navigation_node (MOD-04 · enable_path_validator=false 대기)"]
        R2Nav["/robot2/navigate_to_pose (Nav2) · /robot2/amcl_pose · /tf"]
    end

    subgraph SharedStore["MOD-06 Shared Storage (파일 시스템)"]
        Cfg["trace_bringup (map.yaml, zones.yaml, nav2.yaml, trace_params.yaml)"]
        Snap["runtime/snapshots (선택적 보조 보관)"]
        Logs["runtime/logs (시연·오류 로그)"]
    end

    subgraph Robot1["Robot 1 (TB4-1 /robot1)"]
        R1Cam["/robot1/camera/rgb/compressed, /depth"]
        R1Base["/robot1/scan, /odom, /cmd_vel"]
    end

    subgraph Robot2["Robot 2 (TB4-2 /robot2)"]
        R2Cam["/robot2/camera/rgb/compressed, /depth"]
        R2Base["/robot2/scan, /odom, /cmd_vel"]
    end

    UserUI <-->|"IF-01, IF-02 (REST / WS)"| GW
    StaffUI <-->|"IF-01, IF-02 (REST / WS)"| GW
    GW -->|"IF-01 /ui/submit_request"| Coord
    GW -->|"IF-02 /ui/confirm_candidate, /confirm_departure, /control_mission"| Coord
    Coord -->|"IF-01 /mission/ui_state (TransientLocal)"| GW

    Coord -->|"IF-05 /robot{1,2}/set_perception_mode"| Percep
    Percep -->|"IF-04 /robot{1,2}/perception/detections (JPEG 1장), /guard_alert"| Coord
    Percep -->|"IF-04 /robot{1,2}/perception/status (1Hz)"| Mon

    Coord <-->|"IF-06 /robot1/execute_route (Action)"| NavR1
    Coord -->|"IF-06 /robot1/nav_control, /navigation/validate_path (Srv)"| NavR1
    Coord <-->|"IF-06 /robot2/execute_route (Action)"| NavR2
    Coord -->|"IF-06 /robot2/nav_control (Srv)"| NavR2
    NavR1 <--> R1Nav
    R1Nav <--> R1Base
    NavR2 <--> R2Nav
    R2Nav <--> R2Base

    R1Cam -->|"IF-03 RGB-D"| Percep
    R2Cam -->|"IF-03 RGB-D"| Percep

    NavR1 -->|"IF-07 /robot1/robot_pose (10~20Hz)"| Coord
    NavR1 -->|"IF-07 /robot1/robot_pose (10~20Hz)"| Percep
    NavR1 -->|"IF-07 /robot1/robot_pose (10~20Hz)"| Mon
    NavR2 -->|"IF-07 /robot2/robot_pose (10~20Hz)"| Coord
    NavR2 -->|"IF-07 /robot2/robot_pose (10~20Hz)"| Percep
    NavR2 -->|"IF-07 /robot2/robot_pose (10~20Hz)"| Mon

    Mon -->|"IF-08 /system/health_status (TransientLocal)"| Coord
    Mon -->|"IF-08 /system/health_status (TransientLocal)"| GW

    Cfg -.->|"관제 PC 브링업 로드"| Bringup
    Bringup -.-> Coord
    Bringup -.-> Percep
    Bringup -.-> Mon
    Cfg -.->|"GET /api/zones"| GW
    Cfg -.->|"PC A 런치 로드"| NavR1
    Cfg -.->|"PC B 런치 로드"| NavR2
    Percep -.->|"선택적 보조 저장"| Snap
    Coord --> Logs
```

### 2-1. 노드별 입출력 포트 및 담당 자율 범위

| 노드명 (모듈) | 실행 위치 | Subscribe | Publish | Service (Server / Client) | Action (Server / Client) | 담당자 기술 자율 영역 |
| --- | --- | --- | --- | --- | --- | --- |
| `/trace_gateway_node` (`MOD-01`) | 관제 PC (Central PC) | `/mission/ui_state`, `/system/health_status` | — | Client: `/ui/submit_request`, `/ui/confirm_candidate`, `/ui/confirm_departure`, `/ui/control_mission` | — | 웹 서버 프레임워크(FastAPI/aiohttp 등), 정적 서빙 방식, `Frontend` 프레임워크(React/Vue/Vanilla 등) |
| `/trace_coordinator_node` (`MOD-02`) | 관제 PC (Central PC) | `/robot{1,2}/perception/detections`, `/robot{1,2}/perception/guard_alert`, `/robot{1,2}/perception/status`, `/system/health_status`, `/robot{1,2}/robot_pose` | `/mission/ui_state` | Server: `/ui/submit_request`, `/ui/confirm_candidate`, `/ui/confirm_departure`, `/ui/control_mission` / Client: `/robot{1,2}/set_perception_mode`, `/robot{1,2}/nav_control`, `/navigation/validate_path` | Client: `/robot{1,2}/execute_route` | 1시간 순찰 스케줄러·FSM 구현 방식, 비동기 executor 구성, 로컬 SQLite DB(`observations`/`found_items`/`report_contacts`) 직접 조회·저장 |
| `/trace_perception_node` (`MOD-03`) | 관제 PC (Central PC) | `/robot{1,2}/camera/rgb/compressed`, `/robot{1,2}/camera/depth`, `/robot{1,2}/robot_pose`, `/map` | `/robot{1,2}/perception/detections`, `/robot{1,2}/perception/guard_alert`, `/robot{1,2}/perception/status` | Server: `/robot{1,2}/set_perception_mode` | — | OPUS-MT 한→영 변환, `YOLOE-26n/26s`(+조건부 `YOLO26s`) 추론 및 파인튜닝, 6중 후보 검증, Depth 중앙값 3D 역투영 |
| `/robot{1,2}/trace_navigation_node` (`MOD-04`) | PC A (`/robot1`) · PC B (`/robot2`) 분산 | `/map`, `/robot{1,2}/amcl_pose`, `/robot{1,2}/tf` | `/robot{1,2}/robot_pose` | Server: `/robot{1,2}/nav_control`, `/navigation/validate_path` (PC A `enable_path_validator=true` 활성, PC B `false` 대기) | Server: `/robot{1,2}/execute_route` / Client: `/robot{1,2}/navigate_to_pose` | Nav2 파라미터 튜닝, `local_costmap` 충돌 회피·복구 플러그인, 실제 확인 구역 기록 |
| `/trace_health_monitor_node` (`MOD-05`, 선택 옵션) | 관제 PC (Central PC) | `/robot{1,2}/robot_pose`, `/robot{1,2}/perception/status` (1Hz) | `/system/health_status` | — | — | 옵션 모듈: 미구동 시 `/trace_coordinator_node`가 `RobotPose`+`PerceptionStatus`로 `READY`/이상을 직접 판단하고, 구동 시 `SystemHealth`를 함께 반영 |

*시험용 배치:* 노드가 도는 PC가 달라도 토픽 이름은 같으므로, 시험할 때는 관제 PC 한 대에서 두 로봇의 AMCL·Nav2·주행 노드까지 켤 수 있다. 이때 PC A·PC B에서는 같은 노드를 끈다. 2026-12-31 통합 확인은 이 배치로 했다.

*참고:* 공용 `trace_bringup` 런치/브링업은 관제 PC(Central PC)에서 실행한다. 파트 1 주행 노드(`/robot1/trace_navigation_node`, `/robot2/trace_navigation_node`)와 각 로봇 AMCL·Nav2 스택은 PC A·PC B에 대칭 분산 배치하며, 전역 `/navigation/validate_path` 서비스는 중복 등록을 막기 위해 PC A에서 `enable_path_validator=true`로 단일 활성화하고 PC B는 `false` 대기(PC A 장애 시 페일오버 전환 가능)로 운용한다. `/robot{1,2}/scan`(2D LiDAR `LaserScan`)은 파트 1의 `amcl`·`local_costmap`·`global_costmap`·`collision_monitor` 전용이며 RGB 데이터를 포함하지 않는다(`/robot{1,2}/trace_navigation_node` 자체도 `/scan`을 직접 구독하지 않는다). RGB-D(`IF-03`)는 TB4 온보드 OAK-D 카메라 드라이버가 발행하고 관제 PC `/trace_perception_node`가 Discovery Server를 거쳐 직접 구독하며(PC A/B 중계 없음), 실장비 OAK-D 토픽명은 `trace_params.yaml` 템플릿으로 주입한다. 프론트엔드와 게이트웨이 백엔드 간 통신은 JSON REST/WebSocket 규약만 고정하므로, 프론트엔드 담당자는 ROS 2 설치 없이 Mock 서버로 Day 1부터 병렬 개발할 수 있다.

---

## 3. 서브시스템 책임 분해 (`MOD-01` ~ `MOD-06`)

| ID | 모듈명 | 대응 노드 / 저장소 | 핵심 책임 | 관련 SR |
| --- | --- | --- | --- | --- |
| `MOD-01` | UI Client & Web Gateway | `UserView` / `StaffView` + `/trace_gateway_node` | 이용객 요청 입력·번역 검색어 확인 UI, 후보 사진·`맞아요`/`아니요` 버튼, 직원 관제·오류 대시보드, Stateless REST/WS ↔ ROS 2 중계(`snapshot_jpeg` 전달 및 필요 시 보조 스냅샷 서빙) | `SR-01`, `SR-05`, `SR-08`, `SR-09` |
| `MOD-02` | Mission Coordinator | `/trace_coordinator_node` | 미션·로봇 FSM 단일 SSOT, 2대 로봇(`/robot1`, `/robot2`) 구역·웨이포인트 분배, 후보 확인 대기(동시 팝업 차단) 및 거절 이력 관리, 대칭 역할 전환 오케스트레이션 | `SR-02`, `SR-03`, `SR-05`, `SR-06`, `SR-07`, `SR-09` |
| `MOD-03` | Perception Service | `/trace_perception_node` | 두 로봇 전방 RGB-D 프레임 수신, OPUS-MT 한→영 검색어 변환, 6모드(`IDLE`/`PATROL`/`PATROL_PLUS_RESEARCH`/`ACTIVE_SEARCH`/`SPOT_VERIFY`/`GUARD`) 제어, `YOLOE-26n/26s` 6중 후보 검증·JPEG 전송, 5초 가림 경보, 1Hz 비전 생존 상태 발행, 과거 DB 재조회 | `SR-04`, `SR-08`, `SR-NFR-01`, `SR-NFR-02` |
| `MOD-04` | Multi-Robot Navigation Wrapper | `/robot{1,2}/trace_navigation_node` (PC A·PC B 분산) ↔ 로봇 1·2 Nav2 | 공통 `map` 좌표계 기반 `/robot{1,2}/navigate_to_pose` 호출, 목표 취소/재시도, 경로 차단(`STATUS_BLOCKED`) 결과 정규화 | `SR-02`, `SR-03`, `SR-07`, `SR-NFR-04` |
| `MOD-05` | Health & Safety Monitor | `/trace_health_monitor_node` | 로봇별 pose/카메라 수신 주기 감시, 위치 추정 공분산 이상 감시, 통신 끊김·위치 이탈 시 건전성 이벤트 발행 | `SR-09`, `SR-NFR-04`, `SR-NFR-05` |
| `MOD-06` | Map/Zone & Snapshot Store | `trace_bringup` (관제 PC 공용 브링업 실행 · SSOT 설정/지도) + `runtime/` | 공통 지도(`map.yaml`), 사전 등록 구역 정의(`zones.yaml`), 런타임 파라미터(`trace_params.yaml`), 후보 BBox 스냅샷 이미지 및 시연·오류 로그 보관 | `SR-01`, `SR-02`, `SR-04`, `SR-05`, `SR-NFR-03` |

---

## 4. SSOT (Single Source of Truth) 및 데이터 소유권 규약

| # | 데이터 도메인 | 유일한 원본 (SSOT / Single Writer) | 저장 형태 / 전파 채널 | 읽기 전용 소비자 (Readers) | 불변·동기화 규칙 |
| --- | --- | --- | --- | --- | --- |
| 1 | 공통 지도 및 사전 등록 구역 | `trace_bringup/maps/map.yaml` + `trace_bringup/config/zones.yaml` | YAML 파일 (Git 관리) | 전체 노드, 브라우저 UI (`GET /api/zones`) | 노드·프론트엔드 내부에 좌표·구역명 하드코딩 금지 |
| 2 | 런타임 설정 파라미터 | `trace_bringup/config/trace_params.yaml` | ROS 2 YAML 파라미터 파일 | 관제 PC 4개 노드 + PC A/B 주행 노드 (런치 일괄 주입) | 코드 내 임계값·토픽명 중복 상수 정의 금지 |
| 3 | 미션·로봇 상태 및 세션 (`MissionSession`) | `/trace_coordinator_node` 메모리 | `/mission/ui_state` (`MissionUiState.msg`, `TransientLocal`) | `/trace_gateway_node`, 브라우저 UI | Gateway·Frontend는 상태를 자체 추론하지 않고 수신 스냅샷만 그대로 반영 |
| 4 | 거절 후보 좌표 목록 (`rejected_points`) | `/trace_coordinator_node` | `SetPerceptionMode.srv` 요청 페이로드 | `/trace_perception_node` | Perception은 거절 목록을 독자 영구 저장하지 않고 서비스 호출로 받은 최신 목록만 사용(50~60cm 제외) |
| 5 | 후보 스냅샷 이미지 및 승인 상태 | 이미지: `/trace_perception_node` / 승인 상태: `/trace_coordinator_node` | `DetectionEvent.msg` (`CompressedImage` JPEG 1장) / `MissionUiState.msg` | UI, Gateway | 가장 선명한 JPEG 1장 전송, `PENDING`/`ACCEPTED`/`REJECTED` 전이는 Coordinator 단독 수행 |
| 6 | 로봇 실시간 위치 | `TF(map -> base_link)` (AMCL 보정 + 실시간 Odom 결합) | `/robot{1,2}/robot_pose` (`RobotPose.msg`, 10~20Hz) | Coordinator, Perception, Health Monitor | 정지 중에도 끊김 없이 `map` 프레임 좌표 유지(로봇 간 `/odom` 단독 직접 공유 금지) |
| 7 | 통신·위치·비전·노드 건전성 | `/trace_health_monitor_node` | `/system/health_status` (`SystemHealth.msg`), `/robot{1,2}/perception/status` (`PerceptionStatus.msg`) | Coordinator, Gateway, UI | 타임아웃·공분산·AI 추론 멈춤 판정 기준을 Monitor 한 곳에 집중 |

---

## 5. 핵심 시퀀스 다이어그램

### 5-1. 정상 흐름 (DB 우선 조회 → 탐색 → 원격 확인 → 대칭 역할 전환 → 안내)

```mermaid
sequenceDiagram
    participant U as UserView
    participant G as /trace_gateway_node
    participant C as /trace_coordinator_node
    participant P as /trace_perception_node
    participant N as /robot{1,2}/trace_navigation_node (PC A/B)
    participant R1 as Robot 1 (발견 예)
    participant R2 as Robot 2 (안내 예)

    U->>G: IF-01 POST /api/missions ("검은 가방", selected_zones)
    G->>C: /ui/submit_request (SubmitLostItem)
    C-->>G: accepted, mission_id

    opt FC-03 과거 순찰·습득물 기록 우선 조회 (관제 로컬 SQLite DB 직접 조회)
        C->>C: 로컬 SQLite(observations · found_items) 직접 SELECT 조회 -> (map_x, map_y, zone_id, image_uri)
        Note over C: 유력 후보 존재 시 가까운 로봇 1대에 TASK_SPOT_VERIFY + MODE_SPOT_VERIFY로 현장 재확인
    end

    opt 사용자 지도 선택 좌표 보정 필요 시
        C->>N: IF-06 /navigation/validate_path (ValidatePath)
        N-->>C: valid_waypoints
    end

    C->>P: IF-05 /robot{1,2}/set_perception_mode (MODE_ACTIVE_SEARCH, raw_query_ko)
    Note over P: 비전 노드 내 OPUS-MT 한→영 변환(단어표 병용) 수행
    C->>N: IF-06 /robot1/execute_route (TASK_SEARCH, 구역 A)
    C->>N: IF-06 /robot2/execute_route (TASK_SEARCH, 구역 B)
    N->>R1: /robot1/navigate_to_pose
    N->>R2: /robot2/navigate_to_pose

    R1->>P: IF-03 RGB-D 스트림
    R2->>P: IF-03 RGB-D 스트림
    P->>P: YOLOE-26n/26s 탐지 + 6중 후보 검증 + 가장 선명한 JPEG 1장 선택
    P-->>C: IF-04 /robot1/perception/detections (DetectionEvent, snapshot_jpeg)

    C->>N: IF-06 /robot{1,2}/nav_control (CMD_PAUSE, 동시 팝업 차단)
    C->>P: IF-05 /robot{1,2}/set_perception_mode (MODE_IDLE)
    C-->>G: IF-01 /mission/ui_state (has_pending_candidate=true, FC-06)
    G-->>U: WS /ws/status (후보 사진 팝업)

    U->>G: 맞아요 선택
    G->>C: IF-02 POST /api/candidates/{id}/decision -> /ui/confirm_candidate (accept=true)
    Note over C: 실공항 확장 시 require_staff_approval 승인 게이트 통과

    C->>P: IF-05 /robot1/set_perception_mode (MODE_GUARD, target_point)
    C->>P: IF-05 /robot2/set_perception_mode (MODE_IDLE)
    C->>N: IF-06 /robot2/execute_route (TASK_GUIDE_PICKUP, user_wait_pose)
    N->>R2: /robot2/navigate_to_pose
    N-->>C: STATUS_COMPLETED
    C-->>G: /mission/ui_state (waiting_departure_confirm=true, FC-07)
    U->>G: 출발 확인 클릭
    G->>C: IF-02 POST /api/missions/{id}/departure -> /ui/confirm_departure (confirmed=true)
    C->>N: IF-06 /robot2/execute_route (TASK_GUIDE_ESCORT, safe_arrival_pose)
    N-->>C: STATUS_COMPLETED
    C-->>G: /mission/ui_state (ARRIVED_HANDOFF, 직원 확인·인계 안내)
```

### 5-2. 예외 흐름 (거절·재탐색 / 경로 차단·통신 오류 / 현장 가림)

```mermaid
sequenceDiagram
    participant U as UserView / StaffView
    participant G as /trace_gateway_node
    participant C as /trace_coordinator_node
    participant P as /trace_perception_node
    participant N as /robot{1,2}/trace_navigation_node (PC A/B)
    participant M as /trace_health_monitor_node

    alt A. 후보 거절 (아니요 → 60cm 블락 + 일반 분실물 DB 기록 후 탐색 재개)
        U->>G: IF-02 decision (accept=false)
        G->>C: /ui/confirm_candidate (accept=false)
        C->>C: Depth + RobotPose(Odom+AMCL) 결합 후보 object_pose를 rejected_points에 추가 & 일반 분실물(found_items)로 DB 기록
        C->>P: IF-05 /robot{1,2}/set_perception_mode (MODE_ACTIVE_SEARCH + 최신 rejected_points)
        C->>N: IF-06 /robot{1,2}/nav_control (CMD_RESUME) / 잔여 웨이포인트 ExecuteRoute 재개
    else A-2. 지정 장소 미발견 → 2단계 전체 탐색 → 최종 미발견 시 전화번호 접수 후 종료
        N-->>C: 사용자 지정 순서 웨이포인트 전수 완료 (후보 없음)
        C->>N: IF-06 미방문 전체 구역(zones.yaml) 비겹침 분할 ExecuteRoute(TASK_SEARCH) 자동 전환
        N-->>C: 전체 구역 탐색 완료 (최종 미발견)
        C->>P: IF-05 /robot{1,2}/set_perception_mode (MODE_IDLE)
        C-->>G: /mission/ui_state (NOT_FOUND, 전화번호 입력 요청)
        G-->>U: WS /ws/status (이용객 전화번호 입력 후 report_contacts 저장 · 미션 종료)
    else B. 타 조 로봇 또는 장애물로 경로 차단 (도크 복귀 후 실패 · 다시 찾기 최대 3회 제한)
        N->>N: Nav2 ABORTED -> 대기 및 재시도 한도 초과
        N-->>C: IF-06 ExecuteRoute Result (STATUS_BLOCKED, unverified_zones)
        C->>N: IF-06 타 로봇 진행 중 이동 먼저 취소 (NavControl CMD_STOP / Goal Cancel)
        C->>P: IF-05 /robot{1,2}/set_perception_mode (MODE_IDLE)
        C->>N: IF-06 두 로봇 dock_approach_poses 도크 복귀 (TASK_RETURN_DOCK=5 확정, 충전기 앞 대기 위치 기준)
        C-->>G: /mission/ui_state (status_message="경로가 막혀 대기 위치로 복귀 중입니다.")
        N-->>C: 두 로봇 복귀 완료 (복귀 불가 시 현 위치 정지)
        C-->>G: /mission/ui_state (실패 ABORTED 기록 후 자동 IDLE 전환: 3회 미만이면 [다시 찾기] 허용, 3회 초과 시 차단·전화번호/직원 안내)
        G-->>U: WS /ws/status (3회 미만: [다시 찾기] 새 신고 가능 / 3회 초과: 재탐색 차단 및 문의 안내)
    else C. 통신·비전·위치 이상 감지
        M->>M: IF-07 RobotPose / IF-04 PerceptionStatus(1Hz) 타임아웃 또는 공분산 초과
        M-->>C: IF-08 /system/health_status (SystemHealth, SEVERITY_CRITICAL, ERR_COMM_LOST)
        M-->>G: IF-08 /system/health_status
        C->>N: IF-06 /robot{1,2}/nav_control (CMD_STOP, 가능 시)
        C-->>G: /mission/ui_state (FC-09, PAUSED_FAULT)
    else D. 현장 관찰 중 지속 미확인
        P->>P: MODE_GUARD 미검출 시간 임계 초과 (초기 기준 5초, TBD)
        P-->>C: IF-04 /robot{1,2}/perception/guard_alert (GuardAlert, is_missing=true)
        C-->>G: /mission/ui_state (안내 유지 + 확인 불가 상태 문구)
        G-->>U: 확인 불가 알림 (가림/인식 실패 가능, 도난 단정 표현 배제)
    end
```

---

## 6. 통신 인터페이스 명세 (ICD: `IF-01` ~ `IF-08` & REST/WS API)

문서에 표기된 `/robot{1,2}/camera/rgb/compressed`, `/robot{1,2}/camera/depth`는 논리 토픽명이며, 실물 TB4 OAK-D 실제 토픽명(`ros2 topic list` 확인값) 등 로봇 벤더·버전 의존 이름은 `trace_params.yaml`의 `camera_rgb_topic_template` / `camera_depth_topic_template` 파라미터로 주입해 매핑한다. 커스텀 IDL의 상세 필드 정의는 [04_detailed_design.md](./04_detailed_design.md#2-ros-2-커스텀-인터페이스-상세-스키마-trace_interfaces--14종)를 단일 원본으로 삼는다.

### 6-1. 모듈 간 통합 인터페이스 및 QoS

| ID | 연결 구간 | ROS 2 채널 / 타입 (또는 HTTP/WS) | QoS 프로필 | 방향 | 관련 SR | 통합 테스트 (IT) |
| --- | --- | --- | --- | --- | --- | --- |
| `IF-01` | UI ↔ Gateway ↔ Coordinator | `POST /api/missions` → `/ui/submit_request` (`SubmitLostItem.srv`), `GET /api/zones`, `/mission/ui_state` (`MissionUiState.msg`) → `WS /ws/status` | `/mission/ui_state`: `RELIABLE`, `TRANSIENT_LOCAL` | 양방향 | `SR-01`, `SR-09` | `IT-01`: 미션 시작 시 두 로봇에 비중복 구역이 할당되고 `TRANSIENT_LOCAL` 초기 상태 포함 실시간 UI 반영 확인 |
| `IF-02` | UI ↔ Gateway ↔ Coordinator | `/ui/confirm_candidate` (`ConfirmCandidate.srv`), `/ui/confirm_departure` (`ConfirmDeparture.srv`), `/ui/control_mission` (`ControlMission.srv`) | Service 기본 (`RELIABLE`) | UI → Coord | `SR-05`, `SR-06`, `SR-07`, `SR-09` | `IT-02`: `REJECT` 시 거절 목록 전달·탐색 재개, `ACCEPT` 시 역할 전환, 출발 확인 및 직원 재개/중단/종료 제어 확인 |
| `IF-03` | Robot Camera ↔ Perception | `/robot{1,2}/camera/rgb/compressed` (`CompressedImage`), `/robot{1,2}/camera/depth` (전방 RGB-D 2~3fps) | `BEST_EFFORT` (`SensorData`), `KEEP_LAST(1)` | Robot → Percep | `SR-04`, `SR-08`, `SR-NFR-01` | `IT-03`: 두 로봇의 전방 압축 RGB-D 영상이 중앙 PC에서 타임스탬프와 함께 정상 디코딩·정렬되는지 확인 |
| `IF-04` | Perception ↔ Coordinator / Monitor | `/robot{1,2}/perception/detections` (`DetectionEvent.msg`), `/robot{1,2}/perception/guard_alert` (`GuardAlert.msg`), `/robot{1,2}/perception/status` (`PerceptionStatus.msg`, 1Hz) | `RELIABLE`, `KEEP_LAST(10)` (status: `KEEP_LAST(5)`) | Percep → Coord / Mon | `SR-04`, `SR-05`, `SR-08` | `IT-04`: 6중 검증 통과 후보 수신 시 양쪽 로봇 `PAUSE`, JPEG 팝업 표시, 5초 미확인 경보(초기 기준, 실장비 검증 후 확정), 1Hz 추론 감시 확인 |
| `IF-05` | Coordinator ↔ Perception | `/robot{1,2}/set_perception_mode` (`SetPerceptionMode.srv`) *(과거 순찰 DB 조회는 관제 로컬 SQLite 직접 조회)* | Service 기본 (`RELIABLE`) | Coord ↔ Percep | `SR-04`, `SR-05`, `SR-06`, `SR-08` | `IT-05`: 비전 모드 전환, `rejected_points`·`active_zones` 동기화 확인 |
| `IF-06` | Coordinator ↔ Navigation ↔ Nav2 | `/robot{1,2}/execute_route` (`ExecuteRoute.action`), `/robot{1,2}/nav_control` (`NavControl.srv`), `/navigation/validate_path` (`ValidatePath.srv`) | Action/Service 기본 (`RELIABLE`) | Coord ↔ Nav ↔ Nav2 | `SR-03`, `SR-06`, `SR-07`, `SR-NFR-04` | `IT-06`: 분할 탐색·`verified_zones`/`unverified_zones` 반환, `PAUSE`/`RESUME`/`STOP`, GUIDE 안전 지점(1~1.5m) 안내 확인 |
| `IF-07` | Localization/Nav ↔ Coord / Percep / Monitor | `/robot{1,2}/robot_pose` (`RobotPose.msg`, `TF map->base_link` 10~20Hz) | `BEST_EFFORT`, `KEEP_LAST(5)` | Nav (PC A/B) → 관제 PC 노드 | `SR-02`, `SR-NFR-05` | `IT-07`: 정지·주행 중 모두 공통 `map` 프레임에서 두 로봇 위치와 공분산이 끊김 없이 수신되는지 확인 |
| `IF-08` | Health Monitor ↔ Coordinator / Gateway | `/system/health_status` (`SystemHealth.msg`) | `RELIABLE`, `TRANSIENT_LOCAL` | Mon → Coord / GW | `SR-09`, `SR-NFR-04`, `SR-NFR-05` | `IT-08`: 통신·위치·카메라·AI 단절 시 `severity`/`error_code` 전파 및 안전 정지·UI 경고 확인 |

### 6-2. 웹 게이트웨이 REST / WebSocket 엔드포인트 명세

| 엔드포인트 | 메서드 | 요청 JSON / 파라미터 | 응답 JSON (성공) | 연결 ROS 2 인터페이스 |
| --- | --- | --- | --- | --- |
| `/api/zones` | `GET` | 없음 | `{ "map_frame": "map", "zones": [...], "user_wait_zones": [...] }` | `zones.yaml` 직접 조회 |
| `/api/missions` | `POST` | `{ "item_type": "가방", "color": "검정", "features": "...", "selected_zones": ["ZONE_A", "ZONE_B"] }` | `{ "accepted": true, "mission_id": "<id>", "message": "" }` | `/ui/submit_request` (`SubmitLostItem.srv`, 길 막힘 도크 복귀 후 `[다시 찾기]` 최대 3회도 본 API로 새 신고 호출 확정) |
| `/api/candidates/{candidate_id}/decision` | `POST` | `{ "mission_id": "<id>", "accept": true \| false }` | `{ "processed": true, "message": "" }` | `/ui/confirm_candidate` (`ConfirmCandidate.srv`) |
| `/api/missions/{mission_id}/departure` | `POST` | `{ "confirmed": true }` | `{ "started": true, "message": "" }` | `/ui/confirm_departure` (`ConfirmDeparture.srv`) |
| `/api/missions/{mission_id}/contact` | `POST` | `{ "phone": "010-1234-5678" }` | `{ "saved": true, "message": "" }` | 로컬 SQLite `report_contacts` 직접 저장 (전체 탐색 미발견 결과 화면(⑥) · 길 막힘 3회 초과 시 전화번호 등록 확정) |
| `/api/missions/{mission_id}/control` | `POST` | `{ "command": "RESUME" \| "ABORT" \| "FINISH", "reason": "..." }` | `{ "success": true, "message": "" }` | `/ui/control_mission` (`ControlMission.srv`, 직원 전용 장애 복구 제어) |
| 로그인, 가입, 신고 목록, 유실물, 관측, 미해결 요청 | - | - | - | 직원·관리자 화면용. 형식은 [trace_ui README](../ros2_ws/src/trace_ui/README.md#rest--websocket) 참조 |
| `/ws/status` | `WS` | 구독 연결 유지 | `MissionUiState.msg` 1:1 매핑 JSON 푸시 + `SystemHealth` 최신 상태 | `/mission/ui_state`, `/system/health_status` |

---

## 7. 공유 데이터 스키마

### 7-1. 구역 정의 파일 (`trace_bringup/config/zones.yaml`)

> 실측 좌표의 유일한 원본은 [ros2_ws/src/trace_bringup/config/zones.yaml](../ros2_ws/src/trace_bringup/config/zones.yaml)이며, 문서에 좌표를 중복 관리하지 않는다. 아래는 현재 스키마 구조 요약이다.

```yaml
map_frame: map
zones:
  - zone_id: zone_a          # zone_a, zone_b, zone_c (3개 구역)
    name: "탐색 구역 A"
    search_waypoints:
      - { x: 0.0, y: 0.0, yaw: 0.0 }   # 방 입구·안 실측 좌표는 zones.yaml 원본 참조
    safe_arrival_pose: { x: 0.0, y: 0.0, yaw: 0.0 }
user_wait_zones:
  # 임시 좌표: 도킹 전 위치 두 곳의 중간값으로 정했고 현장에서 재지 않았다. 값은 zones.yaml 원본 참조
  - zone_id: wait_desk
    name: "안내 데스크 앞 대기 지점"
    pose: { x: 0.0, y: 0.0, yaw: 0.0 }
dock_approach_poses:
  - robot_ns: robot1
    pose: { x: 0.0, y: 0.0, yaw: 0.0 } # 실측 좌표는 zones.yaml 원본 참조
  - robot_ns: robot2
    pose: { x: 0.0, y: 0.0, yaw: 0.0 }
```

### 7-2. 논리 데이터 구조 (`MissionSession`, `CandidateRecord`)

| 엔티티 | 필드 | 타입 / 예시 | 설명 |
| --- | --- | --- | --- |
| `MissionSession` | `mission_id` | `string` (UUID) | 단일 탐색 요청 식별자 |
| `MissionSession` | `query_text` | `string` | 이용객 입력 원문(예: `검은 가방`) |
| `MissionSession` | `text_prompts` | `list[string]` | OPUS-MT 한→영 변환 후 `YOLOE-26n/26s`에 전달할 영문 프롬프트 목록(예: `["black bag"]`) |
| `MissionSession` | `robot_namespaces` | `list[string]` | 운용 로봇 2대 네임스페이스 고정 (`["robot1", "robot2"]`) |
| `MissionSession` | `user_wait_zone_id` | `string` | 이용객 대기 지점 식별자 |
| `MissionSession` | `state` | `enum` | 현재 미션 FSM 상태 (`04_detailed_design.md` 참조) |
| `MissionSession` | `guard_robot`, `guide_robot` | `string \| null` | 역할 전환 후 확정된 현장 관찰 / 안내 로봇 |
| `MissionSession` | `rejected_points` | `list[Point]` | `아니요`로 거절된 후보의 `map` 좌표 목록 (`SetPerceptionMode.srv`로 동기화) |
| `CandidateRecord` | `candidate_id` | `string` (UUID) | 개별 후보 식별자 |
| `CandidateRecord` | `robot_id` | `string` | 발견 로봇 식별자(`"robot1"` / `"robot2"`) |
| `CandidateRecord` | `mission_id` | `string` | 정기 순찰 기록 시 `""`, 사용자 탐색 중이면 활성 미션 ID |
| `CandidateRecord` | `mode` | `uint8` | 탐지 당시 비전 모드 (`SetPerceptionMode.MODE_*`) |
| `CandidateRecord` | `zone_id` | `string` | 발견 지점이 속한 사전 등록 구역 ID |
| `CandidateRecord` | `object_pose` | `Point` | 추정된 물품 기준점의 `map` 좌표 `(x, y, z)` |
| `CandidateRecord` | `label` | `string` | 매칭된 영문 물품명(예: `"black bag"`) |
| `CandidateRecord` | `confidence` | `float` | `YOLOE-26n/26s` 출력 후보 점수(단독 정답·소유권·확률 비교 금지) |
| `CandidateRecord` | `snapshot_jpeg` | `CompressedImage` | 6중 검증 통과 후보의 가장 선명한 JPEG 1장(`DetectionEvent.msg` 전송) |
| `CandidateRecord` | `status` | `enum` | `PENDING` / `ACCEPTED` / `REJECTED` (Coordinator 단독 전이) |

### 7-3. `WS /ws/status` 브로드캐스트 JSON 예시 (`MissionUiState.msg` + `SystemHealth.msg` 1:1 매핑)
```json
{
  "mission_id": "550e8400-e29b-41d4-a716-446655440000",
  "fc_stage": "FC-06",
  "robot1_role": 2,
  "robot2_role": 2,
  "robot1_pose": {
    "header": { "frame_id": "map" },
    "pose": { "position": { "x": -2.21, "y": 2.88, "z": 0.0 }, "orientation": { "z": 0.62, "w": 0.78 } }
  },
  "robot2_pose": {
    "header": { "frame_id": "map" },
    "pose": { "position": { "x": -0.52, "y": 2.40, "z": 0.0 }, "orientation": { "z": 0.74, "w": 0.67 } }
  },
  "has_pending_candidate": true,
  "pending_candidate": {
    "robot_id": "robot1",
    "mission_id": "550e8400-e29b-41d4-a716-446655440000",
    "candidate_id": "cand-001",
    "mode": 3,
    "label": "black bag",
    "confidence": 0.64,
    "object_pose": { "x": -2.07, "y": 4.07, "z": 0.0 },
    "zone_id": "zone_a",
    "snapshot_jpeg_base64": "<base64-encoded-jpeg>"
  },
  "waiting_departure_confirm": false,
  "status_message": "후보 사진을 확인해 주세요.",
  "system_health": [
    {
      "robot_id": "",
      "is_ready": true,
      "severity": 0,
      "fault_module": "",
      "error_code": "",
      "last_seen_sec": -1.0,
      "recoverable": true,
      "message": "시스템 정상 대기 중"
    },
    {
      "robot_id": "robot1",
      "is_ready": true,
      "severity": 0,
      "fault_module": "",
      "error_code": "",
      "last_seen_sec": 0.1,
      "recoverable": true,
      "message": ""
    },
    {
      "robot_id": "robot2",
      "is_ready": true,
      "severity": 0,
      "fault_module": "",
      "error_code": "",
      "last_seen_sec": 0.1,
      "recoverable": true,
      "message": ""
    }
  ]
}
```
