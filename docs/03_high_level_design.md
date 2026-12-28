# 03. High Level Design (HLD) — TRACE

> `[기준 아키텍처 초안 — 파트 간 공통 계약 기준선; 내부 구현 기술은 각 담당자 자율]`  
> **문서 성격:** V-모델 3단계(High Level Design) 기준 문서 — 대응 검증 단계: **Integration Testing (`IT-01` ~ `IT-08`)**  
> **상위 문서:** [02_system_requirements.md](./02_system_requirements.md)  
> **짝 문서:** [04_detailed_design.md](./04_detailed_design.md) (폴더구조·커스텀 IDL·코드 흐름·FSM·파라미터)

---

## 1. 주요 아키텍처 결정 (`ADR-01` ~ `ADR-05`)

| ID | 결정 내용 | 근거 및 제약 |
| --- | --- | --- |
| `ADR-01` | **TurtleBot 4 멀티로봇 네임스페이스 분리:** `/robot1`, `/robot2`로 ROS 2 네임스페이스를 분리하고, 사전 제작된 공통 지도(`map` 프레임) 위에서 개별 AMCL·Nav2를 운용한다. | TurtleBot 4 공식 다중 로봇 구성 가이드 참고. 공통 좌표계를 유지해야 구역 분할·후보 좌표 억제·안전 도착점 안내가 가능하다. |
| `ADR-02` | **비전 추론 중앙 PC 오프로딩:** 객체 탐지 추론을 로봇 보드가 아닌 중앙 PC(노트북/워크스테이션)에서 수행한다. | 사전 학습 대형 모델(1안) 실행 자원을 확보하기 위함. 무선 네트워크의 압축 영상 전송 대역폭과 지연은 실장비 PoC로 검증한다(`SR-NFR-01`). |
| `ADR-03` | **`Detector Adapter` 추상 경계 도입:** `Perception Service` 내부에 어댑터 계층을 두고 앞단에 한→영 프롬프트 정규화기를 배치한다. 기준 모델은 **`Grounding DINO` (`Swin-T`)**로 확정하며, 제로샷 체크포인트 ↔ 도메인 부분 파인튜닝 체크포인트(또는 추론 백엔드 `Transformers` / `MMDetection`)를 동일 인터페이스로 교체한다. | 추론 가중치나 백엔드를 교체하더라도 상위 코디네이터·UI·내비게이션 계약을 변경하지 않도록 격리한다. |
| `ADR-04` | **직원 승인 게이트 확장성 확보:** 교육장 모형 시연에서는 이용객 `맞아요` 확인 후 역할 전환으로 바로 진입하되, 실제 공항 확장 시 확인과 역할 전환 사이에 직원 승인 게이트(`require_staff_approval`)를 켤 수 있는 흐름으로 설계한다. | 실제 공항에서는 방치 가방 보안 확인 및 이동 허가가 이용객 화면 확인보다 우선한다는 운영 제약을 구조적으로 반영한다. |
| `ADR-05` | **파트 간 프로세스 격리 및 코디네이터 단일 SSOT 구조:** 주행(`trace_navigation`), 비전(`trace_perception`), 코디네이터(`trace_coordinator`), 건전성 감시(`trace_monitor`), 웹 게이트웨이(`trace_ui/backend`)를 독립 ROS 2 노드로 분리한다. 런타임 미션 상태는 오직 `/trace_coordinator_node`만 갱신(Single Writer)한다. | 3개 파트가 CLI/Mock 기반으로 서로 블로킹 없이 개발·단위 테스트할 수 있게 하고, 다중 노드 간 상태 불일치를 구조적으로 차단한다. |

---

## 2. 노드 구조 (ROS 2 Node & Process Architecture)

```mermaid
flowchart TD
    subgraph ClientLayer["Browser Client (웹 브라우저)"]
        UserUI["UserView (이용객: 요청, 후보 확인, 상태)"]
        StaffUI["StaffView (직원: 관제, 오류, 승인 확장)"]
    end

    subgraph CentralPC["Central PC (중앙 관제·추론 5개 독립 노드)"]
        GW["/trace_gateway_node (MOD-01 REST/WS 브리지)"]
        Coord["/trace_coordinator_node (MOD-02 FSM 단일 SSOT)"]
        Percep["/trace_perception_node (MOD-03 탐지·필터·가림 감시)"]
        Nav["/trace_navigation_node (MOD-04 Nav2 래핑·재시도)"]
        Mon["/trace_health_monitor_node (MOD-05 건전성·타임아웃)"]
    end

    subgraph SharedStore["MOD-06 Shared Storage (파일 시스템)"]
        Cfg["trace_bringup/config (zones.yaml, trace_params.yaml, map.yaml)"]
        Snap["runtime/snapshots/{mission_id}/{candidate_id}.jpg"]
        Logs["runtime/logs (시연·오류 로그)"]
    end

    subgraph Robot1["Robot 1 (/robot1)"]
        R1Cam["/robot1/camera/image_raw/compressed"]
        R1Loc["/robot1/amcl_pose"]
        R1Nav["/robot1/navigate_to_pose (Nav2)"]
    end

    subgraph Robot2["Robot 2 (/robot2)"]
        R2Cam["/robot2/camera/image_raw/compressed"]
        R2Loc["/robot2/amcl_pose"]
        R2Nav["/robot2/navigate_to_pose (Nav2)"]
    end

    UserUI <-->|"IF-01, IF-02 (REST / WS)"| GW
    StaffUI <-->|"IF-01, IF-02 (REST / WS)"| GW
    GW -->|"IF-01, IF-02 (ROS 2 Service)"| Coord
    Coord -->|"IF-01 /trace/mission_status"| GW
    GW -->|"IF-01 NormalizePrompt"| Percep

    Coord -->|"IF-05 SetDetectionMode"| Percep
    Percep -->|"IF-04 /trace/candidate_event"| Coord
    Coord <-->|"IF-06 NavigateRobot Action"| Nav
    Nav <--> R1Nav
    Nav <--> R2Nav

    R1Cam -->|"IF-03 Image"| Percep
    R2Cam -->|"IF-03 Image"| Percep

    R1Loc -->|"IF-07 Pose"| Coord
    R2Loc -->|"IF-07 Pose"| Coord
    R1Loc -->|"IF-07 Pose"| Percep
    R2Loc -->|"IF-07 Pose"| Percep
    R1Loc -->|"IF-07 Pose"| Mon
    R2Loc -->|"IF-07 Pose"| Mon

    Mon -->|"IF-08 /trace/system_health"| Coord
    Mon -->|"IF-08 /trace/system_health"| GW

    Cfg -.->|"Launch 로드"| Coord
    Cfg -.->|"GET /api/zones"| GW
    Cfg -.->|"Launch 로드"| Percep
    Cfg -.->|"Launch 로드"| Nav
    Cfg -.->|"Launch 로드"| Mon
    Percep -->|"Write-once 저장"| Snap
    Snap -.->|"정적 서빙 GET /snapshots"| GW
    Coord --> Logs
```

### 2-1. 노드별 입출력 포트 및 담당 자율 범위

| 노드명 (모듈) | 실행 위치 | Subscribe | Publish | Service (Server / Client) | Action (Server / Client) | 담당자 기술 자율 영역 |
| --- | --- | --- | --- | --- | --- | --- |
| `/trace_gateway_node` (`MOD-01`) | 중앙 PC | `/trace/mission_status`, `/trace/system_health` | — | Client: `/trace/start_mission`, `/trace/submit_decision`, `/trace/control_mission`, `/trace/normalize_prompt` | — | 웹 서버 프레임워크(FastAPI/aiohttp 등), 정적 서빙 방식, `Frontend` 프레임워크(React/Vue/Vanilla 등) |
| `/trace_coordinator_node` (`MOD-02`) | 중앙 PC | `/trace/candidate_event`, `/trace/system_health`, `/robot{1,2}/amcl_pose` | `/trace/mission_status` | Server: `/trace/start_mission`, `/trace/submit_decision`, `/trace/control_mission` / Client: `/trace/set_detection_mode`, `/trace/normalize_prompt` | Client: `/trace/navigate_robot` | FSM 구현 라이브러리 유무, 내부 스레드/비동기 executor 구성, 로그 직렬화 포맷 |
| `/trace_perception_node` (`MOD-03`) | 중앙 PC | `/robot{1,2}/camera/image_raw/compressed`, `/robot{1,2}/amcl_pose` (선택: Depth/CameraInfo) | `/trace/candidate_event` | Server: `/trace/set_detection_mode`, `/trace/normalize_prompt` | — | 한→영 변환 수단(오프라인 사전/경량 모델/API), `Grounding DINO` 로더(`Transformers`/`MMDetection`), 파인튜닝/LoRA 세부 기법, 3D 역투영 여부 |
| `/trace_navigation_node` (`MOD-04`) | 중앙 PC | — | — | — | Server: `/trace/navigate_robot` / Client: `/robot{1,2}/navigate_to_pose` | Nav2 파라미터 튜닝, 코스트맵/복구 동작 플러그인, 경로 차단 대기/재시도 내부 구현 |
| `/trace_health_monitor_node` (`MOD-05`) | 중앙 PC | `/robot{1,2}/amcl_pose`, `/robot{1,2}/camera/image_raw/compressed` (헤더/수신시각) | `/trace/system_health` | — | — | 공분산 이상 판정 수학적 계산 방식, 추가 진단 항목 확장 |

*참고:* 프론트엔드와 게이트웨이 백엔드 간 통신은 JSON REST/WebSocket 규약만 고정하므로, 프론트엔드 담당자는 ROS 2 설치 없이 Mock 서버로 Day 1부터 병렬 개발할 수 있다.

---

## 3. 서브시스템 책임 분해 (`MOD-01` ~ `MOD-06`)

| ID | 모듈명 | 대응 노드 / 저장소 | 핵심 책임 | 관련 SR |
| --- | --- | --- | --- | --- |
| `MOD-01` | UI Client & Web Gateway | `UserView` / `StaffView` + `/trace_gateway_node` | 이용객 요청 입력·번역 검색어 확인 UI, 후보 사진·`맞아요`/`아니요` 버튼, 직원 관제·오류 대시보드, Stateless REST/WS ↔ ROS 2 중계 및 스냅샷 정적 서빙 | `SR-01`, `SR-05`, `SR-08`, `SR-09` |
| `MOD-02` | Mission Coordinator | `/trace_coordinator_node` | 미션·로봇 FSM 단일 SSOT, 2대 로봇(`/robot1`, `/robot2`) 구역·웨이포인트 분배, 후보 확인 대기(동시 팝업 차단) 및 거절 이력 관리, 대칭 역할 전환 오케스트레이션 | `SR-02`, `SR-03`, `SR-05`, `SR-06`, `SR-07`, `SR-09` |
| `MOD-03` | Perception Service | `/trace_perception_node` | 두 로봇 카메라 프레임 수신, 한→영 프롬프트 정규화, 탐지 모드(`OFF`/`SEARCH`/`GUARD`) 제어, 어댑터 기반 `Grounding DINO` 후보 검출·스냅샷 Write-once 저장, 연속 프레임 안정화, 현장 가림 감시 | `SR-04`, `SR-08`, `SR-NFR-01`, `SR-NFR-02` |
| `MOD-04` | Multi-Robot Navigation Wrapper | `/trace_navigation_node` ↔ 로봇 1·2 Nav2 | 공통 `map` 좌표계 기반 `/robot{1,2}/navigate_to_pose` 호출, 목표 취소/재시도, 경로 차단(`STATUS_BLOCKED`) 결과 정규화 | `SR-02`, `SR-03`, `SR-07`, `SR-NFR-04` |
| `MOD-05` | Health & Safety Monitor | `/trace_health_monitor_node` | 로봇별 pose/카메라 수신 주기 감시, 위치 추정 공분산 이상 감시, 통신 끊김·위치 이탈 시 건전성 이벤트 발행 | `SR-09`, `SR-NFR-04`, `SR-NFR-05` |
| `MOD-06` | Map/Zone & Snapshot Store | `trace_bringup/config` + `runtime/` | 공통 지도(`map.yaml`), 사전 등록 구역 정의(`zones.yaml`), 런타임 파라미터(`trace_params.yaml`), 후보 BBox 스냅샷 이미지 및 시연·오류 로그 보관 | `SR-01`, `SR-02`, `SR-04`, `SR-05`, `SR-NFR-03` |

---

## 4. SSOT (Single Source of Truth) 및 데이터 소유권 규약

| # | 데이터 도메인 | 유일한 원본 (SSOT / Single Writer) | 저장 형태 / 전파 채널 | 읽기 전용 소비자 (Readers) | 불변·동기화 규칙 |
| --- | --- | --- | --- | --- | --- |
| 1 | 공통 지도 및 사전 등록 구역 | `trace_bringup/maps/map.yaml` + `trace_bringup/config/zones.yaml` | YAML 파일 (Git 관리) | 전체 노드, 브라우저 UI (`GET /api/zones`) | 노드·프론트엔드 내부에 좌표·구역명 하드코딩 금지 |
| 2 | 런타임 설정 파라미터 | `trace_bringup/config/trace_params.yaml` | ROS 2 YAML 파라미터 파일 | 중앙 PC 5개 노드 (launch 일괄 주입) | 코드 내 임계값·토픽명 중복 상수 정의 금지 |
| 3 | 미션·로봇 상태 및 세션 (`MissionSession`) | `/trace_coordinator_node` 메모리 | `/trace/mission_status` (`TransientLocal`) | `/trace_gateway_node`, 브라우저 UI | Gateway·Frontend는 상태를 자체 추론하지 않고 수신 스냅샷만 그대로 반영 |
| 4 | 거절 후보 좌표 목록 (`rejected_poses`) | `/trace_coordinator_node` (`MissionSession.rejected_poses`) | `SetDetectionMode.srv` 요청 페이로드 | `/trace_perception_node` | Perception은 거절 목록을 독자 영구 저장하지 않고 서비스 호출로 받은 최신 목록만 사용 |
| 5 | 후보 스냅샷 이미지 및 승인 상태 | 이미지 파일: `/trace_perception_node` / 승인 상태: `/trace_coordinator_node` | 파일: `runtime/snapshots/{mission_id}/{candidate_id}.jpg` / 상태: `MissionStatus` | UI (`GET /snapshots/...`), Gateway | 이미지는 Write-once 불변 생성(덮어쓰기 금지), `PENDING`/`ACCEPTED`/`REJECTED` 전이는 Coordinator 단독 수행 |
| 6 | 로봇 실시간 위치 | 각 로봇 AMCL (`/robot{1,2}/amcl_pose`) | ROS 2 Topic (`frame_id: map`) | Coordinator, Perception, Health Monitor | 모듈 간 `odom` 등 로봇 로컬 프레임 좌표 직접 공유 금지(`map` 프레임 통일) |
| 7 | 통신·위치·노드 건전성 | `/trace_health_monitor_node` | `/trace/system_health` | Coordinator, Gateway, UI | 타임아웃·공분산 이상 판정 기준을 Monitor 한 곳에 집중 |

---

## 5. 핵심 시퀀스 다이어그램

### 5-1. 정상 흐름 (탐색 → 원격 확인 → 대칭 역할 전환 → 안내)

```mermaid
sequenceDiagram
    participant U as UserView
    participant G as /trace_gateway_node
    participant C as /trace_coordinator_node
    participant P as /trace_perception_node
    participant N as /trace_navigation_node
    participant R1 as Robot 1 (발견 예)
    participant R2 as Robot 2 (안내 예)

    U->>G: POST /api/prompts/normalize (검은 가방)
    opt 변환 영문 검색어 사용자 확인 활성화 시
        G->>P: IF-01 /trace/normalize_prompt
        P-->>G: normalized_prompt ("black bag .")
        G-->>U: 확인 및 수정 UI 응답
    end

    U->>G: IF-01 POST /api/missions
    G->>C: /trace/start_mission
    C->>P: IF-05 /trace/set_detection_mode (MODE_SEARCH)
    C->>N: IF-06 NavigateRobot (robot1, 구역 A)
    C->>N: IF-06 NavigateRobot (robot2, 구역 B)
    N->>R1: /robot1/navigate_to_pose
    N->>R2: /robot2/navigate_to_pose

    R1->>P: IF-03 압축 영상 스트림
    R2->>P: IF-03 압축 영상 스트림
    P->>P: 탐지 + K/N 필터 + 스냅샷 Write-once 저장
    P-->>C: IF-04 /trace/candidate_event (CANDIDATE_FOUND)

    C->>N: 양쪽 Goal Cancel (발견 정지 + 타 로봇 대기로 동시 팝업 차단)
    C->>P: IF-05 set_detection_mode (MODE_OFF)
    C-->>G: /trace/mission_status (WAITING_USER_CONFIRM)
    G-->>U: WS /ws/status (후보 사진 팝업)

    U->>G: 맞아요 선택
    G->>C: IF-02 POST /api/candidates/{id}/decision -> /trace/submit_decision (ACCEPT)
    Note over C: 실공항 확장 시 require_staff_approval 승인 게이트 통과

    C->>P: IF-05 set_detection_mode (robot1=MODE_GUARD, robot2=MODE_OFF)
    C->>N: IF-06 NavigateRobot (robot2, user_wait_zone, MOVE_TO_USER)
    N->>R2: /robot2/navigate_to_pose
    N-->>C: STATUS_SUCCEEDED
    C-->>G: /trace/mission_status (ROLE_SWITCHING, 출발 대기)
    U->>G: 출발 확인 클릭
    G->>C: IF-02 /trace/control_mission (CONFIRM_DEPARTURE)
    C->>N: IF-06 NavigateRobot (robot2, safe_arrival_pose, GUIDE_TO_SAFE_POSE)
    N-->>C: STATUS_SUCCEEDED
    C-->>G: /trace/mission_status (ARRIVED_HANDOFF)
```

### 5-2. 예외 흐름 (거절·재탐색 / 경로 차단·통신 오류 / 현장 가림)

```mermaid
sequenceDiagram
    participant U as UserView / StaffView
    participant G as /trace_gateway_node
    participant C as /trace_coordinator_node
    participant P as /trace_perception_node
    participant N as /trace_navigation_node
    participant M as /trace_health_monitor_node

    alt A. 후보 거절 (아니요)
        U->>G: IF-02 decision (REJECT)
        G->>C: /trace/submit_decision (REJECT)
        C->>C: rejected_poses에 후보 좌표 추가
        C->>P: IF-05 set_detection_mode (MODE_SEARCH + 최신 rejected_poses)
        C->>N: IF-06 중단 웨이포인트부터 양쪽 탐색 재개
    else B. 타 조 로봇 또는 장애물로 경로 차단
        N->>N: Nav2 ABORTED -> 대기 및 재시도 한도 초과
        N-->>C: IF-06 Result (STATUS_BLOCKED, ERR_PATH_BLOCKED)
        C->>N: 활성 Goal Cancel
        C-->>G: /trace/mission_status (PAUSED_FAULT, ERR_PATH_BLOCKED)
        G-->>U: WS /ws/status (담당자 확인 요청)
    else C. 통신 끊김 감지
        M->>M: IF-07 pose / heartbeat 타임아웃 초과
        M-->>C: IF-08 /trace/system_health (ERR_COMM_LOST)
        M-->>G: IF-08 /trace/system_health
        C->>N: 활성 Goal Cancel (가능 시)
        C-->>G: /trace/mission_status (PAUSED_FAULT, ERR_COMM_LOST)
    else D. 현장 관찰 중 지속 미확인
        P->>P: GUARD 모드 미검출 시간 임계 초과
        P-->>C: IF-04 /trace/candidate_event (VISIBILITY_LOST)
        C-->>G: /trace/mission_status (안내 유지 + ERR_GUARD_VISIBILITY_LOST)
        G-->>U: 확인 불가 알림 (가림/인식 실패 가능, 도난 단정 표현 배제)
    end
```

---

## 6. 통신 인터페이스 명세 (ICD: `IF-01` ~ `IF-08` & REST/WS API)

카메라 토픽 등 로봇 벤더·버전 의존 이름은 `trace_params.yaml` 파라미터로 주입한다. 커스텀 IDL의 상세 필드 정의는 [04_detailed_design.md](./04_detailed_design.md#2-ros-2-커스텀-인터페이스-상세-스키마-trace_interfaces)를 단일 원본으로 삼는다.

### 6-1. 모듈 간 통합 인터페이스 및 QoS

| ID | 연결 구간 | ROS 2 채널 / 타입 (또는 HTTP/WS) | QoS 프로필 | 방향 | 관련 SR | 통합 테스트 (IT) |
| --- | --- | --- | --- | --- | --- | --- |
| `IF-01` | UI ↔ Gateway ↔ Coordinator / Perception | `POST /api/missions` → `/trace/start_mission` (`StartMission.srv`), `GET /api/zones`, `POST /api/prompts/normalize` → `/trace/normalize_prompt` (`NormalizePrompt.srv`), `/trace/mission_status` (`MissionStatus.msg`) → `WS /ws/status` | `/trace/mission_status`: `Reliable`, `TransientLocal`, `KeepLast(1)` | 양방향 | `SR-01`, `SR-09` | `IT-01`: 미션 시작 시 두 로봇에 비중복 구역 큐가 할당되고 `TransientLocal` 초기 상태 포함 실시간 UI 반영 확인 |
| `IF-02` | UI ↔ Gateway ↔ Coordinator | `POST /api/candidates/{id}/decision` → `/trace/submit_decision` (`SubmitDecision.srv`), `POST /api/missions/{id}/control` → `/trace/control_mission` (`ControlMission.srv`) | Service 기본 (`Reliable`) | UI → Coord | `SR-05`, `SR-06`, `SR-07`, `SR-09` | `IT-02`: `REJECT` 시 거절 목록 전달·탐색 재개, `ACCEPT` 시 역할 전환, `CONFIRM_DEPARTURE`/`RESUME`/`ABORT` 제어 확인 |
| `IF-03` | Robot Camera ↔ Perception / Monitor | `/robot{1,2}/camera/image_raw/compressed` (`sensor_msgs/msg/CompressedImage`, 선택: Depth/CameraInfo 파라미터 슬롯) | `BestEffort` (`SensorData`), `KeepLast(1)` | Robot → Percep / Mon | `SR-04`, `SR-08`, `SR-NFR-01` | `IT-03`: 두 로봇의 압축 영상이 중앙 PC에서 타임스탬프와 함께 정상 디코딩되는지 확인 |
| `IF-04` | Perception ↔ Coordinator | `/trace/candidate_event` (`trace_interfaces/msg/CandidateEvent`) | `Reliable`, `KeepLast(10)` | Percep → Coord | `SR-04`, `SR-05`, `SR-08` | `IT-04`: 후보 이벤트 수신 시 양쪽 로봇 정지/대기, 탐지 `OFF`, UI 팝업 표시 동기화 확인 |
| `IF-05` | Coordinator ↔ Perception | `/trace/set_detection_mode` (`trace_interfaces/srv/SetDetectionMode`) | Service 기본 (`Reliable`) | Coord → Percep | `SR-04`, `SR-05`, `SR-06`, `SR-08` | `IT-05`: 로봇별 `MODE_OFF`/`MODE_SEARCH`/`MODE_GUARD` 전환과 `rejected_poses` 동기화 확인 |
| `IF-06` | Coordinator ↔ Navigation ↔ Nav2 | `/trace/navigate_robot` (`trace_interfaces/action/NavigateRobot`) → 내부 `/robot{1,2}/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`) | Action 기본 | Coord ↔ Nav ↔ Nav2 | `SR-03`, `SR-06`, `SR-07`, `SR-NFR-04` | `IT-06`: 확인 직후 안내 로봇의 대기 지점→안전 도착 지점 순차 Goal 전송 및 차단 시 `STATUS_BLOCKED` 정규화 확인 |
| `IF-07` | Localization ↔ Coord / Percep / Monitor | `/robot{1,2}/amcl_pose` (`geometry_msgs/msg/PoseWithCovarianceStamped`) | `Reliable`, `KeepLast(1)` | Robot → 중앙 노드 | `SR-02`, `SR-NFR-05` | `IT-07`: 공통 `map` 프레임에서 두 로봇 위치가 좌표 왜곡 없이 동시에 수신되는지 확인 |
| `IF-08` | Health Monitor ↔ Coordinator / Gateway | `/trace/system_health` (`trace_interfaces/msg/SystemHealth`) | `Reliable`, `KeepLast(10)` | Mon → Coord / GW | `SR-09`, `SR-NFR-04`, `SR-NFR-05` | `IT-08`: 노드/네트워크 단절 시 오류 코드가 코디네이터 `PAUSED_FAULT` 정지 및 UI 경고로 전달되는지 확인 |

### 6-2. 웹 게이트웨이 REST / WebSocket 엔드포인트 명세

| 엔드포인트 | 메서드 | 요청 JSON / 파라미터 | 응답 JSON (성공) | 연결 ROS 2 인터페이스 |
| --- | --- | --- | --- | --- |
| `/api/zones` | `GET` | 없음 | `{ "map_frame": "map", "zones": [...], "user_wait_zones": [...] }` | `zones.yaml` 직접 조회 |
| `/api/prompts/normalize` | `POST` | `{ "query_text": "검은 가방" }` | `{ "accepted": true, "normalized_prompt": "black bag .", "message": "" }` | `/trace/normalize_prompt` |
| `/api/missions` | `POST` | `{ "query_text": "검은 가방", "search_prompt": "black bag .", "user_wait_zone_id": "wait_desk" }` | `{ "accepted": true, "mission_id": "<uuid>", "message": "" }` | `/trace/start_mission` |
| `/api/candidates/{candidate_id}/decision` | `POST` | `{ "mission_id": "<uuid>", "decision": "ACCEPT" \| "REJECT", "staff_approved": false }` | `{ "accepted": true, "message": "" }` | `/trace/submit_decision` |
| `/api/missions/{mission_id}/control` | `POST` | `{ "command": "CONFIRM_DEPARTURE" \| "STAFF_APPROVE" \| "RESUME" \| "ABORT" \| "CLOSE" }` | `{ "accepted": true, "message": "" }` | `/trace/control_mission` |
| `/snapshots/{mission_id}/{filename}` | `GET` | 경로 파라미터 | `image/jpeg` 바이너리 | `runtime/snapshots/` 정적 서빙 |
| `/ws/status` | `WS` | 구독 연결 유지 | `MissionStatus.msg` 1:1 매핑 JSON 푸시 + `system_health` 최신 배열 | `/trace/mission_status`, `/trace/system_health` |

---

## 7. 공유 데이터 스키마

### 7-1. 구역 정의 파일 (`trace_bringup/config/zones.yaml`)
```yaml
map_frame: map
zones:
  - zone_id: zone_a
    name: "대기 공간 A"
    search_waypoints:
      - { x: 1.2, y: 0.8, yaw: 0.0 }
      - { x: 2.5, y: 0.8, yaw: 1.57 }
    safe_arrival_pose: { x: 1.0, y: 0.2, yaw: 0.0 }
  - zone_id: zone_b
    name: "대기 공간 B"
    search_waypoints:
      - { x: 1.2, y: -1.0, yaw: 0.0 }
      - { x: 2.5, y: -1.0, yaw: -1.57 }
    safe_arrival_pose: { x: 1.0, y: -0.4, yaw: 0.0 }
user_wait_zones:
  - zone_id: wait_desk
    name: "안내 데스크 앞 대기 지점"
    pose: { x: 0.0, y: 0.0, yaw: 0.0 }
```

### 7-2. 논리 데이터 구조 (`MissionSession`, `CandidateRecord`)

| 엔티티 | 필드 | 타입 / 예시 | 설명 |
| --- | --- | --- | --- |
| `MissionSession` | `mission_id` | `string` (UUID) | 단일 탐색 요청 식별자 |
| `MissionSession` | `query_text` | `string` | 이용객 입력 원문(예: `검은 가방`) |
| `MissionSession` | `search_prompt` | `string` | `Grounding DINO` 전달 최종 영문 프롬프트(예: `black bag .`) |
| `MissionSession` | `robot_namespaces` | `list[string]` | 운용 로봇 2대 네임스페이스 고정 (`["robot1", "robot2"]`) |
| `MissionSession` | `user_wait_zone_id` | `string` | 이용객 대기 지점 식별자 |
| `MissionSession` | `state` | `enum` | 현재 미션 FSM 상태 (`04_detailed_design.md` 참조) |
| `MissionSession` | `guard_robot`, `guide_robot` | `string \| null` | 역할 전환 후 확정된 현장 관찰 / 안내 로봇 |
| `MissionSession` | `rejected_poses` | `list[Pose2D]` | `아니요`로 거절된 후보의 `map` 좌표 목록 |
| `CandidateRecord` | `candidate_id` | `string` (UUID) | 개별 후보 스냅샷 식별자 |
| `CandidateRecord` | `robot_ns` | `string` | 발견 로봇 네임스페이스(`robot1` / `robot2`) |
| `CandidateRecord` | `zone_id` | `string` | 발견 지점이 속한 사전 등록 구역 ID |
| `CandidateRecord` | `map_pose` | `Pose2D` | 추정된 물품(또는 발견 시 로봇)의 `map` 좌표 |
| `CandidateRecord` | `bbox` | `[x1, y1, x2, y2]` | 원본 프레임 기준 경계 상자 좌표 |
| `CandidateRecord` | `score` | `float` | 모델 출력 후보 점수(단독 정답·소유권·확률 비교 금지) |
| `CandidateRecord` | `image_uri` | `string` | 게이트웨이 상대 URL (`/snapshots/{mission_id}/{candidate_id}.jpg`) |
| `CandidateRecord` | `status` | `enum` | `PENDING` / `ACCEPTED` / `REJECTED` |

### 7-3. `WS /ws/status` 브로드캐스트 JSON 예시 (`MissionStatus.msg` 1:1 매핑)
```json
{
  "mission_id": "550e8400-e29b-41d4-a716-446655440000",
  "mission_state": "WAITING_USER_CONFIRM",
  "query_text": "검은 가방",
  "search_prompt": "black bag .",
  "guard_robot": "",
  "guide_robot": "",
  "awaiting_staff_approval": false,
  "awaiting_departure_confirm": false,
  "active_error_code": "",
  "active_message": "후보 사진을 확인해 주세요.",
  "active_candidate": {
    "candidate_id": "cand-001",
    "robot_ns": "robot1",
    "zone_id": "zone_a",
    "map_pose": { "x": 1.45, "y": 0.72, "theta": 0.12 },
    "bbox": [180, 210, 340, 390],
    "score": 0.48,
    "image_uri": "/snapshots/550e8400-e29b-41d4-a716-446655440000/cand-001.jpg",
    "decision_status": "PENDING"
  },
  "robot_statuses": [
    { "robot_ns": "robot1", "robot_state": "R_HOLD_CANDIDATE", "current_zone_id": "zone_a", "progress_idx": 1, "progress_total": 2, "error_code": "" },
    { "robot_ns": "robot2", "robot_state": "R_STOPPED", "current_zone_id": "zone_b", "progress_idx": 0, "progress_total": 2, "error_code": "" }
  ],
  "system_health": [
    { "robot_ns": "robot1", "comm_ok": true, "loc_ok": true, "camera_ok": true, "error_code": "", "last_seen_sec": 0.1 },
    { "robot_ns": "robot2", "comm_ok": true, "loc_ok": true, "camera_ok": true, "error_code": "", "last_seen_sec": 0.1 }
  ]
}
```
