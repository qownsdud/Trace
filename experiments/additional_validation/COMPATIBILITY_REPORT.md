# 호환성 보고서 (2027-01-01)

## 1. 최신 `main` (`48e5d2d`)

- `origin/main`은 이 브랜치의 기준과 같다. 새 커밋이 없어 Git 충돌이 없다.
- 이 브랜치는 `trace_interfaces`, `trace_storage`, `trace_ui`, `trace_navigation`, `trace_perception`을 바꾸지 않았다. msg·srv·action 정의와 DB 스키마가 `main`과 같다.
- 바뀐 곳: `trace_coordinator`, `trace_monitor`(새 구현), `trace_fakes`, `trace_bringup`(launch, `trace_params.yaml`, `package.xml`), `tools`, 문서.
- 관제가 추가로 쓰는 계약은 이미 정의된 것이다(`TASK_PATROL`·`TASK_SPOT_VERIFY`·`TASK_RETURN_DOCK`, `MODE_PATROL`·`MODE_SPOT_VERIFY`·`MODE_GUARD`, `SystemHealth`). 주행 노드의 처리는 `trace_navigation` 코드에 있고 FAKE(같은 `RouteExecutor`)로 확인했다.

### 다른 원격 브랜치

| 브랜치 | 이 브랜치와 병합 | 내용 |
|---|---|---|
| `test-trace-mock-verification` `dddf449` | 충돌 없음(`git merge-tree`) | UI 변경 39개 파일. 아래 2절 |
| `feat/coverage-exploration` | 충돌 없음 | 주행 파트의 커버리지 탐색·시험 러너. 관제 계약 변경 없음. 실행 시험 안 함 |
| `feat/perception-patrol-v5` | 충돌 없음 | 비전 시험 코드 추가. 실행 시험 안 함 |

## 2. 최신 UI 브랜치를 HEAD 관제에 연결 (FAKE)

HTTP API로 신고 → 수락 → 출발 확인 → 종료를 확인했다. main 병합본 UI도 같은 절차로 확인했다.

| 항목 | main의 UI | 최신 브랜치 UI |
|---|---|---|
| 신고·수락·출발·종료·연락처 | 통과 | 통과 |
| 비전 `text_prompts` | `검은색 가방 지퍼 있음` | `black bag 지퍼 있음` |
| 탐색 구역(zone_a만 선택) | 전 구역 전달 | 전 구역 전달 |
| `/ui/zone_order` | 없음 | `{"zone_a": 1, "zone_b": 2, "zone_c": 3}` |
| 카메라·로봇 기록 API | 없음(404) | 있음(204, 200) |
| 막힌 미션의 `종료` 버튼 | 비활성 | 비활성 |

## 3. 비전 검색어 (`SetPerceptionMode.text_prompts`) — 현장 전 합의 필요

- IDL 주석은 `text_prompts`를 "영문 프롬프트 목록"으로, 상세 설계는 비전이 `raw_query_ko`를 번역한다고 적는다.
- 실제 코드: 관제는 `색상 + 종류 + 특징` 원문을 `text_prompts[0]`에 넣고, 비전은 번역 없이 `text_prompts`만 쓴다(`raw_query_ko`를 읽지 않음).
- 비전의 `head_word()`는 **마지막 낱말**로 모델을 고른다. `black wallet` → `wallet`, `wallet with zipper` → `zipper`, `검은색 지갑` → `지갑`. 특징을 적거나 한글이면 지갑·여권용 모델이 선택되지 않는다.
- 권장: 비전·관제·UI가 한 가지를 정한다. 예: 관제는 `색상 + 영문 종류`만 `text_prompts`에 넣고 특징은 `raw_query_ko`에 둔다. 계약이 확정되지 않아 이번에 고치지 않았다.

## 4. UI 탐색 순서 계약 (P0-02, ISS-B01)

- **4단계 딕셔너리 스키마는 코드와 문서에서 찾지 못했다.** 확인한 것은 최신 UI 브랜치의 `/ui/zone_order`(`std_msgs/String`, JSON `{구역 ID: 순번}`, 구역 3개)뿐이다.
- 이 토픽 이름은 UI 설명에 "확정 전 임시값"으로 적혀 있고, **구독하는 노드가 어느 원격 브랜치에도 없다.** 실제 순서는 `selected_zones` 배열이 정한다.
- 전 구역을 순서대로 보내는 것은 UI의 **의도된 동작**이다(UI README "방문 구역과 탐색 순서"). 관제 설계의 "선택 구역(FC-04) → 확대 탐색(FC-05)"과는 맞지 않는다. 코드 결함이 아니라 **계약 불일치**다.
- 영향: 웹 신고에서는 FC-05가 표시·실행되지 않고, 선택 구역과 나머지 구역이 두 로봇에 섞여 배정되며, 선택하지 않은 구역의 과거 기록도 재확인 대상이 된다.

| 검토 항목 | 현재 동작 |
|---|---|
| 순서 보존, 두 로봇 배정 | 배열 순서대로 robot1, robot2에 번갈아 배정 |
| 선택 구역과 전체 구역 구분 | ROS 직접 호출은 구분됨. 웹은 구분 안 됨 |
| 미발견 확대, 후보 정지, 거절 후 재개, 장애 후 진행 위치 | FAKE 통과(S03, S04, S08) |
| 빈 배열 | 관제는 전체 구역을 탐색. Gateway는 구역과 누른 지점이 모두 없으면 422(코드 확인) |
| 잘못된 구역, 중복 구역 | 관제가 걸러냄. 모두 잘못되면 거절(단위 시험). Gateway는 미등록 구역 422 |
| 딕셔너리의 빈 값·중복 순번 | 계약이 없어 NOT_TESTED |
