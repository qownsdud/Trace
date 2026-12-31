# `trace_storage`

순찰에서 본 물품(`FC-02`, `FC-03`)과 찾지 못한 요청(`FC-08`)을 SQLite에 저장·조회하는 라이브러리입니다. ROS 노드가 아니므로 ROS 없이 시험할 수 있습니다.

## 소유권

- **쓰기:** `trace_coordinator`만 합니다. 조회 시점과 재탐색 정책도 Coordinator가 정합니다.
- **읽기:** Gateway는 `PatrolStore(path, read_only=True)`로 직원 화면에 보여 줄 내용만 읽습니다.
- **지금 관제가 쓰는 함수:** 후보를 받으면 `record_observation`, 안내를 마치고 `FINISH`를 받으면 `remove_observation`, `ABORT`를 받으면 `add_unresolved`입니다. `find_observations`, `find_unresolved`, `mark_retried`, `resolve`는 아직 쓰지 않습니다(과거 기록 조회와 재탐색 미구현).
- **Mock:** 웹을 `ROS_MODE=mock`으로 켜면 `trace_ui/backend/fixture.py`의 가상 관제가 대신 씁니다.

## 사용법

```python
from trace_storage import PatrolStore

store = PatrolStore("runtime/logs/patrol.sqlite3")
# 순찰 DetectionEvent 1건을 등록하거나 갱신한다.
store.record_observation(event.candidate_id, event.label, event.zone_id,
                         event.object_pose.x, event.object_pose.y, event.confidence, event.robot_id)
store.find_observations("black bag", zone_id="zone_a")   # 과거 관측 조회
store.remove_observation(observation_id)                  # 주인이 찾아간 물품 삭제
store.add_unresolved(mission_id, "가방", "NOT_FOUND")     # 미발견 요청 저장
store.find_unresolved()                                   # 다음 순찰에서 다시 찾을 요청
store.mark_retried(mission_id); store.resolve(mission_id) # 재탐색 기록과 해결 처리
```

## 팀 합의가 필요한 임시 기준

| 항목 | 현재 값 | 이유 |
| --- | --- | --- |
| 같은 물품 판단 | 같은 구역·같은 영문 이름·0.5 m 이내 | 설계의 후보 검증 기준 50 cm를 빌린 값. 실제 좌표 오차 측정 전 |
| 미해결로 남기는 경우 | `NOT_FOUND`, `ABORTED` | 직원 중단도 미해결로 볼지는 Coordinator 담당과 확정 필요 |
| 관측 물품 삭제 | 도착 후 `CMD_FINISH` | 이용객이 찾았다고 확인하거나 직원이 종료한 때. 실제 인계 절차에 맞는지 확인 필요 |
| DB 파일 위치 | 환경변수 `TRACE_PATROL_DB` 또는 관제 파라미터 `patrol_db_path` | 관제와 Gateway가 같은 파일을 봐야 한다. 기본값은 상대 경로라 켠 폴더에 따라 달라지므로 절대 경로로 정한다. `trace_params.yaml` 항목은 아직 추가하지 않음 |

## 시험

```bash
cd ros2_ws/src/trace_storage && python3 -m pytest test -q
```
