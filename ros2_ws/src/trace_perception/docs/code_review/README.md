# 비전 파트 코드 리뷰

로봇 카메라로 분실물을 찾아 **지도 위치와 사진**을 관제에 보내고, 안내 중에는 **이용객이 따라오는지** 알려 줍니다.
로봇을 움직이는 명령은 내리지 않습니다.

> **파란 글자를 누르면 실제 코드의 그 줄로 이동합니다.** 새 탭으로 열려면 Ctrl(맥은 ⌘)을 누른 채 누릅니다.

| 시간 | 순서 |
|---|---|
| 0~2분 | 비전 파트가 하는 일 |
| 2~7분 | [1. 기능 흐름도](#1-기능-흐름도) |
| 7~13분 | [2. 핵심 코드](#2-핵심-코드) |
| 13~19분 | [3. 단위 검증](#3-단위-검증) |
| 19~20분 | [4. 아직 안 된 것](#4-아직-안-된-것) |
| 10분 | 질의응답 |

---

## 1. 기능 흐름도

### 1-1. 누구와 무엇을 주고받나

![통신 구조](flow_comm.png)

이름 앞에는 `/robot1`이나 `/robot2`가 붙습니다.

| 통신 | 방향 | 들어 있는 내용 | 코드 |
|---|---|---|---|
| `set_perception_mode` | 관제 → 비전 | 모드 번호, 임무 번호, 영어 이름, 거절한 위치, 확인할 위치 | [명령 받기](../../trace_perception/item/perception_node.py#L165-L180) |
| `perception/detections` | 비전 → 관제 | 물품 이름, 점수, 지도 좌표, 잘라 낸 사진 | [보내기](../../trace_perception/item/perception_node.py#L307-L324) |
| `perception/guard_alert` | 비전 → 관제 | 안 보임 / 다시 보임, 안 보인 시간 | [보내기](../../trace_perception/item/perception_node.py#L326-L339) |
| `perception/status` | 비전 → 관제 | 지금 모드, 마지막 영상 시각, 오류 코드 (1초마다) | [보내기](../../trace_perception/item/perception_node.py#L341-L356) |
| `perception/person_track_status` | 비전 → 관제 | 등록했는지, 사람 수, 같은 사람인지, 거리, 카메라 상태 (1초에 5번) | [내용 모으기](../../trace_perception/follow/follow_node.py#L292-L313) · [보내기](../../trace_perception/follow/guide_reporter.py#L60-L75) |
| `follow/set_mode` | 물품 노드 → 이용객 노드 | 등록(6), 추적(7), 끝(0) | [넘기기](../../trace_perception/item/perception_node.py#L165-L180) · [받기](../../trace_perception/follow/guide_reporter.py#L42-L52) |
| 카메라 영상, TF, 지도 | 로봇 → 비전 | 컬러, Depth, 로봇 위치, 벽과 바닥 | [받기](../../trace_perception/item/perception_node.py#L118-L146) |
| 웹캠 영상 | 로봇 → 비전 | 로봇 뒤쪽 영상 (**안내 중에만** 보냄) | [보내기(로봇)](../../trace_perception/follow/webcam_pub.py#L32-L87) · [받기 시작](../../trace_perception/follow/follow_node.py#L102-L111) · [그만 받기](../../trace_perception/follow/follow_node.py#L113-L120) |

### 1-2. 명령을 받으면 어떤 순서로 일하나

![모드별 흐름](flow_mode.png)

| 모드 | 하는 일 | 코드 |
|---|---|---|
| 0 쉬기 | 모델을 돌리지 않음 | [모드별로 나누기](../../trace_perception/item/perception_node.py#L182-L205) |
| 1 순찰 | 찾은 물품을 모두 한 번씩 보냄 | [PatrolBranch](../../trace_perception/item/mode_logic.py#L80-L99) · [순찰 거르기](../../trace_perception/item/perception_node.py#L268-L277) |
| 3 탐색 · 4 재확인 | 요청한 물품 하나를 보내고 쉼 | [RequestBranch](../../trace_perception/item/mode_logic.py#L102-L126) |
| 5 지키기 | 물품이 5초 넘게 안 보이면 알림 | [GuardBranch](../../trace_perception/item/mode_logic.py#L129-L166) |
| 6 등록 · 7 추적 | 이용객 한 명을 등록하고 따라오는지 알림 | [GuideReporter](../../trace_perception/follow/guide_reporter.py#L21-L75) |

영상 한 장이 지나가는 전체 순서: [process_latest](../../trace_perception/item/perception_node.py#L221-L255)

**코드 구조를 자세히 볼 때:** [파일 구조도](map_files.png) · [perception_node 구조도](map_perception_node.png) · [follow_node 구조도](map_follow_node.png) · [물품 찾기 상세 흐름](map_item_detail.png)

### 1-3. 순찰은 어떻게 하나

신고가 없을 때 돌면서 분실물을 미리 찾아 둡니다. 신고가 들어오면 관제가 이 기록부터 찾아봅니다.

![순찰 흐름](flow_patrol.png)

| 순서 | 하는 일 | 실제 코드 | 시험 코드 |
|---|---|---|---|
| ① | 물품, 사람, 충전 독을 함께 찾기 | [detect](../../trace_perception/item/detector.py#L40-L51) · [찾을 이름 목록](../../config/perception.yaml) | [`test_only_wallet_and_passport_go_to_learned_model`](../../test/test_patrol_filter.py#L97-L107) |
| ② | 물품·사람·독으로 나누고 이름을 하나로 | [sort](../../trace_perception/item/patrol_filter.py#L154-L170) | [`test_wallet_called_dock_or_power_bank_is_sent_once`](../../test/test_patrol_filter.py#L119-L124) |
| ③ | 충전 독 빼기 | [drop_docks](../../trace_perception/item/patrol_filter.py#L172-L175) | [`test_item_inside_dock_box_is_dropped`](../../test/test_patrol_filter.py#L137-L144) |
| ④ | 사람이 든 것 빼기 | [_is_held](../../trace_perception/item/patrol_filter.py#L194-L210) | [`test_held_item_is_dropped`](../../test/test_patrol_filter.py#L156-L162) · [`test_item_away_from_person_stays`](../../test/test_patrol_filter.py#L165-L174) |
| ⑤ | 바닥에서 뜬 것 빼기 | [바닥 찾기](../../trace_perception/item/patrol_filter.py#L112-L142) · [_is_raised](../../trace_perception/item/patrol_filter.py#L212-L226) | [`test_height_above_floor`](../../test/test_patrol_filter.py#L187-L195) |
| ⑥ | 지도 좌표 구하기 | [locate](../../trace_perception/item/perception_node.py#L279-L288) | [`test_search_sends_position_and_photo_then_idles`](../../test/test_node_with_fake_camera.py#L168-L183) |
| ⑦ | 상대 로봇 빼기 | [is_at](../../trace_perception/item/patrol_filter.py#L273-L284) | [`test_item_at_other_robot_is_dropped`](../../test/test_patrol_filter.py#L272-L275) |
| ⑧ | 5장 중 3장, 거리, 지도 안 | [confirm](../../trace_perception/item/mode_logic.py#L63-L71) | [`test_three_of_five_ignores_short_mistakes`](../../test/test_mode_logic.py#L18-L23) |
| ⑨ | 처음 본 것만 보내기 | [PatrolBranch](../../trace_perception/item/mode_logic.py#L80-L99) | [`test_patrol_sends_same_item_once`](../../test/test_mode_logic.py#L51-L57) |

③~⑤, ⑦은 **순찰에서만** 씁니다. 탐색에서는 이용객이 사진을 보고 직접 확인하기 때문입니다([`test_search_does_not_use_patrol_filters`](../../test/test_patrol_node.py#L50-L58)).
순찰 거르기는 정우현 님의 순찰 코드(V7.3)에서 필요한 부분을 옮겼습니다. 순서를 부르는 곳: [find_lost_items](../../trace_perception/item/perception_node.py#L268-L277)

---

## 2. 핵심 코드

| | 설계 | 왜 이렇게 했나 | 실제 코드 |
|---|---|---|---|
| 1 | 지갑·여권은 학습한 모델, 나머지는 YOLOE로 찾는다 | YOLOE는 지갑과 여권을 40장씩 중 한 장도 못 찾음 | [detect](../../trace_perception/item/detector.py#L40-L51) |
| 2 | 상자 가운데 5×5칸에서 비슷한 거리만 모아 중앙값을 쓴다 | 한 픽셀만 보면 튀는 값에 속고, 넓게 보면 배경이 섞임 | [거리 재기](../../trace_perception/item/depth_localization/detections.py#L13-L45) · [비슷한 값 고르기](../../trace_perception/item/depth_localization/geometry.py#L54-L73) |
| 3 | 사진을 찍은 순간의 로봇 위치로 지도 좌표를 구한다 | 지금 위치를 쓰면 움직이는 동안 어긋남 | [그때의 위치](../../trace_perception/item/depth_localization/localization.py#L60-L72) · [지도 좌표로](../../trace_perception/item/depth_localization/localization.py#L76-L96) |
| 4 | 최근 5장 중 3장에서 같은 이름, 같은 자리여야 인정한다 | 잘못 본 것은 한두 장에만 나옴 | [confirm](../../trace_perception/item/mode_logic.py#L63-L71) · [_count](../../trace_perception/item/mode_logic.py#L73-L77) |
| 5 | 순찰에서는 분실물이 아닌 것을 뺀다 | 사람이 든 가방이나 충전 독을 분실물로 보내지 않으려고 | [충전 독](../../trace_perception/item/patrol_filter.py#L172-L175) · [사람이 든 것](../../trace_perception/item/patrol_filter.py#L194-L210) · [바닥에서 뜬 것](../../trace_perception/item/patrol_filter.py#L212-L226) · [상대 로봇](../../trace_perception/item/patrol_filter.py#L273-L284) |
| 6 | 지키던 물품이 5초 넘게 안 보이면 한 번 알린다 | 영상이 끊긴 시간은 '사라짐'이 아니므로 세지 않음 | [handle](../../trace_perception/item/mode_logic.py#L146-L166) |
| 7 | 등록한 이용객과 옷차림을 비교한다 | 다른 사람을 따라가지 않으려고 | [닮은 정도](../../trace_perception/follow/follow_logic.py#L130-L135) · [이용객 고르기](../../trace_perception/follow/follow_node.py#L267-L280) |
| 8 | 비전은 본 사실만 보내고, 멈춤은 관제가 정한다 | 명령하는 곳이 둘이면 서로 부딪침 | [send](../../trace_perception/follow/guide_reporter.py#L60-L75) |

모든 숫자와 그 이유: [perception.yaml](../../config/perception.yaml) · [follow.yaml](../../config/follow.yaml)

---

## 3. 단위 검증

코드 작성에 AI의 도움을 받았습니다. 그래서 **설계를 먼저 문장으로 적고, 그 문장이 지켜지는지 시험으로 확인**했습니다.

### 3-1. 테스트 코드 (Test Code)

자동 시험 **86개 모두 통과** (2027-01-03, 로봇과 GPU 없이 실행). 대표 시험만 적습니다.

| 설계 | 일부러 만든 상황 | 시험 코드 |
|---|---|---|
| 5장 중 3장이어야 보낸다 | 띄엄띄엄 보여 줌 | [`test_three_of_five_ignores_short_mistakes`](../../test/test_mode_logic.py#L18-L23) |
| 0.7~2.5m만 인정한다 | 양쪽 끝 값을 넣음 | [`test_distance_limits_include_both_ends`](../../test/test_mode_logic.py#L37-L41) |
| 지도 밖 물품은 보내지 않는다 | 벽 너머에 물품을 둠 | [`test_items_outside_map_are_ignored`](../../test/test_mode_logic.py#L133-L142) |
| 순찰은 같은 물품을 한 번만 보낸다 | 같은 물품을 계속 보여 줌 | [`test_patrol_sends_same_item_once`](../../test/test_mode_logic.py#L51-L57) |
| 거절한 위치는 다시 보내지 않는다 | 거절한 자리에 물품을 둠 | [`test_search_skips_rejected_and_unlocated`](../../test/test_mode_logic.py#L66-L71) |
| 5초 넘게 안 보이면 한 번 알린다 | 12초 동안 숨김 | [`test_guard_alerts_once_after_five_seconds`](../../test/test_mode_logic.py#L86-L90) |
| 지갑·여권만 학습한 모델로 간다 | 물품 이름을 섞어 넣음 | [`test_only_wallet_and_passport_go_to_learned_model`](../../test/test_patrol_filter.py#L97-L107) |
| 좌표와 사진이 맞게 나간다 | 정답이 (3.0, 3.5)인 가짜 로봇 | [`test_search_sends_position_and_photo_then_idles`](../../test/test_node_with_fake_camera.py#L168-L183) |
| 상대 로봇을 물품으로 보내지 않는다 | 물품 자리에 상대 로봇을 둠 | [`test_patrol_uses_other_robot_pose`](../../test/test_patrol_node.py#L70-L84) |
| 등록 실패는 한 번만, 다시 시도 가능 | 두 명, 0명 | [`test_registration_failure_is_sent_once_and_can_retry`](../../test/test_guide_reporter.py#L63-L75) |
| 카메라 끊김과 사람 없음을 구분한다 | 웹캠 영상을 멈춤 | [`test_camera_loss_is_not_an_empty_scene`](../../test/test_guide_reporter.py#L78-L87) |
| 웹캠 영상은 안내 중에만 받는다 | 등록 전, 안내 중, 안내 뒤를 비교 | [`test_camera_is_used_only_while_guiding`](../../test/test_follow_node.py#L165-L180) |
| 안내가 끝나면 이용객 정보를 지운다 | 끝 명령, 관제 끊김 | [`test_guest_is_forgotten_at_end_or_silence`](../../test/test_guide_reporter.py#L101-L114) |

**시험이 잡은 문제:** 상대 로봇의 위치 오차가 숫자가 아닐 때(nan)도 그 위치를 믿었습니다.
[고친 코드](../../trace_perception/item/patrol_filter.py#L268-L271) · [잡은 시험](../../test/test_patrol_filter.py#L278-L290)

```bash
cd ~/Trace/ros2_ws/src/trace_perception
python3 -m pytest -v test
```

### 3-2. 실행 기록 (Log Output)

최신 관제 코드와 비전 노드를 함께 켠 기록입니다. 카메라, 주행, 모델은 가짜입니다. 이름과 시각은 줄였습니다.

```text
[robot1 비전]   모드 3(으)로 바꿨습니다. 찾을 이름: ['black passport']
[robot1 비전]   보냄: black passport (3.00, 3.50) 거리 1.50m 점수 0.90
[관제]         후보 수신 -> coverage pause 및 UI 팝업 발행
[관제]         후보 수락 -> robot1=GUARD, robot2=GUIDE
[robot2 이용객] 이용객 등록 실패를 관제에 알렸습니다: 화면에 두 명 이상 있습니다
[관제]         이용객 등록 성공 -> 추적 전환 및 안내 시작
[관제]         GUIDE 추적 PAUSE(PERSON_LOST)
[관제]         GUIDE 추적 RESUME
[관제]         안내 완료
[robot2 이용객] 안내가 끝나 이용객 정보를 지웁니다
```

| 일부러 만든 상황 | 설계 | 걸린 시간 |
|---|---|---|
| 이용객이 사라짐 | 3초 뒤 정지 | 3.2~3.4초 |
| 다른 사람만 보임 | 3초 뒤 정지 | 3.2초 |
| 웹캠이 끊김 | 1.5초 뒤 오류로 정지 | 1.5~1.6초 |
| 이용객이 돌아옴 | 1초 뒤 재출발 | 1.1~1.3초 |

### 3-3. 실물 결과 (사진, 영상, 수치)

| 기능 | 결과 | 시험한 양 | 영상 |
|---|---|---|---|
| 지갑 찾기 | 학습 전 0장 → 학습 후 **37장** | 사진 40장 | 일요일에 추가 |
| 여권 찾기 | 학습 전 0장 → 학습 후 **40장** | 사진 40장 | 일요일에 추가 |
| 지갑으로 잘못 봄 | 1장 | 지갑 없는 사진 60장 | |
| 여권으로 잘못 봄 | 5장 | 여권 없는 사진 60장 | |
| 같은 사람 알아보기 | 본인 180장 인정, 다른 사람 0장 인정 | 본인 183장, 다른 사람 1명 44장 | |
| 물품까지 거리 | 평균 17.8cm 차이, **기준 10cm 불합격** | 백팩 24번 | |
| 지도 위치 | 6cm 차이 | 1번 | 일요일에 30번 |
| 순찰: 물품을 모두 보냈나 | 아직 안 잼 | 물품 5개, 사람, 충전 독을 놓고 한 바퀴 | 일요일에 추가 |
| 순찰: 잘못 보내거나 두 번 보낸 수 | 아직 안 잼 | 위와 같음 | 일요일에 추가 |
| 지키기 · 움직이며 이용객 추적 | 아직 안 잼 | | 일요일에 추가 |

사진 시험은 거리를 재지 않고 찍은 예비 시험입니다.

---

## 4. 아직 안 된 것

| 문제 | 지금 상태 |
|---|---|
| 2m보다 멀면 거리 차이가 큼 | 원인 모름. 벽까지의 거리를 재서 카메라 문제인지 확인 |
| 웹 입력이 한글 | 비전은 영어 이름이 필요. 웹 목록을 영어 값으로 바꾸자고 제안 |
| 구역 이름이 비어 있음 | 관제가 좌표로 구역을 정해야 함. 지금은 항상 A구역으로 안내하고, 순찰 기록의 구역도 '모름'으로 저장 |
| 순찰을 실제 로봇으로 안 돌려 봄 | 자동 시험은 통과. 일요일에 로봇으로 확인 |
| 이용객과의 거리를 모름 | 웹캠으로 1m, 2m, 3m를 재면 켤 수 있음. [계산 코드](../../trace_perception/follow/follow_logic.py#L27-L38) |
| 겉옷을 벗으면 이용객을 못 알아봄 | 벗은 본인 40장 중 0장 인정. 이어 보기 기능은 시험 중이라 꺼 둠 |
