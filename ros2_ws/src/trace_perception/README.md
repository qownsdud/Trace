# `trace_perception`

> **코드 리뷰 자료:** [docs/code_review](docs/code_review/README.md) — 흐름도, 핵심 코드, 검증 결과. 누르면 실제 코드로 이동합니다.

- **담당 파트:** 파트 2 (3명)
- **대응 노드 / 모듈:** `/trace_perception_node` (`MOD-03`)
- **역할:** OPUS-MT 한→영 검색어 변환, `YOLOE-26n / 26s` 기반 물품 탐지 및 6중 후보 검증(5장 중 3장, 0.7~3.0m, 50cm 일치, 폭 10~80cm, 벽 너머·타 로봇·거절 위치 제외), 가장 선명한 JPEG 1장 전송, GUARD 5초 미확인 경보, 1Hz 비전 생존 상태 발행
- **ROS 2 인터페이스:**
  - Subscribe: `/robot{1,2}/camera/rgb/compressed`, `/robot{1,2}/camera/depth`, `/robot{1,2}/tf`, `/robot{1,2}/amcl_pose`(상대 로봇 위치), `/robot{1,2}/map`
  - Publish: `/robot{1,2}/perception/detections` (`DetectionEvent.msg`), `/robot{1,2}/perception/guard_alert` (`GuardAlert.msg`), `/robot{1,2}/perception/status` (`PerceptionStatus.msg`, 1Hz), `/robot{1,2}/perception/person_track_status` (`std_msgs/String` JSON, 안내 중 5Hz)
  - Service Server: `/robot{1,2}/set_perception_mode` (`SetPerceptionMode.srv`)
- **담당자 자율 영역:** OPUS-MT·단어표 변환 튜닝, `YOLOE-26n`/`26s` 비교 및 조건부 파인튜닝(2m 탐지 80% 목표), Depth 중앙값 3D 역투영 방식
- **주의:** `weights/` 내부 가중치 파일은 `.gitignore` 처리되어 있습니다.
- **규약 문서:**
  - [03_high_level_design.md](../../../docs/03_high_level_design.md)
  - [04_detailed_design.md](../../../docs/04_detailed_design.md)

## 비전 노드 (1차 뼈대)

```bash
cd ~/Trace/ros2_ws
colcon build --packages-up-to trace_perception
source install/setup.bash
ros2 launch trace_perception perception.launch.py robots:=robot2   # 두 대면 robots:=robot1,robot2
```

| 파일 | 하는 일 |
|---|---|
| `common.py` | 두 노드가 함께 쓰는 코드(설정 읽기, 기록 파일, 켜고 끄기) |
| `item/perception_node.py` | 영상·TF·명령을 받고, 순서대로 실행하고, 관제로 보냄 |
| `item/mode_logic.py` | 순찰 / 탐색·재확인 / 지키기의 판단 |
| `item/map_area.py` | 물품이 지도 안에 있는지 보기 |
| `item/patrol_filter.py` | 순찰에서만 쓰는 거르기. 정우현 님의 순찰 코드 V7.3에서 필요한 부분만 옮김 |
| `item/detector.py` | YOLOE-26s와 YOLO26s 실행 |
| `item/frame_builder.py` | 영상 압축 풀기, 컬러와 Depth 맞추기, 사진 자르기 |
| `item/depth_localization/` | 지도 좌표 계산 (`feat/part2-depth-localization` 32d01a6에서 옮기고 안 쓰는 기능만 지움) |
| `item/photo_test.py`, `item/field_test.py` | 검증 기록용 시험 도구 |
| `follow/follow_node.py` | 이용객 등록 요청과 웹캠 영상을 받고, 상태를 관제로 보냄 |
| `follow/follow_logic.py` | 멈출지 다시 갈지 판단 |
| `follow/person_finder.py` | 사람 찾기와 옷차림 특징 뽑기 |
| `follow/guide_reporter.py` | 관제의 등록(6)·추적(7) 명령을 받고 추적 상태 보내기 |
| `follow/follow_calibrate.py` | 사람까지의 거리 환산값 재기 |
| `follow/webcam_pub.py` | 로봇에서 켜는 웹캠 영상 보내기 |
| `config/perception.yaml` | 모든 숫자와 이유 |

설정이나 코드를 고치면 `colcon build`를 다시 한다.

시험: `python3 -m pytest test` (로봇과 GPU 필요 없음)

## 순찰에서만 쓰는 거르기

순찰(모드 1)에서만 아래를 차례로 뺀다. 탐색, 재확인, 지키기에는 쓰지 않는다. 숫자는 `config/perception.yaml`에 있다.

| 순서 | 빼는 것 | 판단할 수 없을 때 |
|---|---|---|
| 1 | 지갑·여권과 같은 자리를 YOLOE가 다른 이름으로 부른 것 | 남김 |
| 2 | 충전 독 상자와 80% 이상 겹치는 물품 | 남김 |
| 3 | 사람이 든 물품 | 거리를 모르면 남김 |
| 4 | 바닥보다 10cm 넘게 높이 있는 물품 | 거리나 바닥을 모르면 남김 |
| 5 | 상대 로봇 중심에서 22cm 안의 물품 | 상대 위치를 모르면 남김 |

그다음은 전과 같이 거리, 지도 안인지, 5장 중 3장, 한 번만 보내기를 본다.

## 한 번에 켜기

```bash
# 로봇(라즈베리파이)마다: 웹캠 영상 보내기
scp trace_perception/follow/webcam_pub.py ubuntu@로봇IP:~      # 처음 한 번, 노트북에서
python3 webcam_pub.py robot2 --device 0                        # 로봇에서. 켜 두면 이용객을 안내하는 동안에만 영상을 보낸다

# 비전 노트북: 물품 찾기와 이용객 확인을 모두 켠다
ros2 launch trace_perception vision.launch.py item_model:=~/item_result/item_model_base.pt log_dir:=~/trace_result
```

웹캠이 한 대뿐이면 `webcams:=robot2`, 로봇이 한 대면 `robots:=robot1`을 붙인다.

## 안내 중 이용객 확인 (`follow_node`)

로봇 뒤쪽 웹캠으로 이용객이 따라오는지 보고 `GO`, `STOP`, `ALERT`를 알린다. 로봇을 직접 멈추지 않으며, 멈춤과 재출발은 관제가 한다.

| 이름 (`/로봇 이름/` 뒤) | 종류 | 뜻 |
|---|---|---|
| `follow/register` | `std_srvs/Trigger` 서비스 | 출발 확인 때 부른다. 웹캠 앞의 한 명을 등록하고 확인을 시작한다. 약 2초 걸린다 |
| `follow/state` | `std_msgs/String` 토픽 | `IDLE`(등록 전), `GO`, `STOP`, `ALERT`, `CAMERA_LOST`, `ERROR`. 바뀔 때와 1초마다 보낸다 |
| `follow/clear` | `std_srvs/Trigger` 서비스 | 안내가 끝나면 부른다. 이용객 정보를 지운다 |

```bash
pip install onnxruntime                                                           # 처음 한 번, rokey_venv에서
ros2 run trace_perception follow_calibrate --device 0                             # 거리 환산값 재기 → config/follow.yaml에 넣고 다시 빌드
ros2 launch trace_perception follow.launch.py robot:=robot1 device:=0 log:=~/trace_result/follow.csv
ros2 service call /robot1/follow/register std_srvs/srv/Trigger
```

관제와 연결할 때는 따로 붙일 것이 없다. 물품 찾기 노드도 같은 로봇 이름으로 켜져 있어야 한다.

| 관제가 `set_perception_mode`로 보내는 모드 | 하는 일 |
|---|---|
| 6 등록 | 웹캠 앞의 한 명을 등록하고 결과를 `perception/person_track_status`로 알린다. 실패는 한 번만 알린다 |
| 7 추적 | 이용객이 보이는지, 같은 사람인지를 1초에 5번 알린다 |
| 그 밖의 모드 | 이용객 정보를 지우고 알리기를 멈춘다. 관제의 소식이 10초 끊겨도 지운다 |

명령은 `perception_node`가 받아 `follow/set_mode`로 넘겨준다. `follow_node`가 꺼져 있으면 6과 7을 거부한다.
물품을 찾은 로봇의 반대쪽이 안내하므로 웹캠은 두 로봇에 모두 필요하다.
옷이 바뀌어도 이어 보려면 `keep:=true`를 붙인다(시험 중).

`device`를 빼면 `/robot1/webcam/image_raw/compressed`로 로봇의 웹캠 영상을 받는다. `reid:=false`면 같은 사람인지 구분하지 않는다.

## 검증 기록

| 시험 | 명령 | 결과 |
|---|---|---|
| 탐지·오탐 (사진) | `photo_test run` → `review.csv` 확인 → `photo_test report` | `~/trace_result/photo/report.md` |
| 거리 | `field_test distance --robot robot1 --item backpack` | `~/trace_result/distance.csv` |
| 지도 위치 | `field_test position --robot robot1 --item wallet` | `~/trace_result/position.csv` |
| 속도 | `field_test speed --robots robot1,robot2` | `~/trace_result/speed.csv` |

앞에 `ros2 run trace_perception`을 붙인다. 로봇 시험은 비전 노드를 `log:=~/trace_result/vision.csv`로 켠 다음 한다.
