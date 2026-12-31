# `trace_perception`

- **담당 파트:** 파트 2 (3명)
- **대응 노드 / 모듈:** `/trace_perception_node` (`MOD-03`)
- **역할:** OPUS-MT 한→영 검색어 변환, `YOLOE-26n / 26s` 기반 물품 탐지 및 6중 후보 검증(5장 중 3장, 0.7~3.0m, 50cm 일치, 폭 10~80cm, 벽 너머·타 로봇·거절 위치 제외), 가장 선명한 JPEG 1장 전송, GUARD 5초 미확인 경보, 1Hz 비전 생존 상태 발행
- **ROS 2 인터페이스:**
  - Subscribe: `/robot{1,2}/camera/rgb/compressed`, `/robot{1,2}/camera/depth`, `/robot{1,2}/robot_pose` (`RobotPose.msg`), `/map`
  - Publish: `/robot{1,2}/perception/detections` (`DetectionEvent.msg`), `/robot{1,2}/perception/guard_alert` (`GuardAlert.msg`), `/robot{1,2}/perception/status` (`PerceptionStatus.msg`, 1Hz)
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
| `perception_node.py` | 영상·TF·명령을 받고, 순서대로 실행하고, 관제로 보냄 |
| `mode_logic.py` | 순찰 / 탐색·재확인 / 지키기의 판단 |
| `detector.py` | YOLOE-26s와 YOLO26s 실행 |
| `frame_builder.py` | 영상 압축 풀기, 컬러와 Depth 맞추기, 사진 자르기 |
| `depth_localization/` | 지도 좌표 계산 (`feat/part2-depth-localization` 32d01a6에서 옮김, import 경로만 바꿈) |
| `config/perception.yaml` | 모든 숫자와 이유 |

설정이나 코드를 고치면 `colcon build`를 다시 한다.

시험: `python3 -m pytest test/test_mode_logic.py test/test_node_with_fake_camera.py` (로봇과 GPU 필요 없음)
