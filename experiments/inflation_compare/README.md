# 문 통과(1→3) 주행 설정 비교

- **목적:** 1번(방 안)에서 3번(방 밖)으로 나갈 때 로봇이 문 모서리에서 멈추는 문제를 해결한다.
- **담당:** 파트 1 (angry-cat55) / **장비:** 실물 TurtleBot 4 `/robot2`, ROS 2 Jazzy
- **시간:** 2026-12-30 13:56 ~ 16:53 KST
- **저장소:** 커밋 `44bfd84`에서 실행(시험 스크립트와 설정은 당시 미커밋)
- **판정 기준:** `1`에서 `3`까지 Nav2가 `SUCCEEDED`로 도착. 소요 시간, 벽 거리, 경로와 어긋난 시간을 함께 비교한다. 줄자 측정은 하지 않았다.

## 설정 (각 폴더의 `nav2.yaml`)

| 폴더 | 전역 inflation (반경 m / scale) | 지역 inflation | 제어기 |
| --- | --- | --- | --- |
| `20261230-145741-team` (변경 전) | 0.2 / 4.0 | 0.2 / 4.0 | DWB |
| `20261230-145741-wide` | 0.45 / 3.0 | 0.2 / 4.0 | DWB |
| `20261230-145741-shim` (채택) | 0.45 / 3.0 | 0.2 / 4.0 | Rotation Shim + DWB |

## 결과 (rosbag을 남긴 실행, `compare_1to3.txt`)

| 설정 | 결과 | 소요 | 첫 계획의 벽 최소 | 실제 궤적의 벽 최소 | 경로와 90도 넘게 어긋난 시간 |
| --- | --- | --- | --- | --- | --- |
| team | 성공 | 29.3초 | 0.22 m | 0.18 m | 0.9초 |
| wide | 정체 후 취소 | 62.0초 | 0.35 m | 0.20 m | 46.2초 |
| shim | 성공 | 14.5초 | 0.34 m | 0.30 m | 1.5초 |

벽 거리는 저장한 지도와 AMCL 위치로 계산한 값이며 실측이 아니다.

## 오늘의 1→3 전체 시도

| 설정 | 성공/시도 | 내역 |
| --- | --- | --- |
| 0.2 (변경 전) | 1/3 | 14:03 실패(적용값 미확인), 14:43 시간 초과, 16:02 성공 |
| 0.45 (DWB) | 2/3 | 14:55 성공 2회(12.1초, 12.2초, 적용값 미확인), 16:13 정체 |
| 0.45 + Rotation Shim | 1/1 | 16:52 성공 |

**해석:** `wide` 실패 때는 계획 경로가 올바른데도 로봇이 그 방향으로 돌지 못했다. Rotation Shim은 이 동작을 겨냥한 것이다. 다만 `shim`은 1회만 시험해 더 낫다고 확정할 수 없다.

## 재현

1. `/robot2` localization, RViz를 켜고 2D Pose Estimate를 한다.
2. Nav2를 원하는 설정으로 켠다. `ros2 launch turtlebot4_navigation nav2.launch.py namespace:=/robot2 params_file:=<저장소>/experiments/inflation_compare/<폴더>/nav2.yaml`
3. `bash experiments/inflation_compare/run.sh team|wide|shim` 실행 후 `1`, `3`, `q`를 입력한다.
4. 분석: `source /opt/ros/jazzy/setup.bash` 후 `/usr/bin/python3 experiments/inflation_compare/analyze_bags.py`

폴더의 `check_waypoints.py`는 주행 뒤에 줄자 입력을 없앤 버전이다. 주행 당시에는 줄자 입력이 있었고 값은 넣지 않았다(`../waypoint_check/20261230-142309/check_waypoints.py`와 같다). `compare_1to3_team_wide.*`는 `shim` 시험 전의 중간 분석이다.

## 원본 rosbag (Git에 올리지 않음, 시험 PC에 보관, 미업로드)

| 폴더 | bag | 크기 | 비고 |
| --- | --- | --- | --- |
| team | `bag_155919` | 19 MB | 분석에 사용 |
| team | `bag_145907` | 12 KB | 실패한 시작 |
| wide | `bag_161122` | 9.2 MB | 분석에 사용 |
| wide | `bag_160324` | 1.0 MB | Nav2 시작 멈춤 |
| shim | `bag_165102` | 9.3 MB | 분석에 사용 |

`bag_record.log`는 개인 PC 경로가 있어 올리지 않았다.

## 남은 일
- `shim` 설정으로 1→3 반복 시험, 다른 구간과 `/robot1` 시험
- RViz 화면 녹화와 실물 촬영(시험 전)
- 시험 중 Nav2 시작이 응답 시간 초과로 멈춘 일이 여러 번 있었다(원인 미해결, 재실행으로 진행).
