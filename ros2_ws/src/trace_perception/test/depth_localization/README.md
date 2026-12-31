# TRACE 실장비 객체 위치 검증 웹

ROS 2 Jazzy의 `cv_bridge`, `message_filters`, `tf2_ros`, `tf2_geometry_msgs`, `tf2_msgs`와 Python OpenCV, NumPy, Flask, PyYAML이 필요하다. 저장소 루트에서 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws/src/trace_perception/test/depth_localization
python3 app.py --namespace robot1 --namespace robot2 --port 8082
```

[웹 UI](http://127.0.0.1:8082)에서 로봇을 선택한다. `--namespace`를 생략하면 두 로봇을 모두 구독한다. 웹 서버는 실행한 셸의 ROS 환경을 사용하므로 두 로봇의 토픽이 발견되는 환경에서 실행한다. robot1만 기존 발견 서버로 확인할 때는 다음과 같이 실행한다.

```bash
ROS_DISCOVERY_SERVER=192.168.108.101:11811 ROS_DOMAIN_ID=6 \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_SUPER_CLIENT=True \
python3 app.py --namespace robot1 --port 8082
```

로봇별로 RGB는 `/<namespace>/oakd/rgb/image_raw/compressed` (`sensor_msgs/msg/CompressedImage`), Depth는 기본값인 `--depth-transport raw`에서 `/<namespace>/oakd/stereo/image_raw` (`sensor_msgs/msg/Image`, 16UC1)를 구독한다. 두 스트림의 `camera_info`와 `/<namespace>/{tf,tf_static}`도 각각 구독한다. 영상은 BEST_EFFORT, VOLATILE, 깊이 3의 수신 큐를 사용한다. 원본 헤더 시각으로 매칭한 뒤 RGB를 OpenCV로 디코딩한다. 동기화 대기 중 원본 미리보기만 별도로 제한된 빈도로 디코딩한다. Base와 Map의 기본 프레임은 각각 `base_link`, `map`이다. `--tf-topic`, `--tf-static-topic`, `--base-frame`, `--map-frame`은 실제 구성에 맞게 변경할 수 있으며 `{namespace}`를 로봇 네임스페이스로 치환한다. 로봇별 TF 저장소를 분리하므로 두 로봇이 같은 프레임 이름을 써도 서로 섞이지 않는다. 지도는 `trace_bringup/maps/map.yaml`과 YAML이 가리키는 PGM을 읽는다. 두 로봇 모두 이 물리 지도를 기준으로 Localization을 완료해야 지도에 함께 표시할 수 있다. 필요하면 `--map-yaml`을 지정한다.

로봇에서 압축 Depth를 발행하면 다음 명령으로 robot1과 robot2의
`/<namespace>/oakd/stereo/image_raw/compressedDepth` (`sensor_msgs/msg/CompressedImage`)를 구독한다.

```bash
python3 app.py --namespace robot1 --namespace robot2 --port 8082 --depth-transport compressedDepth
```

16UC1 PNG는 PNG 단독 또는 12바이트 설정 헤더가 붙은 형식을 지원한다. 32FC1과 RVL은 거부한다.
디코딩한 `uint16` 깊이값은 mm 단위이며, 정렬 전에 배열 크기를 Depth CameraInfo와 비교한다.
시작 로그에서 선택된 Depth 토픽과 전송 방식을 확인할 수 있다. `--mode`는 공간 정렬을 별도로 선택한다.

## robot1 카메라 기울기 보정

```bash
python3 app.py --namespace robot1 --namespace robot2 --port 8082 --robot1-camera-pitch-deg 4
```

`--robot1-camera-pitch-deg`는 도 단위이며 기본값은 0이다. 양수는 실물 광축의 하향 기울기를 보정한다.
예시의 4도는 팀원 커밋 `754e92e`의 robot1 기본값을 참고했다. 실장비에는 확인한 설치 오차를 입력한다.
실제 Camera → Base TF에 설치 기울기 보정이 이미 반영되어 있다면 중복 보정을 피하려고 0도를 사용한다.
시작 로그에서 로봇별 적용값을 확인할 수 있으며 robot2는 항상 0도다.

robot1의 카메라 광학 좌표(+X 오른쪽, +Y 아래, +Z 전방)에 X축 기준 `-pitch` 회전을 적용한 뒤
촬영 시점 TF로 Base와 Map 좌표를 계산한다. 클릭·단일 BBox·배치 측정은 이 변환을 공유한다.
Base 수평거리와 안정화에 들어가는 Map 좌표는 보정된 값을 사용한다. 카메라 XYZ·Depth·직선거리와
지도 위 로봇 자세는 기존 값을 사용한다.

## 좌표 계산용 초점거리 배율

```bash
python3 app.py --namespace robot1 --namespace robot2 --port 8082 --mode both --focal-scale 1.8181818181818181
```

`--focal-scale`은 양쪽 로봇에 적용되며 유한한 양수만 받는다. 실장비에서 정확도를 확인하기 전에는
기본값 `1.0`을 권장한다. 예시는 팀원 커밋 `754e92e`의 제안값 `1280/704`를 적용하는 방법이다.

`both`와 `rgb` 모드는 기존 CameraInfo와 영상 정렬 매핑을 사용한다. 정렬 후 좌표 계산에서만
복사한 내부 파라미터의 `fx`, `fy`에 배율을 한 번 곱한다. `cx`, `cy`와 Depth의 mm 값은
기존 값을 사용한다. 이 옵션은 측정 좌표에 대한 경험적 보정이다. 실제 CameraInfo 오류 수정과
영상 정렬 재보정은 실장비 확인 후 별도로 진행한다.

보정 전후 값은 로그와 관리자 화면에서 확인할 수 있다. `/frame`의 기존 `intrinsics`는
정렬 기준의 `[fx, fy, cx, cy]`이며, `measurement_intrinsics`와 `focal_scale`은
좌표 계산에 쓴 값과 배율을 제공한다. 비단위 배율에서는 `--mode raw`와 관리자 화면의
원본 픽셀 비교 모드를 사용할 수 없다. Depth 전송 방식 `--depth-transport raw`는 선택할 수 있다.

## 실장비 검증

1. 웹 서버와 같은 ROS 환경에서 각 로봇의 압축 RGB, 선택한 Depth 전송 방식의 토픽, 두 `camera_info`, `tf`, `tf_static` 발행을 확인한다. 웹에서 두 로봇을 번갈아 선택하고 FPS, 동기화 성공률, 매칭 시간차와 CameraInfo 수신 상태를 확인한다.
2. 배경과 거리가 다른 물체를 영상 중앙과 가장자리에서 관찰한다. 기본 **RGB·Depth 왜곡 보정**에서 Overlay의 깊이 경계가 RGB 윤곽과 일치하는지 확인한다. Depth가 CameraInfo의 P에 이미 정류된 스트림이라면 **RGB 보정 → 정류된 Depth** 모드를 비교한다. 원본 비교 모드는 드라이버가 두 원본의 픽셀을 이미 정렬한 경우에만 측정에 사용한다. 현재 카메라 모델은 두 영상과 CameraInfo가 동일 광학 프레임을 공유하는 구성을 지원한다.
3. 공용 지도에서 로봇 위치와 방향을 확인하고 RGB에서 물체를 클릭한다. 줄자로 확인한 값과 카메라 직선거리를 비교하고, Base·Map 좌표 및 지도 위 물체 위치를 확인한다. 카메라 깊이 Z는 광축 방향, 로봇 수평거리는 Base의 XY 평면 기준이다.
4. 촬영 시점 TF가 없을 때 Base 또는 Map 좌표와 물체 마커가 표시되지 않는지 확인한다. 유효 Depth가 없으면 카메라 좌표도 생성되지 않는다. 촬영 시점 TF 조회는 동기화된 쌍의 **Depth 헤더 시각**으로 수행한다. 로봇 마커는 최근 Map → Base TF를 사용하며 기본 5초의 시각 차이 허용 범위는 `--tf-max-age`로 설정한다. 최근 TF를 확인하려면 PC와 로봇의 시계도 맞아 있어야 한다.

동기화 큐는 스트림당 최대 6프레임을 보관한다. 다음 영상이 도착하면 수신 후 350ms가 지난 미매칭 프레임을 폐기한다. UI의 동기화 성공률은 최근 5초간 수신한 RGB·Depth 메시지 중 짝을 찾은 메시지의 비율이다. 매칭 시간차는 표시된 쌍의 원본 RGB 타임스탬프에서 Depth 타임스탬프를 뺀 값이다.

기본 설정은 동기화 허용차 45 ms, 연결·프레임 타임아웃 2초, 클릭 반경 2픽셀(5×5), 유효 깊이 200–10000 mm다. `--slop-ms`, `--timeout`, `--radius`, `--min-mm`, `--max-mm`으로 조정한다. 동기화 전에는 수신된 영상을 개별 원본으로 미리 볼 수 있다.

촬영 헤더가 기존 역행 기준인 1초를 초과해 뒤로 이동하면 해당 로봇의 영상 큐, 동적 TF와 배치 안정화 이력을 비운다.
정적 TF는 유지하며, 새 촬영 시각의 경로가 확보될 때까지 Map 좌표를 비워 둔다.
복구 중에는 기존 영상 동기화 대기값인 350 ms를 새 영상보다 앞선 TF의 허용 범위로 사용한다.
DDS 수신 시각을 사용할 수 있으면 초기화 전에 수신한 TF도 걸러낸다. 초기화 뒤 도착한 과거 TF의 헤더 시각이
새 구간의 허용 범위와 겹치면 구분할 수 없으므로 두 로봇에서 재연결·시각 역행, 지연 TF와 발행기별 선행 시각을 실장비로 확인한다.
압축 Depth의 12바이트 헤더 구성은 두 로봇의 실제 발행기 메시지로 확인한다. 헤더 내용의 검증 범위는 확인 후 결정한다.

## 탐지 결과 연동

`POST /localize`에 로봇, 원본 RGB 메시지의 헤더 시각, 그리고 하나의 탐지 영역을 JSON으로 전달한다.

| 필드 | 값 |
|---|---|
| `robot` | `robot1` 또는 `robot2` |
| `rgb_stamp_ns` | `sec * 1000000000 + nanosec`의 10진 문자열 |
| `bbox` | 원본 RGB 좌표계의 정수 `[x_min, y_min, x_max, y_max]`. 최대 경계는 제외한다. |
| `mask` | bbox 대신 보내는 원본 RGB 크기의 2차원 0/1 배열 |

모델 입력 영상을 축소하거나 패딩했다면 영역을 원본 RGB 좌표계로 복원한 뒤 전송한다. 앱은 영역을 표시 격자로 변환하고 영역 안의 유효 Depth 중앙값을 사용한다. 광선은 영역 중심에 가까운 유효 픽셀을 기준으로 계산한다. 같은 타임스탬프의 동기화 프레임이 버퍼에 없으면 HTTP 409가 반환된다. 기본 프레임 유효 기간은 2초이며 모델 추론 지연에 맞춰 `--timeout`을 조정할 수 있다. 응답에는 카메라 `xyz_m`, `distance_m`, `base_xyz_m`, `horizontal_m`, `map_xyz_m`, `tf_status`가 포함된다. 유효 Depth 또는 해당 변환이 필요한데 없으면 해당 값은 `null`이다.

```bash
python3 -m pytest -q
```

### BBox 중심 Depth 추정

`POST /localize`의 기존 BBox 또는 마스크 요청은 영역 전체의 유효 Depth 중앙값을 사용한다. 정수 BBox 요청에 `"depth_method": "bbox_center"`를 추가하면 중심 주변만 추정한다. 예를 들어 다음과 같이 요청하고, 로봇명·시각·BBox를 실제 프레임에 맞게 바꾼다.

```json
{"robot":"robot1","rgb_stamp_ns":"1798588800000000000","bbox":[100,80,140,120],"depth_method":"bbox_center"}
```

`--bbox-radius`의 기본값은 2픽셀(5×5)이다. 창은 기존 RGB 정렬 맵으로 변환된 BBox 마스크 및 영상 경계와 교차한다. 정렬 모드에서는 마스크 내부에서 원본 RGB 중심에 가장 가까운 원본 좌표를 참조하는 정렬 픽셀을 창 중심으로 사용한다. 원본 모드에서는 기하학적 중심 좌표를 내림한다. 클릭 측정은 별도의 `--radius`를 사용한다.

0, NaN, Inf, 65535 및 설정 범위 밖의 깊이는 유효 샘플에서 제외된다. 중앙값으로부터의 편차에 MAD 기반 허용폭을 적용한다. 허용폭의 하한은 15 mm이며 상한은 30 mm와 중앙값의 2% 중 큰 값이다. 남은 샘플이 3개 이상이고 유효 샘플의 2/3 이상이면 그 중앙값을 대표 깊이로 사용한다. 역투영 광선은 남은 샘플 중 창 중심에 가장 가까운 픽셀을 사용한다. 큰 배경이 유효 샘플을 지배하면 배경 깊이가 선택될 수 있으므로 단일 측정으로 물체와 배경을 식별할 수 없다.

신규 모드에서 `valid_samples`는 범위 필터를 통과한 샘플 수, `samples`는 대표 깊이에 사용한 샘플 수다. `depth_status`는 `ok`, `insufficient_samples` 또는 `ambiguous_depth`다. 깊이 추정에 실패하면 HTTP 200 응답에서 측정 픽셀, 대표 깊이, 거리 및 좌표가 `null`이다. 프레임을 찾지 못하면 기존과 같이 HTTP 409가 반환된다.

#### 실제 터틀봇에서 확인

1. 위 실장비 절차대로 서버와 웹 UI를 열고 터틀봇을 정지 상태로 둔다. 물체가 RGB 영상 중심 근처에 오도록 놓고 Overlay에서 깊이 윤곽을 확인한다. 웹 개발자 도구에서 `/frame` 응답의 `rgb_stamp_ns`를 확인한다. BBox는 카메라 원본 RGB 좌표를 사용한다.
2. 동일 시각과 BBox를 `/localize`에 기본 요청과 중심 모드 요청으로 연속 전송한다. HTTP 409가 나오면 최신 프레임을 사용하거나 실험용 `--timeout`을 조정한다. 광축 근처 물체의 `median_mm`을 실측 광축 깊이와 비교하고, `distance_m`은 카메라부터 물체까지 잰 직선거리와 비교한다. `pixel`과 `samples`를 기록한다.
3. 물체를 영상 모서리 가까이 두고 작은 BBox를 적용한다. 범위 밖 배경이 샘플링되지 않는지 확인하고, 1픽셀 BBox에서는 `insufficient_samples` 및 거리·좌표 `null`을 확인한다.
4. 깊이가 뚜렷이 다른 배경과 물체의 경계에 중심 창을 놓고, 물체 깊이가 창 대부분을 차지할 때와 깊이가 비슷한 개수로 섞일 때를 비교한다. 전자는 물체 깊이에 가까운 중앙값, 후자는 `ambiguous_depth`와 거리·좌표 `null`을 확인한다. Depth가 비는 위치에서도 실패 응답을 확인한다.
5. 기존 UI에서 클릭 측정이 표시되는지 확인한다. 촬영 시각 TF가 없는 프레임에서는 해당 Base·Map 좌표가 `null`인지 확인한다.

## 3단계 RGB·Depth 실장비 검증

### ROS 토픽과 카메라 메타데이터

로봇 토픽이 발견되는 PC에서 실행한다. 아래 환경값은 위 robot1 발견 서버 예시와 같다. 다른 로봇은 실제 네임스페이스와 발견 설정을 사용한다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DISCOVERY_SERVER=192.168.108.101:11811 ROS_DOMAIN_ID=6
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_SUPER_CLIENT=True
robot=robot1
rgb="/$robot/oakd/rgb"
depth="/$robot/oakd/stereo"
ros2 topic list --no-daemon --spin-time 4 -t
for topic in "$rgb/camera_info" "$depth/camera_info"; do
  timeout 10s ros2 topic echo "$topic" --once --qos-profile sensor_data
done
timeout 10s ros2 topic echo "$rgb/image_raw/compressed" --once --qos-profile sensor_data --no-arr
timeout 10s ros2 topic echo "$depth/image_raw" --once --qos-profile sensor_data --no-arr
```

RGB 압축 메시지에는 크기 필드가 없으므로 JPEG 디코딩 크기와 RGB CameraInfo를 비교한다. 깊이의 width·height와 Depth CameraInfo, 16UC1 인코딩, 네 메시지의 광학 frame_id, 두 CameraInfo의 K·D·P·R과 왜곡 모델을 기록한다. 뷰어는 디코딩한 RGB 크기, Depth 크기 또는 광학 frame_id가 해당 CameraInfo와 불일치하면 정렬 프레임을 만들지 않는다.

### 공간 정렬과 시간 동기화

```bash
python3 app.py --namespace robot1 --port 8082 --mode both
```

별도 셸에서 아래 명령으로 현재 프레임과 상태를 확인할 수 있다. 반복 표본을 기록할 때는 이전 ID를 `&after=ID`로 보내고 새 ID만 시간차 통계에 포함한다.

```bash
endpoint=http://127.0.0.1:8082
robot=robot1
curl -fsS "$endpoint/frame?robot=$robot" |
  jq 'del(.frame.image, .previews)'
```

- 배경과 깊이가 다른 고정 표적을 영상 중앙과 각 가장자리에서 관찰한다. Overlay에서 동일 경계의 RGB·Depth 픽셀 오프셋을 기록한다. 먼저 기본 `both` 모드를 확인한다. Depth가 P 기준으로 정류돼 있으면 `rgb` 모드를 비교하고, 드라이버가 원본 정렬을 제공할 때 원본 모드도 비교한다.
- 조건별로 같은 시간 동안 FPS와 5초 매칭 성공률을 기록한다. 수신 메시지 기준 미매칭률은 `100 - sync_success_pct`다. 이 값에는 수신 전에 유실된 메시지가 포함되지 않으며, ATS 매칭 후 영상 처리 실패도 매칭으로 집계된다. 수신 직후 아직 매칭을 기다리는 메시지도 그 시점의 미매칭 수에 포함된다. `status`와 새 프레임 ID도 함께 기록한다.
- 고유 프레임마다 `rgb_stamp_ns - depth_stamp_ns`를 밀리초로 환산해 `delta_ms`와 비교한다. 부호 있는 차이와 절대 차이의 중앙값·95백분위·최댓값을 기록하고 실제로 사용한 `--slop-ms`와 비교한다.

### 오래된 프레임과 거리 오차

아래 명령은 프레임 ID를 확보한 뒤 기본 2초 유효 기간을 넘겨 기존 클릭 요청이 HTTP 409인지 확인한다. UI에서도 영상이 멈췄을 때 새 거리 측정이 생성되지 않는지 확인한다. 만료는 서버에서 처리된 프레임의 로컬 시각 기준이므로, 오래된 촬영 헤더가 새로 도착하는 경우의 지연 검증은 로봇과 PC의 시계를 맞추고 별도로 수행한다.

```bash
id=$(curl -fsS "$endpoint/frame?robot=$robot" | jq -er '.frame.id')
sleep 3
curl -sS -w '\nHTTP %{http_code}\n' \
  -H 'Content-Type: application/json' -d "{\"id\":$id,\"u\":0,\"v\":0}" \
  "$endpoint/measure?robot=$robot"
```

정지·직선 이동·제자리 회전 각각에서 같은 표적을 영상 중심부와 가장자리에서 반복 측정한다. 비교 기준은 카메라부터 같은 표적 지점까지의 직선거리와 `distance_m`이다. 정지 상태는 줄자로 확인한다. 주행 중에는 Depth 촬영 시각과 대응하는 독립 기준 거리를 확보한 표본으로 오차를 계산한다. 기준값을 확보하지 못한 표본은 동기화·정렬과 거리 편차만 기록한다. 조건별 유효 표본 수, 부호 있는 거리 오차, 절대 오차의 중앙값·95백분위, 측정 실패 수를 기록한다. 로봇 주행 조작은 현장 담당자가 승인된 절차로 수행한다.

## 4단계 고정 물품의 맵 좌표 반복 검증

1. 같은 물리 지도와 `map.yaml`로 로봇 위치 추정을 완료한다. 움직이지 않는 물품의 표면에 반복해서 선택할 한 지점을 표시한다. 절대 오차도 필요하면 지도 기준점에서 그 지점의 맵 XY를 독립적으로 측량한다.
2. 물품을 볼 수 있는 여러 위치에 로봇을 정지시키고 서로 다른 방향에서 같은 표면 지점을 측정한다. 두 로봇을 사용하는 경우 동일한 물리 지도를 기준으로 각각 반복한다. 위치·방향별로 여러 프레임을 사용하고, `/measure` 결과의 로봇명, RGB·Depth 헤더 시각, 픽셀, 카메라·Base·Map 좌표, `tf_status`를 기록한다. 지도의 현재 로봇 마커는 최근 TF를 쓰므로 촬영 시점 좌표의 기준으로 사용하지 않는다.
3. 로봇 위치와 방향이 바뀔 때 Base 좌표가 어떻게 달라지는지 확인한다. Map XY는 전체 중앙값 위치와의 평면 거리로 편차를 계산하고 로봇·위치·방향별 유효 표본 수, 중앙값, 최댓값을 비교한다. 독립 측량값을 확보했다면 그 위치와의 절대 오차도 계산한다. `map_xyz_m`이 `null`인 건 별도 실패 건수로 기록한다.
4. 촬영 시점 Camera → Base TF만 확보된 경우 Base 좌표가 유지되고 Map 좌표는 `null`인지 확인한다. 이때 UI에 선택 물체의 마커가 없어야 한다. 지도 원점에서 알려진 오프셋을 가진 기준점을 사용해 PGM 상의 표시 위치를 확인한다. 지도 yaw가 0이 아닌 경우 원점 기준 역회전과 이미지 Y축 반전이 적용된 위치를 비교한다.

## 비전 관리자 화면

ROS 2 Jazzy를 불러온 뒤 기존 뷰어를 실행한다. 로봇 토픽 발견 설정은 이 문서 상단의 실장비 실행 예제를 따른다.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws/src/trace_perception/test/depth_localization
python3 app.py --namespace robot1 --port 8082
```

[비전 관리자](http://127.0.0.1:8082)에서 실시간 영상과 픽셀 클릭 측정을 사용할 수 있다. 기본 실행은 **모델 미연동 · 탐지 결과 대기 중**을 표시한다. 탐지 결과가 연결되면 물품 목록에서 크롭, 신뢰도 및 원본·안정화 측정 상세를 확인할 수 있다. 실시간 영상에는 해당 RGB·Depth 프레임의 탐지만 겹쳐 표시한다. 실시간 영상이 앞서간 경우 **탐지 영상 보기**에서 버퍼에 남은 탐지 프레임을 열 수 있다. 지도는 유효한 Map 좌표가 있는 물품만 표시하고, 유효한 안정화값이 있으면 그 좌표를 사용한다.

### 향후 탐지 소스 연결

`web_app(cameras, map_image, detection_provider=provider)`의 `provider(robot_ns)`는 결과가 준비된 경우 완성된 `detection_view.DetectionBatch(rgb_stamp_ns, depth_stamp_ns, records, capture_epoch=frame.capture_epoch)`를 반환한다. `records`는 원본 RGB 영상과 같은 프레임의 배치 위치 추정 결과로 만든 `build_detection_records` 출력이다. 촬영 프레임마다 완성된 배치를 한 번 제공하며, 탐지가 없는 프레임은 빈 `records`로 전달한다. 준비된 배치가 없으면 `None`을 반환한다. 프레임 버퍼에서 RGB·Depth 시각과 촬영 구간 번호가 모두 일치할 때 결과와 해당 영상을 제공한다. 모델 처리 지연은 실제 프레임 보존량과 `--timeout` 안에서 확인해야 한다.
