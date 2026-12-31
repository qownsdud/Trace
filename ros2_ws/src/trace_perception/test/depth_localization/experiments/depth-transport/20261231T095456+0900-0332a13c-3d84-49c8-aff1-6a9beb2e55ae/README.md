# 파트 2 Depth 전송 방식 단위 검증

2026-12-31 KST에 로컬 Linux x86_64 환경에서 ROS 2 Jazzy를 불러와 실행했습니다. 실행 시각, 기준 커밋, 작업 트리 변경사항과 라이브러리 버전은 [환경 기록](environment.txt)에, 원본 실행 결과는 [pytest 로그](pytest.log)에 있습니다. 두 파일의 크기는 각각 235바이트와 180바이트입니다.

## 재현

저장소의 `ros2_ws/src/trace_perception/test/depth_localization`에서 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider
```

## 조건과 결과

- 합성 ROS 메시지로 두 네임스페이스의 구독 토픽과 타입, 원본 헤더 시각, PNG 디코딩 후 mm 값의 일치를 확인했습니다. PNG 단독 및 12바이트 헤더 형식과 Raw의 빅엔디언 입력을 사용했습니다.
- 손상된 PNG, 잘못된 포맷·인코딩·픽셀 자료형, CameraInfo와 다른 해상도에서 미리보기와 측정 프레임을 만들지 않는지 확인했습니다.
- 전체 102건 중 102건 통과했습니다. pytest가 보고한 경과 시간은 1.09초입니다.
- 로봇 연결을 사용할 수 없어 실제 토픽 발행, DDS 수신, 현장 동기화·정렬·TF 및 거리 오차는 측정 전입니다. ROS bag과 실측 자료는 생성하지 않았습니다.
- 원본 로그와 환경 기록은 이 실행 폴더에 로컬 보존했습니다. 커밋과 업로드는 수행하지 않았습니다.
