# 파트 2 촬영 시각 복구와 좌표 유한성 단위 검증

실행 시각(KST), 로컬 Linux 환경과 라이브러리 버전, Git 브랜치·커밋·미커밋 파일은 [환경 기록](environment.txt)에 저장했습니다. ROS 2 Jazzy를 사용했습니다.

## 재현

저장소의 `ros2_ws/src/trace_perception/test/depth_localization`에서 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider --basetemp "$(mktemp -d /tmp/trace-capture-pytest.XXXXXXXX)"
git diff --check
```

## 조건과 결과

- 합성 ROS 메시지로 시각이 계속 증가하는 재연결, 6초에서 2초로 역행한 영상, 이전 구간의 지연 영상·TF, 정적 TF 보존 및 새 Map TF 복구를 확인했습니다. 기존 역행 기준인 1초 초과와 동기화 대기값인 350ms를 복구 범위에 사용했습니다. robot1이 초기화되어도 robot2의 이력과 TF는 유지되는지 확인했습니다.
- 초점거리 극단 배율 `1e-310`과 `3.9e-309`에서 클릭·BBox가 기존 오류 응답을 사용하고 배치에서 정상 물품과 안정화 결과가 보존되는지 확인했습니다. 유한한 큰 표본의 안정화 중앙값이 표준 JSON으로 직렬화되는지도 확인했습니다.
- 실장비 검증은 수행하지 않았습니다. ROS bag·실측 자료는 생성하지 않았으며 압축 Depth의 헤더 판별 코드는 수정하지 않았습니다.
- 원본 로그와 환경 기록은 이 폴더에 로컬 보존했습니다. 커밋과 업로드는 진행하지 않았습니다.

[pytest 원본 로그](pytest.log)의 마지막 줄입니다.

132 passed in 1.25s

근거 파일 크기(바이트)

- `environment.txt` 548
- `pytest.log` 180
- `diff-check.log` 0
