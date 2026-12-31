# 파트 2 좌표 계산용 초점거리 배율 단위 검증

실행 시각(KST), 로컬 Linux 장비 환경과 라이브러리 버전, Git 브랜치·기준 커밋·미커밋 변경은 [환경 기록](environment.txt)에 남겼습니다. ROS 2 Jazzy 환경을 사용했습니다.

## 재현

저장소의 `ros2_ws/src/trace_perception/test/depth_localization`에서 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider
```

## 조건과 결과

- 합성 RGB·Depth·CameraInfo·TF로 `both`와 `rgb` 모드에서 기본 배율 1.0과 팀원 제안값 `1280/704`를 비교했습니다. Team 커밋 `754e92e`의 실험 배율은 실장비 보정값으로 검증하지 않았습니다. 저장소에서 관련 강사 실습 자료는 찾지 못했습니다.
- robot1은 compressedDepth와 4도 피치를 함께 사용했고 robot2는 Raw Depth를 사용했습니다. RGB 정렬 매핑, 내부 파라미터 원본, Depth와 Z의 보존 및 반복 프레임에서 배율이 누적되지 않는 것을 확인했습니다.
- 클릭·단일 BBox·배치·좌표 안정화와 프레임 API를 확인했습니다. 단위 배율의 원본 모드는 허용되고, 비단위 배율의 원본 모드와 잘못된 배율은 거부됩니다.
- [pytest 원본 로그](pytest.log) 기준 전체 127건 중 127건 통과했습니다. pytest가 보고한 경과 시간은 0.94초입니다.
- 실장비의 좌표 정확도, CameraInfo 정합 및 영상 정렬 오차는 검증 보류로 측정하지 않았습니다. ROS bag과 실측 자료는 생성하지 않았습니다.
- 로그와 환경 기록은 이 실행 폴더에 로컬 보존했습니다. 커밋과 업로드는 수행하지 않았습니다.

환경 기록은 389바이트이며 pytest 로그는 180바이트입니다.
