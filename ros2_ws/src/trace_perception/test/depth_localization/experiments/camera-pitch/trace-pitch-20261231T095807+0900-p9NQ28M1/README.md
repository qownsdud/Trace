# 파트 2 robot1 카메라 기울기 보정 단위 검증

실행 시각(KST), 로컬 Linux 장비 환경과 라이브러리 버전, Git 브랜치·기준 커밋·미커밋 변경은 [환경 기록](environment.txt)에 남겼습니다. ROS 2 Jazzy 환경을 사용했습니다.

## 재현

저장소의 `ros2_ws/src/trace_perception/test/depth_localization`에서 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider
```

## 조건과 결과

- 0도는 기존 좌표 유지 기준입니다. 4도는 팀원 커밋 `754e92e`의 robot1 기본값을 참고한 합성 단위 테스트 입력으로, 실측 설치각은 아닙니다.
- 합성 점과 TF로 회전 방향과 수치, 직선거리 보존, robot2와 로봇 자세, 변환 단계별 실패, 같은 TF 재사용 시 회전 누적 여부를 검증했습니다. 합성 Depth로 클릭·단일 BBox·배치·안정화 경로를 확인했습니다.
- [pytest 원본 로그](pytest.log) 기준 전체 116건 중 116건 통과했습니다. pytest가 보고한 경과 시간은 0.89초입니다.
- 실제 카메라 설치각, TF 반영 여부, 표적의 Base·Map 좌표와 수평거리 오차는 실장비 검증 보류로 측정하지 않았습니다. ROS bag 및 실측 자료는 생성하지 않았습니다.
- 원본 로그와 환경 기록은 이 폴더에 로컬 보존했습니다. 커밋과 업로드는 수행하지 않았습니다.

환경 기록은 326바이트이며 pytest 로그는 180바이트입니다.
