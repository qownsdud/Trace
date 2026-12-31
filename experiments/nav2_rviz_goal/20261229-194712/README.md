# RViz 목표 자율 주행 시험

- 2026-12-29 19:47~19:49 KST · 파트 1 · baeksewoong
- 목적: 저장한 지도와 AMCL, Nav2로 로봇 1이 RViz에서 지정한 목표까지 이동하는지 확인
- 환경: 실물 TurtleBot 4 `/robot1`, ROS 2 Jazzy. 기록 정리 시점의 저장소는 `docs/part1-notes` ef401ec이고 `docs/part1_notes/page.html`은 미커밋 상태
- 설정: 지도 `trace_bringup/maps/map.yaml`, 주행 설정은 이 폴더의 `nav2.yaml`(최고 속도 0.26m/s, 벽 여유 0.2m, 도착 판정 0.25m)
- 재현: 도크에서 나온 뒤 localization, rviz, nav2를 켜고 초기 위치를 지정한 다음 RViz의 Nav2 Goal로 목표 전송

## 결과

11회 중 11회 Nav2가 도착으로 보고했다. 출발점에서 목표까지 직선거리는 0.31~3.69m, 소요 시간은 2.5~19.6초다. 목표별 값은 `goals.csv`에 있다.

마지막 도착 위치는 목표에서 약 12cm 떨어져 있었다(AMCL 좌표 기준, 실측 아님).

현장에 있던 담당자가 충돌이 없었다고 확인했다.

## 확인하지 못한 것

- 도착 위치를 줄자로 재지 않았다. 마지막 목표 외에는 도착 후 오차를 따로 재지 않았다.
- 장애물 회피와 주행 중 정지는 이 시험에 포함하지 않았다.

`bt_navigator.log`와 `controller_server.log`는 원본이고, `goals.csv`는 `summarize.py`로 만들었다. ROS bag은 저장하지 않았다.
