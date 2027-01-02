# TRACE P0 시간 역행 재검증

- 실행 ID `20270102-231113-5e39`. 개인 브랜치의 통합 안전성 보강 작업입니다. 담당 기록은 `ai-orch`, 시험 범위는 관제 CRITICAL 해제와 주행 STOP odom입니다.
- 2027-01-02 23:11~23:17 KST, 단일 Linux PC의 ROS 2 Jazzy, LOCALHOST DDS 도메인 81~85에서 가짜 시계와 가짜 Nav2로 실행했습니다. `metadata.json`은 실험 폴더 생성 당시의 깨끗한 기준 HEAD를 보존합니다. 실물 로봇·실제 Nav2·무선망 시험이나 다중 호스트 시계 측정은 **미실행**입니다.
- 수정 전 `6359ae893349c7675c81d3c66b3b4c2799f81bfe`, 수정 후 코드 `f52a42b0b9cf7e26854365ce50c3ed7a6a31b968`. 수정 후 실제 실행에 사용한 작업 트리를 이 코드 커밋에 담았으며, 빌드 설치 디렉터리의 구현 파일 세 개가 커밋된 파일과 일치함을 확인했습니다. [결과와 Git 트리 식별자](results.json)

## 판정과 근거

| 검증 | 결과 | 보존 파일 |
|---|---|---|
| 역행 뒤 지연·중복 OK로 CRITICAL 해제, 이전 zero odom으로 STOP 성공 | 기준판 **2건 FAIL** | `raw/before_coordinator.log`, `raw/before_navigation.log` |
| 재시작 뒤 이전 OK·odom 수락, 콜백 사이 ROS 역행 | 기준판 **3건 FAIL** | `raw/before_restart_coordinator.log`, `raw/before_restart_navigation.log` |
| 빌드 | **5개 패키지 PASS** | `raw/final/build.log`. Python 바이트코드 생성을 끈 경고가 있습니다. |
| 시계 저장과 단조 시각 비교 | **4/4 PASS** | `raw/final/clock.log` |
| 관제 CRITICAL·재개·STOP 응답 표적 회귀 | **110/110 PASS** | `raw/final/coordinator.log` |
| 주행 odom·STOP 표적 회귀 | **28/28 PASS** | `raw/final/navigation.log` |
| 주행 프로세스와 목표 기록 재시작 회귀 | **2/2 PASS**, 6개 선택 제외 | `raw/final/restart.log` |

수정 후 **144/144**이며 검증 명령은 코드 0으로 종료했습니다. 첫 수정 후 실행에서 관제 재시작 시험의 가짜 하네스에 위치·비전 입력 필드가 없어 1건 실패했습니다. 정상 위치·비전 입력을 명시한 뒤 다시 실행했습니다. 첫 시험 로그도 `raw/attempt1/`에 보존했습니다. 이전 192건과 706건 전체 묶음은 이번 작업에서 별도로 재실행하지 않았습니다.

## 재현

저장소 루트에서 다음 명령을 사용합니다. 빌드 경로와 로그 경로는 이 검증 전용을 지정합니다. 스크립트는 ROS 2 Jazzy를 사용하고, 실행별로 분리한 상태 경로를 만들어 실물 운용의 시계 상태와 목표 DB를 사용하지 않습니다.

```bash
bash experiments/safety_clock_rewind/20270102-231113-5e39/verify.sh \
  /tmp/trace-clock-build /tmp/trace-clock-results
```

기준판은 `git archive 6359ae8 ros2_ws/src/trace_coordinator ros2_ws/src/trace_navigation`으로 별도 디렉터리에 펼치고 해당 신규 시험 파일만 덮었습니다. 첫 재현은 관제와 주행 각각 `-k pre_rewind`로 실행했습니다. 추가 재현은 관제 `-k restart_keeps_clock`, 주행 `-k 'restarted_wrapper or jump_callback'`을 선택했습니다. 관제 재시작 시험은 새 시험의 참조 저장소를 가져오기 위해 수정 후 설치에 연결했지만, 실행한 관제 제품 모듈은 기준판의 소스입니다. 제품을 가져오기 전에 각 기준 패키지 디렉터리에서 pytest를 실행했습니다. 결과 판단은 동일한 지연 입력으로 장애 해제 또는 정지 확인이 잘못 성공하는지에 따랐습니다.

## 증거 보존

- 이 폴더의 로그 15개는 로컬 절대경로와 줄 끝 공백을 정리한 사본입니다. [사본 체크섬](SHA256SUMS)과 [파일 크기](results.json)를 확인했습니다.
- 원본 로그와 실행 중 생성된 일부 상태 DB 및 체크섬은 작업 폴더 상위 `evidence/safety_clock_rewind_20270102-231113-5e39/`에 보존했습니다. 원본은 별도 공유 저장소에 올리지 않았습니다. ROS bag 또는 실물 측정값은 생성하지 않았습니다.
- [설계 비교, 시간 조건 및 제한](../../../docs/SAFETY_CLOCK_REWIND_REPORT.md)
