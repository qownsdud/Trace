# GUIDE 사용자 추적 예비 검증

- 실행 ID `20270101-154229-75d2`, 시험 초안 G01~G15, 파트 3 관제, 담당 CHOI-510
- 기준 `e6d44e5b94fc858e0c1dc9179d476efab2c138ea`, 독립 브랜치 `feat/local-guide-user-tracking`의 구현 중 워킹 트리에서 실행
- 환경은 Python 3.12, 합성 시각·추적 이벤트, 실제 카메라/로봇 및 ROS 그래프 없음입니다. 설정 사본은 `config/`에 있습니다. 단위 시험 파라미터는 각 시험에서 명시합니다.
- 목적은 출발 전 키오스크 인증 및 데이터 계약, 동일인/타인, 오래된 영상, 유실 유예 및 장기 잠금 확인입니다. 실행 시각과 환경의 확인 가능한 값은 `raw/execution.txt`를 참고하세요.

## 실행 결과

| 항목 | 결과 | 근거 |
| --- | --- | --- |
| ROS 없는 추적 단위 시험 | 5/5 통과 | `raw/pytest-policy-final.log` |
| 선별 기존 readiness·확대 탐색 회귀 1차 | 수집 실패, 미실행 | `raw/pytest-first.log`. 독립 환경에서 ROS 표준 메시지 import가 없었습니다. 해당 회귀에는 새 IDL이 설치된 독립 오버레이가 필요합니다. |
| G01~G15 ROS FAKE | BLOCKED, 0/15 실행 | 기존 TRACE 동적 검증이 진행 중이어서 안전한 빌드·DDS 시험 시점을 확정할 수 없었습니다. |
| 실물 인수 | 미실행 | 실물, Nav2 속도 체인, 제동 및 카메라 신선도는 현장 시험에서 확인합니다. |

G10의 ROS 시나리오는 후방 유실과 실제 위치 신호 이상을 함께 주입하며 주행 실패 설정도 함께 활성화합니다. 가짜 경로가 이미 PAUSED이면 주행 실패 설정만으로 실제 FAILED 결과가 발행되지 않으므로, 주행 종료 결과와 두 보류가 정확히 겹치는 주입 확인은 추가 검증 항목입니다. 아직 성공으로 판정하지 않았습니다.

## 재현과 근거 보존

정책 단위 시험은 아래 명령을 독립 저장소 루트에서 실행합니다.

```bash
PYTHONPATH=ros2_ws/src/trace_coordinator python3 -m pytest -p no:cacheprovider -q \
  ros2_ws/src/trace_coordinator/test/test_guide_tracking.py
```

기존 동적 시험·벤치마크 종료를 확인한 후 새 실행 ID를 `create_experiment.py`로 만듭니다. ROS Jazzy를 source한 셸에서 **독립 체크아웃의** `ros2_ws`에 들어가 `colcon build --packages-up-to trace_fakes trace_coordinator`로 IDL과 관련 패키지를 빌드하고 자체 `install/setup.bash`를 source합니다. 통합 시험의 기존 fixture가 discovery override를 제거하고 LOCALHOST와 전용 DDS 도메인을 선택합니다. 시험은 루트에서 다음을 실행합니다. `$GUIDE_EVIDENCE`는 새 실행 ID의 절대 경로입니다.

```bash
python3 -m pytest -q \
  ros2_ws/src/trace_coordinator/test/test_guide_tracking_integration.py \
  ros2_ws/src/trace_coordinator/test/test_stop_confirmation.py \
  ros2_ws/src/trace_coordinator/test/test_fault_recovery.py \
  ros2_ws/src/trace_coordinator/test/test_readiness.py \
  ros2_ws/src/trace_coordinator/test/test_expanded_search.py \
  --basetemp "$GUIDE_EVIDENCE/raw/pytest" --junitxml "$GUIDE_EVIDENCE/raw/results.xml" \
  > "$GUIDE_EVIDENCE/raw/pytest.log" 2>&1
```

시험은 사례별 `launch.log`와 `guide_events.jsonl`에 모의 입력 전환의 단조 시각 및 GUIDE NavControl 요청·응답 시각을 남깁니다. 원본은 해당 실행에 보존합니다. 실제 시간 측정은 같은 호스트 단조 시계 기준으로 아래를 산출합니다.

- 유실 판정(`GUIDE user_lost`) → 첫 PAUSE 발행, PAUSE 발행 → 긍정 응답의 초 차이
- 합성 재획득 입력 → RESUME 발행의 초 차이. 안정화·신선 odom·건강 조건이 구비된 관제 판정 시각은 이 구현에서 RESUME 발행과 같은 타이머 처리 내의 시각입니다.
- 정상 복구 성공 횟수/시도 횟수 및 잘못된 재개 건수, G12 상태 잔류와 G13 로봇 간섭은 시험 사례별 판정과 원본 로그로 집계합니다.

이번에는 동적 사례 실행이 없어 정지/재개 지연, 복구 성공률, 오재개, 상태 잔류 및 로봇 간섭은 **미측정**입니다. 단위 시험 시간은 해당 지연을 나타내지 않습니다. 원시 로그는 이 로컬 커밋에 보존하며 원격 업로드하지 않았습니다.
