# 독립 리뷰 지적 후속 수정 검증 (FAKE)

- 실행 ID: 20270102-214525-4215
- 시험 ID / 기준 버전: SAFETY-P0-FOLLOWUP / v0.1
- 담당 파트 / 담당자: integration / ai-orch
- 시험 종류 / 실행 환경: IT / fake
- 실제 시험 시각: 2027-01-02 20:40 ~ 21:45 (KST). 이 폴더는 시험 뒤에 만들었다.
- Git: `fix/safety-review-followup-20270102`, 기준 `d7738fe`, 시험 코드 `8bf186cb0181a3c6fb3ba7fca492301988883284`

## 목적과 결과

P0-1~P0-4 수정을 한 PC의 가짜 노드로 확인한다. 전체 회귀 706/706, P0 시나리오 9/9는 통과했고 **FAKE 통합은 S04 1건 때문에 FAIL**이다. 판정표와 남은 위험은 [보고서](../../../docs/SAFETY_P0_FOLLOWUP_REPORT.md)에 있다.

## 실행 방법

시험할 커밋을 빌드해 `ros2_ws/install/setup.bash`를 적용한 뒤 **빌드한 폴더에서** 실행한다.

```bash
cd ros2_ws/src/trace_navigation
python3 -m pytest -q test/test_command_serialization.py test/test_coverage_stop_gate.py
cd ../trace_coordinator
python3 -m pytest -q test/test_safety_races.py test/test_health_reconfirm.py
```

`scripts/`에는 전체 순서 실행, P0 시나리오, S04 측정에 쓴 스크립트 사본이 있다. 경로는 시험 PC 기준이라 그대로는 실행되지 않는다.

## 원본 데이터 (`raw/`)

| 경로 | 내용 |
|---|---|
| `before_d7738fe/` | 수정 전 코드에 새 시험을 적용한 결과(26건 실패) |
| `dev_failures/` | 개발 중 실패 로그. 관제 시간 초과 로그는 이전 빌드의 통합 시험이 섞인 무효 실행이다 |
| `8bf186c/` | 시험 코드의 결과. `p0_invalid_wrong_path/`는 노드가 켜지지 않은 무효 실행이다 |
| `s04_probe/` | 데몬이 없을 때 노드 조회 20회씩의 성공 수 |
| `wrapper.diff` | 이전 시험 래퍼와의 차이 |

개인 경로를 바꾼 사본이다. 노드 로그와 사건 기록을 포함한 원본은 시험 PC에만 있으며 **공유 저장소에는 올리지 않았다.** `original_SHA256SUMS`는 원본의 해시다.

## 확인하지 못한 것

- 실물의 정지 거리와 시간, 로봇과 PC의 시계 차이, 무선망 지연
- 커버리지 노드와 관제를 함께 켠 전체 스택
