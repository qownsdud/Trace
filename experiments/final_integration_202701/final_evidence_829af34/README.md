# 최종 후보 시험 증거 (`829af34`)

모두 FAKE 또는 정적 시험이다. 전체 로그는 크기 때문에 저장소 밖 `~/trace-final-202701/`에 둔다.

| 파일 | 내용 |
|---|---|
| `pytest_totals.csv` | 외부에서 실행한 전체 회귀와 GUIDE 604건의 묶음별 결과 |
| `external_timings.csv`, `fake_integration.json` | 외부에서 실행한 빌드·정적·계약·FAKE 통합 결과 |
| `fault_injection.json`, `endurance.json`, `fault_comparison.json`, `unit.json` | 이번 마무리에서 실행한 결과 |
| `wrapper.diff` | 원래 시험 래퍼와 실행에 쓴 사본의 차이 |
| `external_SHA256SUMS` | 외부 증거 원본 2,060개 파일의 해시 |

JSON의 홈 디렉터리 경로는 `~`로 바꿨다.
