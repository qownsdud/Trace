# 안전 결함 수정 검증 (FAKE)

- 실행 ID: 20270102-162047-90d4
- 시험 ID / 기준 버전: SAFETY-P0 / v0.1
- 담당 파트 / 담당자: integration / ai-orch
- 시험 종류 / 실행 환경: IT / fake
- 실제 시험 시각: 2027-01-02 16:24 ~ 19:44 (KST)
- Git: `fix/safety-p0-20270102`, 기준 `5e54741`, 최종 시험 코드 `5a9300b35bd8d5e2bf491be923b08e96f168d3af`. `metadata.json`은 폴더를 만든 시점의 기록이다.

## 목적과 조건

F-4, LINK, N-1, F-3과 P1 결함의 수정을 한 PC의 가짜 노드로 확인한다. 실물 로봇, 실제 Nav2, 무선망은 쓰지 않았다.

## 결과

**최종 코드의 FAKE 통합 시험은 S04 1건 때문에 FAIL이다.** 나머지 묶음은 통과했다. 판정표, 원인, 남은 위험은 [검증 보고서](../../../docs/SAFETY_P0_REPORT.md)에 있다.

## 실행 방법

시험할 커밋을 빌드하고 `ros2_ws/install/setup.bash`를 적용한 뒤 저장소 루트에서 실행한다. 마지막 숫자는 다른 시험과 겹치지 않는 ROS 도메인이다.

```bash
D=experiments/safety_p0_20270102/20270102-162047-90d4/scripts
python3 $D/p0_scenarios.py /tmp/p0_out 81                 # P0 시나리오 9개
python3 $D/p0_scenarios.py /tmp/p0_out 81 late_detection  # 하나만 실행
python3 $D/gap_probe/probe.py /tmp/gap_out 82 gap1        # 관제 멈춤 때 비전 상태 처리 시각
ROS_DOMAIN_ID=83 python3 $D/latency_probe.py after 300    # 명령 응답 시간
```

`regression` 등 전체 묶음은 저장소 밖의 시험 래퍼로 실행했다. 이전 래퍼와의 차이는 `raw/wrapper.diff`에 있다.

## 원본 데이터 (`raw/`)

| 폴더·파일 | 내용 |
|---|---|
| `base_5e54741/` | 수정 전 코드에서 결함을 재현한 기록 |
| `fbd6a45/`, `5c01775/` | 중간 커밋 결과. 실패와 중단 기록 포함 |
| `5a9300b/` | 최종 코드 결과. S04 실패 기록은 `results/dynamic_extra_results.json` |
| `short_gap_compare/`, `short_gap_trace/` | `link_short_gap` 비교 6회, 수신 시각 기록 12회 |
| `late_detection_compare/` | 늦은 후보 수정 전(`late_old`)과 시제품(`late`) 각 2회 |
| `latency.txt` | 명령 응답 시간. `base`는 `5e54741`, `before`는 `5c01775`, `after`는 `5a9300b` 코드 |

Git에는 개인 경로를 `~`로 바꾼 사본을 넣었다. 사건 기록(`*.events.jsonl`)과 노드 로그를 포함한 원본은 시험 PC에만 있고 **공유 저장소에는 올리지 않았다.** 커밋별 `original_SHA256SUMS`는 원본 로그 폴더의 해시다.

## 확인하지 못한 것

- S04 실패가 이번 수정의 영향인지 여부
- `fbd6a45`에서 Goal 응답이 유실된 원인
- 실물의 정지 거리와 시간, 무선망의 신호 간격
