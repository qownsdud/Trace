# Nav2 단일 컨테이너(`use_composition=True`) 비교

노드 11개를 삭제하거나 기능을 바꾸는 것이 아니라, **동일한 순정 Nav2 노드 11개를 별도 프로세스 11개로 띄울지, 공식 컨테이너(`component_container_isolated`) 1개 안에 담을지**의 차이입니다.

![Nav2 개별 프로세스 11개와 단일 컨테이너 1개의 통신 경로 비교](diagrams/01_nav2_composition_comparison.png)
*출처: 2027-01-02 `robot1`·`robot2` 실물 브링업 측정 로그.*

## 핵심 차이

| 항목 | 기존 (`use_composition=False`) | 변경 (`use_composition=True`) |
|---|---|---|
| 실행 프로세스 수 | OS 프로세스 11개 | `nav2_container` 1개 |
| 노드·토픽·액션 | 순정 Nav2 11개 동일 | 순정 Nav2 11개 동일 (타 파트 수정 0개) |
| `lifecycle_manager` ↔ 서버 통신 | 별도 프로세스 간 매칭 (원격 Discovery 경유) | 동일 프로세스 내부 처리 |
| 실물 `robot1` 결과 | `change_state` 0.20 s 타임아웃 정체 | **28.2 s `Nav2 active`**, 타임아웃 0건 |
| 실물 `robot2` 결과 | `get_state` 0.16 s 타임아웃 중단 | **29.6 s `Nav2 active`**, 타임아웃 0건 |

## 참고 사항
- **단순 `bond_timeout` 문제 아님:** `failed to send response (timeout)`은 `active` 전 `configure` 단계에서 DDS 서비스 응답 자체가 버려진 현상입니다.
- **Discovery PC가 켜진 환경:** 기존 방식도 돌아갈 수 있지만, 단일 컨테이너는 Discovery PC 유무와 관계없이 동일하게 동작하며 기동이 더 빠릅니다.
