# TRACE 한국어 번역 UI

담당자: 정우현 (Part 2 - Perception)

## 구현 기능

- 한국어 분실물 검색어 입력 UI
- MarianMT 기반 한국어 → 영어 번역
- 번역 결과 수정 및 검색어 확정
- 객체 탐지 모델 연동 REST API

## 번역 모델

Helsinki-NLP/opus-mt-tc-big-ko-en

https://huggingface.co/Helsinki-NLP/opus-mt-tc-big-ko-en

한국어 토큰 인식 오류를 해결하기 위해
한국어와 영어 vocabulary를 분리한다.
prepare_tokenizer.py에서 수정된 토크나이저를 생성한다.

## 설치

translation_ui 폴더에서 실행한다.

    python3 -m venv .venv
    source .venv/bin/activate

    pip install torch --index-url https://download.pytorch.org/whl/cpu
    pip install -r requirements.txt

    python prepare_tokenizer.py

## 실행

    source .venv/bin/activate

    export HF_HUB_DISABLE_XET=1
    export HF_HUB_DOWNLOAD_TIMEOUT=120
    export HF_HUB_ETAG_TIMEOUT=60

    uvicorn app:app --host 127.0.0.1 --port 8000

UI: http://127.0.0.1:8000

API 문서: http://127.0.0.1:8000/docs

최초 번역 시 약 418MB 모델 다운로드가 필요하다.
이후 CPU 기반 로컬 추론이 가능하다.

## API 연동 규격

### 한국어 번역

POST /api/prompts/normalize

요청:

    {"query_text": "빨간색 우산"}

응답:

    {
      "accepted": true,
      "normalized_prompt": "red umbrella .",
      "message": "번역 완료"
    }

### 영어 검색어 확정

POST /api/prompts/confirm

요청:

    {"prompt_en": "red umbrella"}

응답:

    {"accepted": true, "prompt_en": "red umbrella"}

### 확정 검색어 조회

GET /api/prompts/current

응답:

    {"accepted": true, "prompt_en": "red umbrella"}

검색어 미확정 시 accepted는 false이다.

## 객체 탐지 담당자 연동 방법

같은 PC에서 번역 서버를 실행한 후
탐지 코드에서 다음과 같이 검색어를 조회한다.

    import json
    from urllib.request import urlopen

    with urlopen(
        "http://127.0.0.1:8000/api/prompts/current",
        timeout=3
    ) as response:
        data = json.load(response)

    if data["accepted"]:
        prompt = data["prompt_en"]
        # 최종 선정된 객체 탐지 모델에 prompt 전달

특정 탐지 모델에 종속되지 않는다.
YOLOE, Grounding DINO 등 최종 선정 모델의
입력 형식에 맞춰 prompt를 전달하면 된다.

## 실제 번역 검증 결과

| 한국어 입력 | 실제 번역 결과 |
|---|---|
| 검은색 가방 | the black bag |
| 빨간색 우산 | red umbrella |
| 파란색 물병 | blue water bottle |
| 흰색 운동화 | white sneakers |
| 손잡이가 달린 갈색 가방 | brown bag with handle |
| 노란색 손잡이가 있는 검은색 우산 | black umbrella with yellow handle |
| 안녕하세요. 만나서 반갑습니다. | hello. nice to meet you |

기존 로컬 환경에서 7개 예제 번역 성공 확인.

## 개발 범위 및 제한 사항

- 독립 실행 가능한 UI 및 번역 모듈
- 실제 객체 탐지 모델 연동은 미검증
- ROS 2 및 카메라 연동은 포함하지 않음
- 고급 프롬프트 정규화는 추후 개발
- 확정 검색어는 서버 재시작 시 초기화
- 신규 환경에서의 전체 재설치 검증은 미완료
- 기존 팀 프로젝트 파일은 변경하지 않음
