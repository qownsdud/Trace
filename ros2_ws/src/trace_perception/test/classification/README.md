# SigLIP2 물품 분류

## 목적

순찰 로봇이 물품 후보에 접근한 뒤 촬영한
바운딩박스 크롭 이미지의 물품 종류를 분류한다.

## 모델

- google/siglip2-base-patch16-384
- 물품별 프롬프트 3개 앙상블
- 분류 대상: bag, wallet, laptop, tumbler
- CPU 실행 가능
- 외부 API 불필요

## 설치 및 실행

기존 PyTorch 환경에서:

    python -m pip install transformers pillow protobuf sentencepiece

    python siglip2_classifier.py image.jpg

## 예비 검증 결과

- 전체 입력 이미지: 616장
- 크롭 이미지: 505장
- 정상 크롭 확인: 489장
- 정상 크롭 분류: 456/489 (93.25%)
- 0.7~1.0m 분류: 269/271 (99.26%)
- 평균 CPU 추론 시간: 1.716초

## 제한사항

증강 이미지 기반 예비 검증 결과이다.
실제 로봇 연동 및 미등록 물품 거부 기능은 검증 전이다.
현재 네 가지 후보 중 하나를 선택하는 방식이다.

test_prompt_v2.py와 test_prompt_v4.py는
기존 로컬 검증 데이터 및 결과 폴더를 사용하는
비교 시험 코드이다.
