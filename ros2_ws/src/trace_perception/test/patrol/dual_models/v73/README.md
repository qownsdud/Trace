# TRACE Patrol Recognition V7.3

## 목적

순찰 중 실제 분실물의 바운딩박스 검출을 우선하며
공간 필터를 통해 불필요한 후보를 제외한다.

## 모델 구성

- YOLOE-26s-seg: 범용 물품 탐지
- YOLO26s: 여권 및 지갑 전문 탐지
- 유사 클래스 프롬프트
- 입력 크기 640px
- Confidence 0.15
- CPU, 두 모델 순차 실행
- SAM2 및 추가 학습 제외

## 주요 파일

- patrol_recognition.py: 통합용 인식 모듈
- verify_dual_patrol_v73_final.py: 검증 코드
- shared_robot_filter.py: 상대 로봇 제외 필터
- classes_patrol_v7_no_robot.yaml: 물품 프롬프트

## 인식 모듈 사용법

    from patrol_recognition import PatrolRecognition

    model = PatrolRecognition(
        general_weights="yoloe-26s-seg.pt",
        specialist_weights="item_model_base.pt",
        device="cpu",
    )

    result = model.detect(bgr_image)
    candidates = result["fused"]

주요 반환값은 box, item_key, confidence,
source 및 사용 가능한 segmentation mask이다.

입력 영상은 OpenCV BGR 배열이다.

## 공간 필터

apply_filters()로 기존 V7.3 공간 필터를 적용한다.

- 바닥에서 떨어진 물품 제외
- 사람이 소지한 것으로 추정되는 물품 보류
- 벽 및 충전기 필터
- 깊이 정보가 불확실한 후보 보류

입력 depth는 RGB에 정렬된 미터 단위 배열이다.
보정된 카메라 행렬, 바닥 평면 및 TF 정보가 필요하다.

ACCEPT 후보와 HOLD 후보를 구분한다.
원시 검출 후보를 그대로 분실물 이벤트로 발행하지 않는다.

## 상대 로봇 제외

SharedRobotFilter를 사용한다.
상대 로봇과 물품의 위치는 동일한 map 좌표계여야 한다.

별도 모의 단위 시험 4/4 통과.
실제 ROS2 공유 좌표 연동은 통합 담당자가 수행한다.

## 검증 결과

- MANY: 25장, 최초 29개, 최종 6개
- EMPTY: 20장, 최초 34개, 최종 0개
- 평균 처리 시간: 약 490~495ms
- 빈 영상 인식 모듈 실행 시험 성공

상세 기록:
experiments/patrol_v73_preliminary/20270102_160700/

검증 코드는 --help 옵션으로 실행 조건을 확인할 수 있다.
모델 가중치와 영상 데이터는 별도로 제공한다.

## 통합 담당자 참고

기존 좌표 산출, 주행, 관제, ROS2 인터페이스를 변경하지 않는다.

정식 탐지 정확도 시험과 실제 ROS2 통합 시험은 미완료다.
