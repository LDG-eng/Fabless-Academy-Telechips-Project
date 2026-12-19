# Model Preparation & Verification Scripts

`tc-nn-toolkit` 환경에서 NPU 듀얼 모델 구성 및 전처리·양자화 캘리브레이션 검증을 위해 직접 작성한 오프라인 Python 스크립트입니다.  
*(용량 및 보안 정책상 원본 ONNX/ENLIGHT 모델 파일과 얼굴·눈 캘리브레이션 이미지 디렉터리는 본 저장소에 포함되지 않습니다.)*

| 파일 | 역할 |
| --- | --- |
| [`benchmark_models.py`](benchmark_models.py) | `yolov8n-pose.onnx` 키포인트 기반 눈 크롭 영역에서 `eye_mobilev2_static.onnx`, `ocec_*.onnx` 후보 모델의 정규화(`m1_1`, `0_1`, `imagenet`) 및 크롭 비율별 정확도·임계값 비교 |
| [`compare_crops.py`](compare_crops.py) | 눈 개별 크롭, 코 기준 크롭, 양눈 미간 기준(`mideye x1.0`~`x2.5`) 및 전처리 방식별 Open/Closed 분리도(`logit_gap`, `BestAcc`) 스윕 → **`mideye x1.6`** 선정 근거 도출 |
| [`crop_and_verify.py`](crop_and_verify.py) | 눈 키포인트 기반 좌·우 눈 개별 크롭 저장 및 MobileNetV2 출력 분포 확인 |
| [`diagnose_eye.py`](diagnose_eye.py) | 원본 전체 이미지 vs 얼굴 정사각형 크롭 vs 개별 눈 크롭 방식 간 정확도 비교 |
| [`sweep_mobilev2.py`](sweep_mobilev2.py) | `eye_mobilev2_static.onnx` 대상 크롭 스케일·Gray/RGB·CenterCrop·정규화 조건별 표준편차/분리도 스윕 및 디버그 격자 확인 |
| [`fix_shape.py`](fix_shape.py) | 동적 배치 축을 가진 ONNX 모델을 NPU 컴파일용 정적 Shape(`[1, 3, 224, 224]` / `[1, 224, 224, 3]`)으로 변환 |
| [`make_calib_mideye16.py`](make_calib_mideye16.py) | `mideye x1.6` 크롭 기준으로 224×224 INT8 양자화 캘리브레이션 이미지 생성 |
