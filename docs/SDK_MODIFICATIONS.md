# SDK 및 Kit 수정 내역 (SDK & Kit Modifications)

본 문서는 TOPST 교육용 kit(`topst-nn-server`, `Zonal-VCP` / `FreeRTOS-VCP`, `tc-nn-toolkit`)의 원본 대비 **어느 모듈에서 무엇을 왜 수정했는지** 정리한 기술 문서입니다.  
라이선스 및 저장소 정책상 SDK/kit 원본과 이를 수정한 소스 파일, 모델 파일, 빌드 바이너리는 본 저장소에 포함하지 않았습니다.

---

## 1. AI-G NPU 추론 서버 (`topst-nn-server`)

TOPST NPU 추론 데모 애플리케이션을 기반으로, **운전자 고개 자세 추정(Model 0) + 눈 개폐 분류(Model 1)의 듀얼 NPU DMS 파이프라인**, **초기 정면 자동 캘리브레이션**, **경고 단계 누적 및 복구 히스테리시스**, **TCP NDJSON 결과 스트리밍**을 추가했습니다.

| 모듈 | 변경 내용 | 변경 이유 |
| --- | --- | --- |
| `inc/app_types.h` | `dms_pose_result_t` 구조체(검출 여부, bbox, 17-keypoint, `dms_state`, `yaw_ratio`, `pitch_ratio`)와 `model_context_t` 내 DMS 상태/타이머/캘리브레이션 필드 추가 (`dms_alert_level`, `dms_reset_ready`, `dms_calib_done`, `dms_base_yaw/pitch`, `dms_recover_start_ms`, `dms_eye_close_start_ms`) | 듀얼 NPU 파이프라인, 후처리, JSON 송신, 오버레이 렌더링 모듈이 프레임 간 DMS 상태와 누적 타이머를 일관되게 공유하기 위함 |
| `src/app_inference.c` | `postprocess_model()`의 `TELECHIPS_NPU_POST_CUSTOM` 분기에서 시작 후 2초간(`>= 2000 ms`, 유효 샘플 5개 이상) `dms_base_yaw` / `dms_base_pitch` 평균을 계산하는 자동 캘리브레이션 구현. 이후 기준점 대비 `dyaw > 0.09 \|\| yaw_ratio > 0.13`이면 `dms_state = 2`(좌우 이탈), `\|dpitch\| > 0.18`이면 `dms_state = 3`(상하 이탈), 그 외 `1`(정면 주시)로 판정 | 운전자 체형 및 카메라 장착 각도 차이를 보정해 오경보를 줄이고, 절대 좌표가 아닌 상대 각도 변화량으로 고개 이탈을 안정적으로 판정하기 위함 |
| `src/app_pipeline.c` | `crop_resize_rgb_bilinear()` 및 `run_ocec_eye_crop()` 추가. Model 0(Pose)의 양눈 키포인트(`kpts[1]`, `kpts[2]`) 기반 양눈 간 거리(`eye_dist`)를 계산해 미간 기준 `mideye x1.6` 영역(`crop_w = eye_dist * 3.2`)을 크롭·리사이즈 후 Model 1(눈 개폐 분류기)을 NPU 동기 추론(`network_run`). 정면 주시(`dms_state == 1`) 중 `open < 0.50`이 `1500 ms` 이상 지속되면 `dms_state = 0`으로 오버라이드(디텍터 모드 fallback: `closed >= 0.35`, `500 ms`). 이탈/눈 감음 누적 시간에 따라 Level 0~4(`1.5s / 3s / 5s / 10s`) 산출, 정면 1초(`1000 ms`) 연속 회복 시 `alert_level` 초기화 및 `dms_alert_level >= 2`였다면 `dms_reset_ready = 1` 설정 | 전체 프레임이 아닌 눈 주변 ROI만 별도 NPU 클러스터로 추론해 졸음(눈 감음) 인식 정확도를 높이고, 순간적 깜빡임이나 프레임 노이즈로 인한 오작동을 시간 기반 누적/복구 히스테리시스로 방지하기 위함 |
| `src/app_json.c` | `app_json_send_results()`에서 TCP 포트 `9998`의 NDJSON 패킷에 `"dms":[...]` 상세 진단 배열과 최상위 `"dms_state"`, `"alert_level"`, `"reset_ready"`, `"perf"` 필드를 직렬화하도록 확장 | D3 IPC Bridge가 프레임별 DMS 상태와 경고 단계를 실시간 파싱해 CAN 제어 명령으로 변환할 수 있도록 경량 텍스트 프로토콜 제공 |
| `src/app_render.c` | `overlay_results()`에서 캘리브레이션 안내(`DMS: CALIBRATING...`), 주행 상태(`FOCUSED` / `DISTRACTED (YAW/PITCH)` / `EYES CLOSED` / `NO DRIVER`), 경고 배너(`NORMAL` / `CAUTION` / `WARNING!`), 얼굴 BBox 및 7-keypoint 스켈레톤 오버레이 렌더링 추가 | 보드 연결 디스플레이에서 NPU 추론 상태, 키포인트 정합, 경고 단계를 실시간 시각 검증하기 위함 |

---

## 2. VCP 차량 제어 펌웨어 (`Zonal-VCP` / `FreeRTOS-VCP`)

원본 `FreeRTOS-VCP` 샘플과 `Zonal-VCP` 소스를 비교(`git diff --no-index --stat FreeRTOS-VCP/sources Zonal-VCP/sources` 기준 21개 파일 변경, `+2208 / -101`)한 결과, Zonal kit의 단일 제어 파일(`can_vcp_ctrl.c`, 레거시 `pdm_ctrl_old.c` 포함)을 주변장치별 FreeRTOS 태스크 모듈(`gpio_ctrl.c`, `i2c_ctrl.c`, `pdm_ctrl.c`)로 분리하고 DMS 경고 출력(LED/LCD/속도 제한) 및 물리 버튼 리셋 송신 기능을 추가했습니다.

| 모듈 | 변경 내용 | 변경 이유 |
| --- | --- | --- |
| `sources/app.sample/app.base/vcp_types.h` | Zonal 제어용 CAN ID 정의 통합 및 DMS 전용 CAN ID 추가 (`0x101` 비상등, `0x102` 브레이크등, `0x103` 조향, `0x104` 속도, `0x105` 방향지시등, `0x106` 전조등, `0x107` LCD 경고 표시용 재활용, `0x110` DMS 상태 수신, `0x111` VCP 리셋 버튼 송신) | D3 Bridge와 VCP 펌웨어 간 CAN 메시지 ID 및 페이로드 규격을 단일 헤더에서 일관되게 관리하기 위함 |
| `sources/app.sample/app.base/main.c` | FreeRTOS 큐 8종(`xQ_Brake`, `xQ_MotorSpeed`, `xQ_MotorWheel`, `xQ_Emer`, `xQ_Fuel`, `xQ_Turn`, `xQ_Head`, `xQ_DmsStatus`) 생성 및 `VCP_CreateApp()`에서 차량 제어 태스크 + `DMSIndicatorTask` 생성. `Main_StartTask()`에서 `LCDSensor_Init()` 선행 호출 | CAN 수신부(`can_demo.c`)와 액추에이터(GPIO/PDM/I2C) 태스크를 비동기 큐로 분리하고, 부팅 시 I2C LCD 초기화를 보장하기 위함 |
| `sources/app.sample/app.can.demo/can_demo.c` | `CAN_DemoReceive()`에서 `VCP_IO_DMS_STATUS(0x110)` 수신 시 `xQueueOverwrite(xQ_DmsStatus, ...)`로 최신 DMS 상태를 덮어쓰고, `0x101`~`0x107` 명령을 각 큐로 라우팅. `ESC_IsReady() == FALSE`일 때 모터/조향 구동 명령(`0x103`, `0x104`) 드롭 처리 추가 | 3바이트 DMS 상태 프레임이 큐 적체 없이 항상 최신 상태를 반영하도록 하고, ESC Arming 완료 전 오동작 구동을 방지하기 위함 |
| `sources/app.sample/test.app.gpio/gpio_ctrl.c`, `gpio_ctrl.h` | 기존 `can_vcp_ctrl.c`의 LED 제어 및 샘플 `led.c`를 대체해 GPIO 태스크(`BrakeLightTask`, `TurnSignalTask`, `EmergencySignalTask`, `HeadLightTask`)로 분리하고 `DMSIndicatorTask` 추가. Port B LED(`GPB28` 녹색, `GPB25` 황색, `GPB26` 적색, `GPB11` 청색 리셋 가능 표시) 구동 및 `GPB27` 리셋 버튼 3-샘플(10 ms 폴링) 디바운스 후 CAN `0x111`(`0x01`) 송신, 로컬 래치/복구 타임아웃(`1000 ms`) 처리 | Level 2 이상 위험 상태에서 운전자에게 시각적 경고(적색 LED)와 리셋 가능 상태(청색 LED)를 직관적으로 안내하고, 물리 버튼 채터링을 제거해 안전한 수동 해제 이벤트를 D3로 전달하기 위함 |
| `sources/app.sample/test.app.i2c/i2c_ctrl.c`, `i2c_ctrl.h` | 기존 연료량 표시 태스크(`FuelLevelTask`, CAN `0x107`)를 DMS 경고 단계 텍스트 표시용으로 수정. I2C LCD(`0x27`, CH0, 100 kHz) 16x2 2행에 Level 0(`normal`), Level 1(`warning`), Level 2(`dangerous`), Level 3(`Coercive` / `intervention`), Level 4(`Emergency stop`) 출력 | 기존 연료량 채널(`0x107`)의 하드웨어 LCD 인터페이스를 재활용해 운전자가 현재 DMS 개입 단계를 즉시 확인할 수 있도록 하기 위함 |
| `sources/app.sample/test.app.pdm/pdm_ctrl.c`, `pdm_ctrl.h` | 기존 `pdm_motor.c` 대체 및 `MotorSpeedTask`, `MotorWheelTask` 분리. `ESC_PWM_Init()`, `ESC_IsReady()` 추가 및 `ESC_SetAngle256()`에서 CAN `0x104` 정규화 속도(`0x00`~`0x64`)를 `0`~`80 kph` → `duty_from_speed()` PWM 듀티로 변환해 양측 모터(`ENA_SEL`, `ENB_SEL`) 구동 | Level 2(50% 감속), Level 3(25% 감속), Level 4(정지) 속도 명령을 실제 DC/서보 모터 PWM 출력에 안전하게 반영하기 위함 |
| `sources/app.sample/*/rules.mk`, `build/tcc70xx/gcc/Makefile`, `scripts/fwdn_zonal_vcp-g.sh` | 각 샘플 모듈의 빌드 소스를 `gpio_ctrl.c`, `i2c_ctrl.c`, `pdm_ctrl.c`로 교체하고 `fwdn-copy` 타겟 및 Zonal VCP 플래싱 스크립트 추가 | 분리된 제어 태스크 모듈을 FreeRTOS-VCP 빌드에 포함시키고 보드 펌웨어 업데이트 워크플로를 단순화하기 위함 |

---

## 3. NPU 모델 변환 및 호환성 확보 (`tc-nn-toolkit`)

Telechips ENLIGHT NPU에서 듀얼 모델을 구동하기 위해 `tc-nn-toolkit`을 사용하여 아래 변환 작업을 수행했습니다(모델 바이너리 및 SDK 미포함).

1. **Pose 모델 (`yolov8n-pose` → `yolov8n-pose_extracted.onnx` → INT8 양자화)**
   - 원본 `yolov8n-pose.onnx`(총 283개 레이어) 호환성 검사 결과, 디코딩/후처리 끝단의 `Concat`, `Permute`, `Softmax`, `Slice` 등 **8개 레이어가 NPU 비호환**으로 판정됨.
   - 비호환 후처리 헤드를 제거한 `yolov8n-pose_extracted.onnx`(239개 레이어) 추출 후 **239/239 전체 레이어 NPU 호환(비호환 0개)** 확인 및 INT8 양자화 컴파일 수행.
2. **눈 개폐 분류 모델 (`eye_mobilev2_static.onnx` → INT8 양자화)**
   - 동적 배치 축을 가진 원본 ONNX 모델의 입출력 Shape을 [`scripts/model_prep/fix_shape.py`](../scripts/model_prep/fix_shape.py)로 `[1, 3, 224, 224]`(또는 NHWC `[1, 224, 224, 3]`) 정적 Shape으로 고정하여 **66/66 전체 레이어 NPU 호환** 확인.
   - [`scripts/model_prep/compare_crops.py`](../scripts/model_prep/compare_crops.py) 실험을 통해 `mideye x1.6` 크롭 영역을 최적 전처리 조건으로 선정하고, [`scripts/model_prep/make_calib_mideye16.py`](../scripts/model_prep/make_calib_mideye16.py)로 224×224 양자화 캘리브레이션 데이터를 생성해 `topst-nn-server`의 런타임 크롭 로직과 일치시켰습니다.
