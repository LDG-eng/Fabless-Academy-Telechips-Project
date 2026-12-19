# Zonal Architecture DMS Integration (Portfolio)

TOPST 보드(AI-G, D3, VCP) 기반 **운전자 모니터링 시스템(DMS) 및 차량 제어 연동 프로젝트**의 포트폴리오용 저장소입니다.  
> **주의**: 이 프로젝트를 빌드/실행하려면 **TOPST 교육용 kit가 필요하며, 이 repo에는 포함되지 않음**을 알려드립니다. (벤더 SDK/kit 원본, 수정된 SDK 소스, 모델 파일, 바이너리는 모두 제외하고 직접 작성한 코드·프로토콜·설계/수정 문서만 공개합니다.)

---

## 1. 시스템 구성

```
+-----------------------+     TCP :9998      +------------------------+     CAN (0x101~0x110)     +-----------------------+
|   AI-G (NPU Server)   | -----------------> |   D3 (IPC/CAN Bridge)  | ------------------------> |   Zonal-VCP (MCU)     |
|  - yolov8n-pose (C0)  |   NDJSON/frame     |  - dms_bridge.py (IPC) |                           |  - PDM Motor (0x104)  |
|  - eye_mobilev2 (C1)  |  dms_state,        |  - IPC_Example.py      | <------------------------ |  - Port B LEDs (0x110)|
|  - 2s Auto-Calib &    |  alert_level,      |  - Level>=2 Latch &    |     CAN 0x111 [0x01]      |  - I2C LCD (0x107)    |
|    Timer Accumulation |  reset_ready       |    Timeout Failsafe    |   (GPB27 Reset Button)    |  - Brake/Hazard Lights|
+-----------------------+                    +------------------------+                           +-----------------------+
```

상세 아키텍처, JSON 스키마, CAN 메시지 테이블(`0x101`~`0x111`), 경고 단계 및 래치/리셋 규칙은 [DMS_SYSTEM.md](DMS_SYSTEM.md)를 참고하세요.

---

## 2. 저장소 구조 (직접 작성한 코드 및 문서)

| 경로 | 설명 |
| --- | --- |
| [`D3-IPC-Bridge/dms_bridge.py`](D3-IPC-Bridge/dms_bridge.py) | AI-G TCP NDJSON 결과를 수신해 TOPST D3 IPC(`/dev/tcc_ipc_micom`)로 VCP CAN 명령을 전달하고, Level 2 이상 래치·AI 타임아웃 페일세이프·버튼 리셋(`0x111`)을 처리하는 브리지 *(런타임에 TOPST D3 kit의 `Library.IPC_Library` 필요)* |
| [`D3-IPC-Bridge/IPC_Example.py`](D3-IPC-Bridge/IPC_Example.py) | Linux SocketCAN(`can0`) 인터페이스 기반 DMS-CAN 브리지 구현 |
| [`scripts/model_prep/`](scripts/model_prep/) | 눈 개폐 분류기 모델 선정, `mideye x1.6` 크롭 비율 최적화, ONNX 정적 Shape 고정, INT8 양자화 캘리브레이션 데이터 생성 스크립트 7종 *(로컬 ONNX/이미지 별도 필요)* |
| [`DMS_SYSTEM.md`](DMS_SYSTEM.md) | 시스템 구성도, AI-G→D3 JSON 형식, CAN ID 정의(`0x107`, `0x110`, `0x111` 등), DMS 경고 단계 및 래치/리셋 규칙 명세 |
| [`docs/SDK_MODIFICATIONS.md`](docs/SDK_MODIFICATIONS.md) | TOPST SDK/kit(`topst-nn-server`, `Zonal-VCP`, `tc-nn-toolkit`)에서 **어느 모듈을 무엇을 위해 어떻게 수정했는지** 정리한 기술 문서 |

---

## 3. DMS 경고 단계 요약

| 단계 | 이탈/졸음 지속 | 주행 속도(`0x104`) | 브레이크등(`0x102`) | 비상등(`0x101`) | Port B LED | I2C LCD (`0x107`) |
| :---: | --- | --- | :---: | :---: | --- | --- |
| **Lv 0** | 정상 / `< 1.5s` | 기준 속도 100% | Off | Off | Green (`GPB28`) | `normal` |
| **Lv 1** | `1.5 ~ 3.0s` | 기준 속도 100% | Off | Off | Yellow (`GPB25`) | `warning` |
| **Lv 2** | `3.0 ~ 5.0s` | 기준 속도 50% | On | Off | Red (`GPB26`) | `dangerous` |
| **Lv 3** | `5.0 ~ 10.0s` | 기준 속도 25% | On | On | Red (`GPB26`) | `Coercive` / `intervention` |
| **Lv 4** | `>= 10.0s` / 통신 단절 | 정지 (`0x00`) | On | On | Red (`GPB26`) | `Emergency stop` |

- Level 2 이상 진입 시 경고가 **래치(Latch)** 되며, 정면 주시 1초 연속 회복 시 `GPB11`(파란색 LED)이 점등되고 `GPB27` 리셋 버튼을 눌러 정상 속도로 복구할 수 있습니다.

---

## 4. 시험 결과 및 시연 영상

### NPU 모델 호환성 검증 결과 (ENLIGHT NPU Compatibility Check)
- `yolov8n-pose` 원본: 283개 레이어 중 후처리부 8개 레이어 비호환 → 헤드 커팅 후 `yolov8n-pose_extracted.onnx` **239/239 레이어 호환(비호환 0개)** 확인
- `eye_mobilev2_static.onnx`: 정적 Shape `[1, 3, 224, 224]` 고정 후 **66/66 레이어 호환(비호환 0개)** 확인

### 보드 통합 시험 및 시연 영상
- 시연 영상: [YouTube 시연 영상 보기](https://www.youtube.com/shorts/Dp2b7fSxls8)
- 크롭 방식별 눈 개폐 분류 정확도 비교: [`scripts/model_prep/compare_crops.py`](scripts/model_prep/compare_crops.py), [`scripts/model_prep/diagnose_eye.py`](scripts/model_prep/diagnose_eye.py) 참조
