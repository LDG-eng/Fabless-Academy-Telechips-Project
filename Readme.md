# TOPST 기반 자율주행 및 운전자 주의 통합 제어 시스템 데모 구현

Fabless Internship 5th's Telechips Project Core — 한국외국어대학교 이동근

> **안내:** 이 프로젝트를 빌드/실행하려면 **TOPST 교육용 kit가 필요하며, 이 repo에는 포함되지 않음**을 알려드립니다.  
> 벤더 SDK 및 kit 원본, SDK를 수정한 소스 파일(`app_pipeline.c`, `can_demo.c`, `gpio_ctrl.c` 등), 모델 파일, 바이너리는 포함하지 않았으며, 직접 작성한 코드와 시스템/프로토콜 명세 및 SDK 수정 내역 문서([docs/SDK_MODIFICATIONS.md](docs/SDK_MODIFICATIONS.md))만 공개합니다.

## **Project Overview**
텔레칩스 TOPST G-Series 보드를 활용하여, 자율주행 제어와 카메라 기반 운전자 모니터링(DMS)을 통합하고 이종 OS 간 실시간 통신과 안전 제어를 검증하는 임베디드 시스템 테스트베드 프로젝트

## 목표 및 배경
- **기존 ADAS 한계 극복:**
    기존 차량의 주의 감지는 핸들 조향·터치 등 물리적 조작 여부로만 집중도를 판단해, 전방을 주시 중에도 오경보 및 ADAS 중단이 발생할 수 있다. 반대로 심정지·의식 상실 등 응급 상황에서 조작이 불가능하다고 ADAS를 해제하면 차량이 무방비로 방치되는 위험이 있다. 카메라 기반 DMS를 통합해 전방 주시를 직접 인지하고, 이상 지속 시 단계적으로 감속·정지까지 능동 개입하는 구조를 구현했다.

- **임베디드 설계 및 검증 역량 함양:**
    이종 OS(Ubuntu Linux, FreeRTOS, Yocto) 간 통신, 실시간 제어, Fail-safe 및 단계별 안전 개입 동작을 실제 3-보드 테스트베드에서 검증하는 데 집중했다.

- **분산 제어 아키텍처 모사:**
    고성능 AP(D3-G), 실시간 MCU(VCP-G), 엣지 NPU(AI-G)로 역할을 분리한 차량 Zonal E/E 아키텍처를 구현하고, 인지 모델 교체 시에도 하위 CAN 제어 구조를 재사용할 수 있는 확장성을 확보했다.

## 프로젝트 범위
- **Phase 1 (코어 제어 및 통신):**
    - **D3-G (Ubuntu 22.04):** 주행 영상(MP4) 재생, OpenCV 차선 및 상황 분석, 멀티스레드 판단 및 제어 명령 송신
    - **VCP-G (FreeRTOS):** 실시간 액추에이터 제어, Heartbeat 감시 및 통신 두절 시 Fail-safe 진입
    - **검증:** MobaXterm(SSH + Serial) 실시간 모니터링 및 응답 지연 시간 측정

- **Phase 2 (엣지 AI 기반 DMS 확장):**
    - **AI-G (Yocto Linux + NPU):** `TC-NN-Toolkit`을 활용한 `yolov8n-pose_cut_quantized` INT8 모델 포팅 및 2초 자동 캘리브레이션 기반 `yaw / pitch` 주시 판별
    - **통합 제어:** TCP/JSON(Port `9998`) → D3-G IPC-CAN 브리지(`/dev/tcc_ipc_micom`) → VCP-G 5단계 경고·감속·정지 및 버튼 복귀 래치(Latch) 연동

## 시스템 아키텍처 및 핵심 기능

![시스템 구성도](images/system.jpeg)

> 상세 시스템 구성, AI-G→D3 JSON 형식, CAN 메시지 정의(`0x101`~`0x111`), 경고/래치 규칙은 [DMS_SYSTEM.md](DMS_SYSTEM.md)에, TOPST SDK/kit 모듈별 수정 내역은 [docs/SDK_MODIFICATIONS.md](docs/SDK_MODIFICATIONS.md)에 정리되어 있습니다.

- **AI-G (엣지 추론 모듈, Phase 2):**
    MIPI 카메라 입력을 `640×640`으로 리사이즈해 `yolov8n-pose_cut_quantized.enlight`를 NPU에서 추론한다. COCO 17개 키포인트 중 코(`nc`)와 좌·우 눈(`lc`, `rc`) 좌표의 비율로 `yaw_ratio`, `pitch_ratio`를 계산하고, 주행 시작 후 2초간 정면 기준점(`base_yaw`, `base_pitch`)을 자동 학습한다. 판별 결과(`0`: 판별불가, `1`: 정면, `2`: 좌/우 이탈, `3`: 상/하 이탈)는 줄 단위 JSON으로 TCP 포트 `9998`에 송신한다.

- **D3-G (중앙 제어기 / IPC-CAN 게이트웨이):**
    AI-G의 JSON 스트림을 수신해 이탈 지속 시간(`alert_level 0~4`)과 `Level 2+` 래치 상태를 관리하고, 커널(`5.10.205-tcc`) 환경에 맞춰 `/dev/tcc_ipc_micom` 및 `IPC_Library`를 통해 VCP-G로 CAN 제어 명령을 송신하며 복귀 버튼 이벤트(`0x111`)를 수신한다.

- **VCP-G (실시간 ECU, `Zonal-VCP`):**
    FreeRTOS 태스크/큐 기반으로 CAN 명령(`0x101` 비상등, `0x102` 후미등, `0x104` 속도 `0x00~0x64`, `0x107` LCD1602, `0x110` DMS 상태)을 수신해 모터·등화·GPIO LED(`B28/B25/B26/B11`)·I2C LCD1602를 제어한다. 복귀 버튼(`GPIOB 27`)은 3회 연속 안정 입력 디바운싱 후 CAN `0x111`로 D3-G에 송신한다.

## 프로젝트 결과

### Phase 1: 코어 제어 및 통신 (D3-G 영상 분석·제어, VCP-G Heartbeat·Fail-safe)

| 구현 항목 | 환경 / 대상 | 구현 내용 |
| :--- | :--- | :--- |
| **주행 영상 분석 및 제어 명령 송신** | D3-G (Ubuntu 22.04, OpenCV) | MP4 주행 영상 재생 기반 차선·상황 분석 및 멀티스레드 제어 명령 송신 구현 |
| **Heartbeat 감시 및 Fail-safe 진입** | VCP-G (FreeRTOS) | 상위 제어기 생존 신호 감시 및 통신 두절 시 안전 모드(Fail-safe) 전환 구조 구현 |
| **보드 상태 및 통신 모니터링** | D3-G ↔ VCP-G | MobaXterm(SSH + Serial)을 통한 보드 간 실시간 로그 및 동작 상태 확인 |

### Phase 2: 엣지 AI 기반 DMS 통합 제어

#### 1. 구현 결과 요약
- **AI-G → D3-G 실시간 파이프라인 정상 동작:** `topst-nn-server_dms -n yolov8n-pose_cut_quantized/ -j` 실행 시 TCP 포트 `9998`로 약 **30 FPS**(`29.99 ~ 30.07 fps`, CPU 3%, MEM 38%)의 JSON 스트림 송신 확인 및 D3-G(`dms_bridge.py`) 수신·파싱 정상 동작.
- **D3-G 커널 통신 이슈 해결:** D3 보드 커널(`5.10.205-tcc`)에서 표준 SocketCAN(`PF_CAN`) 모듈이 미지원됨을 확인하고, 기존 `IPC_Library`(`/dev/tcc_ipc_micom`)를 직접 연동해 CAN 패킷 송수신 구현.
- **Zonal-VCP 펌웨어 통합 및 빌드 완료:** `can_demo.c`(CAN 큐 라우팅), `gpio_ctrl.c`(Port B LED·버튼), `i2c_ctrl.c`(LCD1602) 연동 및 빌드 완료.
- **통합 실기 테스트에서 확인된 잔여 이슈:**
  - VCP-G 보드는 동작하나, 인식 기반 차량 제어 시 **`state`와 반대로 동작하는 현상** 발생.
  - 보드 간 통신 과정에서 간헐적인 **signal loss** 존재.

#### 2. 경고 단계 전환 시간 및 차량 제어 매트릭스 (`Level 0 ~ 4`)
미주시(`state 2, 3`) 및 판별 불가(`state 0`) 상태는 동일하게 취급해 누적 지속 시간에 따라 단계가 상승한다. 감속 시 매 루프 현재 속도를 나누지 않고 초기 설정 속도(`base_speed`, `0x00~0x64`: 0~80 kph)에 고정 배율을 적용한다.

| 단계 (`alert_level`) | 전환 시간 조건 | 속도 (`0x104`) | 후미등 (`0x102`) | 비상등 (`0x101`) | LCD1602 (`0x107`) | VCP LED (`GPIOB`) / 복귀 방식 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Level 0 (정상)** | 정상 / `1.5초 미만` | `base_speed` (`100%`) | `02` (OFF) | `02` (OFF) | `normal` | **초록 (`B28`)** |
| **Level 1 (주의)** | `1.5초 ~ 3.0초 미만` | `base_speed` (`100%`) | `02` (OFF) | `02` (OFF) | `warning` | **노랑 (`B25`)** / 정면 회복 시 자동 복귀 |
| **Level 2 (1차 감속)** | `3.0초 ~ 5.0초 미만` | `base_speed × 0.5` (`50%`) | **`01` (ON)** | `02` (OFF) | `dangerous` | **빨강 (`B26`)** / 정면 회복 후 **파랑 (`B11`) + 버튼 (`B27`)** |
| **Level 3 (2차 감속)** | `5.0초 ~ 10.0초 미만` | `base_speed × 0.25` (`25%`) | **`01` (ON)** | **`01` (ON)** | `Coercive` / `intervention` | **빨강 (`B26`)** / 정면 회복 후 **파랑 (`B11`) + 버튼 (`B27`)** |
| **Level 4 (정지)** | `10.0초 이상` | **`00` (정지)** | **`01` (ON)** | **`01` (ON)** | `Emergency stop` | **빨강 (`B26`)** / 정면 회복 후 **파랑 (`B11`) + 버튼 (`B27`)** |

#### 3. 리셋(Reset) 및 래치(Latch) 동작
- **`Level 1` (주의):** 정면 주시(`state == 1`)가 **1.0초 이상** 회복되면 별도 버튼 입력 없이 자동으로 `Level 0`으로 복귀한다.
- **`Level 2 ~ 4` (감속·비상 정지 래치):**
  1. 한 번 `Level 2` 이상에 진입하면 운전자가 다시 정면을 봐도 **현재 단계(감속/정지·등화·경고)를 유지**한다.
  2. 정면 주시(`state == 1`)가 **1.0초 이상** 회복되면 `reset_ready = 1`로 전환되고, **파란 LED(`GPIOB 11`)가 점등**되어 복귀 가능 상태를 안내한다.
  3. **`reset_ready == 1`인 상태에서 `GPIOB 27` 복귀 버튼을 누를 때만** (3회 연속 안정 입력 디바운싱 후 CAN `0x111`, data `0x01` 송신) D3-G의 래치가 해제되고 `Level 0`(속도 `base_speed`, 후미등/비상등 OFF, 초록 LED `B28`, LCD `normal`)으로 복귀한다.

#### 4. 시연 영상
- [시연 영상 보기 (YouTube)](https://www.youtube.com/shorts/Dp2b7fSxls8)

#### 5. 2-Stage 눈 개폐(졸음) 감지 트러블슈팅 요약
초기에는 `yolov8n-pose` 눈 키포인트 Crop과 경량 눈 개폐 분류 모델을 결합한 2-Stage 구성을 시도했으나, 임베디드 NPU 제약으로 최종적으로 `yolov8n-pose` 단독 고개 방향 추적 구조로 정리했다.

| 시도 모델 | PC / 시뮬레이션 결과 | AI-G 보드(NPU) 결과 | 결론 |
| :--- | :--- | :--- | :--- |
| **`v8m_drowsy`** (6클래스 YOLO) | FP32 원본에서 뜬 눈(`cls 3`: ~0.73~0.76) / 감은 눈(`cls 4`: ~0.58~0.70) 정상 구분 | Enlight INT8 양자화 후 두 클래스가 `cls 1`로 뭉개짐 (채널 보정·`force-output-scale 16`·2클래스 슬라이싱 후에도 동일) | 양자화 손실로 제외 |
| **`OCEC`** (`ocec_m.onnx`, `24×40`) | 연산 치환 후 `converter` `102/102` 통과, `enlight_sim` 뜬 눈 `0.9062` / 감은 눈 `0.0000` | SE 블록(`Upsample_BroadMul`, `0x3b`)에서 **`NPU DMA waiting timeout`** 발생 | NPU 미호환 연산으로 제외 |
| **`MobileNetV2`** (`224×224`) | `converter` `66/66` 통과 (SE 블록 없음) | 타임아웃 없이 실시간 동작하나 타이트한 눈 크롭 스케일 불일치로 뜬 눈·감은 눈 모두 `cls 0` 출력 | 스케일 불일치로 제외 |

## 향후 연구 과제
1. **VCP-G 통합 제어 안정화:** `state` 반전 동작 및 보드 간 signal loss 원인(CAN 수신 주기, FreeRTOS 태스크 우선순위·큐 덮어쓰기, 초기 상태 동기화 등) 규명 및 실차 완주 테스트 완료.
2. **눈 개폐(졸음) 감지 재도입:** TCC7500 NPU에서 멈춤을 유발하는 SE 블록(`Upsample_BroadMul`)·`ReduceMax`를 배제한 순수 CNN(`Conv + ReLU + MaxPool + GAP`) 구조의 초경량 모델을 직접 학습·양자화해 `yolov8n-pose` 눈 키포인트 Crop과 결합.
3. **실시간 주행 입력 및 차선 유지 연동:** 고정 `base_speed` 가정 대신 실제 페달/ADC 가속 입력과 차선 이탈(`laneAF`) 정보를 결합한 통합 ADAS 제어로 확장.

## 기술 스택
- **OS / Firmware:** Embedded Linux (Ubuntu 22.04), FreeRTOS (`Zonal-VCP`), Yocto Project (Phase 2)
- **Language / Middleware:** C, C++, Python 3, OpenCV, POSIX Threads, TCP/JSON, CAN / `/dev/tcc_ipc_micom` (`IPC_Library`)
- **AI / Tools:** `yolov8n-pose` (`TC-NN-Toolkit`, INT8 `.enlight`), MobaXterm

## 저장소 구성
| 경로 | 설명 |
| :--- | :--- |
| [`D3-IPC-Bridge/dms_bridge.py`](D3-IPC-Bridge/dms_bridge.py) | AI-G TCP NDJSON 수신 → D3 IPC(`/dev/tcc_ipc_micom`) 기반 VCP CAN 제어 및 래치·리셋 처리 브리지 |
| [`D3-IPC-Bridge/IPC_Example.py`](D3-IPC-Bridge/IPC_Example.py) | Linux SocketCAN(`can0`) 인터페이스 기반 DMS-CAN 브리지 |
| [`scripts/model_prep/`](scripts/model_prep/) | 눈 개폐 분류 모델 검증, `mideye x1.6` 크롭 최적화, ONNX 정적 Shape 고정 및 캘리브레이션 스크립트 |
| [`DMS_SYSTEM.md`](DMS_SYSTEM.md) | 시스템 구성도, JSON 스키마, CAN ID 정의(`0x101`~`0x111`), DMS 경고 단계 및 래치/리셋 규칙 명세 |
| [`docs/SDK_MODIFICATIONS.md`](docs/SDK_MODIFICATIONS.md) | TOPST SDK/kit(`topst-nn-server`, `Zonal-VCP`, `tc-nn-toolkit`) 모듈별 수정 내용 및 사유 정리 |
| [`System_구조.md`](System_구조.md) | 시스템 구성 및 DMS 연동 요약 문서 |
| [시연 영상 (YouTube)](https://www.youtube.com/shorts/Dp2b7fSxls8) | 통합 동작 시연 영상 |

## 참고 사항
- **topst-vcp 관련:** `topst-vcp`는 교재의 실습 자료를 따라가기 위한 example 실행 파일이다. 실제 프로젝트 통합 동작 대상은 `zonal` 내부의 `Zonal-VCP`(`TOPST-VCP`)를 참고한다.
- **실행 순서 (Phase 2):**
  1. **AI-G:** `./topst-nn-server_dms -n yolov8n-pose_cut_quantized/ -j` (TCP `9998` 오픈)
  2. **D3-G:** `sudo python3 dms_bridge.py --ai-host <AI-G-IP> --ai-port 9998 --base-speed 40`
  3. **VCP-G:** `Zonal-VCP` 펌웨어 플래싱 후 CAN 수신 및 GPIO/LCD/모터 제어 대기