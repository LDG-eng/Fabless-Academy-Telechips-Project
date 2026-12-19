# DMS Vehicle-Control Integration Specification

이 문서는 AI-G, D3, VCP 보드 간 DMS(Driver Monitoring System) 연동 **시스템 구성**, **JSON 스키마**, **CAN 메시지 정의**, **경고 단계 및 래치/리셋 규칙**을 정의합니다.

---

## 1. 시스템 구성도

```mermaid
flowchart LR
    CAM["Camera (/dev/video2)"] --> AIG["AI-G (NPU Server)<br/>Cluster 0: yolov8n-pose<br/>Cluster 1: eye_mobilev2<br/>TCP :9998 NDJSON"]
    AIG -->|"NDJSON over TCP :9998<br/>(dms_state, alert_level, reset_ready)"| D3["D3 (IPC / CAN Bridge)<br/>dms_bridge.py (/dev/tcc_ipc_micom)<br/>or IPC_Example.py (SocketCAN)"]
    D3 -->|"CAN TX: 0x101, 0x102,<br/>0x104, 0x107, 0x110"| VCP["Zonal-VCP (FreeRTOS)<br/>CAN Demo + Control Tasks"]
    VCP -->|"CAN TX: 0x111 [0x01]<br/>(GPIO B27 Reset Button)"| D3
    VCP --> MOTOR["Motor / Servo<br/>(PDM PWM, 0x104/0x103)"]
    VCP --> LED["Port B DMS LEDs & Lights<br/>(GPB28/25/26/11, Brake/Hazard)"]
    VCP --> LCD["I2C 16x2 LCD (0x27)<br/>(0x107 Stage Text)"]
```

- **AI-G (`topst-nn-server`)**: 카메라 프레임에서 운전자 고개 자세(`yolov8n-pose`)와 양눈 중심 크롭(`mideye x1.6`) 기반 눈 개폐(`eye_mobilev2`)를 추론하고, 주의 이탈/졸음 누적 시간에 따라 `dms_state`, `alert_level`, `reset_ready`를 TCP 포트 `9998`의 NDJSON으로 송출합니다.
- **D3 (`D3-IPC-Bridge`)**:
  - [`D3-IPC-Bridge/dms_bridge.py`](D3-IPC-Bridge/dms_bridge.py): TOPST D3 IPC 디바이스(`/dev/tcc_ipc_micom`)와 `IPC_Library` CRC16 프레임을 통해 VCP와 CAN 프레임을 송수신하며, `ai_timeout`(기본 2.0 s) 초과 시 Level 4 비상 정지를 래치합니다.
  - [`D3-IPC-Bridge/IPC_Example.py`](D3-IPC-Bridge/IPC_Example.py): Linux SocketCAN(`can0`) 환경에서 동작하는 경량 브리지입니다.
- **VCP (`Zonal-VCP`)**: FreeRTOS 기반 `can_demo.c`가 CAN 프레임을 수신해 각 제어 태스크 큐로 전달하고, `GPB27` 리셋 버튼 3-샘플 디바운스 입력 시 CAN `0x111`을 송신합니다. (SDK 수정 상세는 [SDK_MODIFICATIONS.md](docs/SDK_MODIFICATIONS.md) 참조)

---

## 2. AI-G → D3 JSON 형식 (`TCP :9998`, NDJSON)

AI-G는 프레임당 1줄의 개행 문자(`\n`)로 구분된 JSON 객체를 전송합니다.

### 전체 송출 예시 (`app_json.c`)

```json
{
  "frame_index": 120,
  "width": 1280,
  "height": 720,
  "objects": [],
  "lanes": [],
  "dms": [
    {
      "model": 0,
      "detected": 1,
      "state": 1,
      "alert": 0,
      "reset_ready": 0,
      "distracted_ms": 0,
      "score": 0.912,
      "yaw": 0.015,
      "pitch": 0.420
    }
  ],
  "dms_state": 1,
  "alert_level": 0,
  "reset_ready": 0,
  "perf": {
    "fps": 30.00,
    "cpu": 18,
    "mem": 27
  }
}
```

### D3 Bridge가 검증·소비하는 최상위 필드

| 필드 | 타입 / 범위 | 의미 |
| --- | --- | --- |
| `dms_state` | `int` (`0..3`) | `0`: 미검출 또는 눈 감음 지속 / `1`: 정면 주시 / `2`: 좌·우 이탈(Yaw) / `3`: 상·하 이탈(Pitch) |
| `alert_level` | `int` (`0..4`) | 누적 이탈 시간에 따른 경고 단계 (`0`: 정상 ~ `4`: 비상 정지) |
| `reset_ready` | `int` (`0..1`) | `1`: Level 2 이상 경고 후 정면 주시 1초 연속 회복으로 리셋 버튼 입력 대기 가능 |

> `dms[]` 배열(`detected`, `distracted_ms`, `score`, `yaw`, `pitch` 등)과 `perf`는 모니터링/디버깅 진단 정보이며, D3 제어 로직은 최상위 3개 필드(`dms_state`, `alert_level`, `reset_ready`)를 필수 검증합니다.

---

## 3. CAN 메시지 정의 (Standard 11-bit ID)

### D3 → VCP 제어 및 상태 프레임

| CAN ID | DLC | 페이로드 (Hex) | 의미 및 매핑 |
| --- | :---: | --- | --- |
| `0x101` | 1 | `01` ON / `02` OFF | 비상등(Hazard / Emergency lights) |
| `0x102` | 1 | `01` ON / `02` OFF | 브레이크/후미등(Brake / Tail lights) |
| `0x103` | 1 | `00`~`7F` (65 중앙) | 조향 서보 각도 제어(기존 Zonal ID 정의) |
| `0x104` | 1 | `00`~`64` | 주행 속도 명령 (`0x00`=0 kph, `0x64`=80 kph 정규화) |
| `0x105` | 2 | `[01\|02, 01\|02]` | 좌/우 방향지시등(기존 Zonal ID 정의) |
| `0x106` | 1 | `01` ON / `02` OFF | 전조등(기존 Zonal ID 정의) |
| `0x107` | 1 | `00`~`04` | **I2C LCD DMS 경고 단계 표시** (기존 연료량 `VCP_IO_FUEL_LEVEL` 채널 재활용) |
| `0x110` | 3 | `[dms_state, alert_level, reset_ready]` | DMS 상태 및 리셋 가능 여부 동기화 (Port B LED 제어용) |

- **속도 스케일링 규칙 (`0x104`)**: `--base-speed`(0~80 kph)를 기준으로 매 단계 속도를 계산한 뒤 `int(speed_kph * 100.0 / 80.0 + 0.5)`로 `0x00`~`0x64` 범위로 변환합니다. (단계 전환 시 직전 감속 속도가 아닌 설정된 `base_speed` 기준으로 계산)

### VCP → D3 리셋 이벤트 프레임

| CAN ID | DLC | 페이로드 (Hex) | 의미 |
| --- | :---: | --- | --- |
| `0x111` | 1 | `01` | `GPIO B27` 리셋 버튼 3회 연속 안정 입력(10 ms 주기) 감지 시 송신 |

---

## 4. DMS 판정 및 경고 단계 규칙

### 4.1 AI-G 상태 판정 규칙
1. **초기 자동 캘리브레이션**: 구동 후 2초(`>= 2000 ms`) 동안 유효 샘플(`detected == 1`, `dms_state >= 1`, `pitch_ratio > 0.01`) 5개 이상 수집 시 정면 평균 `dms_base_yaw`, `dms_base_pitch` 확정.
2. **고개 방향 판정 (`app_inference.c`)**:
   - 운전자 미검출(`detected == 0`) 또는 `dms_state == 0`이면 `dms_state = 0` 유지.
   - `|yaw_ratio - base_yaw| > 0.09` 또는 `yaw_ratio > 0.13` → `dms_state = 2` (좌우 이탈)
   - `|pitch_ratio - base_pitch| > 0.18` → `dms_state = 3` (상하 이탈)
   - 그 외 → `dms_state = 1` (정면 주시)
3. **눈 개폐 융합 (`app_pipeline.c`)**:
   - `dms_state == 1`일 때만 `mideye x1.6` 크롭 영역으로 눈 개폐 모델 추론 수행.
   - `open < 0.50` 상태가 `1500 ms` 이상 지속되면 `dms_state = 0`으로 오버라이드하여 경고 타이머 누적.

### 4.2 경고 단계 및 차량 제어 매핑

| Level | 이탈/졸음 지속 시간 | 속도 (`0x104`) | 후미등 (`0x102`) | 비상등 (`0x101`) | Port B LED | I2C LCD (`0x107`) |
| :---: | --- | --- | :---: | :---: | --- | --- |
| **0** | 정상 / `< 1.5 s` | 100% (`base-speed`) | Off (`02`) | Off (`02`) | `GPB28` Green | `normal` |
| **1** | `1.5 ~ 3.0 s` | 100% (`base-speed`) | Off (`02`) | Off (`02`) | `GPB25` Yellow | `warning` |
| **2** | `3.0 ~ 5.0 s` | 50% of `base-speed` | On (`01`) | Off (`02`) | `GPB26` Red | `dangerous` |
| **3** | `5.0 ~ 10.0 s` | 25% of `base-speed` | On (`01`) | On (`01`) | `GPB26` Red | `Coercive` / `intervention` |
| **4** | `>= 10.0 s` (또는 D3 `ai_timeout > 2.0s`) | Stop (`0x00`) | On (`01`) | On (`01`) | `GPB26` Red | `Emergency stop` |

### 4.3 경고 래치(Latch) 및 리셋(Reset) 규칙
- **래치 조건**: `alert_level >= 2`에 도달하면 D3 Bridge(`dms_bridge.py` / `IPC_Example.py`)와 VCP(`gpio_ctrl.c`)는 해당 최고 단계(`max(latched_level, reported_level)`)를 로컬에 래치합니다. (AI-G가 정면 1초 회복 후 `alert_level = 0`, `reset_ready = 1`을 보내더라도 주행 제한은 즉시 풀리지 않음)
- **리셋 가능 조건 (`reset_ready == 1`)**: `latched_level >= 2` 상태에서 운전자가 정면 주시(`dms_state == 1`)를 `>= 1.0 s` 연속 유지하면 `reset_ready = 1`이 활성화되고, VCP `GPB11` 파란색 LED가 점등됩니다. (`dms_bridge.py`는 AI-G의 `reset_ready == 1` 신호뿐 아니라 자체 `forward_since >= 1.0 s` 회복 조건도 함께 판별하며, `IPC_Example.py`는 AI-G의 `reset_ready == 1` 수신 값을 사용합니다.)
- **수동 해제**: `latched_level >= 2`, `dms_state == 1`, `reset_ready == 1`이 모두 충족된 상태에서 `GPB27` 버튼을 누르면 VCP가 CAN `0x111`(`01`)을 송신하고, D3가 이를 검증·수락해 `latched_level = 0`으로 복구하며 정상 속도/소등 명령을 재전송합니다.

---

## 5. 실행 방법 (D3 Bridge)

> **참고**: `dms_bridge.py` 실행 시 TOPST D3 보드 환경에 포함된 `Library.IPC_Library` 모듈이 필요합니다. (본 저장소에는 미포함)

```sh
# 1) D3 IPC 디바이스(/dev/tcc_ipc_micom) 기반 실행
python3 D3-IPC-Bridge/dms_bridge.py \
  --ai-host <AI-G-IP> --ai-port 9998 --base-speed 40 --ai-timeout 2.0

# 2) Linux SocketCAN(can0) 기반 실행
python3 D3-IPC-Bridge/IPC_Example.py \
  --can-interface can0 --ai-host <AI-G-IP> --ai-port 9998 --base-speed 40
```
