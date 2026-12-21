# Firmware (STM32F407VET6)

STM32CubeIDE 프로젝트(`hub_test`)입니다. 보드는 RRC Lite(STM32F407VET6)이고, CubeMX로 I2C1, USART1, SWD, 클럭(HSI → PLL 168 MHz)을 설정했습니다.

## 모듈 구성

| 파일 | 역할 | HAL 의존 |
|---|---|---|
| `Src/main.c` | 초기화, 메인 루프, UART 출력과 명령 처리, I2C 버스 복구, A·B·C 결정 | O |
| `Src/ppg_monitor.c` | PPG 신호처리: 접촉, 바탕 분리, 움직임 제거, 박동 검출, bpm, 이상 판단 | **X** (PC 시험 가능) |
| `Src/dual_grip.c` | 손이 닿은 구역만 모아 양손 교차 판단, 측정 불가 지속 시간 | **X** (PC 시험 가능) |
| `Src/max30102.c` | MAX30102 드라이버: PART ID 확인, 100 sps 설정, FIFO 버스트 읽기, 넘침 감지 | O |
| `Src/mpr121.c` | MPR121 드라이버: 리셋·칩 확인, 필터·임계값·자동 설정, 접촉 마스크, 원시값 | O |
| `Src/i2c_hub.c` | PCA9548A 채널 선택 (열린 채널 캐시) | O |
| `Src/motor.c` | 바퀴 4개 동작·정지 (제조사 hex에서 찾은 핀) | O |
| `Inc/ppg_monitor.h` | **판단 설정값 모음** (임계값, 지속 시간, 근거 표시) | |

`stm32f4xx_*`, `system_stm32f4xx.c`, `syscalls.c`, `sysmem.c`, `Core/Startup/startup_stm32f407vetx.s`, 링커 스크립트(`STM32F407VETX_FLASH.ld`)는 CubeMX/CubeIDE가 생성한 파일입니다. 핀·클럭 설정은 `hub_test.ioc`에 있습니다(STM32Cube FW_F4 V1.28.3). 모터 핀(PE·PB)은 `.ioc`가 아니라 `motor.c`의 `Motor_Init()`에서 직접 설정합니다.

## 컴파일 시 설정 (`main.c` 상단)

| 매크로 | 기본값 | 설명 |
|---|---|---|
| `FIXED_BASELINE_BPM` | 70 | 급감 판단 기준값. 0이면 30박동 자동 측정 |
| `UNMEAS_ALERT_MS` | 15000 | 측정 불가가 이만큼 이어지면 C=1 |
| `HANDSOFF_MS` | 3000 | 4구역 모두 미접촉이 이만큼 이어지면 B=1 |
| `MPR_TOUCH_TH` / `MPR_RELEASE_TH` | 12 / 6 | MPR121 접촉·해제 임계값 |
| `RAW_PRINT_ZONE` | -1 | 0~3이면 그 구역의 IR 원시값만 출력(그래프·조정용) |
| `USE_MAX_CONTACT` | 1 | MPR121이 없으면 MAX30102 접촉으로 대신 |
| `MOTOR_ENABLE` | 1 | 0이면 모터 코드를 끔 (문제 분리 시험용) |

## 빌드

1. STM32CubeIDE에서 `File → Open Projects from File System`으로 이 폴더를 엽니다.
2. `hub_test.ioc`를 열고 **Generate Code**를 누릅니다. `Drivers/`(HAL, CMSIS)는 용량 때문에 저장소에 넣지 않았고, 이 단계에서 다시 생성됩니다.
3. Build 후 ST-LINK(SWD)로 업로드합니다.
4. 시리얼 터미널을 115200 8N1로 열면 1초마다 상태가 출력됩니다.

```text
===== MAX30102 x4 PPG monitor =====
I2C 선: 정상
Z0 (CH0) MAX30102 OK
...
MPR121 (CH4) OK  touch=12 release=6
기준값: 70 bpm 고정 (터미널에 숫자+Enter로 변경, 0 = 30박동 자동 측정)
```

> 전원을 켤 때는 구리 테이프에 손을 대지 마세요. MPR121이 시작할 때 측정한 값을 기준값으로 잡기 때문입니다.
