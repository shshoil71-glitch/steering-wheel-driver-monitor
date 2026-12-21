# 판단 로직 PC 시험

`ppg_monitor.c`와 `dual_grip.c`는 HAL을 쓰지 않도록 분리해 두었습니다. 그래서 **펌웨어와 같은 소스 파일**을 PC에서 gcc로 컴파일해 시험합니다. 센서 대신 `ppg_synth.c`가 100 Hz 가상 PPG 신호(바탕 130,000, 진폭 1%, 잡음 포함)를 만듭니다.

```bash
make test                                  # 시나리오 시험 (29개)
make trace && ./ppg_trace > trace.csv      # 판단 과정 기록
python3 plot_trace.py trace.csv            # docs/images/ppg_trace.png 생성 (matplotlib)
```

| # | 시나리오 | 확인 내용 |
|---|---|---|
| 1 | 정상 72 bpm | 10초 안에 NORMAL, bpm 72±3, 60초 동안 오경보 0 |
| 2 | 급감 (기준값 200) | ABNORMAL, 사유 DROP |
| 3 | 소실 | 박동이 사라진 뒤 4초 이내 ABNORMAL, 사유 LOSS |
| 4 | 빈맥 140 bpm | ABNORMAL, 사유 TACHY |
| 5 | 서맥 35 bpm | ABNORMAL, 사유 BRADY |
| 6 | 움직임 | BAD_SIG로 분리, ABNORMAL로 오판하지 않음, NORMAL 복귀 |
| 7 | 접촉 없음 | NO_TOUCH 유지 |
| 8 | 급감 + 4.5초마다 움직임 | 누적 판단으로 ABNORMAL 판정 |
| 9 | 양손 교차 판단 진리표 | 9가지 조합과 측정 불가 지속 시간 추적 |

가상 신호는 판단 로직이 의도대로 동작하는지 확인하는 용도입니다. 실제 임상 정확도를 뜻하지는 않습니다.
