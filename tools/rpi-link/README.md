# rpi-link: 라즈베리파이 ↔ STM32 연결 모듈

라즈베리파이의 경고 프로그램(팀원 담당)이 STM32와 통신할 때 쓰는 모듈입니다. 통합 단계에서 인터페이스를 맞추기 위해 작성했습니다.

- `Stm32Link`: 백그라운드 스레드로 `ALERT A=.. B=.. C=..` 줄을 읽어 최신 상태를 보관합니다. `g`/`s` 명령과 기준값 변경을 보내고 답장을 확인합니다. ALERT가 3초 넘게 오지 않으면 연결이 끊긴 것으로 판단합니다.
- `AlertGate`: 경고 시작 여부를 정합니다. A·B는 바로 시작합니다. C는 버튼으로 확인하면 일정 시간 다시 울리지 않고, C가 풀리면 대기를 바로 해제합니다.

```python
from stm32_link import Stm32Link
link = Stm32Link("/dev/ttyACM0")
print(link.a, link.b, link.c)   # 예: 0 0 0
print(link.motor_stop())        # 예: MOTOR STOP
print(link.set_baseline(200))   # 예: 기준값: 200 bpm으로 고정
```

의존성: `pyserial`
