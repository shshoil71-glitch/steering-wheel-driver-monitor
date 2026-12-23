"""
stm32_link.py - 라즈베리파이 <-> STM32 USB 시리얼 연결 (양준 경고 프로그램에 붙여 쓰는 모듈)

STM32 -> 라즈베리파이 : 1초마다 아래 줄이 들어옴 (115200, 8N1, UTF-8)
    ALERT A(맥박)=0 B(손 이탈)=0 C(측정 불가)=0
      A=1: 맥박 이상 확정
      B=1: 4구역 모두 손 이탈 3초 이상
      C=1: 손은 동박에 닿아 있는데 맥박을 못 재는 상태(측정 불가)가 15초 이상
           -> 위험 확정이 아니라 "운전자 상태를 모름"이므로 버튼 확인부터 요청 (무응답이면 A·B처럼 비상 대응)
라즈베리파이 -> STM32
    'g' -> 바퀴 전체 동작 (답장: MOTOR RUN)        소문자만
    's' -> 바퀴 전체 정지 (답장: MOTOR STOP)       소문자만
    숫자 + Enter -> 기준 맥박값 변경 (set_baseline 사용, 답장: 기준값: ...)
      예) 160 -> 맥박 60~76이 '기준 대비 50% 이하'가 되어 급감 시연 가능, 70 -> 원래대로
주의: 시리얼 포트는 한 프로그램만 열 수 있음 -> 경고 프로그램 하나가 이 모듈 하나만 열어서 씀
"""
import re
import threading
import time

import serial

# C는 예전 펌웨어(C 없음)와도 호환되도록 있으면 읽고, 없으면 0으로 둠
_ALERT = re.compile(r"ALERT A\(.*?\)=(\d)\s+B\(.*?\)=(\d)(?:\s+C\(.*?\)=(\d))?")


class Stm32Link:
    def __init__(self, port="/dev/ttyACM0", baud=115200):
        self.ser = serial.serial_for_url(port, baud, timeout=0.2)
        self.a = 0                 # 최근 A (맥박 이상)
        self.b = 0                 # 최근 B (손 이탈)
        self.c = 0                 # 최근 C (측정 불가 지속)
        self.last_alert = 0.0      # ALERT 줄을 마지막으로 받은 시각
        self.motor_reply = ""      # 마지막 MOTOR 답장
        self.base_reply = ""       # 마지막 기준값 답장 ("기준값: ...")
        self._stop = False
        self._t = threading.Thread(target=self._reader, daemon=True)
        self._t.start()

    def _reader(self):             # 백그라운드에서 줄을 계속 읽음
        while not self._stop:
            raw = self.ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="ignore").strip()
            m = _ALERT.search(line)
            if m:
                self.a, self.b = int(m.group(1)), int(m.group(2))
                self.c = int(m.group(3)) if m.group(3) else 0
                self.last_alert = time.time()
            elif line.startswith("MOTOR"):
                self.motor_reply = line
            elif line.startswith("기준값"):
                self.base_reply = line

    def connected(self, within=3.0):     # 3초 넘게 ALERT가 없으면 연결 끊김으로 봄
        return (time.time() - self.last_alert) < within

    def send(self, ch, wait=1.5):        # 'g' 또는 's' 보내고 MOTOR 답장 확인
        self.motor_reply = ""
        self.ser.write(ch.encode())
        end = time.time() + wait
        while time.time() < end:
            if self.motor_reply:
                return self.motor_reply
            time.sleep(0.05)
        return None

    def motor_run(self):
        return self.send("g")

    def motor_stop(self):
        return self.send("s")

    def set_baseline(self, bpm, wait=1.5):
        """기준 맥박값 변경. 30~220 = 그 값으로 고정, 0 = 30박동 자동 측정.
        STM32 답장(예: '기준값: 160 bpm으로 고정')을 돌려주고, 답이 없으면 None"""
        bpm = int(bpm)
        if bpm != 0 and not 30 <= bpm <= 220:
            raise ValueError("기준값은 30~220 사이, 0 = 자동 측정")
        self.base_reply = ""
        self.ser.write(f"{bpm}\r\n".encode())     # 숫자 + Enter
        end = time.time() + wait
        while time.time() < end:
            if self.base_reply:
                return self.base_reply
            time.sleep(0.05)
        return None

    def close(self):
        self._stop = True
        self._t.join(timeout=1)
        self.ser.close()


class AlertGate:
    """경고(1단계)를 시작할지 정해 주는 문지기.

    - A 또는 B가 1이면 바로 시작 (기존과 같음)
    - C가 1이면 시작하되, 버튼으로 확인한 뒤에는 rearm_s초 동안 C로는 다시 시작하지 않음
      (측정 불가가 계속되는 동안 버튼을 누르자마자 또 울리는 것을 막음)
    - C가 0으로 돌아오면(맥박을 다시 재거나 손을 뗌) 대기 시간을 바로 풀어 줌
    """

    def __init__(self, rearm_s=30.0):
        self.rearm_s = rearm_s
        self._c_ack_at = None            # C 경고를 버튼으로 확인한 시각, None = 확인 기록 없음

    def check(self, a, b, c, now=None):
        """경고를 시작해야 하면 이유 문자('A','B','C')를, 아니면 None을 돌려줌"""
        now = time.time() if now is None else now
        if not c:
            self._c_ack_at = None        # 측정 불가가 풀리면 대기 해제
        if a:
            return "A"
        if b:
            return "B"
        if c and (self._c_ack_at is None or now - self._c_ack_at >= self.rearm_s):
            return "C"
        return None

    def acknowledged(self, reason, now=None):
        """버튼으로 경고가 해제됐을 때 호출 (reason = check()가 돌려준 값)"""
        if reason == "C":
            self._c_ack_at = time.time() if now is None else now


if __name__ == "__main__":
    # 사용 예 (실제 보드): python3 stm32_link.py
    link = Stm32Link("/dev/ttyACM0")
    time.sleep(2)
    print("연결:", link.connected(), "A =", link.a, "B =", link.b, "C =", link.c)
    print(link.motor_run())      # 예상 출력: MOTOR RUN
    time.sleep(3)
    print(link.motor_stop())     # 예상 출력: MOTOR STOP
    link.close()
