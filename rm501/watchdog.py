"""看門狗：獨立程序。主程式當掉、卡住或被關掉時，0.3 秒內切斷馬達。
擋不住網路線被拔掉或電腦當機，所以一定要有實體急停。"""
import sys
import threading
import time
from . import config as C
from .fpga import find, open_session

TIMEOUT = 0.3


def guard(session, stream, ready=lambda: None, timeout=TIMEOUT):
    regs = session.registers
    cut = ([(find(regs, "emergency button%d" % i), False) for i in range(1, 6)]
           + [(find(regs, "pwm%d" % i), 0) for i in range(1, 6)] + [(find(regs, "Mod6/Motor"), False)])
    state = {"t": None, "eof": False}

    def listen():
        while stream.read(1):
            state["t"] = time.monotonic()
        state["eof"] = True

    threading.Thread(target=listen, daemon=True).start()
    ready()
    while True:
        late = state["t"] is not None and time.monotonic() - state["t"] > timeout
        if late or state["eof"]:
            for reg, v in cut:
                try:
                    reg.write(v)
                except Exception:
                    pass
            if state["eof"]:
                return
        time.sleep(0.02)


if __name__ == "__main__":
    s = open_session(C.ARM_BITFILE, run=False)

    def ready():
        sys.stdout.write("ready\n")
        sys.stdout.flush()

    guard(s, sys.stdin.buffer, ready)
    s.close()
