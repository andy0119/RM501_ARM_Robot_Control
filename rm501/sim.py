"""模擬的 FPGA：暫存器名稱與邏輯照真的 FPGA 檔，用來練習和測試。"""
import threading
import time
from . import config as C


class Reg:
    def __init__(self, sim, v):
        self.sim, self.v = sim, v

    def read(self):
        with self.sim.lock:
            self.sim.update()
            return self.v

    def write(self, v):
        with self.sim.lock:
            self.sim.update()
            self.v = v


class SimSession:
    fpga_vi_state = "Running"

    def __init__(self, counts=(0, 0, 0, 0, 0), arm=True, xy=False):
        self.lock = threading.RLock()
        self.t = time.perf_counter()
        self.pos, self.w = [float(c) for c in counts], [0.0] * 5
        self.sign, self.stuck = [1] * 5, [False] * 5
        self.arm, self.xy = arm, xy
        self.org, self.switch = [0.0] * 5, [None] * 5       # 歸零點的實際位置、感測器 (實際位置 -> 是否觸發)
        self.xp, self.xw, self.xstuck, self.xsign = [0.0, 0.0], [0.0, 0.0], [False] * 2, [1, 1]
        self.xorg, self.xend = [0.0, 0.0], [(-v / 2, v / 2) for v in C.XY_TRAVEL]     # 底板歸零點的實際位置、兩端限位
        self.registers = {}
        if xy:
            g = {"proportional gain": 0.0, "integral gain": 0.0, "derivative gain": 0.0, "filter coefficient": 0.0}
            for n, v in (("M1  encoder position ", 0), ("M2 encoder position", 0), ("setpoint", 0.0), ("setpoint 2", 0.0),
                         ("gains", g), ("gains 2", dict(g)), ("M1 reset ", False), ("M2 reset", False),
                         ("M1 direction ", False), ("M2  direction", False)):
                self.registers[n] = Reg(self, v)
        if arm:
            self.registers.update({"Mod6/Motor": Reg(self, False), "開關": Reg(self, False)})
        for i in range(1, 6) if arm else ():
            for n, v in (("encoder position %d", int(counts[i - 1])), ("pwm%d", 0), ("emergency button%d", False),
                         ("reset %d", False), ("remove%d", False), ("Mod%d/Encoder Index ", False)):
                self.registers[n % i] = Reg(self, v)

    def update(self):
        now = time.perf_counter()
        dt, self.t = now - self.t, now
        R = self.registers
        n = max(1, int(dt / 0.002))
        if self.xy:
            for i, (e, sp, g, rs) in enumerate((("M1  encoder position ", "setpoint", "gains", "M1 reset "),
                                                ("M2 encoder position", "setpoint 2", "gains 2", "M2 reset"))):
                for _ in range(min(n, 500)):
                    h = dt / n
                    u = max(-10, min(10, R[g].v["proportional gain"] * (R[sp].v - self.xp[i])))
                    v = 6500.0 * max(0.0, abs(u) - 0.58) * (1 if u > 0 else -1)     # 真機量到的：0.58 V 以內不動
                    self.xw[i] += (v * self.xsign[i] - self.xw[i]) * min(1, h / 0.01)
                    self.xp[i] += 0 if self.xstuck[i] else self.xw[i] * h
                    self.xp[i] = max(self.xend[i][0] - self.xorg[i], min(self.xend[i][1] - self.xorg[i], self.xp[i]))
                if R[rs].v:
                    self.xorg[i] += self.xp[i]
                    self.xp[i] = self.xw[i] = 0.0
                R[e].v = int(round(self.xp[i]))
        for i in range(5) if self.arm else ():
            k = str(i + 1)
            ok = R["emergency button" + k].v and (R["remove" + k].v or not R["Mod%s/Encoder Index " % k].v)
            u = R["pwm" + k].v if ok else 0
            for _ in range(min(n, 500)):
                h = dt / n
                self.w[i] += (9.0 * u * self.sign[i] - self.w[i]) * min(1, h / 0.02)
                if not self.stuck[i]:
                    self.pos[i] += self.w[i] * h
            if R["reset " + k].v:
                self.org[i] += self.pos[i]
                self.pos[i] = 0.0
            R["encoder position " + k].v = int(round(self.pos[i]))
        for i in range(5) if self.arm else ():
            if self.switch[i]:
                R["Mod%d/Encoder Index " % (i + 1)].v = self.switch[i]([a + b for a, b in zip(self.pos, self.org)])

    def run(self):
        pass

    def close(self):
        pass
