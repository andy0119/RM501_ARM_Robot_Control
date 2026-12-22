"""底板 XY。位置迴路在 FPGA 裡，這裡只慢慢移動設定值，所以電腦當掉時底板會停在原地。"""
from .lang import tr
import threading
import time
from . import config as C
from .fpga import find


def supported(session):
    """這份 FPGA 檔有沒有包含 XY。合併後的檔案會兩邊都有。"""
    try:
        find(session.registers, "M1  encoder position")
        return True
    except KeyError:
        return False


class XY:
    def __init__(self, session):
        r, self.s = session.registers, session
        self.enc = [find(r, "M1  encoder position"), find(r, "M2 encoder position")]
        self.set = [find(r, "setpoint"), find(r, "setpoint 2")]
        self.gain = [find(r, "gains"), find(r, "gains 2")]
        self.rst = [find(r, "M1 reset"), find(r, "M2 reset")]
        self.dir = [find(r, "M1 direction"), find(r, "M2  direction")]
        self.offset, self.homed, self.moving, self.override = [0.0, 0.0], False, False, 0.1
        self._kill = threading.Event()
        self.off()
        for i in (0, 1):
            self.dir[i].write(bool(C.XY_REVERSE[i]))
            self.rst[i].write(False)

    def pos(self):
        return [e.read() + o for e, o in zip(self.enc, self.offset)]

    def _kp(self, i, k):
        g = dict(self.gain[i].read())
        g["integral gain"] = g["derivative gain"] = 0.0
        g["proportional gain"] = k
        self.gain[i].write(g)

    def off(self):
        """增益 0 -> 輸出 0 V。"""
        self._kill.set()
        for i in (0, 1):
            self._kp(i, 0.0)

    def zero(self):
        if self.moving:
            raise RuntimeError(tr("底板移動中不能歸零"))
        self.off()
        for i in (0, 1):
            self.set[i].write(0.0)
            self.rst[i].write(True)
        time.sleep(0.1)
        for i in (0, 1):
            self.rst[i].write(False)
        time.sleep(0.1)
        if any(abs(e.read()) > 5 for e in self.enc):
            raise RuntimeError(tr("底板歸零失敗"))
        self.offset, self.homed = [0.0, 0.0], True

    def check(self, target):
        check_xy(target)
        if not self.homed:
            raise RuntimeError(tr("底板還沒歸零"))

    def move(self, target, stop=None):
        """兩軸同時到位。stop 設定後停在當下位置。單位 counts。"""
        self.check(target)
        if self.moving:
            raise RuntimeError(tr("底板還在移動"))
        self.moving = True
        self._kill.clear()
        try:
            start = self.pos()
            for i in (0, 1):
                self.set[i].write(float(start[i] - self.offset[i]))
                self._kp(i, C.XY_KP)
            dist = max(abs(a - b) for a, b in zip(target, start))
            f, t = 0.0, time.perf_counter()
            while f < 1 and dist > 0:
                time.sleep(0.02)
                n = time.perf_counter()
                f = min(1.0, f + C.XY_SPEED * min(1.0, max(0.01, self.override)) * min(n - t, 0.05) / dist)
                t = n
                if self._kill.is_set():
                    raise RuntimeError(tr("底板已斷電"))
                if stop is not None and stop.is_set():
                    raise InterruptedError(tr("底板已停住"))
                ref, p = [a + (b - a) * f for a, b in zip(start, target)], self.pos()
                for i in (0, 1):
                    if abs(ref[i] - p[i]) > C.XY_FOLLOW_ERR:
                        raise RuntimeError(tr("底板%s跟不上，已停止。檢查 Servo On、卡住，或切換 config.py 的 XY_REVERSE") % "XY"[i])
                    self.set[i].write(float(ref[i] - self.offset[i]))
            time.sleep(0.4)
            p = self.pos()
            for i in (0, 1):
                if abs(p[i] - target[i]) > C.XY_TOL:
                    raise RuntimeError(tr("底板%s沒有到位：目標 %d，實際 %d") % ("XY"[i], target[i], p[i]))
        except InterruptedError:
            raise RuntimeError(tr("底板移動已中止"))      # 維持出力，停在原地
        except BaseException:
            self.off()
            raise
        finally:
            self.moving = False


def check_xy(target):
    if len(target) != 2 or not all(abs(v) < float("inf") for v in target):
        raise ValueError(tr("底板需要 2 個有效數字"))
    for i, v in enumerate(target):
        if abs(v) > C.XY_LIMIT[i]:
            raise ValueError(tr("底板%s超出極限 +-%d counts") % ("XY"[i], C.XY_LIMIT[i]))
