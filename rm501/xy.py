"""底板 XY。位置迴路在 FPGA 裡，這裡只慢慢移動設定值，所以電腦當掉時底板會停在原地。"""
from .lang import tr
import threading
import time
from contextlib import contextmanager
from . import config as C
from .fpga import find


FAST, SLOW = 1000.0, 300.0      # 校正時設定值領先幾 counts：快速找限位、慢速再碰一次
BACK = 20000                    # 碰到後退開多少 counts 再碰第二次
TRAVEL_TOL = 0.02               # 量到的行程和 XY_TRAVEL 最多差多少


def rate(lead):
    """設定值領先 lead counts 時的速度 (counts/s)。2026-12-23 真機量到：58 以內不動，之後每多 1 每秒快 65。"""
    return 65.0 * max(0.0, lead - 58.0)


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
        """增益 0 -> 輸出 0 V。一軸寫入失敗也要繼續關另一軸。"""
        self._kill.set()
        err = None
        for i in (0, 1):
            try:
                self._kp(i, 0.0)
            except Exception as e:
                err = e
        if err:
            raise err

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

    def restore(self, pos):
        """接著用上次的位置。FPGA 沒有重新載入時計數會留著，所以要扣掉現在的讀數。"""
        self.offset, self.homed = [p - e.read() for p, e in zip(pos, self.enc)], True

    def check(self, target):
        check_xy(target)
        if not self.homed:
            raise RuntimeError(tr("底板還沒歸零"))

    @contextmanager
    def _busy(self):
        """移動期間：中止時停在原地並維持出力，其他錯誤都斷電。"""
        if self.moving:
            raise RuntimeError(tr("底板還在移動"))
        self.moving = True
        self._kill.clear()
        try:
            yield
        except InterruptedError:
            raise RuntimeError(tr("底板移動已中止"))
        except BaseException:
            self.off()
            raise
        finally:
            self.moving = False

    def _alive(self, stop):
        if self._kill.is_set():
            raise RuntimeError(tr("底板已斷電"))
        if stop is not None and stop.is_set():
            raise InterruptedError(tr("底板已停住"))

    def _hold(self):
        """兩軸都停在現在的位置並維持出力。"""
        p = self.pos()
        for i in (0, 1):
            self.set[i].write(float(p[i] - self.offset[i]))
            self._kp(i, C.XY_KP)
        return p

    def move(self, target, stop=None):
        """兩軸同時到位。stop 設定後停在當下位置。單位 counts。"""
        self.check(target)
        with self._busy():
            start = self._hold()
            dist = max(abs(a - b) for a, b in zip(target, start))
            f, t = 0.0, time.perf_counter()
            while f < 1 and dist > 0:
                time.sleep(0.02)
                n = time.perf_counter()
                f = min(1.0, f + C.XY_SPEED * min(1.0, max(0.01, self.override)) * min(n - t, 0.05) / dist)
                t = n
                self._alive(stop)
                ref, p = [a + (b - a) * f for a, b in zip(start, target)], self.pos()
                for i in (0, 1):
                    if abs(ref[i] - p[i]) > C.XY_FOLLOW_ERR:
                        raise RuntimeError(tr("底板%s跟不上，已停止。檢查 Servo On、卡住，或切換 config.py 的 XY_REVERSE") % "XY"[i])
                    # 設定值最多領先 1000 counts，卡住時才不會越推越用力
                    self.set[i].write(float(max(p[i] - FAST, min(p[i] + FAST, ref[i])) - self.offset[i]))
            for i in (0, 1):
                self.set[i].write(float(target[i] - self.offset[i]))
            time.sleep(0.4)
            self._alive(None)                           # 最後這一刻被斷電，不能說到位
            p = self.pos()
            for i in (0, 1):
                if abs(p[i] - target[i]) > C.XY_TOL:
                    raise RuntimeError(tr("底板%s沒有到位：目標 %d，實際 %d") % ("XY"[i], target[i], p[i]))

    def _run(self, i, d, lead, dist, stop):
        """第 i 軸往 d 走，設定值只領先一點點，所以電腦當掉也只會再走那一點。回傳 (停下的位置, 是不是走不動了)。
        底板碰到限位開關時驅動器會自己停，程式讀不到開關，只能從走不動看出來。"""
        start = self.pos()[i]
        t0 = t = time.perf_counter()
        old, seen = start, []                       # seen：每一圈的 (時間, 應該走多少, 實際走多少)
        while True:
            time.sleep(0.02)
            n = time.perf_counter()
            self._alive(stop)
            p = self.pos()[i]
            ran, now = n - t0, lead * min(1.0, n - t0)
            # 通訊慢的時候，設定值沒有更新，最多只會走完領先的那一段
            seen = [s for s in seen if n - s[0] < 0.4] + [(n, min(rate(now) * (n - t), max(0.0, now - 58.0)), (p - old) * d)]
            old, t = p, n
            gone, want, real = (p - start) * d, sum(s[1] for s in seen), sum(s[2] for s in seen)
            if gone < -200:
                raise RuntimeError(tr("底板%s往相反方向跑，已停止。請切換 config.py 的 XY_REVERSE") % "XY"[i])
            if real > 2 * rate(lead) * 0.4 + 4000:
                raise RuntimeError(tr("底板%s比預期快很多，已停止") % "XY"[i])
            blocked = ran > 1.3 and len(seen) >= 8 and real < 0.2 * want
            if blocked or gone >= dist:
                self.set[i].write(float(p - self.offset[i]))
                return p, blocked
            self.set[i].write(float(p + d * now - self.offset[i]))

    def _touch(self, i, d, stop):
        """往 d 走到限位，退開，再慢慢碰一次。回傳碰到的位置。"""
        name = "XY"[i] + "+-"[d < 0]
        if not self._run(i, d, FAST, 1.1 * C.XY_TRAVEL[i], stop)[1]:
            raise RuntimeError(tr("底板%s走了整個行程都沒有碰到限位") % name)
        if self._run(i, -d, SLOW, BACK, stop)[1]:   # 急停或 Servo On 沒開時，這裡也不會動
            raise RuntimeError(tr("底板%s沒有動。檢查 S2、S4 的 Servo On 和 S6 急停") % "XY"[i])
        time.sleep(0.2)
        p, blocked = self._run(i, d, SLOW, 2 * BACK, stop)
        if not blocked:
            raise RuntimeError(tr("底板%s兩次碰到的位置不一樣，請重新校正") % name)
        return p

    def home(self, stop=None, say=lambda t: None):
        """兩軸各碰兩端的限位，把行程正中間當成 0，最後停在 0。回傳量到的行程 [X, Y] (counts)。"""
        with self._busy():
            self.homed, out = False, []
            self._hold()
            for i in (0, 1):
                ends = []
                for d in (-1, 1):
                    say(tr("底板%s：找%s端的限位") % ("XY"[i], "-+"[d > 0]))
                    ends.append(self._touch(i, d, stop))
                out.append(ends[1] - ends[0])
                if abs(out[i] - C.XY_TRAVEL[i]) > TRAVEL_TOL * C.XY_TRAVEL[i]:
                    raise RuntimeError(tr("底板%s量到的行程是 %d，應該是 %d。可能中途被擋住，或按到急停") % ("XY"[i], out[i], C.XY_TRAVEL[i]))
                self.offset[i] -= sum(ends) / 2     # 從現在起正中間是 0
                say(tr("底板%s：回到正中間") % "XY"[i])
                if self._run(i, -1, FAST, self.pos()[i], stop)[1]:
                    raise RuntimeError(tr("底板%s回中間時走不動了") % "XY"[i])
                self.set[i].write(float(-self.offset[i]))       # 煞車會多走一點，拉回 0
                time.sleep(0.4)
            self.homed = True
            return out


def check_xy(target):
    if len(target) != 2 or not all(abs(v) < float("inf") for v in target):
        raise ValueError(tr("底板需要 2 個有效數字"))
    for i, v in enumerate(target):
        if abs(v) > C.XY_LIMIT[i]:
            raise ValueError(tr("底板%s超出極限 +-%d counts") % ("XY"[i], C.XY_LIMIT[i]))
