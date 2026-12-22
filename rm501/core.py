"""控制核心：編碼器換算、梯形速度規劃、PI、保護。不碰硬體，方便測試。"""
from .lang import tr
from math import sqrt
from . import config as C

CPD = 160.0        # 1~3 軸 counts/度
CPW = 213.33       # 4、5 軸 counts/度 (差動機構)


S1 = -1 if C.A1_REVERSE else 1


def counts_to_deg(e):
    """編碼器從原點姿勢開始算，所以要加上 HOME_POSE。"""
    q = [S1 * e[0] / CPD, e[1] / CPD, e[2] / CPD, -(e[3] - e[4]) / CPW, -(e[3] + e[4]) / CPW]
    return [a + b for a, b in zip(q, C.HOME_POSE)]


def deg_to_counts(q):
    q = [a - b for a, b in zip(q, C.HOME_POSE)]
    h = CPW / 2
    return [S1 * q[0] * CPD, q[1] * CPD, q[2] * CPD,
            -(q[4] + q[3]) * h, -(q[4] - q[3]) * h]


class Core:
    def __init__(self):
        self.ref = [0.0] * 5
        self.vel = [0.0] * 5
        self.integ = [0.0] * 5
        self.scale = [1.0] * 5      # 各軸速度比例，讓 5 軸同時到位
        self.fault = None
        self.moving = False
        self.loose, self.follow = 0.0, None     # 自動校正用：極限放寬幾度、較小的追隨誤差
        self.line = None            # 走直線或圓滑路徑時的 track.Track

    def sync(self, fb):
        """命令跟著實際位置，之後啟用才不會暴衝。"""
        self.ref, self.vel, self.integ = list(fb), [0.0] * 5, [0.0] * 5
        self.moving, self.line = False, None

    def plan(self, tgt):
        self.line = None
        t = [abs(a - b) / v for a, b, v in zip(tgt, self.ref, C.VMAX)]
        m = max(t)
        self.scale = [max(0.02, x / m) if m > 1e-9 else 1.0 for x in t]

    def step(self, enc, tgt, go, speed, dt):
        """回傳 (5 軸回授角度, 5 個 PWM)。fault 發生後輸出全為 0。"""
        fb = counts_to_deg(enc)
        if self.fault:
            self.sync(fb)
            return fb, [0] * 5
        s = min(1.0, max(0.01, speed))
        self.moving = False
        if self.line:
            old, self.ref = self.ref, self.line.step(go, s, dt)
            self.vel = [(a - b) / dt if dt > 0 else 0.0 for a, b in zip(self.ref, old)]
            self.moving = self.line.v != 0.0
            if not self.moving:
                self.vel = [0.0] * 5
                if go or self.line.u >= self.line.T:
                    self.line = None
        else:
            self._axes(tgt, go, s, dt)
        for i in range(5):
            if abs(self.ref[i] - fb[i]) > min(C.FOLLOW_ERR[i], self.follow or C.FOLLOW_ERR[i]):
                self.fault = (tr("第 %d 軸跟不上命令 (差 %.1f 度)。可能卡住、碰到感測器、"
                              "方向接反或編碼器斷線") % (i + 1, self.ref[i] - fb[i]))
        if self.fault:
            self.sync(fb)
            return fb, [0] * 5
        sp, out = deg_to_counts(self.ref), []
        for i in range(5):
            m = C.PWM_MAX[i]
            e = sp[i] - enc[i]
            self.integ[i] = min(.3 * m, max(-.3 * m, self.integ[i] + C.KI[i] * e * dt))
            out.append(int(round(min(m, max(-m, C.KP[i] * e + self.integ[i])))))
        return fb, out

    def _axes(self, tgt, go, s, dt):
        """每軸各自的梯形速度。"""
        for i in range(5):
            t = tgt[i]
            if t != t:
                t = self.ref[i]
            d = min(C.QMAX[i] + self.loose, max(C.QMIN[i] - self.loose, t)) - self.ref[i]
            v, a = 0.0, C.AMAX[i]
            if go:
                a *= self.scale[i]
                v = min(C.VMAX[i] * self.scale[i] * s, 0.9 * sqrt(2 * a * abs(d)))
                v = -v if d < 0 else v
            dv = a * dt
            v = min(self.vel[i] + dv, max(self.vel[i] - dv, v))
            if go and abs(d) <= abs(v) * dt + 1e-6:
                self.ref[i] += d
                self.vel[i] = 0.0
            else:
                self.ref[i] += v * dt
                self.vel[i] = v
            if self.vel[i] != 0.0:
                self.moving = True
