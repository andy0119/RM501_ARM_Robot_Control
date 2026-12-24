"""軌跡：直線、以及幾段路線圓滑接在一起 (CONT)。先算出一串關節角度，再安排不超過各軸能力的速度。"""
from .lang import tr
from math import ceil, sqrt
from . import config as C
from .kinematics import Unreachable, _solve, check_limits, fk, lowest

STEP = 0.02         # 取樣間隔 (秒，以程式寫的速度計)


class Segment:
    """一段路線。at(u) 是走了 u 秒時的關節角度；rate 是速度 (直線 mm/s，關節 度/秒)。"""

    def __init__(self, kind, q0, q1, v, tool=0.0, line=0):
        self.kind, self.q0, self.q1, self.tool, self.line = kind, list(q0), list(q1), tool, line
        if kind == "lin":                               # v = mm/s
            self.a, self.b = [list(fk(q, tool)) + [q[4]] for q in (q0, q1)]
            d = sqrt(sum((x - y) ** 2 for x, y in zip(self.a[:3], self.b[:3]))) * 1000
            turn = max(abs(self.a[3] - self.b[3]) / min(C.VMAX), abs(self.a[4] - self.b[4]) / C.VMAX[4])
            self.T, self.rate = max(d / v, turn * C.LIN_VMAX * 1000 / v, .05), v
            self.acc = C.LIN_AMAX * 1000 / v
        else:                                           # v = 0 ~ 1
            self.T = max([.05] + [abs(x - y) / (m * v) for x, y, m in zip(q0, q1, C.VMAX)])
            self.rate = max(abs(x - y) for x, y in zip(q0, q1)) / self.T or 1.0
            self.acc = 1e9

    def at(self, u):
        f = min(1.0, max(0.0, u / self.T))
        if f == 0.0 or f == 1.0:
            return self.q1 if f else self.q0
        if self.kind == "lin":
            return _solve(*[x + (y - x) * f for x, y in zip(self.a, self.b)], self.tool)
        return [x + (y - x) * f for x, y in zip(self.q0, self.q1)]


class Track:
    """segs 依序接起來。radius[i] 是第 i 段結束前多遠開始轉彎 (直線 mm，關節 度)，0 = 走到定點。"""

    def __init__(self, segs, radius=()):
        cut = [0.0]
        for a, b, r in zip(segs, segs[1:], radius):
            cut.append(min(r / a.rate, r / b.rate, a.T / 2, b.T / 2))
        cut.append(0.0)
        pieces, t = [], 0.0                             # (開始時間, 長度, 算角度的函式, 加速度, 行號)
        for i, g in enumerate(segs):
            body = g.T - cut[i] - cut[i + 1]
            pieces.append((t, body, lambda u, g=g, c=cut[i]: g.at(c + u), g.acc, g.line))
            t += body
            c = cut[i + 1]
            if c > 0:
                h = segs[i + 1]
                # 前一段的剩餘距離遞減、後一段的距離遞增，兩端的方向剛好接得上
                f = lambda u, g=g, h=h, c=c: [x + y - z for x, y, z in zip(
                    g.at(g.T - c * (1 - u / (2 * c)) ** 2), h.at(c * (u / (2 * c)) ** 2), g.q1)]
                pieces.append((t, 2 * c, f, min(g.acc, h.acc), h.line))
                t += 2 * c
        self.T, self.marks = t, [(p[0], p[4]) for p in pieces]
        self.n = n = max(8, min(20000, ceil(t / STEP)))
        self.h = h = t / n
        self.qs, acc, k = [], [], 0
        low0, tool = min(-.01, lowest(segs[0].q0, segs[0].tool)), max(g.tool for g in segs)
        for j in range(n + 1):
            u = t if j == n else j * h
            while k + 1 < len(pieces) and u >= pieces[k + 1][0]:
                k += 1
            q = list(segs[-1].q1) if j == n else pieces[k][2](u - pieces[k][0])
            if len(segs) > 1:
                check_limits(q)
                if lowest(q, tool) < low0 - 1e-6:
                    raise Unreachable(tr("圓滑通過時會低於桌面，請拿掉 CONT 或把數字改小"))
            self.qs.append(q)
            acc.append(pieces[k][3])
        D = [[(b - a) / h for a, b in zip(self.qs[j], self.qs[j + 1])] for j in range(n)]
        self.acc = [min([acc[j], acc[j + 1]] + [.7 * C.AMAX[i] / abs(D[j][i]) for i in range(5) if abs(D[j][i]) > 1e-9]) for j in range(n)]
        lim = [1.0] * (n + 1)
        for j in range(n):
            m = min([1.0] + [C.VMAX[i] / abs(D[j][i]) for i in range(5) if abs(D[j][i]) > 1e-9])
            lim[j], lim[j + 1] = min(lim[j], m), min(lim[j + 1], m)
        for j in range(1, n):
            for i in range(5):
                c = abs(D[j][i] - D[j - 1][i])
                if c > 1e-9:                            # 彎越急越慢
                    lim[j] = min(lim[j], sqrt(.7 * C.AMAX[i] * h / c), max(.02, 1.5 * C.AMAX[i] * C.PERIOD / c))
        lim[n] = 0.0
        for j in range(n - 1, -1, -1):                  # 往回推，保證前面來得及減速
            lim[j] = min(lim[j], sqrt(lim[j + 1] ** 2 + 1.5 * self.acc[j] * h))       # 只用 75% 的煞車能力來規劃
        self.lim = lim
        self.begin(self.qs[0])

    def begin(self, ref):
        """從頭開始走。ref 和起點的微小誤差沿路慢慢修掉。"""
        self.u = self.v = 0.0
        self.off = [a - b for a, b in zip(ref, self.qs[0])]

    def line_now(self):
        return [m[1] for m in self.marks if m[0] <= self.u + 1e-9][-1]

    def at(self, u):
        k = min(self.n - 1, int(u / self.h))
        f = min(1.0, u / self.h - k)
        r = 1 - min(1.0, u / self.T)
        v = sqrt(max(0.0, self.lim[k] ** 2 + (self.lim[k + 1] ** 2 - self.lim[k] ** 2) * f))
        return [a + (b - a) * f + o * r for a, b, o in zip(self.qs[k], self.qs[k + 1], self.off)], v

    def step(self, go, s, dt):
        """前進一個週期，回傳關節命令。s = 速度倍率 0 ~ 1。"""
        a = self.acc[min(self.n - 1, int(self.u / self.h))]
        v = max(.003, min(s * self.at(self.u)[1], .95 * sqrt(1.5 * a * (self.T - self.u)))) if go else 0.0
        v = min(self.v + a * dt, max(self.v - 1.3 * a * dt, v))
        self.u, self.v = self.u + v * dt, v
        if self.u >= self.T - 1e-6:
            self.u, self.v = self.T, 0.0
        return self.at(self.u)[0]
