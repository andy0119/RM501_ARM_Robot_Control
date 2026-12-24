"""3D 顯示：手臂模型、預定軌跡 (藍)、實際走過的軌跡 (橘)、目前位置和速度。只用 tkinter，不用另外安裝。
   左鍵拖曳旋轉，滾輪縮放。外形比例參考 Jakob Flierl 的 RM-501 模擬器 (LGPL-2.1, github.com/koppi/rm501)，
   程式是另外寫的。外形是示意圖，不能拿來判斷碰撞。"""
from .lang import tr
import time
import tkinter as tk
from math import cos, hypot, pi, radians, sin
from . import config as C
from . import scene
from .kinematics import fk

BASE_H = 0.250          # 底板到肩的高度 (學長的系統架構文件)；桌面比底板高 BASE_H - H


def base_m(xy):
    """底板 counts -> m。還沒校正時用暫定比例，只影響畫面。"""
    k = C.XY_COUNTS_PER_MM
    return [v / (k[i] or C.XY_GUESS) / 1000 for i, v in enumerate(xy)]


def joints(q, xy=(0, 0)):
    """肩、肘、腕、指尖的世界座標。"""
    bx, by = base_m(xy)
    r, z, pts, e = 0.0, C.H, [], 90.0
    pts.append((bx, by, z))
    for L, d in ((C.A2, q[1]), (C.A3, q[2]), (C.D5, q[3])):
        e += d
        r += L * cos(radians(e))
        z += L * sin(radians(e))
        pts.append((bx + r * cos(radians(q[0])), by + r * sin(radians(q[0])), z))
    return pts


def plan_frames(steps, q, xy, n=24):
    """把路徑展開成一張張姿勢 (步驟編號, q, xy)，用來畫線和預演。"""
    q, xy, out = list(q), list(xy), []
    for i, s in enumerate(steps):
        if s.get("joined") or s["type"] == "set":
            continue
        if s.get("track"):
            t = s["track"]
            m = max(n, int(t.T / .2))
            out += [(i, t.qs[t.n * k // m], xy) for k in range(1, m + 1)]
            q = list(t.qs[-1])
        elif s["type"] == "move":
            a, b = q, s["q"]
            out += [(i, [u + (v - u) * k / n for u, v in zip(a, b)], xy) for k in range(1, n + 1)]
            q = list(b)
        elif s["type"] == "xy":
            a, b = xy, s["xy"]
            out += [(i, q, [u + (v - u) * k / n for u, v in zip(a, b)]) for k in range(1, n + 1)]
            xy = list(b)
        else:
            out += [(i, q, xy)] * 8
    return out


def _add(a, *vs):
    x, y, z = a
    for (u, v, w), k in vs:
        x, y, z = x + u * k, y + v * k, z + w * k
    return x, y, z


X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
RED, DARK, BLACK, GREY, STEEL = (226, 62, 40), (150, 36, 26), (52, 57, 63), (120, 128, 136), (178, 186, 194)


class Mesh:
    """小四邊形 (頂點, 法線, 顏色, 深度修正) 和外框線。切成小塊再依遠近畫，互相穿插的零件才不會畫錯。"""

    def __init__(self):
        self.quads, self.lines = [], []

    def slab(self, o, a, b, n, w, rows, col, caps=None, bias=0.0):
        """在 a、b 平面上的輪廓 rows = [(a 方向, 下緣, 上緣)]，往 n 方向拉出厚度 w (以 o 置中)。"""
        pt = lambda x, y, k: _add(o, (a, x), (b, y), (n, k * w / 2))
        Q = self.quads.append
        for s in (-1, 1):                                                           # 兩個側面
            nn = tuple(s * v for v in n)
            for (x0, l0, h0), (x1, l1, h1) in zip(rows, rows[1:]):
                m = max(1, round(max(h0 - l0, h1 - l1) / .035))
                for i in range(m):
                    f, g = i / m, (i + 1) / m
                    Q(([pt(x0, l0 + (h0 - l0) * f, s), pt(x1, l1 + (h1 - l1) * f, s), pt(x1, l1 + (h1 - l1) * g, s), pt(x0, l0 + (h0 - l0) * g, s)],
                       nn, caps or col, bias))
            self.lines.append([pt(r[0], r[1], s) for r in rows] + [pt(r[0], r[2], s) for r in reversed(rows)] + [pt(rows[0][0], rows[0][1], s)])
        edge = [(r[0], r[1]) for r in rows] + [(r[0], r[2]) for r in reversed(rows)]
        m = max(1, round(w / .045))
        for (x0, y0), (x1, y1) in zip(edge, edge[1:] + edge[:1]):                  # 外圈
            L = hypot(x1 - x0, y1 - y0)
            if L < 1e-6:
                continue
            nn = _add((0, 0, 0), (a, (y1 - y0) / L), (b, -(x1 - x0) / L))
            for i in range(m):
                f, g = 2 * i / m - 1, 2 * (i + 1) / m - 1
                Q(([pt(x0, y0, f), pt(x1, y1, f), pt(x1, y1, g), pt(x0, y0, g)], nn, col, bias))
        for r in (rows[0], rows[-1]):
            for y in {r[1], r[2]}:
                self.lines.append([pt(r[0], y, -1), pt(r[0], y, 1)])

    def box(self, o, a, b, n, L, h, w, col):
        """o 是起點面的中心，沿 a 長 L，b 方向高 h，n 方向寬 w。"""
        m = max(1, round(L / .045))
        self.slab(o, a, b, n, w, [(L * i / m, -h / 2, h / 2) for i in range(m + 1)], col)

    def block(self, p, col):
        """8 個角 (下面 4 個、上面 4 個) 圍成的方塊。"""
        mid = [sum(v[k] for v in p) / 8 for k in range(3)]
        for f in ((0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)):
            P = [p[i] for i in f]
            n = [sum(v[k] for v in P) / 4 - mid[k] for k in range(3)]
            L = hypot(*n) or 1.0
            self.quads.append((P, tuple(v / L for v in n), col, 0.0))
            self.lines.append(P + P[:1])

    def disc(self, o, a, b, n, r, w, col, caps=None, bias=0.0, k=5):
        """以 o 為中心、軸向 n 的圓柱。"""
        self.slab(o, a, b, n, w, [(-r * cos(pi * i / (2 * k)), -r * sin(pi * i / (2 * k)), r * sin(pi * i / (2 * k))) for i in range(2 * k + 1)], col, caps, bias)


def stadium(L, r0, r1, k=4):
    """兩端圓弧的連桿輪廓。"""
    arc = [(cos(pi * i / (2 * k)), sin(pi * i / (2 * k))) for i in range(k + 1)]
    rows = [(-r0 * c, -r0 * s, r0 * s) for c, s in arc]
    m = max(2, round(L / .05))
    rows += [(L * i / m, -(r0 + (r1 - r0) * i / m), r0 + (r1 - r0) * i / m) for i in range(1, m)]
    return rows + [(L + r1 * c, -r1 * s, r1 * s) for c, s in reversed(arc)]


def model(q, xy, grip=0.5, camera=True):
    """手臂目前姿勢的 Mesh。"""
    S, E, W, T = joints(q, xy)
    a1 = radians(q[0])
    u, n = (cos(a1), sin(a1), 0), (-sin(a1), cos(a1), 0)
    back = tuple(-v for v in u)
    low, M = C.H - BASE_H, Mesh()
    M.box((S[0] - .05, S[1], low), Z, X, Y, .085, .20, .20, BLACK)                  # 底座
    M.box((S[0], S[1], low + .085), Z, X, Y, .035, .10, .125, BLACK)
    M.disc((S[0], S[1], low + .14), X, Y, Z, .036, .05, GREY, k=3)                  # 腰
    M.slab(S, u, Z, n, .12, [(-.20, -.092, -.005), (-.15, -.092, .012), (-.10, -.092, .026), (-.05, -.092, .041), (0, -.092, .05),
                             (.02, -.092, .046), (.035, -.092, .036), (.046, -.092, .02), (.05, -.092, 0)], RED)      # 機身
    e = 90.0 + q[1]
    frame = lambda e: ((u[0] * cos(radians(e)), u[1] * cos(radians(e)), sin(radians(e))),
                       (-u[0] * sin(radians(e)), -u[1] * sin(radians(e)), cos(radians(e))))
    dr, up = frame(e)
    M.slab(S, dr, up, n, .10, stadium(C.A2, .05, .05), RED)                         # 上臂
    M.disc(S, u, Z, n, .035, .142, DARK, RED, -.018, 4)                             # 肩、肘的馬達蓋
    M.disc(S, u, Z, n, .015, .158, BLACK, BLACK, -.030, 3)
    e += q[2]
    dr, up = frame(e)
    M.slab(E, dr, up, n, .09, stadium(C.A3 - .04, .042, .038), RED)                 # 前臂
    M.disc(E, dr, up, n, .027, .112, DARK, RED, -.018, 4)
    M.disc(E, dr, up, n, .015, .126, BLACK, BLACK, -.030, 3)
    e += q[3]
    dr, up = frame(e)
    M.disc(W, dr, up, n, .031, .12, BLACK, (70, 76, 84), k=4)                       # 手腕
    r5 = radians(q[4])                                                              # 夾爪，隨 A5 旋轉
    s = tuple(n[k] * cos(r5) + up[k] * sin(r5) for k in range(3))
    t = tuple(-n[k] * sin(r5) + up[k] * cos(r5) for k in range(3))
    M.disc(_add(W, (dr, .05)), s, t, dr, .014, .05, GREY, k=3)
    M.box(_add(W, (dr, .07)), dr, t, s, .05, .042, .05, BLACK)
    M.box(_add(W, (dr, .12)), dr, t, s, .025, .042, .084, (38, 42, 47))
    for k in (-1, 1):
        M.box(_add(W, (dr, .145), (s, k * (.009 + .022 * grip))), dr, t, s, C.D5 - .145, .024, .010, STEEL)
    if camera:                                                                      # 眼在手攝影機和鏡頭
        c = C.CAMERAS["hand"]
        M.box(_add(W, (dr, c["forward"] - .07), (t, c["up"])), dr, t, s, .034, .029, .029, STEEL)
        M.disc(_add(W, (dr, c["forward"] - .018), (t, c["up"])), s, t, dr, .017, .036, BLACK, k=3)
    return M


class View(tk.Canvas):
    VIEWS = {tr("斜"): (-55, 18), tr("前"): (0, 2), tr("側"): (-90, 2), tr("上"): (-90, 89)}
    FAR = .35                                   # 透視的強弱
    MID = (.10, 0, .17)                         # 畫面中心對準的位置
    LIGHT = (.36, -.62, .70)
    show_plan = show_trail = True               # 要不要畫預定、實際路徑。換真機重建畫面後也要記得，所以放在這裡

    def __init__(self, p, **k):
        super().__init__(p, bg="#0d1014", highlightthickness=0, **k)
        self.az, self.el, self.zoom = *self.VIEWS[tr("斜")], 1.0
        self.trail, self.plan, self.drag, self.grip = [], [], None, None
        self.four = self.wire = self.cams = False
        self.last, self.vel, self.prev = (list(C.HOME_POSE), [0, 0], False), [0.0] * 11, None
        self.part = self.target = self.ghostq = self.axis = None    # 選取的模型、拖手臂的目標、正在拖的軸
        self.reach, self.blocks = True, ()
        self.on_drag = lambda done: None                            # 拖動時通知面板，done = 放開滑鼠
        self.bind("<ButtonPress-1>", self._press)
        self.bind("<B1-Motion>", self._drag)
        self.bind("<ButtonRelease-1>", self._release)
        for ev, d in (("<MouseWheel>", None), ("<Button-4>", 1), ("<Button-5>", -1)):
            self.bind(ev, lambda e, d=d: self._zoom(d if d else e.delta))
        self.bind("<Configure>", lambda e: self.draw())

    # ---------- 操作 ----------
    AXES = (((1, 0, 0), "#ff6b6b", "X"), ((0, 1, 0), "#5fd38d", "Y"), ((0, 0, 1), "#6fa8ff", "Z"))
    ARROW = .11                                 # 拖拉箭頭的長度 (m)

    def handle(self):
        """目前可以拖的位置 (世界座標)：拖手臂的目標，或選取的模型。"""
        return self.target if self.target is not None else self.part.pos if self.part else None

    def _press(self, e):
        self.drag, self.axis = (e.x, e.y), None
        if self.four:
            return
        o = self.handle()
        if o is not None:                       # 先看有沒有按到箭頭
            a = self.project(o)
            best = 11.0
            for v, _, _ in self.AXES:
                b = self.project(_add(o, (v, self.ARROW)))
                dx, dy = b[0] - a[0], b[1] - a[1]
                L = dx * dx + dy * dy
                if L < 100:                     # 箭頭正對著畫面，沒辦法拖
                    continue
                t = max(0.15, min(1.1, ((e.x - a[0]) * dx + (e.y - a[1]) * dy) / L))
                d = hypot(e.x - a[0] - t * dx, e.y - a[1] - t * dy)
                if d < best:
                    best, self.axis = d, (v, list(o), (e.x, e.y), (dx / self.ARROW, dy / self.ARROW))
        if self.axis is None and self.target is None:               # 再看有沒有點到模型
            hit = None
            for p in scene.parts:
                S = [self.project(v) for q in p.quads() for v in q[0]]
                x, y = [s[0] for s in S], [s[1] for s in S]
                if S and min(x) - 4 <= e.x <= max(x) + 4 and min(y) - 4 <= e.y <= max(y) + 4:
                    z = sum(s[2] for s in S) / len(S)
                    if hit is None or z < hit[0]:
                        hit = (z, p)
            new = hit[1] if hit else None
            if new is not self.part:
                self.part = new
                self.on_drag(True)
                self.draw()

    def _release(self, e):
        if self.axis:
            self.axis = None
            self.on_drag(True)
        self.drag = None

    def _drag(self, e):
        if self.axis:
            v, start, (x, y), (dx, dy) = self.axis
            d = ((e.x - x) * dx + (e.y - y) * dy) / (dx * dx + dy * dy)
            self.handle()[:] = [round(s + a * d, 3) for s, a in zip(start, v)]      # 1 mm 一格
            self.on_drag(False)
            self.draw()
        elif self.drag:
            self.az -= (e.x - self.drag[0]) * .5
            self.el = max(-10, min(89, self.el + (e.y - self.drag[1]) * .5))
            self.drag = (e.x, e.y)
            self.draw()

    def _zoom(self, d):
        self.zoom = max(.4, min(5, self.zoom * (1.12 if d > 0 else 1 / 1.12)))
        self.draw()

    def look(self, name):
        self.az, self.el = self.VIEWS[name]
        self.four = False
        self.draw()

    def toggle(self, k):
        setattr(self, k, not getattr(self, k))
        self.draw()

    # ---------- 資料 ----------
    def set_plan(self, steps, q, xy):
        self.plan = [joints(a, b)[3] for _, a, b in plan_frames(steps, q, xy)]
        if self.plan:
            self.plan.insert(0, joints(q, xy)[3])

    def record(self, q, xy):
        """記下走過的位置，並算出速度 (平均約 0.3 秒，數字才不會亂跳)。"""
        p = joints(q, xy)[3]
        if not self.trail or hypot(*(a - b for a, b in zip(p, self.trail[-1]))) > .0015:
            self.trail.append(p)
            del self.trail[:-4000]
        x, y, z, pitch = fk(q)
        now = [x * 1000, y * 1000, z * 1000, q[4], -pitch, q[0]] + list(q)
        t = time.monotonic()
        if self.prev and t > self.prev[0]:
            dt = min(1.0, t - self.prev[0])
            k = min(1.0, dt / .3)
            self.vel = [v + ((a - b) / dt - v) * k for v, a, b in zip(self.vel, now, self.prev[1])]
        self.prev = (t, now)

    def show(self, q, xy, ghost=False, grip=None, blocks=()):
        """ghost = 預演，畫成藍色的。blocks = 桌上的東西 [(8 個角, 顏色)]。"""
        self.last, self.grip, self.blocks = (list(q), list(xy), ghost), grip, blocks
        self.draw()

    # ---------- 繪圖 ----------
    def camera(self, box, az, el, zoom, persp=True):
        """設定投影：box = (左, 上, 寬, 高)。"""
        a, e = radians(az), radians(el)
        self.ca, self.sa, self.ce, self.se = cos(a), sin(a), cos(e), sin(e)
        self.cx, self.cy = box[0] + box[2] / 2, box[1] + box[3] * .53
        self.mid = (.20, 0, .30) if self.cams else self.MID                         # 要看到外面的相機，畫面拉遠一點
        self.k, self.far = min(box[2], box[3]) * (.86 if self.cams else 1.12) * zoom, self.FAR if persp else 0.0
        self.dir = (-self.ca * self.ce, -self.sa * self.ce, -self.se)               # 往畫面裡面的方向

    def project(self, p):
        x, y, z = p[0] - self.mid[0], p[1] - self.mid[1], p[2] - self.mid[2]
        away = -(x * self.ca + y * self.sa)
        depth = away * self.ce - z * self.se
        k = self.k / (1 + depth * self.far)
        return self.cx + (y * self.ca - x * self.sa) * k, self.cy - (z * self.ce + away * self.se) * k, depth

    def line(self, pts, color, width=1):
        if len(pts) > 1:
            self.create_line(*[c for p in pts for c in self.project(p)[:2]], fill=color, width=width)

    def scene(self, M, tip, ghost):
        for i in range(-4, 7):                                  # 桌面高度的格線，每格 10 cm
            self.line([(i / 10, -.4, 0), (i / 10, .4, 0)], "#222a32")
        for i in range(-4, 5):
            self.line([(-.4, i / 10, 0), (.6, i / 10, 0)], "#222a32")
        if not self.wire:
            d, f = self.dir, self.far
            eye = [m - v / f for m, v in zip(self.mid, d)] if f else None
            out = []
            for P, n, col, bias in M.quads + scene.quads():
                if eye:                                         # 背面不用畫
                    p = P[0]
                    if n[0] * (eye[0] - p[0]) + n[1] * (eye[1] - p[1]) + n[2] * (eye[2] - p[2]) <= 0:
                        continue
                elif n[0] * d[0] + n[1] * d[1] + n[2] * d[2] >= 0:
                    continue
                S = [self.project(p) for p in P]
                L = self.LIGHT
                g = .50 + .55 * max(0.0, n[0] * L[0] + n[1] * L[1] + n[2] * L[2])
                out.append((sum(s[2] for s in S) / len(S) + bias, S, "#%02x%02x%02x" % tuple(min(255, int(c * g)) for c in col)))
            out.sort(key=lambda t: -t[0])
            for _, S, c in out:
                self.create_polygon(*[k for s in S for k in s[:2]], fill=c, outline=c)
        else:
            for L in M.lines:
                self.line(L, "#6fc3ff" if ghost else "#ff8a5c")
            for P, _, col, _ in scene.quads():
                self.line(P + P[:1], "#%02x%02x%02x" % tuple(c * 2 // 3 for c in col))
        if self.cams:
            for role, col in (("hand", "#46e0e0"), ("out", "#e58cff")):             # 相機照到的範圍
                P = V.hit(role, *self.last[:2])
                o = V.pose(role, *self.last[:2])[0]
                if P:
                    for p in P[1:]:
                        self.line([o, p], col)
                    self.create_polygon(*[c for p in P[1:] for c in self.project(p)[:2]], fill="", outline=col, width=2)
        if self.show_plan:
            self.line(self.plan, "#4aa8ff", 2)
        if self.show_trail:
            self.line(self.trail, "#ffc23c", 2)
        if self.ghostq and self.target is not None:             # 拖手臂時，目標姿勢畫成線框
            for L in model(self.ghostq, self.last[1], .5, camera=False).lines:
                self.line(L, "#6fc3ff")
        o = self.handle()
        if o is not None:
            for v, c, t in self.AXES:
                self.create_line(*self.project(o)[:2], *self.project(_add(o, (v, self.ARROW)))[:2], fill=c, width=5, arrow="last", arrowshape=(14, 17, 6))
                self.create_text(*self.project(_add(o, (v, self.ARROW * 1.2)))[:2], text=t, fill=c, font=("Consolas", 12, "bold"))
            x, y, _ = self.project(o)
            self.create_oval(x - 6, y - 6, x + 6, y + 6, fill="white" if self.reach else "#ff4040", outline="")
        x, y, _ = self.project(tip)
        self.create_oval(x - 4, y - 4, x + 4, y + 4, fill="#39ff88", outline="")
        for v, c, t in (((.12, 0, 0), "#ff6b6b", "X"), ((0, .12, 0), "#5fd38d", "Y"), ((0, 0, .12), "#6fa8ff", "Z")):
            o = (-.35, -.35, 0)
            self.line([o, _add(o, (v, 1))], c, 2)
            self.create_text(*self.project(_add(o, (v, 1.25)))[:2], text=t, fill=c)

    def hud(self, q, ghost):
        """左上角：目前位置和速度。"""
        x, y, z, p = fk(q)
        v = [0.0] * 11 if ghost else self.vel
        z0 = lambda a: 0.0 if abs(a) < .05 else a
        rows = [("X", x * 1000, v[0]), ("Y", y * 1000, v[1]), ("Z", z * 1000, v[2]), ("RX", q[4], v[3]), ("RY", -p, v[4]), ("RZ", q[0], v[5])]
        t = tr("XYZ       位置     速度\n") + "\n".join("%-3s%9.1f%9.1f" % (a, z0(b), z0(c)) for a, b, c in rows)
        t += tr("\n\n關節      角度     速度\n") + "\n".join("A%d %9.2f%9.1f" % (i + 1, z0(q[i]), z0(v[6 + i])) for i in range(5))
        if ghost:                                       # 預演沒有即時速度
            t = "\n".join("%-3s%9.1f" % (a, z0(b)) for a, b, _ in rows) + "\n\n" + "\n".join("A%d %9.2f" % (i + 1, z0(a)) for i, a in enumerate(q))
        t += tr("\n\n夾爪  ") + {True: "TRUE", False: "FALSE", None: "--"}[self.grip]
        self.create_text(10, 8, anchor="nw", text=t, fill="#6fc3ff" if ghost else "#c3ccd5", font=("Consolas", 10))

    def draw(self):
        w, h = self.winfo_width(), self.winfo_height()
        if w < 10:
            return
        self.delete("all")
        q, xy, ghost = self.last
        M = model(q, xy, .5 if self.grip is None else 0.0 if self.grip else 1.0)    # 開合只是示意，真機沒有夾爪位置回授
        tip = joints(q, xy)[3]
        if ghost:                                       # 預演的手臂偏藍，才不會以為是真的在動
            M.quads = [(P, n, tuple(int(b * (.45 + sum(col) / 700)) for b in (92, 160, 232)), k) for P, n, col, k in M.quads]
        for p, col in self.blocks:
            M.block(p, col)
        if self.cams:
            for m in (V.objects(), V.rig()):
                M.quads += m.quads
                M.lines += m.lines
        if self.four:
            for i, (n, (az, el)) in enumerate(((tr("側"), self.VIEWS[tr("側")]), (tr("前"), self.VIEWS[tr("前")]), (tr("上"), self.VIEWS[tr("上")]), ("3D", (self.az, self.el)))):
                b = (i % 2 * w / 2, i // 2 * h / 2, w / 2, h / 2)
                self.camera(b, az, el, 1.1 * (self.zoom if n == "3D" else 1), n == "3D")
                self.scene(M, tip, ghost)
                self.create_text(b[0] + w / 2 - 8, b[1] + 8, anchor="ne", text=n, fill="#93a1ae")
            self.create_line(w / 2, 0, w / 2, h, fill="#38424d")
            self.create_line(0, h / 2, w, h / 2, fill="#38424d")
        else:
            self.camera((w * .12, 0, w * .88, h), self.az, self.el, self.zoom)
            self.scene(M, tip, ghost)
            self.hud(q, ghost)
        if ghost:
            self.create_text(w - 10, h - 8, anchor="se", text=tr("預演中，手臂不會動"), fill="#6fc3ff")
        if not all(C.XY_COUNTS_PER_MM) and any(xy):
            self.create_text(10, h - 8, anchor="sw", text=tr("底板比例尚未校正，位移僅示意"), fill="#e0a526")


from . import camview as V      # noqa: E402  放在最後，因為 camview 也要用到上面的 Mesh 和 model
