"""在 3D 圖裡加上兩台相機：照到的範圍，以及從相機看出去的模擬畫面 (也可以換成真相機的畫面)。
   相機位置在 config.py 的 CAMERAS，量過再改。模擬畫面只有幾何，沒有變形和模糊。"""
from .lang import tr
import tkinter as tk
from math import cos, radians, sin
from . import config as C
from . import scene
from .view3d import Mesh, X, Y, Z, _add, joints, model

CUBE = .024                                 # 學長用的方塊大約 24 mm
CUBES = (((.32, 0), (200, 40, 30)), ((.30, -.07), (30, 110, 60)), ((.36, .06), (35, 60, 170)), ((.46, .01), (215, 200, 40)))


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def pose(role, q, xy):
    """相機鏡頭的位置，以及畫面右、畫面下、往前看的方向 (世界座標)。"""
    c = C.CAMERAS[role]
    if role == "out":                       # 固定在外面，朝正下方。方向和學長論文相同
        return c["pos"], (0, -1, 0), (-1, 0, 0), (0, 0, -1)
    W = joints(q, xy)[2]
    a1, e, r5 = radians(q[0]), radians(90 + q[1] + q[2] + q[3]), radians(q[4])
    u, n = (cos(a1), sin(a1), 0), (-sin(a1), cos(a1), 0)
    dr = (u[0] * cos(e), u[1] * cos(e), sin(e))
    up = (-u[0] * sin(e), -u[1] * sin(e), cos(e))
    s = tuple(n[k] * cos(r5) + up[k] * sin(r5) for k in range(3))
    t = tuple(-n[k] * sin(r5) + up[k] * cos(r5) for k in range(3))
    return _add(W, (dr, c["forward"]), (t, c["up"])), tuple(-v for v in s), tuple(-v for v in t), dr


def half(role):
    """離鏡頭 1 m 處，畫面一半的寬和高 (m)。"""
    c = C.CAMERAS[role]
    return c["pixels"][0] * c["um"] / 2000 / c["lens"], c["pixels"][1] * c["um"] / 2000 / c["lens"]


def hit(role, q, xy):
    """畫面中心和四個角落照到桌面的點。沒照到桌面就回傳 None。"""
    p, right, down, fwd = pose(role, q, xy)
    w, h = half(role)
    out = []
    for a, b in ((0, 0), (-1, -1), (1, -1), (1, 1), (-1, 1)):
        d = _add(fwd, (right, a * w), (down, b * h))
        if d[2] > -.15 or p[2] <= 0:        # 幾乎水平或朝上
            return None
        out.append(_add(p, (d, p[2] / -d[2])))
    return out


def describe(role, q, xy):
    """(文字, 正常嗎)"""
    pts = hit(role, q, xy)
    if not pts:
        return tr("沒有照到桌面"), False
    p = pose(role, q, xy)[0]
    far = lambda a, b: sum((m - n) ** 2 for m, n in zip(a, b)) ** .5 * 100
    d = far(p, pts[0])
    t = tr("距離 %.0f cm　看到 %.1f x %.1f cm") % (d, far(pts[1], pts[2]), far(pts[2], pts[3]))
    if d < C.CAMERAS[role]["near"] / 10:
        return t + tr("\n太近，會模糊 (最近 %.0f cm)") % (C.CAMERAS[role]["near"] / 10), False
    return t, True


def objects():
    """桌上的範例方塊。"""
    M = Mesh()
    for (x, y), col in CUBES:
        M.box((x, y, 0), Z, X, Y, CUBE, CUBE, CUBE, col)
    return M


def rig():
    """外面那台相機的外形。"""
    M, p = Mesh(), C.CAMERAS["out"]["pos"]
    M.box(_add(p, (Z, .036)), Z, X, Y, .042, .029, .029, (178, 186, 194))
    M.disc(_add(p, (Z, .018)), X, Y, Z, .017, .036, (52, 57, 63), k=3)
    M.box((p[0], p[1] - .30, p[2] + .09), Y, X, Z, .60, .03, .03, (120, 128, 136))
    return M


class Pane(tk.Canvas):
    """一台相機的畫面。"""

    def __init__(self, parent, role, width=232):
        px = C.CAMERAS[role]["pixels"]
        self.role, self.W, self.H, self.img = role, width, round(width * px[1] / px[0]), None
        super().__init__(parent, width=self.W, height=self.H, bg="#0d1014", highlightthickness=0)

    def live(self, frame):
        from .camera import ppm, shrink
        self.img = tk.PhotoImage(data=ppm(shrink(frame, self.W, self.H)))
        self.delete("all")
        self.create_image(self.W / 2, self.H / 2, image=self.img)
        self.cross()

    def cross(self):
        x, y = self.W / 2, self.H / 2
        self.create_line(x - 9, y, x + 9, y, fill="#ff3df2", width=2)
        self.create_line(x, y - 9, x, y + 9, fill="#ff3df2", width=2)

    def render(self, q, xy, grip):
        """從相機的位置看出去。"""
        self.delete("all")
        p, right, down, fwd = pose(self.role, q, xy)
        w, h = half(self.role)
        kx, ky, W, H = self.W / 2 / w, self.H / 2 / h, self.W, self.H

        def see(v):
            d = (v[0] - p[0], v[1] - p[1], v[2] - p[2])
            z = dot(d, fwd)
            return None if z < .004 else (W / 2 + dot(d, right) / z * kx, H / 2 + dot(d, down) / z * ky, z)
        on = lambda S: None not in S and max(s[0] for s in S) > 0 and min(s[0] for s in S) < W and max(s[1] for s in S) > 0 and min(s[1] for s in S) < H
        G = hit(self.role, q, xy)                                                   # 只畫看得到的那一塊桌面
        box = [(int(min(v[k] for v in G) // .025), int(max(v[k] for v in G) // .025) + 1) for k in (0, 1)] if G else [(-16, 28), (-16, 16)]
        for i in range(max(-16, box[0][0]), min(28, box[0][1])):                    # 桌面，每格 2.5 cm
            for j in range(max(-16, box[1][0]), min(16, box[1][1])):
                a, b, s = i * .025, j * .025, .025
                S = [see((a, b, 0)), see((a + s, b, 0)), see((a + s, b + s, 0)), see((a, b + s, 0))]
                if p[2] > 0 and on(S):
                    self.create_polygon(*[c for t in S for c in t[:2]], fill="#86a39b" if (i + j) % 2 else "#7d9a92", outline="")
        out = []
        for quads in (objects().quads, scene.quads(), model(q, xy, grip, camera=False).quads):
            for P, n, col, bias in quads:
                v = P[0]
                if n[0] * (p[0] - v[0]) + n[1] * (p[1] - v[1]) + n[2] * (p[2] - v[2]) <= 0:
                    continue
                S = [see(v) for v in P]
                if on(S):
                    g = .62 + .38 * max(0.0, n[2])
                    out.append((sum(s[2] for s in S) / len(S) + bias, S, "#%02x%02x%02x" % tuple(min(255, int(c * g)) for c in col)))
        out.sort(key=lambda t: -t[0])
        for _, S, c in out:
            self.create_polygon(*[k for s in S for k in s[:2]], fill=c, outline=c)
        self.cross()
