"""匯入的 3D 模型 (STL、OBJ)：工件、桌子、鋁架等等。只用來看，不會檢查碰撞。
   檔案會複製到 models 資料夾，位置記在 models/scene.json，下次開啟還在。"""
from .lang import tr
import json
import os
import re
import shutil
import struct
from math import cos, radians, sin
from . import config as C

FOLDER = os.path.join(C._HERE, "models")
MAX_TRI = 1500                              # 太多三角形畫面會卡，超過就簡化
COLORS = ((214, 178, 94), (112, 168, 214), (150, 196, 120), (206, 130, 178), (170, 170, 178))


def read(name):
    """回傳 (點, 三角形)，單位照檔案 (通常是 mm)。"""
    ext = os.path.splitext(name)[1].lower()
    if ext in (".step", ".stp", ".dwg", ".dxf", ".f3d", ".sldprt", ".iges", ".igs", ".ipt"):
        raise ValueError(tr("不能直接讀 %s。請用 Fusion 開啟，再匯出成 STL") % ext)
    if ext not in (".stl", ".obj"):
        raise ValueError(tr("只能匯入 .stl 或 .obj"))
    with open(name, "rb") as f:
        d = f.read()
    index, pts, tris = {}, [], []

    def add(p):
        if p not in index:
            index[p] = len(pts)
            pts.append(p)
        return index[p]
    if ext == ".obj":
        for s in d.decode("utf-8", "replace").splitlines():
            t = s.split()
            if t[:1] == ["v"]:
                pts.append(tuple(float(v) for v in t[1:4]))
            elif t[:1] == ["f"]:
                i = [int(v.split("/")[0]) for v in t[1:]]
                i = [v - 1 if v > 0 else len(pts) + v for v in i]
                tris += [(i[0], i[k], i[k + 1]) for k in range(1, len(i) - 1)]
    elif len(d) >= 84 and len(d) >= 84 + 50 * struct.unpack("<I", d[80:84])[0] and struct.unpack("<I", d[80:84])[0]:
        n = struct.unpack("<I", d[80:84])[0]
        for v in struct.iter_unpack("<12fH", d[84:84 + 50 * n]):
            tris.append((add(v[3:6]), add(v[6:9]), add(v[9:12])))
    else:
        v = [tuple(float(x) for x in m) for m in re.findall(r"vertex\s+(\S+)\s+(\S+)\s+(\S+)", d.decode("ascii", "replace"))]
        tris = [tuple(add(p) for p in v[k:k + 3]) for k in range(0, len(v) - 2, 3)]
    if not tris or not pts or any(i < 0 or i >= len(pts) for t in tris for i in t):
        raise ValueError(tr("檔案裡沒有可以用的面"))
    return pts, tris


def simplify(pts, tris, limit=MAX_TRI):
    """把靠得很近的點合併，直到三角形夠少。外形會粗一點。"""
    if len(tris) <= limit:
        return pts, tris
    lo = [min(p[k] for p in pts) for k in range(3)]
    size = max(max(p[k] for p in pts) - lo[k] for k in range(3)) or 1.0
    cell = size / 60
    while True:
        group, where = {}, []
        for p in pts:
            g = group.setdefault(tuple(int((p[k] - lo[k]) / cell) for k in range(3)), [len(group), 0, 0, 0, 0])
            g[1] += p[0]
            g[2] += p[1]
            g[3] += p[2]
            g[4] += 1
            where.append(g[0])
        seen = {}
        for t in tris:
            a, b, c = (where[i] for i in t)
            if a != b and b != c and a != c:
                seen.setdefault(tuple(sorted((a, b, c))), (a, b, c))
        if len(seen) <= limit:
            return [(g[1] / g[4], g[2] / g[4], g[3] / g[4]) for g in group.values()], list(seen.values())
        cell *= 1.25


class Part:
    def __init__(self, file, pos=(.32, 0, 0), rot=0.0, scale=1.0, color=0):
        """pos = 模型底面中心的位置 (m)，rot = 繞 Z 軸轉幾度，scale = 1 表示檔案單位是 mm。"""
        self.file, self.pos, self.rot, self.scale, self.color = file, list(pos), rot, scale, color
        pts, tris = simplify(*read(os.path.join(FOLDER, file)))
        lo, hi = [min(p[k] for p in pts) for k in range(3)], [max(p[k] for p in pts) for k in range(3)]
        self.size = [b - a for a, b in zip(lo, hi)]
        self.pts = [(p[0] - (lo[0] + hi[0]) / 2, p[1] - (lo[1] + hi[1]) / 2, p[2] - lo[2]) for p in pts]
        v = sum(self.pts[a][0] * (self.pts[b][1] * self.pts[c][2] - self.pts[b][2] * self.pts[c][1])
                + self.pts[a][1] * (self.pts[b][2] * self.pts[c][0] - self.pts[b][0] * self.pts[c][2])
                + self.pts[a][2] * (self.pts[b][0] * self.pts[c][1] - self.pts[b][1] * self.pts[c][0]) for a, b, c in tris)
        self.tris = tris if v >= 0 else [(a, c, b) for a, b, c in tris]             # 面的方向要朝外
        self.key = None

    def quads(self):
        """目前位置的三角形，格式和 view3d.Mesh 相同。沒移動就用上次算好的。"""
        key = (tuple(self.pos), self.rot, self.scale)
        if key != self.key:
            k, c, s = self.scale / 1000, cos(radians(self.rot)), sin(radians(self.rot))
            P = [(self.pos[0] + (x * c - y * s) * k, self.pos[1] + (x * s + y * c) * k, self.pos[2] + z * k) for x, y, z in self.pts]
            out, col = [], COLORS[self.color % len(COLORS)]
            for a, b, d in self.tris:
                u = [P[b][i] - P[a][i] for i in range(3)]
                v = [P[d][i] - P[a][i] for i in range(3)]
                n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
                L = (n[0] ** 2 + n[1] ** 2 + n[2] ** 2) ** .5
                if L > 1e-12:
                    out.append(([P[a], P[b], P[d]], (n[0] / L, n[1] / L, n[2] / L), col, 0.0))
            self.key, self.cache = key, out
        return self.cache


parts = []


def add(name):
    """匯入一個檔案，放在手臂前方的桌面上。"""
    read(name)                                  # 先確定讀得到，再複製
    os.makedirs(FOLDER, exist_ok=True)
    base, ext = os.path.splitext(os.path.basename(name))
    file, n = base + ext, 1
    if os.path.abspath(name) != os.path.abspath(os.path.join(FOLDER, file)):
        while os.path.exists(os.path.join(FOLDER, file)):
            n += 1
            file = "%s_%d%s" % (base, n, ext)
        shutil.copyfile(name, os.path.join(FOLDER, file))
    parts.append(Part(file, color=len(parts)))
    save()
    return parts[-1]


def remove(p):
    parts.remove(p)
    save()


def save():
    os.makedirs(FOLDER, exist_ok=True)
    with open(os.path.join(FOLDER, "scene.json"), "w", encoding="utf-8") as f:
        json.dump([dict(file=p.file, pos=p.pos, rot=p.rot, scale=p.scale, color=p.color) for p in parts], f, ensure_ascii=False, indent=1)


def load():
    """讀回上次的模型。檔案不見的就跳過，回傳跳過的檔名。"""
    parts.clear()
    bad = []
    try:
        with open(os.path.join(FOLDER, "scene.json"), encoding="utf-8") as f:
            rows = json.load(f)
    except (OSError, ValueError):
        return bad
    for r in rows:
        try:
            parts.append(Part(**r))
        except (OSError, ValueError, TypeError):
            bad.append(str(r.get("file")) if isinstance(r, dict) else "?")
    return bad


def quads():
    return [q for p in parts for q in p.quads()]
