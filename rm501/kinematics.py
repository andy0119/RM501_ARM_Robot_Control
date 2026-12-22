"""RM-501 正逆運動學。q = [q1..q5] deg，全 0 = 手臂和夾爪全部打直朝上。座標相對底座，z=0 是桌面。"""
from .lang import tr
from math import acos, atan2, cos, degrees, hypot, isfinite, radians, sin
from . import config as C


class Unreachable(ValueError):
    pass


def fk(q, tool=0.0):
    """回傳 (x, y, z, pitch)。pitch = 夾爪俯仰角，0 是水平，-90 是朝下。tool = 工具比指尖多出的長度 m。"""
    e1 = 90 + q[1]
    e2 = e1 + q[2]
    p = e2 + q[3]
    c = lambda a: cos(radians(a))
    s = lambda a: sin(radians(a))
    r = C.A2 * c(e1) + C.A3 * c(e2) + (C.D5 + tool) * c(p)
    z = C.H + C.A2 * s(e1) + C.A3 * s(e2) + (C.D5 + tool) * s(p)
    return r * c(q[0]), r * s(q[0]), z, p


def _solve(x, y, z, pitch, roll, tool=0.0):
    d5 = C.D5 + tool
    rt = hypot(x, y)
    rw = rt - d5 * cos(radians(pitch))
    zw = z - d5 * sin(radians(pitch)) - C.H
    L = hypot(rw, zw)
    if rt < .001 or rw < -.08:
        raise Unreachable(tr("目標太靠近底座"))
    if L > C.A2 + C.A3:
        raise Unreachable(tr("目標太遠，手臂搆不到"))
    if L < abs(C.A2 - C.A3):
        raise Unreachable(tr("目標太近，手臂折不進去"))
    clip = lambda v: max(-1.0, min(1.0, v))
    g = degrees(acos(clip((C.A2 ** 2 + C.A3 ** 2 - L ** 2) / (2 * C.A2 * C.A3))))
    b = degrees(acos(clip((C.A2 ** 2 + L ** 2 - C.A3 ** 2) / (2 * C.A2 * L))))
    e1 = degrees(atan2(zw, rw)) + b
    q3 = g - 180
    q = [degrees(atan2(y, x)), e1 - 90, q3, pitch - (e1 + q3), roll]
    check_limits(q)
    return q


def check_limits(q):
    if len(q) != 5 or not all(isfinite(v) for v in q):
        raise ValueError(tr("需要 5 個有效的角度"))
    for i, v in enumerate(q):
        if not C.QMIN[i] - 1e-6 <= v <= C.QMAX[i] + 1e-6:
            raise Unreachable(tr("第 %d 軸需要 %.1f 度，超出極限 [%.1f, %.1f]")
                              % (i + 1, v, C.QMIN[i], C.QMAX[i]))


AUTO = list(range(-90, 91)) + list(range(-91, -136, -1))     # 自動找俯仰的順序：先朝下，再慢慢抬高


def ik(x, y, z, pitch=None, roll=0.0, tool=0.0, near=None):
    """逆運動學。pitch=None 時從 -90 (朝下) 開始自動找可行角度；給 near 就從最接近 near 的找起。到不了會丟 Unreachable。"""
    if not all(isfinite(v) for v in (x, y, z, roll)):
        raise ValueError(tr("座標含有無效數字"))
    if pitch is not None:
        return _solve(x, y, z, pitch, roll, tool)
    best = under = None
    for p in AUTO if near is None else [near] + sorted(AUTO, key=lambda a: abs(a - near)):
        try:
            q = _solve(x, y, z, p, roll, tool)
        except Unreachable as e:
            best = best or e
            continue
        if lowest(q, tool) >= -.01:
            return q
        under = under or q                      # 手腕會低於桌面，有別的角度就不用這個
    if under:
        return under
    raise Unreachable(str(best) if tr("第") not in str(best) else tr("這個位置超出手臂能彎的範圍"))


def route(q0, q1):
    """從 q0 到 q1 要經過的姿勢。直接走會碰到桌面時，中間加上抬高的點。"""
    try:
        check_clearance(q0, q1)
        return [q1]
    except Unreachable as e:
        first = e
    a, b = fk(q0), fk(q1)
    for up in (.03, .06, .1, .15, .2, .3):
        try:
            over = [ik(x, y, max(z, 0) + up, None, r, near=p) for (x, y, z, p), r in ((a, q0[4]), (b, q1[4]))]
            for way in ([over[1], q1], over + [q1]):
                try:
                    for u, v in zip([q0] + way, way):
                        check_clearance(u, v)
                    return way
                except Unreachable:
                    pass
        except Unreachable:
            pass
    up = [[q[0], 0.0, a3, -90.0, q[4]] for a3 in (-45.0, 0.0) for q in (q0, q1)]       # 最後的辦法：站直再過去
    for way in (up[:2] + [q1], up[2:] + [q1]):
        try:
            for u, v in zip([q0] + way, way):
                check_clearance(u, v)
            return way
        except Unreachable:
            pass
    raise first


def _can(x, y, z, pitch=None, step=5):
    for p in range(-135, 91, step) if pitch is None else [pitch]:
        try:
            return lowest(_solve(x, y, z, p, 0.0)) >= -.01
        except Unreachable:
            pass
    return False


def reach(x, y, z, axis, pitch=None):
    """另外兩軸不變時，axis (0 X、1 Y、2 Z) 可以到的範圍 (mm，10 的倍數)。有好幾段就取離目前最近的，都到不了回傳 None。"""
    t, runs = [x, y, z], []
    now = t[axis] * 1000
    for v in range(0 if axis == 2 else -600, 801 if axis == 2 else 601, 10):
        t[axis] = v / 1000
        if _can(*t, pitch, 1):
            if runs and runs[-1][1] == v - 10:
                runs[-1][1] = v
            else:
                runs.append([v, v])
    return min(runs, key=lambda r: max(r[0] - now, now - r[1], 0)) if runs else None


def nearest(x, y, z):
    """離目標最近、確定到得了的位置 (m)。"""
    a, r, best = atan2(y, x), hypot(x, y), None
    lo, hi = radians(C.QMIN[0]), radians(C.QMAX[0])
    if not lo <= a <= hi:           # A1 兩邊範圍不一樣大，轉過去比較近的那一頭才對
        a = min((lo, hi), key=lambda v: -cos(a - v))
    for i in range(10, 601, 10):
        for j in range(0, 801, 10):
            d = hypot(i / 1000 - r, j / 1000 - z)
            if (best is None or d < best[0]) and _can(i / 1000, 0, j / 1000):
                best = (d, i / 1000, j / 1000)
    return best[1] * cos(a), best[1] * sin(a), best[2]


def lowest(q, tool=0.0):
    """腕部、夾爪指尖、工具尖端之中最低的高度。"""
    z, p = fk(q)[2:]
    k = sin(radians(p))
    return min(z, z + tool * k, z - C.D5 * k)


def check_clearance(a, b, floor=-0.01, tool=0.0):
    """5 軸同步移動時，途中指尖或腕部不能低於桌面 (容許 1 cm)。從更低處往上離開則允許。"""
    za = lowest(a, tool)
    for k in range(1, 41):
        q = [u + (v - u) * k / 40 for u, v in zip(a, b)]
        low = lowest(q, tool)
        if low < floor and low < min(za, floor) - 1e-6:
            raise Unreachable(tr("途中指尖會低於桌面 (%.0f mm)，請加一個較高的中間點") % (low * 1000))


def line(q0, x, y, z, pitch=None, roll=None, tool=0.0):
    """指尖從姿勢 q0 直線走到 (x, y, z) m，俯仰和旋轉平均變化。回傳沿線最多 1 mm 一點的關節角度。
    pitch=None 時盡量維持不變，做不到才找最接近的角度。"""
    roll = q0[4] if roll is None else roll
    try:
        here = _solve(*fk(q0, tool), q0[4], tool)
    except Unreachable:
        here = None
    if here is None or q0[2] > -2 or max(abs(u - v) for u, v in zip(here, q0)) > .6:
        raise Unreachable(tr("目前的姿勢不能開始走直線 (手臂太直或太靠近底座)，前面先加一行 PTP"))
    if pitch is not None:
        return _line(q0, x, y, z, pitch, roll, tool)
    p, first = fk(q0, tool)[3], None
    for d in [0] + [k * j for j in range(1, 61) for k in (1, -1)]:
        try:
            return _line(q0, x, y, z, p + d, roll, tool)
        except Unreachable as e:
            first = first or e
    raise first


def _line(q0, x, y, z, pitch, roll, tool):
    a, b = list(fk(q0, tool)) + [q0[4]], [x, y, z, pitch, roll]
    if not all(isfinite(v) for v in b):
        raise ValueError(tr("座標含有無效數字"))
    try:
        _solve(*b, tool)
    except Unreachable as e:
        raise Unreachable(tr("直線的終點到不了，%s") % e)
    d = hypot(x - a[0], y - a[1], z - a[2])
    n = max(2, min(5000, int(max(d / .001, abs(pitch - a[3]) / .25, abs(roll - a[4]) / .25)) + 1))
    low = lambda p: min(p[2], p[2] - tool * sin(radians(p[3])), p[2] - (C.D5 + tool) * sin(radians(p[3])))
    out, first = [list(q0)], min(a[2], low(a))
    for k in range(n + 1):
        p = [u + (v - u) * k / n for u, v in zip(a, b)]
        try:
            q = _solve(*p, tool)
        except Unreachable as e:
            raise Unreachable(tr("直線走到 %d%% 時%s。可以改用 PTP，或換一個 P (夾爪俯仰)") % (100 * k // n, e))
        if low(p) < -0.01 and low(p) < first - 1e-6:
            raise Unreachable(tr("直線途中會低於桌面 (%.0f mm)") % (low(p) * 1000))
        if max(abs(u - v) for u, v in zip(q, out[-1])) > 1.0:
            raise Unreachable(tr("直線經過手臂打直或底座正上方的位置，關節會轉太快。請改用 PTP"))
        out.append(q)
    return out[1:]
