"""鏡頭座標轉換：畫面上的點 -> 手臂座標。需要: pip install opencv-python numpy
   校正板放在桌上不動。手臂鏡頭 (眼在手) 換不同姿勢拍，外面鏡頭 (眼離手) 也拍同一張板子，兩台一起算出來。
   座標都相對手臂底座 (m)，和面板的 X Y Z 相同。4x4 矩陣 T[a<-b] 把 b 座標換成 a 座標。"""
from .lang import tr
import json
import os
import threading
import time
from math import atan2, cos, degrees, radians, sin
import cv2
import numpy as np
from . import camview
from . import charuco as Q
from . import config as C
from .kinematics import Unreachable, check_clearance, ik, route
from .view3d import joints

FILE = os.path.join(Q.FOLDER, "handeye.json")
LEAST = 8                       # 手臂鏡頭至少要拍幾個姿勢
GOOD, OKAY = 1.0, 3.0           # 板子上的平均誤差 (mm)
TILT, ROLL = 8.0, 40.0          # 姿勢之間的斜度、自轉至少要差幾度，不然算不準


# ---------- 矩陣 ----------
def mat(rvec, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = cv2.Rodrigues(np.asarray(rvec, float).reshape(3, 1))[0], np.ravel(t)
    return T


def vec(T):
    return np.r_[cv2.Rodrigues(T[:3, :3])[0].ravel(), T[:3, 3]]


def inv(T):
    R, out = T[:3, :3].T, np.eye(4)
    out[:3, :3], out[:3, 3] = R, -R @ T[:3, 3]
    return out


def hand(q):
    """T[底座<-手腕]：原點在手腕轉軸，Z 朝夾爪，跟著 A5 轉。"""
    a, e, r = radians(q[0]), radians(90 + q[1] + q[2] + q[3]), radians(q[4])
    u, n = np.array([cos(a), sin(a), 0]), np.array([-sin(a), cos(a), 0])
    z, up = u * cos(e) + np.array([0, 0, sin(e)]), -u * sin(e) + np.array([0, 0, cos(e)])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = np.column_stack([n * cos(r) + up * sin(r), -n * sin(r) + up * cos(r), z]), joints(q)[2]
    return T


def nominal(role):
    """config.py 裡估計的相機位置。hand 是 T[手腕<-相機]，out 是 T[底座<-相機]。"""
    q = C.HOME_POSE
    p, right, down, fwd = camview.pose(role, q, (0, 0))
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = np.column_stack([right, down, fwd]), p
    return inv(hand(q)) @ T if role == "hand" else T


def lens(role):
    """鏡頭校正 (4_calibrate.py) 的結果: (K, dist, 影像大小, 板子的實際比例)。沒做過回傳 None。"""
    got = Q.load(role)
    if got is None:
        return None
    try:
        with open(os.path.join(Q.FOLDER, role + ".json"), encoding="utf-8") as f:
            k = float(json.load(f).get("board_scale", 1.0))
    except (OSError, ValueError):
        k = 1.0
    return got + (k,)


# ---------- 校正 ----------
def _lm(f, x):
    """最小平方 (Levenberg-Marquardt)。回傳 (x, 誤差)。"""
    x, lam = np.array(x, float), 1e-3
    r = f(x)
    for _ in range(60):
        J = np.column_stack([(f(x + d) - r) / 1e-6 for d in np.eye(len(x)) * 1e-6])
        A, g = J.T @ J, J.T @ r
        while lam < 1e9:
            new = x - np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-12), g)
            rn = f(new)
            if rn @ rn < r @ r:
                break
            lam *= 5
        else:
            break
        done = (r @ r - rn @ rn) < 1e-9 * (r @ r)
        x, r, lam = new, rn, max(1e-9, lam / 5)
        if done:
            break
    return x, r


class Shot:
    """一張拍到校正板的照片。q = 拍的時候手臂的角度。"""

    def __init__(self, seen, q, cam):
        self.K, self.dist, _, k = cam
        self.board, self.q, self.pts, self.obj = seen.board, list(q), seen.pts.astype(float), seen.obj.astype(float) * k / 1000
        seen.pose(self.K, self.dist)
        self.T = mat(seen.rvec, seen.tvec * k / 1000)       # T[相機<-板子]

    def miss(self, T):
        """板子在 T[相機<-板子] 時，每個角點差幾像素。"""
        v = vec(T)
        return cv2.projectPoints(self.obj, v[:3], v[3:], self.K, self.dist)[0].reshape(-1, 2) - self.pts

    def mm(self, T):
        """miss 換算成板子上的平均誤差 (mm)。"""
        return float(np.sqrt((self.miss(T) ** 2).sum(1).mean()) / self.K[0, 0] * abs(T[2, 3]) * 1000)


def spread(shots):
    """手臂各姿勢之間最大差幾度：(鏡頭方向的斜度, 繞鏡頭軸的自轉)。兩個都要夠大才算得準。"""
    Z = [hand(s.q)[:3, 2] for s in shots]
    tilt = max((degrees(np.arccos(np.clip(a @ b, -1, 1))) for a in Z for b in Z), default=0)
    r = [s.q[4] for s in shots]
    return tilt, max(r) - min(r) if r else 0


def solve(shots, outs):
    """shots = 手臂鏡頭拍的，outs = 外面鏡頭拍的 (可以沒有)。回傳校正結果 dict。"""
    if len(shots) < LEAST:
        raise ValueError(tr("手臂鏡頭至少要 %d 張，現在 %d 張") % (LEAST, len(shots)))
    if len({s.board for s in shots + outs}) > 1:
        raise ValueError(tr("兩台鏡頭拍到的不是同一塊板子，請按「重來」"))
    tilt, roll = spread(shots)
    if tilt < TILT or roll < ROLL:
        raise ValueError(tr("姿勢變化太少：斜度差 %.0f 度 (要 %.0f)，A5 自轉差 %.0f 度 (要 %.0f)") % (tilt, TILT, roll, ROLL))

    def fit(use, x):
        """每張照片算一票：平均差 0.5 mm 當成 1。手臂能換的角度不多，所以再加上「板子平放在桌面」這個已知條件。"""
        def f(x):
            B = mat(x[6:9], x[9:])
            out = [np.array([B[0, 2], B[1, 2]]) / radians(1.5), [B[2, 3] / .005]]
            for s in use:
                T = inv(hand(s.q) @ mat(x[:3], x[3:6])) @ B
                out.append(s.miss(T).ravel() / (.0005 * s.K[0, 0] / max(.05, abs(T[2, 3])) * len(s.pts) ** .5))
            return np.concatenate(out)
        return _lm(f, x)
    X0, best = nominal("hand"), None
    for s in shots[::max(1, len(shots) // 4)]:              # 從幾張不同的照片開始算，取最好的
        got = fit(shots, np.r_[vec(X0), vec(hand(s.q) @ X0 @ s.T)])
        if best is None or got[1] @ got[1] < best[1] @ best[1]:
            best = got
    err = lambda x, s: s.mm(inv(hand(s.q) @ mat(x[:3], x[3:6])) @ mat(x[6:9], x[9:]))
    e = [err(best[0], s) for s in shots]
    use = [s for s, v in zip(shots, e) if v <= max(1.0, 3 * float(np.median(e)))]       # 拍的時候晃到的不要
    if LEAST <= len(use) < len(shots):
        best = fit(use, best[0])
    else:
        use = shots
    x = best[0]
    X, B = mat(x[:3], x[3:6]), mat(x[6:9], x[9:])
    up = B[:3, 2] * (1 if B[2, 2] > 0 else -1)              # 板子座標的 Z 朝桌子裡面，要反過來
    lean, off = degrees(np.arccos(np.clip(up[2], -1, 1))), B[2, 3] * 1000
    if lean > 5 or abs(off) > 20:
        raise ValueError(tr("算出來的板子斜 %.0f 度、離桌面 %.0f mm，不合理。檢查手臂原點有沒有校正，板子有沒有平放在桌上") % (lean, off))
    out = dict(hand=X.tolist(), board=B.tolist(), up=up.tolist(), photos=len(use), dropped=len(shots) - len(use),
               error_mm=round(float(np.sqrt(np.mean([err(x, s) ** 2 for s in use]))), 2),
               out=None, date=time.strftime("%Y-%m-%d %H:%M"))
    if outs:
        f = lambda v: np.concatenate([s.miss(mat(v[:3], v[3:])).ravel() for s in outs])
        v = min((_lm(f, vec(s.T)) for s in outs), key=lambda t: t[1] @ t[1])[0]
        T = mat(v[:3], v[3:])
        out["out"], out["out_error_mm"] = (B @ inv(T)).tolist(), round(max(s.mm(T) for s in outs), 2)
    return out


def save(cal):
    os.makedirs(Q.FOLDER, exist_ok=True)
    with open(FILE, "w", encoding="utf-8") as f:
        json.dump(cal, f, indent=1)


def load():
    try:
        with open(FILE, encoding="utf-8") as f:
            d = json.load(f)
        if np.shape(d["hand"]) == np.shape(d["board"]) == (4, 4) and len(d["up"]) == 3 and "out" in d:
            return d
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return None


# ---------- 畫面 -> 手臂座標 ----------
def camera(cal, role, q):
    """T[底座<-相機]"""
    if role == "hand":
        return hand(q) @ np.array(cal["hand"])
    if cal["out"] is None:
        raise ValueError(tr("外面鏡頭還沒校正：拍校正板時，外面鏡頭也要看得到板子"))
    return np.array(cal["out"])


def to_table(T, cam, cal, px, h=0.0):
    """畫面上的點 (像素) -> 桌面上方 h (m) 那一層的座標。px 是 n x 2，回傳 n x 3。"""
    p = cv2.undistortPoints(np.asarray(px, np.float64).reshape(-1, 1, 2), cam[0], cam[1]).reshape(-1, 2)
    d = np.column_stack([p, np.ones(len(p))]) @ T[:3, :3].T
    up = np.array(cal["up"])
    k = ((np.array(cal["board"])[:3, 3] + up * h - T[:3, 3]) @ up) / (d @ up)
    if not (np.isfinite(k).all() and (k > 0).all()):
        raise ValueError(tr("鏡頭沒有朝向桌面"))
    return T[:3, 3] + d * k[:, None]


def to_pixel(T, cam, p):
    """手臂座標 (m) -> 畫面上的點。"""
    v = vec(inv(T))
    return cv2.projectPoints(np.asarray(p, float).reshape(-1, 1, 3), v[:3], v[3:], cam[0], cam[1])[0].reshape(-1, 2)


class Thing:
    """找到的物體：中心 (m)、長短邊 (mm)、長邊的方向 (度)、畫面上的輪廓。
    top、low = 輪廓投影到頂面、桌面的座標。斜著看會連側面一起拍到，兩個重疊的部分才是物體真正的底面積。"""

    def __init__(self, edge, top, low, h):
        self.edge, self.top, self.low, self.h, self.part = edge, top, low, h, False      # part = 只看到一部分
        self.color = ""
        P = [cv2.convexHull((p[:, :2] * 1000 - top[0, :2] * 1000).astype(np.float32)) for p in (top, low)]
        area, both = cv2.intersectConvexConvex(*P)
        (x, y), (a, b), t = cv2.minAreaRect(both if area > .2 * cv2.contourArea(P[0]) else P[0])
        if a < b:
            a, b, t = b, a, t + 90
        self.x, self.y, self.z = float(x / 1000 + top[0, 0]), float(y / 1000 + top[0, 1]), float(top[:, 2].mean())
        self.turn = 90 if a < 1.2 * b else 180                  # 接近正方形的話，轉 90 度看起來一樣
        self.size, self.angle = (a, b), (t + self.turn / 2) % self.turn - self.turn / 2


WIDE = 340                      # 找物體時先把畫面縮到大約這麼寬。比過 6 種做法：快 10 倍以上，位置最多差 0.03 mm


NAMES = ("紅", "橘", "黃", "綠", "藍", "紫", "粉紅", "黑", "灰", "白")
COLORS = tuple(tr(n) for n in NAMES)


def color_name(lab):
    """LAB 平均值 -> 顏色的名稱，讓人在清單裡分得出是哪一個。"""
    L, a, b = float(lab[0]) / 2.55, float(lab[1]) - 128, float(lab[2]) - 128
    if np.hypot(a, b) < 12:
        return tr("黑") if L < 35 else tr("白") if L > 78 else tr("灰")
    t = degrees(atan2(b, a)) % 360
    return next(n for m, n in ((15, tr("粉紅")), (52, tr("紅")), (75, tr("橘")), (115, tr("黃")), (190, tr("綠")), (300, tr("藍")), (335, tr("紫")), (361, tr("粉紅"))) if t < m)


class Small:
    """縮小並轉成 LAB 的畫面。空桌面只要算一次，之後每張都可以用。"""

    def __init__(self, img):
        self.shape, self.k = img.shape, max(1, round(img.shape[1] / WIDE))
        a = cv2.resize(img, None, fx=1 / self.k, fy=1 / self.k, interpolation=cv2.INTER_AREA) if self.k > 1 else img
        self.lab = cv2.GaussianBlur(cv2.cvtColor(a, cv2.COLOR_RGB2LAB), (0, 0), max(.6, 2 / self.k))


def things(img, T, cam, cal, h, empty=None, cut=False):
    """找畫面裡的物體，大的在前面。empty = 空桌面 (照片或 Small)；沒有的話用畫面四周的顏色當桌面。
    cut=True：只看到一部分的也要 (用來決定往哪邊移、夾的時候避開)。"""
    s = Small(img)
    a = s.lab
    if empty is not None and not isinstance(empty, Small):
        empty = Small(empty)
    if empty is not None and empty.shape == s.shape:
        b = empty.lab
    else:
        b = np.median(np.concatenate([a[:4].reshape(-1, 3), a[-4:].reshape(-1, 3), a[:, :4].reshape(-1, 3), a[:, -4:].reshape(-1, 3)]), axis=0)
        b = np.full_like(a, np.round(b).astype(np.uint8))
    d = cv2.absdiff(a, b).astype(np.float32)
    d = np.minimum(np.sqrt((d * d).sum(2)), 255).astype(np.uint8)
    t = max(18, cv2.threshold(d, 0, 255, cv2.THRESH_OTSU)[0] * .8)
    k = np.ones((3, 3), np.uint8)
    m = cv2.morphologyEx(cv2.morphologyEx((d > t).astype(np.uint8), cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE, k)
    H, W = m.shape
    out = []
    for c in sorted(cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea, reverse=True)[:20]:
        x, y, w, v = cv2.boundingRect(c)
        part = x <= 1 or y <= 1 or x + w >= W - 1 or y + v >= H - 1
        if cv2.contourArea(c) < .0015 * W * H or part and not cut:      # 太小，或只看到一部分
            continue
        on = np.zeros((v, w), np.uint8)
        cv2.drawContours(on, [c - (x, y)], -1, 1, -1)
        on = cv2.erode(on, k, iterations=2)
        shade = cv2.mean(a[y:y + v, x:x + w], on if on.any() else None)
        c = (c.reshape(-1, 2) + .5) * s.k - .5
        out.append(Thing(c, to_table(T, cam, cal, c, h), to_table(T, cam, cal, c), h))
        out[-1].part, out[-1].color = part, color_name(shade)
    return out


def shapes(mask, T, cam, cal, h):
    """遮罩 (True = 物體) 裡的每一塊，大的在前面。"""
    m, out = mask.astype(np.uint8), []
    H, W = m.shape
    for c in sorted(cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea, reverse=True)[:20]:
        x, y, w, v = cv2.boundingRect(c)
        if cv2.contourArea(c) < .0015 * W * H:
            break
        c = c.reshape(-1, 2).astype(float)
        out.append(Thing(c, to_table(T, cam, cal, c, h), to_table(T, cam, cal, c), h))
        out[-1].part = x <= 1 or y <= 1 or x + w >= W - 1 or y + v >= H - 1
    return out


class Tracker:
    """連續追蹤一個物體：認出下一張畫面裡的同一個，並估計它移動多快。
    做法參考 AnyGrasp：比位置和方向找出同一個，再用最近幾張算出接下來會在哪裡。"""
    KEEP, JUMP = 10, .03                # 記最近幾張、兩張之間最多移動多遠 (m)

    def __init__(self, thing, now):
        self.log, self.thing, self.lost = [(now, thing.x, thing.y)], thing, 0

    def cost(self, t, now):
        """和預測的位置差多少 (m)。大小、方向不像也算進去，兩個東西靠近時才不會認錯。"""
        x, y = self.at(now)
        turn = abs((t.angle - self.thing.angle + 45) % 90 - 45)
        return np.hypot(t.x - x, t.y - y) + .1 * .01 * turn / 10 + abs(t.size[0] - self.thing.size[0]) / 5000 + abs(t.size[1] - self.thing.size[1]) / 5000 + (.008 if t.color != self.thing.color else 0)

    def feed(self, found, now):
        """給新的一張找到的物體。回傳同一個物體，沒看到回傳 None。"""
        got = min(found, key=lambda t: self.cost(t, now), default=None)
        if got is None or self.cost(got, now) > self.JUMP:
            self.lost += 1
            return None
        self.thing, self.lost = got, 0
        self.log = (self.log + [(now, got.x, got.y)])[-self.KEEP:]
        return got

    def speed(self):
        """(vx, vy) m/s。"""
        a = np.array(self.log)
        if len(a) < 4 or a[-1, 0] - a[0, 0] < .05:
            return np.zeros(2)
        t = a[:, 0] - a[:, 0].mean()
        return (t @ (a[:, 1:] - a[:, 1:].mean(0))) / (t @ t)

    def at(self, now):
        """now 這個時間會在哪裡 (m)。停著的物體不會因為雜訊飄走。"""
        v, (t, x, y) = self.speed(), self.log[-1]
        if np.hypot(*v) < .002:
            return x, y
        dt = min(.5, now - t)
        return x + v[0] * dt, y + v[1] * dt


# ---------- 手臂要站在哪裡拍 ----------
def aim(X, x, y, z, far, pitch, roll):
    """鏡頭正對 (x, y, z)、離 far (m) 的關節角度。X = T[手腕<-相機]。"""
    goal, a1 = np.array([x, y, z]), degrees(atan2(y, x))
    for _ in range(40):
        R = hand([a1, 0, 0, pitch - 90, roll])[:3, :3]      # 方向只和 A1、俯仰、自轉有關，先算出手腕要在哪裡
        w = goal - R @ (X[:3, 3] + X[:3, 2] * far)
        new = degrees(atan2(w[1], w[0]))
        if abs(new - a1) < .001:
            return ik(*(w + R[:, 2] * C.D5), pitch, roll)
        a1 = new
    raise Unreachable(tr("算不出拍照的位置"))


def _safe(q0, q):
    """鏡頭比夾爪高，拍照的距離又遠，只要夾爪和手腕不碰桌面就可以。"""
    way = route(q0, q)
    for a, b in zip([q0] + way, way):
        check_clearance(a, b)
    return q


def look(X, x, y, z, q0, near=None):
    """手臂鏡頭看 (x, y, z) 的姿勢：盡量從正上方看，搆不到才斜著看。"""
    near = near or C.CAMERAS["hand"]["near"] / 1000
    for pitch in np.arange(-90, -44, 2.5):
        for far in np.arange(near + .01, near + .11, .01):
            for roll in (0.0, 90.0, -90.0, 45.0, -45.0):
                try:
                    return _safe(q0, aim(X, x, y, z, far, pitch, roll))
                except Unreachable:
                    pass
    raise Unreachable(tr("手臂鏡頭看不到這個位置，太遠或太靠近底座"))


def poses(X, B, size, q0, n=14):
    """自動拍校正板用的姿勢。鏡頭要離桌面 30 cm 以上，手臂幾乎折到底，同一點能斜的角度很少，
    所以看板子的不同位置來換角度，再挑差最多的 n 個，排成走得最短的順序。B = T[底座<-板子]，size = 板子寬高 (m)。"""
    near, can = C.CAMERAS["hand"]["near"] / 1000, []
    for u in (.2, .35, .5, .65, .8):
        for v in (.25, .5, .75):
            c = (B @ np.array([u * size[0], v * size[1], 0, 1.0]))[:3]
            for far in (near + .01, near + .035, near + .06):
                for roll in (-90.0, -45.0, 0.0, 45.0, 90.0):
                    for pitch in np.arange(-90, -39, 2.5):
                        try:
                            can.append(((pitch / 8, roll / 40, far / .03, u * 2, v * 2), aim(X, *c, far, pitch, roll)))
                        except Unreachable:
                            pass
    got = []
    if can:
        F = np.array([c[0] for c in can])
        gap = np.linalg.norm(F - F.mean(0), axis=1)         # 先拿最邊邊的，之後每次拿離已選的最遠的
        while len(got) < n and gap.max() > 0:
            j = int(gap.argmax())
            d = np.linalg.norm(F - F[j], axis=1)
            gap = np.minimum(gap, d) if got else d
            gap[j] = 0
            try:
                got.append(_safe(q0, can[j][1]))
            except Unreachable:
                pass
    out, q = [], q0
    while got:
        j = min(range(len(got)), key=lambda j: max(abs(a - b) for a, b in zip(q, got[j])))
        q = got.pop(j)
        out.append(q)
    return out


# ---------- 模擬 ----------
class Room:
    """模擬的桌面：校正板、方塊，以及故意和 config.py 差一點的相機位置，練習時看得出來有沒有算對。"""

    def __init__(self, board=(.45, .005, 4.0), cubes=((.484, .047, 25.0), (.450, -.010, -10.0), (.507, -.034, 0.0)), seed=3,
                 tags=((1, .380, .220, 20.0), (2, .330, .330, -35.0), (3, .400, -.200, 5.0))):
        r = np.random.default_rng(seed)
        off = lambda mm, deg: mat(np.radians(r.uniform(-deg, deg, 3)), r.uniform(-mm, mm, 3) / 1000)
        self.true = {"hand": nominal("hand") @ off(6, 2), "out": nominal("out") @ off(8, 1)}
        self.board, self.full, self.show, self.rng = board, tuple(cubes), "board", r
        self.tags = [(Q.TAG.generateImageMarker(n, 140), x, y, t) for n, x, y, t in tags]       # 放置點的標籤：編號、中心、角度
        self.fill()
        self.cams, self.lock = {}, threading.Lock()
        for k in ("hand", "out"):
            c = C.CAMERAS[k]
            (w, h), f = c["pixels"], c["lens"] * 1020 / c["um"]
            self.cams[k] = (np.array([[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1.0]]), np.zeros(5), (w, h), 1.0)
        self.name = max(Q.SIZES, key=lambda n: Q.SIZES[n][0])               # 小格的，鏡頭看得到比較多格
        fw, fh, self.mm, _ = Q.SIZES[self.name]
        self.size, self.px = (fw * self.mm / 1000, fh * self.mm / 1000), 40
        self.tex = cv2.copyMakeBorder(Q.BOARDS[self.name].generateImage((fw * self.px, fh * self.px)), 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=235)

    def fill(self):
        """把方塊放回原位。"""
        self.cubes = list(self.full)

    def take(self, x, y, to=None):
        """夾走 (x, y) 旁邊的方塊。to = 放到哪裡 (x, y, 角度)，沒有就是還夾著。"""
        for i, c in enumerate(self.cubes):
            if c and np.hypot(c[0] - x, c[1] - y) < .01:
                self.cubes[i] = to

    def B(self):
        """T[底座<-板子]：印刷面朝上，X 往手臂的右邊，Y 朝手臂。"""
        x, y, a = self.board
        T = mat((0, 0, radians(a)), (x, y, 0)) @ np.array([[0, -1, 0, 0], [-1, 0, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1.0]])
        T[:3, 3] -= T[:3, :3] @ np.array([self.size[0] / 2, self.size[1] / 2, 0])
        return T

    def view(self, role, q):
        """這台相機現在看到的畫面 (RGB)。"""
        K, dist, (w, h), _ = self.cams[role]
        T = inv(self.true["out"] if role == "out" else hand(q) @ self.true["hand"])
        a = np.full((h, w, 3), 150, np.uint8)
        for t, x, y, turn in self.tags:                         # 16 mm 的標籤，四周 4 mm 白邊
            V = np.array([(-12, 12), (12, 12), (12, -12), (-12, -12)]) / 1000
            p = np.column_stack([V, [0] * 4]) @ mat((0, 0, radians(turn)), (0, 0, 0))[:3, :3].T + (x, y, 0)
            p = p @ T[:3, :3].T + T[:3, 3]
            if p[:, 2].min() < .02:
                continue
            p = (p @ K.T)[:, :2] / p[:, 2:]
            if p[:, 0].max() < 0 or p[:, 0].min() > w or p[:, 1].max() < 0 or p[:, 1].min() > h:
                continue
            t = cv2.copyMakeBorder(t, 35, 35, 35, 35, cv2.BORDER_CONSTANT, value=235)
            M = cv2.getPerspectiveTransform(np.float32([(0, 0), (209, 0), (209, 209), (0, 209)]), p.astype(np.float32))
            on = cv2.warpPerspective(np.full_like(t, 255), M, (w, h)) > 127
            a[on] = cv2.warpPerspective(t, M, (w, h), flags=cv2.INTER_AREA)[on][:, None]
        if self.show == "board":
            P = T @ self.B()
            if (P @ np.array([[0, 0, 0, 1], [self.size[0], 0, 0, 1], [0, self.size[1], 0, 1], [*self.size, 0, 1]]).T)[2].min() > .02:
                k = self.mm / 1000 / self.px
                M = K @ P[:3][:, [0, 1, 3]] @ np.array([[k, 0, -39.5 * k], [0, k, -39.5 * k], [0, 0, 1]])
                t = cv2.GaussianBlur(self.tex, (0, 0), max(.3, .4 * P[2, 3] / K[0, 0] / k))
                on = cv2.warpPerspective(np.full_like(t, 255), M, (w, h)) > 127
                a[on] = cv2.warpPerspective(t, M, (w, h))[on][:, None]
        elif self.show == "cubes":
            s = camview.CUBE / 2
            for i, cube in enumerate(self.cubes):
                if cube is None:                # 已經夾走了
                    continue
                x, y, t = cube
                V = np.array([[sx * s, sy * s, z] for z in (0, 2 * s) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]) @ mat((0, 0, radians(t)), (0, 0, 0))[:3, :3].T + (x, y, 0)
                p = V @ T[:3, :3].T + T[:3, 3]
                if p[:, 2].min() < .02:
                    continue
                p = np.round((p @ K.T)[:, :2] / p[:, 2:] * 16).astype(np.int32)
                col = camview.CUBES[i % len(camview.CUBES)][1]
                for g, f in ((.6, (0, 1, 5, 4)), (.7, (1, 2, 6, 5)), (.6, (2, 3, 7, 6)), (.7, (3, 0, 4, 7)), (1, (4, 5, 6, 7))):       # 頂面最後畫
                    if cv2.contourArea(p[list(f)].astype(np.float32), True) != 0:
                        cv2.fillConvexPoly(a, p[list(f)], [int(c * g) for c in col], cv2.LINE_AA, 4)
        a = cv2.GaussianBlur(a, (0, 0), .7)
        return cv2.add(a, self.rng.integers(0, 6, a.shape, np.uint8))
