"""夾取姿勢：試很多種夾法，每一種打分數，挑最好的。只需要物體的外形和高度，不用深度相機。需要: pip install opencv-python numpy
   評分的想法參考 AnyGrasp (IEEE T-RO 2023)：接觸面要平行、靠近重心、手指不能碰到旁邊的東西、兩指同時碰到物體。
   手臂只有 5 軸，斜著伸過去時夾爪一轉，兩指就會一高一低，所以這一點也要算進去。"""
from .lang import tr
from math import atan2, cos, degrees, radians, sin, tan
import cv2
import numpy as np
from . import config as C
from .kinematics import Unreachable, check_clearance, fk, ik, line, lowest, route

MM = .5                         # 每格 mm
HALF = 130                      # 只看物體周圍這麼遠 (mm)
SIDE = 4.0                      # 夾爪張開時，物體兩邊至少要留的空隙 (mm)
FLOOR = 3.0                     # 指尖最低的地方離桌面至少幾 mm
SLOPE = 20.0                    # 接觸面最多可以斜幾度，再斜會滑掉
LEAN = 20.0                     # 兩指一高一低最多可以差幾度
OFF = 15.0                      # 夾的位置離重心最多幾 mm，再遠拿起來會歪掉
BACK = (.08, .06, .04, .03)     # 夾之前先停在後面多遠 (m)，再直直伸過去


class Grasp:
    """一種夾法。x y z = 指尖中心 (m)，pitch、roll 同面板的 RY (變號)、RX，width = 物體在兩指之間的寬度 (mm)。"""

    def __init__(self, score, x, y, z, pitch, roll, width, q, turn, lean, part):
        self.score, self.x, self.y, self.z, self.pitch, self.roll, self.width = score, x, y, z, pitch, roll, width
        self.q, self.turn, self.lean, self.part, self.pre = q, turn, lean, part, None

    def fingers(self):
        """兩隻手指張開時在桌面上的四個角 (m)，畫圖用。"""
        g, a = C.GRIPPER, radians(self.turn)
        c, s, out = np.array([cos(a), sin(a)]), np.array([-sin(a), cos(a)]), []
        for k in (-1, 1):
            m = np.array([self.x, self.y]) + c * k * (g["open"] + g["thick"]) / 2000
            out.append(np.array([m + c * u * g["thick"] / 2000 + s * v * g["wide"] / 2000 for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))]))
        return out


def _fill(t, o):
    """物體的底面積：頂面和桌面兩個投影重疊的部分。回傳格子圖。"""
    n = int(2 * HALF / MM)
    out = np.full((n, n), 255, np.uint8)
    for p in (t.top, t.low):
        m = np.zeros((n, n), np.uint8)
        cv2.fillPoly(m, [np.round(((p[:, :2] - o) * 1000 + HALF) / MM * 16).astype(np.int32)], 255, shift=4)
        out &= m
    return out


def closing(az, pitch, turn):
    """兩指要沿著桌面上 turn 度的方向合起來，A5 要轉幾度，以及兩指會一高一低幾度。
    夾爪朝正下方時差多少角度就轉多少，斜的時候不是，所以要用投影算。"""
    b, p = radians(az + 90 - turn), radians(pitch)
    r = degrees(atan2(sin(b), -sin(p) * cos(b)))
    r = (r + 90) % 180 - 90                                 # 兩指一樣，差 180 度沒有分別
    return r, degrees(np.arcsin(np.clip(cos(p) * sin(radians(r)), -1, 1)))


def _turns(own):
    """要試的方向：和物體每一條直邊垂直的方向一定試，其他每 15 度試一個 (圓的、不規則的用)。"""
    c = max(cv2.findContours(own, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)
    p = cv2.approxPolyDP(c, 1.5 / MM, True).reshape(-1, 2).astype(float)
    d = np.roll(p, -1, 0) - p
    edge = [(np.hypot(*v), (degrees(atan2(v[1], v[0])) + 90) % 180) for v in d]
    out = [a for n, a in sorted(edge, reverse=True) if n * MM >= 6][:10]
    for a in range(0, 180, 15):
        if all(abs((a - b + 90) % 180 - 90) > 4 for b in out):
            out.append(float(a))
    return out


def _spots(own, other):
    """只看形狀：每個方向、每個位置夾下去的 (分數, 方向, 中心 x y, 寬度, 各項)。單位 mm，原點在圖中央。"""
    g, n, out = C.GRIPPER, own.shape[0], []
    m = cv2.moments(own, True)
    if not m["m00"]:
        return []
    cog, mid, half = np.array([m["m10"], m["m01"]]) / m["m00"], (n - 1) / 2, int(g["wide"] / MM / 2)
    side, rows = int(np.ceil((g["open"] / 2 + g["thick"] + 2) / MM)), np.arange(n)
    for turn in _turns(own):
        M = cv2.getRotationMatrix2D((mid, mid), turn, 1.0)              # 轉到合起來的方向變成水平
        a = cv2.warpAffine(own, M, (n, n), flags=cv2.INTER_NEAREST) > 0
        b = cv2.integral((cv2.warpAffine(other, M, (n, n), flags=cv2.INTER_NEAREST) > 0).astype(np.uint8))
        has = a.any(1)
        left, right, use = a.argmax(1), n - 1 - a[:, ::-1].argmax(1), rows[has]
        c0, back = M @ np.r_[cog, 1], cv2.invertAffineTransform(M)
        for s in range(use[0], use[-1] + 1, max(1, int(2 / MM))):
            y0, y1 = max(0, s - half), min(n, s + half + 1)
            r = rows[y0:y1][has[y0:y1]]
            lo, hi = left[r].min(), right[r].max()
            w, far = (hi - lo + 1) * MM, abs(s - c0[1]) * MM
            if w + 2 * SIDE > g["open"] or far > OFF:
                continue
            c = (lo + hi) / 2                                           # 夾爪置中：兩指同時碰到，才不會把物體推開
            x0, x1 = max(0, int(c) - side), min(n, int(c) + side + 1)
            if b[y1, x1] - b[y0, x1] - b[y1, x0] + b[y0, x0]:            # 手指的地方有別的東西
                continue
            touch, slope, ends = [], 0.0, []
            for e, edge in ((lo, left[r]), (hi, right[r])):
                on = np.abs(edge - e) <= 1.0 / MM
                touch.append(on.sum() / len(on))                       # 手指的寬度有多少真的碰到
                ends.append((r[on].min(), r[on].max()))
                if on.sum() > 6:                                        # 只看碰到的那一段，不然轉角會把斜度抵消掉
                    slope = max(slope, abs(degrees(np.arctan(np.polyfit(r[on], edge[on], 1)[0]))))
            # 兩邊接觸的地方要互相正對。一邊是尖角也可以，但是要頂在另一邊平面的範圍裡
            if slope > SLOPE or max(touch) < .3 or min(ends[0][1], ends[1][1]) - max(ends[0][0], ends[1][0]) < 0:
                continue
            flat, near = (.7 * min(touch) + .3 * max(touch)) * (1 - slope / 25), 1 - far / OFF
            x, y = (back @ np.array([c, s, 1]) - mid) * MM
            out.append((.6 * flat + .4 * near, turn, x, y, w, flat, near))
    return sorted(out, reverse=True)


def grasps(t, others, q0, n=5, fits=None):
    """t = 要夾的物體 (handeye.Thing)，others = 旁邊的東西，只看到一部分的也要給。
    回傳最多 n 種夾法，分數 (0~100) 高的在前面。沒有辦法夾就丟 Unreachable，並說明原因。
    fits(x, y, z, pitch, roll) = 這樣夾可不可以，例如放的地方也要到得了。"""
    g, o, h = C.GRIPPER, np.array([t.x, t.y]), t.h * 1000
    own, u = _fill(t, o), o / np.linalg.norm(o)
    other = np.zeros_like(own)
    for v in others:
        other |= _fill(v, o)
    # 手臂斜著伸過去時，手指上半段比較靠底座，所以旁邊的東西要往外多留一點
    raw, best, tall = _spots(own, other), [], {}
    if not raw:
        if min(t.size) + 2 * SIDE > g["open"]:
            raise Unreachable(tr("物體最窄 %.0f mm，夾爪只能張開 %.0f mm") % (min(t.size), g["open"]))
        raise Unreachable(tr("旁邊的東西太近，手指放不下去") if other.any() else tr("找不到夾得穩的地方"))
    keep, seen = [], {}
    for v in raw:                                                       # 每個方向留 3 個最好的位置，不要擠在一起
        old = seen.setdefault(v[1], [])
        if len(old) < 3 and all(np.hypot(v[2] - a, v[3] - b) > 6 for a, b in old):
            old.append(v[2:4])
            keep.append(v)
    for base, turn, dx, dy, w, flat, near in keep:
        x, y = t.x + dx / 1000, t.y + dy / 1000
        az = degrees(atan2(y, x))
        for pitch in range(-90, -44, 5):
            r, lean = closing(az, pitch, turn)
            if abs(lean) > LEAN:
                continue
            low = (g["open"] / 2 + g["thick"]) * abs(sin(radians(lean))) + g["wide"] / 2 * abs(cos(radians(pitch)) * cos(radians(r)))
            z = max(h / 2, FLOOR + low, h - g["deep"])
            if z > max(h - 4, h * .75):                                 # 指尖要低於頂面，才夾得到
                continue
            if pitch > -90:
                if pitch not in tall:
                    tall[pitch] = [_reachover(m, u, h / tan(radians(-pitch))) for m in (other, own)]
                if _blocked(tall[pitch][0], dx, dy, turn) or _blocked(tall[pitch][1], dx, dy, turn, False):
                    continue
            try:
                q = ik(x, y, z / 1000, pitch, r)
            except Unreachable:
                continue
            if lowest(q) < -.001 or fits and not fits(x, y, z / 1000, pitch, r):
                continue
            level, down, turnless = 1 - abs(lean) / LEAN, 1 - (pitch + 90) / 45, 1 - abs(r - q0[4]) / 270
            score = 100 * (.35 * flat + .25 * near + .2 * level + .1 * down + .1 * turnless)
            best.append(Grasp(score, x, y, z / 1000, pitch, r, w, q, turn, lean, dict(flat=flat, near=near, level=level, down=down)))
    best.sort(key=lambda v: -v.score)
    out = []
    for v in best:
        if any(abs((v.turn - k.turn + 90) % 180 - 90) < 25 and np.hypot(v.x - k.x, v.y - k.y) < .01 for k in out):
            continue                                                    # 和前面的差不多
        v.pre = before(v)
        if v.pre:
            out.append(v)
            if len(out) == n:
                break
    if not out:
        if others:                              # 分清楚是旁邊的東西擋住，還是手臂到不了
            grasps(t, [], q0, 1, fits)
            raise Unreachable(tr("旁邊的東西太近，手指放不下去"))
        raise Unreachable(tr("手臂用夾得到的角度到不了這裡，請把物體移近或轉個方向"))
    return out


def before(v):
    """夾之前先停的姿勢：沿著夾爪的方向退後，再直直伸過去就不會撞到物體。到不了回傳 None。"""
    a, p = atan2(v.y, v.x), radians(v.pitch)
    for d in BACK:
        try:
            x, y, z = v.x - d * cos(p) * cos(a), v.y - d * cos(p) * sin(a), v.z - d * sin(p)
            q = ik(x, y, z, v.pitch, v.roll)
            line(q, v.x, v.y, v.z, v.pitch, v.roll)
            return q
        except Unreachable:
            pass
    return None


# ---------- 去的路徑 ----------
AIR = .010                      # 經過物體上面時至少留的高度 (m)
CAM = .12                       # 離外面鏡頭至少多遠 (m)


def _hits(a, b, target, others, goal, eye, carry=0.0):
    """五軸一起從 a 走到 b，夾爪和手臂鏡頭途中會不會碰到桌上的東西或外面鏡頭。
    carry = 夾著的東西在指尖下面有多長 (m)，它也不能碰到桌面和別的東西。"""
    z0 = fk(a)[2]
    n = max(2, int(max(abs(u - v) for u, v in zip(a, b)) / 1.5) + 1)
    for k in range(n + 1):
        q = [u + (v - u) * k / n for u, v in zip(a, b)]
        x, y, z, p = fk(q)
        c, d = cos(radians(p)), np.array([cos(radians(q[0])), sin(radians(q[0]))])
        s = np.linspace(0, C.D5, 9)                                     # 從指尖往手腕
        r = np.where(s < .07, .040, .075)                               # 粗細。後面那段有手臂鏡頭，比較寬
        P, h = np.array([x, y]) - np.outer(s * c, d), z - s * sin(radians(p)) - r * abs(c)
        if eye is not None and (np.hypot(np.hypot(*(P - eye[:2]).T), z - s * sin(radians(p)) - eye[2]) < CAM).any():
            return True
        near = np.linalg.norm(np.array([x, y, z]) - goal) < .025        # 已經在物體前面，接下來就是直直伸過去
        h[0] = min(h[0], z - carry)
        if carry and not near and z < min(carry, z0 - 1e-6):
            return True
        for t in others + ([] if near or target is None else [target]):
            if ((h < t.h + AIR) & (np.hypot(*(P - (t.x, t.y)).T) < r + np.hypot(*t.size) / 2000)).any():
                return True
    return False


def journey(q0, v, t, others=(), eye=None, carry=0.0):
    """從現在的姿勢 q0 到夾之前的位置 v.pre，要依序經過的姿勢。直接過去會碰到東西就先抬高。eye = 外面鏡頭的位置。
    去放的時候 t = None，carry 是夾著的東西在指尖下面有多長。"""
    goal, others = np.array(fk(v.pre)[:3]), list(others)

    def up(q, d):
        x, y, z, p = fk(q)
        return ik(x, y, max(z, 0) + d, None, q[4], near=p)

    def ways():
        yield [v.pre]
        yield route(q0, v.pre)
        for d in (.04, .08, .12, .16, .20):
            for f in (lambda: [up(v.pre, d), v.pre], lambda: [up(q0, d), up(v.pre, d), v.pre]):
                try:
                    yield f()
                except Unreachable:
                    pass
    for w in ways():
        try:
            for a, b in zip([q0] + w, w):
                check_clearance(a, b)
        except Unreachable:
            continue
        if not any(_hits(a, b, t, others, goal, eye, carry) for a, b in zip([q0] + w, w)):
            return w
    raise Unreachable(tr("找不到不會碰到東西的路徑，請先把手臂抬高或移開旁邊的東西"))


# ---------- 放下 ----------
GAP = .002                      # 放開時離桌面多高 (m)，才不會壓到桌面
SLOTS = 4                       # 放置點左右各可以多放幾個


def can_place(x, y):
    """手臂能不能把東西放到這裡 (用一般方塊的高度試)。"""
    for pitch in range(-90, -44, 5):
        try:
            v = Grasp(0, x, y, .014, pitch, 0, 0, ik(x, y, .014, pitch, 0), 0, 0, {})
        except Unreachable:
            continue
        if lowest(v.q) > -.001 and before(v):
            return True
    return False


def reaches(t, spot):
    """給 grasps 的 fits：用同樣的斜度和 A5，能不能把 t 的中心放到 spot (x, y)。"""
    seen, turn = {}, atan2(spot[1], spot[0])

    def fits(x, y, z, pitch, roll):
        a = turn - atan2(y, x)
        dx, dy = x - t.x, y - t.y                       # 指尖離物體中心多遠，放的時候跟著底座一起轉
        at = Grasp(0, x, y, z, pitch, roll, 0, None, 0, 0, {})
        x, y = spot[0] + dx * cos(a) - dy * sin(a), spot[1] + dx * sin(a) + dy * cos(a)
        k = round(np.hypot(x, y), 3), round(z, 4), pitch, round(roll, 1)
        if k not in seen:
            try:
                v = Grasp(0, x, y, z + GAP, pitch, roll, 0, ik(x, y, z + GAP, pitch, roll), 0, 0, {})
                v.pre = before(v)                       # 放開後退得夠遠，夾爪才不會還包著它
                seen[k] = lowest(v.q) > -.001 and v.pre is not None and not _hits(v.pre, v.pre, None, [moved(t, at, x, y)[0]], np.zeros(3), None)
            except Unreachable:
                seen[k] = False
        return seen[k]
    return fits


def hang(t, v):
    """夾著 t 的時候，指尖下面最多有多長 (m)。路上夾爪會改變斜度，所以算最長的方向。"""
    return float(np.hypot(max(v.z, t.h - v.z), np.hypot(*t.size) / 2000))


def moved(t, v, x, y):
    """用夾法 v 夾著 t，指尖移到 (x, y) 以後 t 會在哪裡。底座轉多少，東西就跟著轉多少。"""
    a = atan2(y, x) - atan2(v.y, v.x)
    R, o, to = np.array([[cos(a), sin(a)], [-sin(a), cos(a)]]), np.array([v.x, v.y]), np.array([x, y])
    top, low = [np.column_stack([(p[:, :2] - o) @ R + to, p[:, 2]]) for p in (t.top, t.low)]
    out = type(t)(t.edge, top, low, t.h)
    out.color = t.color
    return out, degrees(a)


def place(t, v, spot, others=(), keep=()):
    """把用 v 夾著的 t 放到 spot (x, y)。那裡已經有東西才往旁邊排開，到不了就說到不了，不會自己換地方。keep = 要留給別人的位置。
    斜度和 A5 都和夾的時候一樣，放下去才會是平的。回傳 Grasp，多一個 .thing = 放好之後的物體。"""
    step = C.GRIPPER["open"] / 2 + C.GRIPPER["thick"] + np.hypot(*t.size) / 2 + 5
    s = np.array(spot, float)
    side, tall, full, k = np.array([-s[1], s[0]]) / np.hypot(*s), max([o.h for o in others] + [0]) * 1000, False, np.ones((17, 17), np.uint8)
    for i in sorted(range(-SLOTS, SLOTS + 1), key=lambda i: (abs(i), -i)):
        want = s + side * i * step / 1000
        if i and any(np.hypot(*(want - k0)) < step / 1000 for k0 in keep):
            continue
        x, y = map(float, want)
        for _ in range(4):                                              # 夾的地方不一定在正中間，所以要讓物體的中心對準，不是指尖
            thing, turned = moved(t, v, x, y)
            x, y = float(x + want[0] - thing.x), float(y + want[1] - thing.y)
        thing, turned = moved(t, v, x, y)
        o = np.array([x, y])
        other = np.zeros((int(2 * HALF / MM),) * 2, np.uint8)
        for n in others:
            if np.hypot(n.x - x, n.y - y) < HALF / 1000:
                other |= _fill(n, o)
        turn = (v.turn + turned) % 180
        if v.pitch > -90 and other.any():
            other = _reachover(other, o / np.hypot(*o), tall / tan(radians(-v.pitch)))
        if other.any() and (_blocked(other, 0, 0, turn) or (cv2.dilate(other, k) & _fill(thing, o)).any()):
            full = True
            continue
        try:
            out = Grasp(v.score, x, y, v.z + GAP, v.pitch, v.roll, v.width, ik(x, y, v.z + GAP, v.pitch, v.roll), turn, v.lean, {})
            out.pre, out.thing = before(out), thing
        except Unreachable:
            out = None
        if out is None or lowest(out.q) < -.001 or not out.pre or _hits(out.pre, out.pre, None, [thing], np.zeros(3), None):
            if i == 0:
                break
            continue
        if _hits(out.pre, out.pre, None, list(others), np.zeros(3), None):
            full = True
            continue
        return out
    raise Unreachable(tr("放置點放滿了，請先收走，再到「放置點」按「收走了」") if full else tr("用這種夾法，手臂放不到放置點，請把放置點移近一點或遠一點"))


def _reachover(other, u, mm):
    """旁邊的東西往外 (遠離底座) 拖長 mm，等於手指斜著伸過去會掃到的範圍。"""
    n = max(1, int(np.ceil(mm / 3)))
    out = other.copy()
    for k in range(1, n + 1):
        d = u * mm * k / n / MM
        out |= cv2.warpAffine(other, np.float64([[1, 0, d[0]], [0, 1, d[1]]]), other.shape[::-1], flags=cv2.INTER_NEAREST)
    return out


def _blocked(other, dx, dy, turn, middle=True):
    """手指張開時的兩個長方形 (middle=True 連中間也算) 有沒有碰到 other。"""
    g, a = C.GRIPPER, radians(turn)
    c, s, m = np.array([cos(a), sin(a)]), np.array([-sin(a), cos(a)]), (np.array([dx, dy]) + HALF) / MM
    a, b, k = g["open"] / 2 / MM, (g["open"] / 2 + g["thick"] + 2) / MM, (g["wide"] / 2) / MM
    box = np.zeros_like(other)
    for i, j in ((-b, b),) if middle else ((-b, -a), (a, b)):
        cv2.fillConvexPoly(box, np.round([m + c * i - s * k, m + c * j - s * k, m + c * j + s * k, m + c * i + s * k]).astype(np.int32), 255)
    return bool((box & other).any())
