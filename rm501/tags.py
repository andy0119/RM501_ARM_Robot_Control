"""ArUco 標籤：貼在桌上告訴程式「這種顏色放這裡」。編號對應的顏色在 config.py 的 TAGS，標籤在 aruco_tags_A4.pdf。
   位置由校正過的鏡頭換算，和標籤印多大沒有關係。"""
from .lang import tr
import cv2
import numpy as np
from . import charuco as Q
from . import config as C
from . import grasp
from . import handeye as H
from .kinematics import Unreachable

SIZE = 16.0                                 # 印出來黑框的邊長 (mm)
REACH = (.30, .50)                          # 掃描時從離底座多近看到多遠 (m)
_P = cv2.aruco.DetectorParameters()
_P.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
_D = cv2.aruco.ArucoDetector(Q.TAG, _P)


def color(n):
    """標籤編號 -> 顏色的名稱。沒有用到的編號回傳 None。"""
    k = C.TAGS.get(int(n))
    return H.COLORS[H.NAMES.index(k)] if k else None


def number(name):
    """顏色的名稱 -> 標籤編號。"""
    return next((n for n in C.TAGS if color(n) == name), None)


def find(img, T, cam, cal, fast=False):
    """畫面裡的標籤：{顏色: (x, y) m}。fast=True 縮小一半再找，手臂移動中用。"""
    g = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
    k = 2 if fast else 1
    if fast:
        g = cv2.resize(g, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
    pts, ids, _ = _D.detectMarkers(g)
    out = {}
    for p, n in zip(pts, [] if ids is None else ids.ravel()):
        c = color(n)
        if not c:
            continue
        v = H.to_table(T, cam, cal, (p.reshape(4, 2) + .5) * k - .5)[:, :2]
        e = np.linalg.norm(v - np.roll(v, 1, 0), axis=1) * 1000
        if e.min() > 6 and e.max() < 80 and e.max() < 1.25 * e.min():           # 不是正方形的是看錯了
            out[c] = (float(v[:, 0].mean()), float(v[:, 1].mean()))
    return out


def _span(q, cam, cal):
    """這個姿勢左右掃過去時，離底座多近到多遠的標籤可以整張看到 (m)。"""
    w, h = cam[2]
    p = H.to_table(H.camera(cal, "hand", q), cam, cal, [[0, 0], [w, 0], [w, h], [0, h]])[:, :2] * 1000
    o = p.min(0) - 5
    m = np.zeros([int(v) + 12 for v in (p.max(0) - o)[::-1]], np.uint8)
    cv2.fillConvexPoly(m, np.round(p - o).astype(np.int32), 1)
    n = int(SIZE * 1.5) | 1                                                     # 標籤可能是斜的，所以留對角線
    y, x = np.nonzero(cv2.erode(m, np.ones((n, n), np.uint8)))
    if not len(x):
        raise ValueError(tr("鏡頭看到的範圍太小，標籤放不進畫面"))
    r = np.hypot(x + o[0], y + o[1]) / 1000
    return float(r.min()), float(r.max())


def sweeps(cam, cal):
    """要掃幾圈，每一圈的姿勢 (只差 A1)。從中間開始，再往外、往內。"""
    X, out, mid = np.array(cal["hand"]), [], sum(REACH) / 2

    def at(d):
        """看 d 這麼遠的桌面，在搆得到的姿勢裡挑看得最寬的，圈數才會少。"""
        near, best = C.CAMERAS["hand"]["near"] / 1000, None
        for pitch in range(-90, -49, 5):
            for far in (near + .10, near + .07, near + .04, near + .01):
                for roll in (90.0, -90.0, 0.0):
                    try:
                        q = H.aim(X, d, 0.0, 0.0, far, pitch, roll)
                        s = _span(q, cam, cal)
                        if best is None or s[1] - s[0] > best[1][1] - best[1][0] + .001:
                            best = H._safe(C.HOME_POSE, q), s
                    except ValueError:                                          # Unreachable 也是 ValueError
                        pass
        if not best:
            raise Unreachable(tr("手臂鏡頭看不到這個位置，太遠或太靠近底座"))
        return best
    q, (lo, hi) = at(mid)
    out.append(q)
    for way in (1, -1):
        a, b = lo, hi
        while (b < REACH[1]) if way > 0 else (a > REACH[0]):
            step = (b - a) * .9 / 2
            d = b + step if way > 0 else a - step
            try:
                for _ in range(4):                                              # 和上一圈之間不能留空隙
                    q, (a2, b2) = at(d)
                    gap = a2 - b if way > 0 else a - b2
                    if gap <= 0:
                        break
                    d -= way * (gap + .001)
            except Unreachable:                                                 # 再遠或再近就看不到了
                break
            if (b2 <= b) if way > 0 else (a2 >= a):
                break
            out.append(q)
            a, b = a2, b2
    return out


def travel(q0, q, others=(), eye=None):
    """從 q0 到 q 不會碰到桌上東西和外面鏡頭的路徑。"""
    v = grasp.Grasp(0, 0, 0, 0, 0, 0, 0, q, 0, 0, {})
    v.pre = q
    return grasp.journey(q0, v, None, others, eye)
