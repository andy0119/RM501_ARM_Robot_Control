"""ChArUco 校正：找角點、在畫面上標註、算出鏡頭的焦距和變形。需要: pip install opencv-python numpy
   板子是 charuco_A4.pdf 印出來的，兩種大小程式會自己分辨。"""
from .lang import tr
import json
import os
import time
from math import degrees, hypot
import cv2
import numpy as np
from . import config as C

FOLDER = os.path.join(C._HERE, "calib")
_D = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
TAG = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_50)          # 放置點的標籤 (tags.py)，和校正板用不同的一套才不會混在一起
# 名稱: (格數 橫, 直, 一格 mm, 第一個標記的編號)
SIZES = {tr("小格 6 mm"): (24, 16, 6.0, 0), tr("大格 20 mm"): (12, 8, 20.0, 192)}
BOARDS = {k: cv2.aruco.CharucoBoard((w, h), s, s * .75, _D, np.arange(a, a + w * h // 2)) for k, (w, h, s, a) in SIZES.items()}
_P = cv2.aruco.DetectorParameters()
_P.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
_FIND = {k: cv2.aruco.CharucoDetector(b, detectorParams=_P) for k, b in BOARDS.items()}
MIN = 12                                    # 一張至少要看到幾個角點
TILT = 15.0                                 # 斜多少度以上才算「有斜」
NEED = (("flat", tr("正對鏡頭"), 3), ("left", tr("畫面左邊靠近鏡頭"), 3), ("right", tr("畫面右邊靠近鏡頭"), 3), ("top", tr("畫面上面靠近鏡頭"), 3), ("bottom", tr("畫面下面靠近鏡頭"), 3))
GOOD, OKAY = 0.5, 1.0                       # 平均誤差 (像素) 的標準


class Seen:
    """一張畫面裡找到的板子。"""

    def __init__(self, board, pts, ids):
        self.board, self.pts, self.ids = board, pts.reshape(-1, 2), ids.ravel()
        self.obj = BOARDS[board].getChessboardCorners()[self.ids].astype(np.float32)
        self.rvec = self.tvec = self.err = None
        self.nx = self.ny = 0.0

    def pose(self, K, dist):
        """板子相對鏡頭的位置，以及斜的方向。"""
        ok, self.rvec, self.tvec = cv2.solvePnP(self.obj, self.pts, K, dist, flags=cv2.SOLVEPNP_IPPE)
        if ok:
            ok, self.rvec, self.tvec = cv2.solvePnP(self.obj, self.pts, K, dist, self.rvec, self.tvec, True, cv2.SOLVEPNP_ITERATIVE)
        n = cv2.Rodrigues(self.rvec)[0][:, 2]
        n = n * (1 if n[2] > 0 else -1)
        self.nx, self.ny = degrees(np.arcsin(n[0])), degrees(np.arcsin(n[1]))       # 正 = 右邊、下面比較遠
        self.err = cv2.projectPoints(self.obj, self.rvec, self.tvec, K, dist)[0].reshape(-1, 2) - self.pts

    def dist(self):
        """板子中間離鏡頭多遠 (mm，印出來尺寸正確時)。"""
        return float(np.linalg.norm(cv2.Rodrigues(self.rvec)[0] @ self.obj.mean(0) + self.tvec.ravel()))

    def kind(self):
        # 法向量朝右 (nx > 0)：往右走板面越近，所以是右邊靠近鏡頭
        if max(abs(self.nx), abs(self.ny)) < TILT:
            return "flat"
        if abs(self.nx) > abs(self.ny):
            return "right" if self.nx > 0 else "left"
        return "bottom" if self.ny > 0 else "top"


def find(img):
    """在 RGB 或灰階影像裡找板子，找不到回傳 None。"""
    g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
    best = None
    for k, d in _FIND.items():
        pts, ids, _, _ = d.detectBoard(g)
        if ids is not None and len(ids) >= 6 and (best is None or len(ids) > len(best.ids)):
            s = Seen(k, pts, ids)
            if np.linalg.matrix_rank(s.obj[:, :2] - s.obj[0, :2]) == 2:             # 全在一直線上不能用
                best = s
    return best


class Calibrator:
    def __init__(self, role, size, um=None):
        self.role, self.size, self.views, self.result = role, tuple(size), [], None
        w, h = self.size
        f = C.CAMERAS[role]["lens"] * 1000 / (um or C.CAMERAS[role]["um"])          # 先用鏡頭標示的焦距估計
        self.K0 = self.K = np.array([[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1.0]])
        self.dist = np.zeros(5)
        self.last, self.calm = None, 0

    def look(self, img):
        s = find(img)
        if s:
            try:
                s.pose(self.K, self.dist)
            except cv2.error:
                return None
        return s

    def steady(self, s):
        """板子停住了嗎：連續 3 張幾乎沒動。手晃的照片不準。"""
        now = dict(zip(s.ids.tolist(), s.pts)) if s else {}
        both = [i for i in now if i in self.last] if self.last else []
        move = np.mean([hypot(*(now[i] - self.last[i])) for i in both]) if len(both) >= 6 else 99
        self.last = now
        self.calm = self.calm + 1 if move < max(.7, self.size[0] / 1000) else 0
        return self.calm >= 3

    def why_not(self, s):
        """這張為什麼不收。可以收就回傳 None。"""
        if s is None:
            return tr("看不到板子")
        if self.views and self.views[0].board != s.board:
            return tr("換了不同的板子，請先按「重來」")
        if len(s.ids) < MIN:
            return tr("看到的角點太少，再靠近或對焦")
        w, h = self.size
        if np.ptp(s.pts[:, 0]) < .25 * w or np.ptp(s.pts[:, 1]) < .25 * h:
            return tr("板子在畫面裡太小，靠近一點")
        c = s.pts.mean(0)
        for v in self.views:
            d = v.pts.mean(0) - c
            if hypot(v.nx - s.nx, v.ny - s.ny) < 6 and hypot(d[0] / w, d[1] / h) < .12 and abs(v.dist() / s.dist() - 1) < .1:
                return tr("和拍過的太像，換個角度或位置")
        return None

    def add(self, s):
        self.views.append(s)
        self.result = None

    def left(self):
        """還缺哪些姿勢: [(名稱, 還缺幾張)]"""
        n = {}
        for v in self.views:
            n[v.kind()] = n.get(v.kind(), 0) + 1
        return [(t, m - n.get(k, 0)) for k, t, m in NEED if m > n.get(k, 0)]

    def cover(self):
        """畫面分成 4 x 3 區，每區收集到的角點數。"""
        g = np.zeros((3, 4), int)
        for v in self.views:
            x = np.clip((v.pts[:, 0] * 4 / self.size[0]).astype(int), 0, 3)
            y = np.clip((v.pts[:, 1] * 3 / self.size[1]).astype(int), 0, 2)
            np.add.at(g, (y, x), 1)
        return g

    def _run(self, views, K):
        w = self.size[0]
        narrow = 2 * degrees(np.arctan(w / 2 / K[0, 0])) < 25       # 視角很窄時，中心點和高次變形算不準，固定住
        fl = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_ASPECT_RATIO | cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST
        if narrow:
            fl |= cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_FIX_K2
        r = cv2.calibrateCameraExtended([v.obj for v in views], [v.pts.astype(np.float32) for v in views], self.size, K.copy(), np.zeros(5), flags=fl)
        return r[0], r[1], r[2].ravel()[:5], float(r[5].ravel()[0]), r[7].ravel()

    def solve(self):
        """算內部參數。誤差特別大的照片會自動丟掉。"""
        if len(self.views) < 8:
            raise ValueError(tr("至少要 8 張，建議 15 張以上"))
        if sum(v.kind() != "flat" for v in self.views) < 4:
            raise ValueError(tr("斜的照片太少，焦距會算不準。請把板子斜 20 ~ 40 度再拍幾張"))
        use, best = list(self.views), None
        guess = [self.K0]
        try:
            guess.append(cv2.initCameraMatrix2D([v.obj for v in use], [v.pts.astype(np.float32) for v in use], self.size, aspectRatio=1))
        except cv2.error:
            pass
        for K in guess:
            try:
                r = self._run(use, K)
            except cv2.error:
                continue
            if np.isfinite(r[0]) and r[1][0, 0] > 0 and (best is None or r[0] < best[0]):
                best = r
        if best is None:
            raise ValueError(tr("算不出來，請重拍"))
        keep = [v for v, e in zip(use, best[4]) if e <= max(.3, 2.5 * np.median(best[4]))]
        dropped = len(use) - len(keep)
        if dropped and len(keep) >= 8:
            use, best = keep, self._run(keep, best[1])
        else:
            dropped = 0
        rms, self.K, self.dist, sd, _ = best
        for v in self.views:
            v.pose(self.K, self.dist)
        um = C.CAMERAS[self.role]["um"]
        self.result = dict(camera=self.role, size=list(self.size), K=self.K.tolist(), dist=self.dist.tolist(), error_px=round(float(rms), 4),
                           focal_mm=round(float(self.K[0, 0]) * um / 1000, 3), focal_uncertainty_mm=round(2 * sd * um / 1000, 3),
                           photos=len(use), dropped=dropped, board=self.views[0].board, date=time.strftime("%Y-%m-%d %H:%M"))
        return self.result

    def save(self, scale=1.0):
        os.makedirs(FOLDER, exist_ok=True)
        n = os.path.join(FOLDER, self.role + ".json")
        with open(n, "w", encoding="utf-8") as f:
            json.dump(dict(self.result, board_scale=scale), f, ensure_ascii=False, indent=1)
        return n


def load(role):
    """讀校正結果: (K, dist, 影像大小)。還沒校正就回傳 None。"""
    try:
        with open(os.path.join(FOLDER, role + ".json"), encoding="utf-8") as f:
            d = json.load(f)
        return np.array(d["K"]), np.array(d["dist"]), tuple(d["size"])
    except (OSError, ValueError, KeyError):
        return None


def annotate(img, cal, s, W, H, color=(57, 255, 136)):
    """縮小並畫上標註：綠點 = 抓到的角點和編號，黃框 = 板子，紅綠藍 = 板子的 XYZ 軸，藍色格子 = 那一區還沒拍到。"""
    h, w = img.shape[:2]
    k = min(W / w, H / h)
    out = cv2.resize(img if img.ndim == 3 else cv2.cvtColor(img, cv2.COLOR_GRAY2RGB), (max(1, int(w * k)), max(1, int(h * k))), interpolation=cv2.INTER_AREA)
    h, w = out.shape[:2]
    g, tint = cal.cover(), out.copy()
    for y in range(3):
        for x in range(4):
            if g[y, x] < 15:
                cv2.rectangle(tint, (x * w // 4 + 2, y * h // 3 + 2), ((x + 1) * w // 4 - 3, (y + 1) * h // 3 - 3), (40, 110, 220), -1)
    cv2.addWeighted(tint, .22, out, .78, 0, out)
    if s is None:
        return out
    q = lambda p: tuple(int(round(float(v) * k)) for v in p)
    fw, fh, mm, _ = SIZES[s.board]
    if s.rvec is not None:
        far = np.abs(s.err).max() < 20      # 位置算壞了就不畫框和軸
        o = s.obj.mean(0)
        if far:
            box = cv2.projectPoints(np.float32([[0, 0, 0], [fw * mm, 0, 0], [fw * mm, fh * mm, 0], [0, fh * mm, 0]]), s.rvec, s.tvec, cal.K, cal.dist)[0].reshape(-1, 2)
            cv2.polylines(out, [np.int32(np.clip(box * k, -20000, 20000))], True, (255, 210, 60), 1, cv2.LINE_AA)
    step = max(1, len(s.ids) // 40)
    for j, (p, i) in enumerate(zip(s.pts, s.ids)):
        cv2.circle(out, q(p), 3, color, 1, cv2.LINE_AA)
        if j % step == 0:
            cv2.putText(out, str(i), (q(p)[0] + 4, q(p)[1] - 4), cv2.FONT_HERSHEY_SIMPLEX, .33, (255, 235, 90), 1, cv2.LINE_AA)
    if s.rvec is not None and far:
        # 板子座標是 X 右、Y 下、Z 進去；顯示時 Z 朝向鏡頭，比較好看懂
        L = min(np.ptp(s.obj[:, 0]), np.ptp(s.obj[:, 1])) * .45
        ax = cv2.projectPoints(np.float32([o, o + [L, 0, 0], o + [0, -L, 0], o + [0, 0, -L]]), s.rvec, s.tvec, cal.K, cal.dist)[0].reshape(-1, 2)
        for p, c, t in zip(ax[1:], ((255, 80, 80), (80, 220, 120), (90, 150, 255)), "XYZ"):
            cv2.arrowedLine(out, q(ax[0]), q(p), c, 2, cv2.LINE_AA, tipLength=.15)
            cv2.putText(out, t, (q(p)[0] + 5, q(p)[1] + 5), cv2.FONT_HERSHEY_SIMPLEX, .55, c, 2, cv2.LINE_AA)
    return out


class FakeCamera:
    """沒有相機時練習用：電腦畫出來的板子，每 1.2 秒換一個姿勢。"""

    def __init__(self, role, seed=1, focal=None, k1=-.12):
        c = C.CAMERAS[role]
        self.model, self.error, self.fps, self.count, self.frame = tr("模擬相機"), None, 10.0, 0, None
        self.w, self.h = c["pixels"]
        f = focal or c["lens"] * 1020 / c["um"]                     # 故意和標示差 2%，看算不算得出來
        self.K, self.dist = np.array([[f, 0, (self.w - 1) / 2], [0, f, (self.h - 1) / 2], [0, 0, 1.0]]), np.array([k1, 0, 0, 0, 0.0])
        fov = self.w / f * 420
        self.name = min(SIZES, key=lambda n: abs(SIZES[n][0] * SIZES[n][2] / (fov * 1.6) - 1))
        fw, fh, mm, _ = SIZES[self.name]
        self.px, self.mm = 48, mm
        self.tex = cv2.copyMakeBorder(BOARDS[self.name].generateImage((fw * self.px, fh * self.px)), 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=235)
        self.rng, self.t0, self.n = np.random.default_rng(seed), None, -1
        g = np.stack(np.meshgrid(np.arange(self.w), np.arange(self.h)), -1).astype(np.float32).reshape(-1, 1, 2)
        self.map = cv2.undistortPoints(g, self.K, self.dist, P=self.K).reshape(self.h, self.w, 2)
        self.R, self.t = None, None

    def render(self, rx, ry, rz, dist, dx=0.0, dy=0.0):
        fw, fh, mm, _ = SIZES[self.name]
        self.R = cv2.Rodrigues(np.radians([rx, 0, 0]))[0] @ cv2.Rodrigues(np.radians([0, ry, 0]))[0] @ cv2.Rodrigues(np.radians([0, 0, rz]))[0]
        self.t = np.array([dx, dy, dist]) - self.R @ np.array([fw * mm / 2, fh * mm / 2, 0])
        M = self.K @ np.column_stack([self.R[:, 0], self.R[:, 1], self.t]) @ np.array([[mm / self.px, 0, (-60 + .5) * mm / self.px], [0, mm / self.px, (-60 + .5) * mm / self.px], [0, 0, 1]])
        a = cv2.warpPerspective(cv2.GaussianBlur(self.tex, (0, 0), max(.3, .4 * self.px / mm * dist / self.K[0, 0])), M, (self.w, self.h), flags=cv2.INTER_LINEAR, borderValue=120)
        a = cv2.remap(a, self.map, None, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        a = cv2.GaussianBlur(a, (0, 0), .7).astype(np.float32) * .8 + 25 + self.rng.normal(0, 2, a.shape)
        return cv2.cvtColor(np.clip(a, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2RGB)

    def step(self):
        """算下一張畫面。"""
        now = time.monotonic()
        self.t0 = self.t0 or now
        n = int((now - self.t0) / 1.2)
        if n != self.n:
            self.n, r = n, self.rng.uniform
            a, b = [(0, 0), (30, 0), (-30, 0), (0, 30), (0, -30)][n % 5]
            d = self.w / self.K[0, 0] * 420
            self.still = self.render(a + r(-6, 6), b + r(-6, 6), r(-15, 15), 420 * r(.92, 1.15), d * r(-.2, .2), d * r(-.15, .15))
        self.frame, self.count = self.still, self.count + 1

    def view_mm(self, dist):
        return None

    def close(self):
        pass
