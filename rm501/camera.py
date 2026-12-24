"""兩台 Basler 相機。需要: pip install pypylon numpy
   手臂上 acA1440-220uc (USB 3.0)、外面 acA640-120gc (網路線)。綁在 NI 驅動上的相機用 nicam.py 讀。"""
from .lang import tr
import struct
import threading
import time
import zlib

ROLES = (("hand", tr("手臂上"), "acA1440"), ("out", tr("外面"), "acA640"))
SLOW_FPS = 10                               # 平常每秒 10 張就夠，不佔頻寬。追蹤時才調快
LENS_MM = 25.0                              # 鏡頭焦距
PIXEL_UM = {"acA1440": 3.45, "acA640": 5.6}


def find():
    """回傳 {角色: 裝置}。依型號認相機，不靠插的順序。pylon 看不到的，再問 NI 的驅動。"""
    from pypylon import pylon
    from . import nicam
    out, rest = {}, []

    def add(d):
        k = next((r for r, _, m in ROLES if d.GetModelName().startswith(m)), None)
        if k and k not in out:
            out[k] = d
        elif d.GetModelName() == "Emulation":
            rest.append(d)
    for d in pylon.TlFactory.GetInstance().EnumerateDevices():
        add(d)
    if len(out) < len(ROLES):
        for d in nicam.devices():
            add(d)
    for r, _, _ in ROLES:                   # pylon 的模擬相機，測試用
        if r not in out and rest:
            out[r] = rest.pop(0)
    return out


def start(dev):
    """接上 find() 找到的一台相機。pylon 開不起來時，改用 NI 的驅動。"""
    from . import nicam
    if isinstance(dev, nicam.Device):
        return nicam.NiCamera(dev)
    try:
        return Camera(dev)
    except Exception:
        same = next((d for d in nicam.devices() if d.model == dev.GetModelName()), None)
        if same is None:
            raise
        return nicam.NiCamera(same)


class Camera:
    """背景抓圖。frame 是最新一張 RGB 影像 (numpy，高 x 寬 x 3)。接上時是自動曝光，關掉時會把改過的設定還給相機。"""

    def __init__(self, dev):
        self.model, self.serial = dev.GetModelName(), dev.GetSerialNumber()
        self.frame, self.count, self.fps, self.error, self.old = None, 0, 0.0, None, {}
        self.when = 0.0                     # frame 是什麼時候收到的 (time.monotonic)
        self._open(dev)
        self._set("AcquisitionMode", "Continuous")
        self._set("TriggerMode", "Off")
        self._set("AcquisitionFrameRateEnable", True)
        self.rate(SLOW_FPS)
        self.auto(True)
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()

    # ---------- pylon 的部分，nicam.py 會換掉 ----------
    def _open(self, dev):
        from pypylon import pylon
        self.p = pylon
        self.cam = pylon.InstantCamera(pylon.TlFactory.GetInstance().CreateDevice(dev))
        self.cam.Open()
        self.conv = pylon.ImageFormatConverter()
        self.conv.OutputPixelFormat = pylon.PixelType_RGB8packed

    def _find(self, name):
        return getattr(self.cam, name)

    def _start(self):
        self.cam.StartGrabbing(self.p.GrabStrategy_LatestImageOnly)

    def _grab(self):
        """等下一張。沒有等到就是 None，原因在 error。"""
        g = self.cam.RetrieveResult(1000, self.p.TimeoutHandling_Return)
        if g is None or not g.IsValid():
            self.error = tr("收不到影像")
            return None
        with g:
            if not g.GrabSucceeded():
                self.error = tr("影像不完整: %s") % g.GetErrorDescription()
                return None
            return self.conv.Convert(g).GetArray().copy()

    def _stop_grab(self):
        self.cam.StopGrabbing()

    def _shut(self):
        self.cam.Close()

    # ---------- 設定 ----------
    def rate(self, fps):
        """每秒拍幾張。自動曝光最長也要跟著縮短，不然暗的時候拍不到這麼快。"""
        for n in ("AcquisitionFrameRate", "AcquisitionFrameRateAbs"):
            self._set(n, float(fps))
        for n in ("AutoExposureTimeUpperLimit", "AutoExposureTimeAbsUpperLimit"):
            self._set(n, 900000.0 / fps)

    def _node(self, *names):
        """同一個設定在 USB 和網路相機上名稱不同，找到能用的那個。"""
        for n in names:
            try:
                x = self._find(n)
                x.GetValue()
                return x
            except Exception:
                pass
        return None

    def _set(self, name, v):
        x = self._node(name)
        try:
            if x is not None:
                self.old.setdefault(name, x.GetValue())
                x.SetValue(min(x.GetMax(), max(x.GetMin(), v)) if isinstance(v, float) else v)
                return True
        except Exception:
            pass
        return False

    def _loop(self):
        last = time.monotonic()
        try:
            self._start()
            while not self._stop.is_set():
                img = self._grab()
                if img is None:
                    continue
                self.frame, now = img, time.monotonic()
                self.fps, last = .8 * self.fps + .2 / max(1e-3, now - last), now
                self.count, self.when, self.error = self.count + 1, now, None
        except Exception as e:
            self.error = tr("相機中斷: %s") % e

    def exposure(self, ms=None):
        """曝光時間 (毫秒)。給 ms 就設定，並關掉自動曝光。"""
        x = self._node("ExposureTime", "ExposureTimeAbs")
        if x is None:
            return 0.0
        if ms is not None:
            self.auto(False)
            x.SetValue(min(x.GetMax(), max(x.GetMin(), ms * 1000.0)))
        return x.GetValue() / 1000

    def auto(self, on):
        for n in ("ExposureTime", "ExposureTimeAbs"):       # 自動曝光會改到這個，先記下來
            x = self._node(n)
            if x is not None:
                self.old.setdefault(n, x.GetValue())
        return self._set("ExposureAuto", "Continuous" if on else "Off")

    def white(self):
        """自動白平衡一次。鏡頭前放白紙。"""
        return self._set("BalanceWhiteAuto", "Once")

    def view_mm(self, dist):
        """鏡頭距離物體 dist mm 時，看得到的寬和高 (mm)。"""
        u = next((v for k, v in PIXEL_UM.items() if self.model.startswith(k)), None)
        if u is None or self.frame is None or dist <= LENS_MM:
            return None
        h, w = self.frame.shape[:2]
        return tuple(n * u / 1000 * (dist - LENS_MM) / LENS_MM for n in (w, h))

    def close(self):
        self._stop.set()
        self._t.join(2)
        for f in [self._stop_grab] + [lambda n=n, v=v: self._find(n).SetValue(v) for n, v in reversed(list(self.old.items()))] + [self._shut]:
            try:
                f()
            except Exception:
                pass


def sharpness(img):
    """畫面中央的清晰度，對焦時越大越清楚。已除以亮度，調曝光時數字不會跟著跑。"""
    h, w = img.shape[:2]
    g = img[h // 4:h * 3 // 4, w // 4:w * 3 // 4].astype("float32").mean(axis=2)
    lap = 4 * g[1:-1, 1:-1] - g[:-2, 1:-1] - g[2:, 1:-1] - g[1:-1, :-2] - g[1:-1, 2:]
    return float(lap.std() / max(5.0, g.mean()) * 1000)


def shrink(img, w, h):
    """縮到放得進 w x h，給畫面顯示用。"""
    import numpy as np
    H, W = img.shape[:2]
    k = min(w / W, h / H)
    n, m = max(1, int(W * k)), max(1, int(H * k))
    return img[(np.arange(m) / k).astype(int)[:, None], (np.arange(n) / k).astype(int)]


def ppm(img):
    """tkinter 可以直接顯示的格式。"""
    return b"P6 %d %d 255 " % (img.shape[1], img.shape[0]) + img.tobytes()


def save_png(name, img):
    h, w = img.shape[:2]
    raw = b"".join(b"\0" + img[y].tobytes() for y in range(h))
    part = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d))
    with open(name, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + part(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)) + part(b"IDAT", zlib.compress(raw, 3)) + part(b"IEND", b""))
