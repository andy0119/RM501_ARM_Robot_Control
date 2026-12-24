"""用 NI 的相機驅動 (NI-IMAQdx) 讀相機。裝過 LabVIEW 的電腦，USB 相機會綁在 NI 的驅動上，pylon 看不到它。
   這裡直接呼叫 niimaqdx.dll，驅動不用換，LabVIEW 照樣能用。寫法照 NI 的 NIIMAQdx.h。"""
from .lang import tr
import ctypes as ct
from .camera import Camera

U32, LONG = ct.c_uint32, 512
INT, REAL, TEXT = (1, ct.c_int64), (2, ct.c_double), (3, None)      # 讀寫設定時用的型別：(編號, 怎麼存)
KINDS = {0: INT, 1: INT, 2: REAL, 3: TEXT, 4: TEXT, 5: (5, U32)}    # 設定自己的型別 -> 上面哪一種
BAYER = {"Bayer RG 8": "BG", "Bayer BG 8": "RG", "Bayer GB 8": "GR", "Bayer GR 8": "GB"}     # 相機的叫法 -> OpenCV 的叫法 (看的是下一列)
BAND, LINE = "AcquisitionAttributes::AdvancedEthernet::BandwidthControl::DesiredPeakBandwidth", 90.0
# 網路相機最快傳多少 (Mbps)。它和控制器共用一條 100 Mbps 的線，不限速的話會掉封包 (每秒 10 張只收到 4 張)，
# 手臂的控制迴圈也從 21 ms 變成 84 ms。限在 90 就都正常，每秒 30 張也收得完 (實測)
TIMEOUT = 0xBFF6901B                                                # 這段時間內沒有新的影像
IN_USE = 0xBFF6900A
_dll = None


class Info(ct.Structure):
    _pack_ = 4
    _fields_ = [(n, U32) for n in ("Type", "Version", "Flags", "High", "Low", "Bus")] + [(n, ct.c_char * LONG) for n in ("Name", "Vendor", "Model", "File", "Url")]


class NiError(RuntimeError):
    def __init__(self, code, text):
        super().__init__(text)
        self.code = code


def call(name, *a):
    """呼叫一個 IMAQdx 函式。沒有裝 NI-IMAQdx 時丟 OSError。"""
    global _dll
    if _dll is None:
        _dll = ct.WinDLL("niimaqdx.dll")
    f = getattr(_dll, "IMAQdx" + name)
    f.restype = U32
    code = f(*a)
    if code:
        b = ct.create_string_buffer(LONG)
        _dll.IMAQdxGetErrorString(U32(code), b, U32(LONG))
        raise NiError(code, b.value.decode("utf-8", "replace") or "0x%X" % code)


class Device:
    """一台找到的相機。名稱和 pypylon 的一樣，其他程式才不用分。"""

    def __init__(self, info):
        self.name, self.model, self.serial = info.Name, info.Model.decode("utf-8", "replace"), str(info.Low)

    def GetModelName(self):
        return self.model

    def GetSerialNumber(self):
        return self.serial


def devices():
    """NI 驅動看得到的相機。沒有裝 NI-IMAQdx 就是空的。"""
    try:
        n = U32(0)
        call("EnumerateCameras", None, ct.byref(n), U32(1))
        if not n.value:
            return []
        a = (Info * n.value)()
        call("EnumerateCameras", a, ct.byref(n), U32(1))
        return [Device(i) for i in a[:n.value]]
    except (OSError, AttributeError, NiError):
        return []


class Node:
    """相機的一個設定，用法和 pypylon 的一樣。"""

    def __init__(self, sid, name):
        t = U32()
        self.sid, self.name = sid, name.encode()
        call("GetAttributeType", sid, self.name, ct.byref(t))
        self.kind, self.box = KINDS[t.value]

    def _read(self, what):
        b = self.box() if self.box else ct.create_string_buffer(LONG)
        call(what, self.sid, self.name, U32(self.kind), ct.byref(b))
        return b.value if self.box else b.value.decode("utf-8", "replace")

    def GetValue(self):
        return self._read("GetAttribute")

    def GetMin(self):
        return self._read("GetAttributeMinimum")

    def GetMax(self):
        return self._read("GetAttributeMaximum")

    def SetValue(self, v):
        call("SetAttribute", self.sid, self.name, U32(self.kind), self.box(v) if self.box else ct.c_char_p(v.encode()))


class NiCamera(Camera):
    """和 Camera 一樣用，只是影像從 NI 的驅動來。"""

    def _open(self, dev):
        self.sid = U32()
        try:
            call("OpenCamera", dev.name, U32(0), ct.byref(self.sid))
        except NiError as e:
            raise RuntimeError(tr("這台相機正在被別的程式使用，請先關掉 LabVIEW 或 NI MAX") if e.code == IN_USE else str(e))
        self.on = False

    def _find(self, name):
        return Node(self.sid, name)

    def _start(self):
        """相機送原始的 Bayer 影像 (傳得快)，彩色由 OpenCV 算。"""
        import cv2
        kind = self._find("PixelFormat").GetValue()
        if kind not in BAYER:
            kind = next((k for k in BAYER if self._set("PixelFormat", k)), None)
            if not kind:
                raise RuntimeError(tr("這台相機不能輸出彩色影像"))
        self.code = getattr(cv2, "COLOR_Bayer%s2RGB" % BAYER[kind])
        self._set("AcquisitionAttributes::Timeout", 1000)
        self._set("PacketSize", 1500)       # 網路相機才有這兩個設定
        self._set(BAND, LINE)
        call("ConfigureAcquisition", self.sid, U32(1), U32(4))
        self.on = True
        self.size = self._find("Height").GetValue(), self._find("Width").GetValue()
        self.buf = (ct.c_ubyte * max(self.size[0] * self.size[1], self._find("PayloadSize").GetValue()))()
        call("StartAcquisition", self.sid)

    def _grab(self):
        import cv2
        import numpy as np
        try:
            call("GetImageData", self.sid, self.buf, U32(len(self.buf)), U32(4), U32(0), ct.byref(U32()))      # 4 = 還沒看過的最新一張
        except NiError as e:
            if e.code != TIMEOUT:
                raise
            self.error = tr("收不到影像")
            return None
        h, w = self.size
        return cv2.cvtColor(np.frombuffer(self.buf, np.uint8)[:h * w].reshape(h, w), self.code)

    def _stop_grab(self):
        if self.on:
            call("StopAcquisition", self.sid)
            call("UnconfigureAcquisition", self.sid)
            self.on = False

    def _shut(self):
        call("CloseCamera", self.sid)
