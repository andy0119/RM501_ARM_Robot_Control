"""手臂 FPGA 的讀寫。真機與模擬共用同一個類別，差別只在 session。"""
from .lang import tr
import subprocess
import sys
import threading
import time
from . import config as C

GRIP_ON, GRIP_DIR = "Mod6/Motor", "開關"


def find(regs, name):
    """原程式有些名稱尾端多了空白，這裡容許。"""
    for k in regs:
        if k.strip() == name.strip():
            return regs[k]
    raise KeyError(tr("FPGA 檔裡找不到 %r") % name)


DRIVER_HELP = (
    tr("找不到 NiFpga.dll。請確認電腦已安裝相容的 NI CompactRIO 驅動。"
    "重裝 Python 套件 nifpga 無法補上 DLL。\n"
    "本專案的 cRIO-9104 需注意 Windows 版本，請看 README「接真機」。")
)


def _load_nifpga():
    try:
        import nifpga
    except ModuleNotFoundError as exc:
        if exc.name != "nifpga":
            raise
        raise RuntimeError(tr("請先執行 python -m pip install nifpga")) from exc
    return nifpga


def check_driver():
    """只測試本機函式庫，不建立 Session 或載入位元檔。"""
    import ctypes.util

    _load_nifpga()
    path = ctypes.util.find_library("NiFpga")
    if not path:
        raise RuntimeError(DRIVER_HELP)
    try:
        ctypes.CDLL(path)
    except OSError as exc:
        raise RuntimeError(tr("無法載入 %s，請檢查驅動位元數及相依檔案。%s") % (path, exc)) from exc
    return path


def open_session(bitfile, run=True):
    nifpga = _load_nifpga()
    try:
        # NI-RIO 16 沒有 GetFpgaViState，不能查有沒有在跑，由 Open 處理啟動。
        # 看門狗傳入 run=False，只附加到現有的工作階段，不啟動 VI。
        return nifpga.Session(bitfile, C.RESOURCE, no_run=not run)
    except nifpga.LibraryNotFoundError as exc:
        raise RuntimeError(DRIVER_HELP) from exc


class ArmFpga:
    def __init__(self, session, watchdog=False):
        self.s = session
        r = session.registers
        each = lambda n: [find(r, n % i) for i in range(1, 6)]
        self.enc, self.pwm = each("encoder position %d"), each("pwm%d")
        self.safe, self.rst = each("emergency button%d"), each("reset %d")
        self.remove, self.idx = each("remove%d"), each("Mod%d/Encoder Index")
        self.g_on, self.g_dir = find(r, GRIP_ON), find(r, GRIP_DIR)
        self.offset = [0] * 5       # 自動校正算出的修正 (counts)
        self.dog = None
        self.off()
        for i in range(5):
            self.remove[i].write(bool(C.IGNORE_SENSOR[i]))
            self.rst[i].write(False)
        if watchdog:
            self.dog = subprocess.Popen([sys.executable, "-m", "rm501.watchdog"],
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        # 和主程式分開：關掉黑色視窗時，看門狗還活著才能斷電
                                        creationflags=0x08000000 if sys.platform == "win32" else 0, cwd=C._HERE)
            if self.dog.stdout.readline().strip() != b"ready":
                self.dog.kill()
                raise RuntimeError(tr("看門狗啟動失敗，為了安全不繼續"))

    def read(self):
        return [int(e.read()) + o for e, o in zip(self.enc, self.offset)]

    def sensors(self):
        return [bool(i.read()) for i in self.idx]

    def write(self, pwm):
        for p, v in zip(self.pwm, pwm):
            p.write(int(v))

    def feed(self):
        """告訴看門狗程式還活著。"""
        if self.dog:
            if self.dog.poll() is not None:
                raise RuntimeError(tr("看門狗停止了"))
            self.dog.stdin.write(b".")
            self.dog.stdin.flush()

    def power(self, on):
        """安全開關：False 時 FPGA 直接切斷馬達輸出。"""
        self.write([0] * 5)
        for b in self.safe:
            b.write(bool(on))

    def gripper(self, on, direction):
        self.g_on.write(False)
        time.sleep(0.02)
        self.g_dir.write(bool(direction))
        self.g_on.write(bool(on))

    def off(self):
        """全部斷電。一個寫入失敗也要繼續關其他軸。"""
        err = None
        for reg, v in ([(b, False) for b in self.safe] + [(p, 0) for p in self.pwm]
                       + [(self.g_on, False)]):
            try:
                reg.write(v)
            except Exception as e:
                err = e
        if err:
            raise err

    def zero(self):
        for b in self.rst:
            b.write(True)
        time.sleep(0.05)
        for b in self.rst:
            b.write(False)
        self.offset = [0] * 5
        time.sleep(0.05)

    def close(self):
        try:
            self.off()
        finally:
            try:
                if self.dog:
                    try:
                        self.dog.stdin.close()
                    except OSError:         # 看門狗已經不在了
                        pass
                    try:
                        self.dog.wait(3)
                    except subprocess.TimeoutExpired:
                        self.dog.kill()
            finally:
                self.s.close()      # 不重設 FPGA，編碼器位置會留著
