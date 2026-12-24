"""用 MATLAB (或免費的 Octave) 執行 .m：給一張照片，拿回物體在照片上的位置。
.m 只負責看照片，不會碰到手臂。每次都在暫存資料夾裡跑，原本的檔案不會被改到。"""
from .lang import tr
import glob
import os
import re
import shutil
import signal
import subprocess
import tempfile
import time

LIMIT = 180                 # 最多等幾秒 (MATLAB 第一次開要 10 ~ 60 秒)
GO = """try
  if exist('OCTAVE_VERSION', 'builtin'), try, pkg('load', 'image'); catch, end, end
  img = imread('photo.png');
  %s
  if isa(p, 'table'), p = table2struct(p); end
  if isstruct(p), p = cat(1, p.Centroid); end
  if size(p, 1) == size(img, 1) && size(p, 2) == size(img, 2)
    imwrite(uint8(255 * any(p, 3)), 'mask.png');
  else
    f = fopen('out.txt', 'w'); fprintf(f, '%%d\\n', size(p, 2)); fprintf(f, '%%.4f\\n', double(p).'); fclose(f);
  end
catch e
  f = fopen('err.txt', 'w', 'n', 'UTF-8'); fprintf(f, '%%s', e.message); fclose(f);
end
"""
TWO = """[p, b] = %s(img);
  if isnumeric(p) && isnumeric(b) && isvector(p) && numel(p) == numel(b), p = [p(:) b(:)]; end"""


def check(file):
    """看 .m 能不能用：要是 function，一個輸入 (照片)、至少一個輸出。回傳有幾個輸出。"""
    name = os.path.splitext(os.path.basename(file))[0]
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", name):
        raise ValueError(tr("MATLAB 的檔名只能用英文、數字和底線，而且英文開頭。請先改檔名"))
    with open(file, encoding="utf-8-sig", errors="replace") as f:
        t = f.read()
    t = re.sub(r"(?ms)^[ \t]*%\{[ \t]*$.*?^[ \t]*%\}[ \t]*$", "", t)
    t = re.sub(r"\.\.\.[^\n]*\n", " ", re.sub(r"(?m)^\s*%.*$", "", t)).strip()
    m = re.match(r"function\s+(?:(\[[^\]]*\]|\w+)\s*=\s*)?\w+\s*(?:\(([^)]*)\))?", t)
    if not m:
        raise ValueError(tr("這個 .m 要寫成 function 才能用：輸入照片、輸出位置。第一行像這樣：function p = %s(img)") % name)
    outs, ins = re.findall(r"\w+", m[1] or ""), re.findall(r"[\w~]+", m[2] or "")
    if len(ins) != 1 or not outs:
        raise ValueError(tr("這個 function 要剛好一個輸入 (照片)，而且要有輸出 (位置)。第一行像這樣：function p = %s(img)") % name)
    return len(outs)


def program():
    """(哪一種, 執行檔)。先找 MATLAB，沒有才用 Octave。"""
    e = shutil.which("matlab")
    k = [e] if e else sorted(f for d in "CDE" for p in ("Program Files\\MATLAB", "MATLAB") for f in glob.glob("%s:\\%s\\R*\\bin\\matlab.exe" % (d, p)))
    if k:
        return "matlab", k[-1]
    e = shutil.which("octave-cli")
    k = [e] if e else sorted(glob.glob("C:\\Program Files\\GNU Octave\\Octave-*\\mingw64\\bin\\octave-cli.exe"))
    if k:
        return "octave", k[-1]
    raise RuntimeError(tr("這台電腦沒有 MATLAB，也沒有 Octave (免費，可以跑大部分的 .m)。請先裝其中一個"))


def command(kind, exe):
    if kind == "octave":
        return [exe, "-qf", "--eval", "go"]
    y = re.search(r"R(20\d\d)[ab]", exe)
    if y and int(y[1]) < 2019:                          # R2019a 才有 -batch
        return [exe, "-wait", "-nosplash", "-nodesktop", "-minimize", "-r", "go, exit"]
    return [exe, "-batch", "go"]


def _end(p):
    """關掉自己開的 MATLAB。Windows 的 matlab.exe 會再開一個，所以要連它開的一起關。"""
    if p.poll() is None:
        if os.name == "nt":
            subprocess.run(["taskkill", "/T", "/F", "/PID", str(p.pid)], capture_output=True)
        else:
            os.killpg(p.pid, signal.SIGKILL)
        p.wait(10)


def call(file, img, stopped=lambda: False):
    """執行 file，回傳 (位置, 遮罩)，其中一個是 None。位置 = [[x, y, ...], ...] 像素，從 0 開始數。按了中止就兩個都是 None。"""
    import cv2
    import numpy as np
    n, (kind, exe) = check(file), program()
    name, src = os.path.splitext(os.path.basename(file))[0], os.path.dirname(os.path.abspath(file))
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as d:
        def at(k):
            return os.path.join(d, k)
        for f in glob.glob(os.path.join(glob.escape(src), "*.ma*")) + glob.glob(os.path.join(glob.escape(src), "*.m")):
            if f.lower().endswith((".m", ".mat")):      # 它可能會用到同資料夾的其他檔案
                shutil.copy(f, d)
        with open(at("go.m"), "w", encoding="ascii") as f:
            f.write(GO % (TWO % name if n > 1 else "p = %s(img);" % name))
        with open(at("photo.png"), "wb") as f:
            f.write(cv2.imencode(".png", cv2.cvtColor(img, cv2.COLOR_RGB2BGR))[1].tobytes())
        with open(at("log.txt"), "wb") as log:
            p = subprocess.Popen(command(kind, exe), cwd=d, stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=os.name != "nt")
            end = time.monotonic() + LIMIT
            try:
                while p.poll() is None:
                    if stopped():
                        return None, None
                    if time.monotonic() > end:
                        raise RuntimeError(tr("%s 跑了 %d 秒還沒算完，已經關掉") % (os.path.basename(file), LIMIT))
                    time.sleep(.05)
            finally:
                _end(p)
        if os.path.exists(at("err.txt")):
            with open(at("err.txt"), encoding="utf-8", errors="replace") as f:
                raise RuntimeError(tr("%s 出錯：%s") % (os.path.basename(file), f.read().strip()))
        if os.path.exists(at("mask.png")):
            with open(at("mask.png"), "rb") as f:
                return None, cv2.imdecode(np.frombuffer(f.read(), np.uint8), cv2.IMREAD_GRAYSCALE) > 0
        if not os.path.exists(at("out.txt")):
            with open(at("log.txt"), encoding="utf-8", errors="replace") as f:
                raise RuntimeError(tr("%s 沒有跑起來：%s") % (kind.capitalize(), f.read().strip()[-300:]))
        with open(at("out.txt")) as f:
            v = [float(k) for k in f.read().split()]
    w, v = int(v[0]), v[1:]
    if not v:
        return np.zeros((0, 2)), None
    if w < 2:
        raise RuntimeError(tr("%s 的輸出看不懂。要是 [x y] (一列一個物體)、[x y 角度]，或和照片一樣大的遮罩") % os.path.basename(file))
    v = np.array(v).reshape(-1, w)
    v = v[np.isfinite(v[:, :2]).all(1)]
    v[:, :2] -= 1                                       # MATLAB 從 1 開始數
    if ((v[:, :2] < -1) | (v[:, :2] > (img.shape[1], img.shape[0]))).any():
        raise RuntimeError(tr("%s 給的位置在照片外面。x 是往右、y 是往下的像素") % os.path.basename(file))
    return v, None
