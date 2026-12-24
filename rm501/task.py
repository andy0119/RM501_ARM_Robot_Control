"""任務：控制程式以外、可以匯入的程式。放在 tasks 資料夾，一個檔案就是一個任務。
   .py  要有 run(arm)，arm 就是下面的 Arm。長度都是 mm，角度都是度，和面板上的數字一樣。
   .txt 面板的路徑程式。
   .m   MATLAB 的 function，輸入照片、輸出位置。匯入時會自動做一個呼叫它的 .py。"""
from .lang import tr
import ast
import importlib
import inspect
import os
import re
import shutil
import sys
import time
import traceback
import types
from . import config as C
from . import matlab
from . import path as P
from . import steps as S
from .kinematics import Unreachable, fk, ik, route

FOLDER = os.path.join(C._HERE, "tasks")
MOVES = {"home", "joints", "move", "line", "close", "open", "table", "run", "check", "pick", "grab", "put", "collect"}      # 一定會動到手臂的
EMPTY = '''"""這裡寫這個任務在做什麼。"""
NAME = "%s"


def run(arm):
    arm.home()                              # 回原點姿勢
    arm.move(400, 0, 100, ry=70)            # 指尖到 X Y Z (mm)。ry 是夾爪俯仰，90 朝下、0 水平
    arm.line(400, 0, 40)                    # 走直線
    arm.close()                             # 夾緊
    arm.line(400, 0, 100)
    arm.open()                              # 打開
    print("做完了")                         # 會顯示在面板上
'''

MATLAB = '''"""用 MATLAB 程式 %(m)s 看照片找物體，一個一個夾到 TO。要先在「手動夾取」算好座標，最好也拍空桌面。"""
NAME = "%(n)s (MATLAB)"
TO = (380, 200)                             # 放到哪裡 X Y (mm)。改成 None 就放到 color 的放置點


def run(arm):
    found = arm.matlab("%(m)s", color="", height=24)        # height 是物體高度 (mm)
    print("找到 %%d 個" %% len(found))
    for t in found:
        arm.pick(t, to=TO)
    arm.home()
'''


class Stopped(BaseException):
    """按了中止。不是 Exception，任務裡的 except Exception 才不會把它吃掉。"""


class CannotPick(ValueError):
    """這個物體現在不能夾 (或不能放)。"""


# ---------- 檔案 ----------
class Task:
    """一個任務檔。只讀文字，還不會執行。plan = 用按鈕建的步驟 (自己寫的程式是 None)，moves = 一定會動到手臂。"""

    def __init__(self, file):
        self.file, self.bad, self.plan, self.moves = file, "", None, True
        self.name, self.note = os.path.splitext(os.path.basename(file))[0], ""
        self.py = file.lower().endswith(".py")
        try:
            if not self.py:
                self.note = tr("路徑程式。直接在下面改，會自動存檔")
                P.load(file)                    # 讀不了的話在這裡就會知道
                return
            with open(file, encoding="utf-8-sig") as f:
                text = f.read()
            t, self.plan = ast.parse(text), S.read(text)
            self.moves = any(isinstance(n, ast.Attribute) and getattr(n.value, "id", "") == "arm" and n.attr in MOVES for n in ast.walk(t))
            self.note = tr((ast.get_docstring(t) or "").strip())
            for n in t.body:
                if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "NAME":
                    v = n.value.args[0] if isinstance(n.value, ast.Call) and n.value.args else n.value
                    if isinstance(v, ast.Constant):
                        self.name = tr(str(v.value))
            if not any(isinstance(n, ast.FunctionDef) and n.name == "run" and len(n.args.args) == 1 for n in t.body):
                self.bad = tr("這個檔案沒有 run(arm)，不能當成任務。請把要做的事放進 def run(arm): 裡面")
        except SyntaxError as e:
            self.bad = tr("第 %s 行寫錯了：%s") % (e.lineno, e.msg)
        except (OSError, UnicodeDecodeError, ValueError) as e:
            self.bad = tr("檔案讀不了：%s") % e


def listing():
    """tasks 資料夾裡的任務。底線開頭的是給別的任務用的，不列出來。"""
    os.makedirs(FOLDER, exist_ok=True)
    out = [Task(os.path.join(FOLDER, n)) for n in sorted(os.listdir(FOLDER)) if n.lower().endswith((".py", ".txt")) and n[0] not in "_."]
    return sorted(out, key=lambda t: bool(t.bad))


def bring(src, over=False):
    """把外面的檔案複製進 tasks，回傳任務檔。已經有同名的就丟 FileExistsError。"""
    m, name = src.lower().endswith(".m"), os.path.basename(src)
    if not m and not src.lower().endswith((".py", ".txt", ".json")):
        raise ValueError(tr("任務要是 .py、.txt 或 .m 檔"))
    if m:
        matlab.check(src)
    elif Task(src).bad:
        raise ValueError(Task(src).bad)
    j = name.lower().endswith(".json")          # 最早版本的路徑，轉成文字
    to = os.path.join(FOLDER, name[:-5] + ".txt" if j else name)
    os.makedirs(FOLDER, exist_ok=True)
    if os.path.exists(to) and not os.path.samefile(src, to):
        if not over:
            raise FileExistsError(to)
        shutil.copy2(to, to + ".bak")
    if j:
        P.save(to, P.load(src))
    elif not os.path.exists(to) or not os.path.samefile(src, to):
        shutil.copyfile(src, to)
    if m:
        n = os.path.splitext(os.path.basename(src))[0]
        to = os.path.join(FOLDER, n + "_m.py")
        if not os.path.exists(to):              # 已經有就是改過的，不蓋掉
            with open(to, "w", encoding="utf-8") as f:
                f.write(MATLAB % dict(m=os.path.basename(src), n=n))
    return to


def new(name="", path=False):
    """開一個新的任務，還沒有步驟。path = 路徑程式，名稱就是檔名。"""
    os.makedirs(FOLDER, exist_ok=True)
    kind, n = "path_%d.txt" if path else "task_%d.py", 1
    while os.path.exists(os.path.join(FOLDER, kind % n)):
        n += 1
    f = os.path.join(FOLDER, kind % n)
    if path:
        f = _named(name) if name else f
        P.save(f, "HOME")
    else:
        S.Plan(name or tr("新任務 %d") % n).save(f)
    return f


def _named(name, old=""):
    """路徑程式的名稱 -> 檔案。檔名不能用的字換成底線。"""
    n = re.sub(r'[\\/:*?"<>|\x00-\x1f]', "_", name).strip(" .").lstrip("_.")
    if not n:
        raise ValueError(tr("這個名稱不能用"))
    f = os.path.join(FOLDER, n + ".txt")
    if os.path.exists(f) and not (old and os.path.samefile(f, old)):
        raise ValueError(tr("已經有叫「%s」的任務，請換一個名稱") % n)
    return f


def rename(task, name):
    """路徑程式改名，回傳新的檔案。"""
    f = _named(name, task.file)
    os.rename(task.file, f)
    return f


def start(task, arm, only=None):
    """執行 .py 任務 (路徑程式在 path_box.py 執行)。在背景呼叫。每次都重新讀檔，改完存檔再按執行就是新的。only = 只執行第幾行那一步。"""
    if FOLDER not in sys.path:
        sys.path.append(FOLDER)                 # 任務可以 import 同資料夾的檔案
    for n, m in list(sys.modules.items()):      # 那些檔案也可能改過，所以要重新讀
        if os.path.dirname(os.path.abspath(getattr(m, "__file__", None) or os.sep)) == os.path.abspath(FOLDER):
            del sys.modules[n]
    importlib.invalidate_caches()
    try:
        with open(task.file, encoding="utf-8-sig") as f:
            t = ast.parse(f.read())
        if only:
            run = [n for n in t.body if getattr(n, "name", "") == "run"][0]
            run.body = [n for n in ast.walk(run) if isinstance(n, ast.Expr) and n.lineno == only]
        code = compile(t, task.file, "exec")
        arm._file = task.file
        m = types.ModuleType("rm501_task")
        m.__file__ = task.file
        m.print = lambda *a, sep=" ", **k: arm.say(sep.join(map(str, a)))
        exec(code, m.__dict__)
        m.run(arm)
    except Stopped:
        raise RuntimeError(tr("已停止"))
    except SystemExit:
        pass
    except Exception as e:
        at = [f.lineno for f in traceback.extract_tb(e.__traceback__) if f.filename == task.file]
        if not at:
            raise
        n = [s.line for s in task.plan.steps] if task.plan else []
        raise RuntimeError((tr("第 %d 步：%s") % (n.index(at[-1]) + 1, e)) if at[-1] in n else tr("第 %d 行：%s") % (at[-1], str(e) or type(e).__name__)) from e


def help_text():
    """任務能用的功能，由 Arm 的說明自動產生。"""
    out = [tr("任務是一個 .py 檔，裡面要有 def run(arm):。長度是 mm，角度是度，和面板上的數字一樣。"),
           tr("print(...) 會顯示在面板上。按「中止」會在下一個動作前離開。"), ""]
    for n, f in vars(Arm).items():
        d = inspect.getdoc(f)
        if n[0] == "_" or not d or isinstance(f, type):
            continue
        s = "" if isinstance(f, property) else "(%s)" % ", ".join(str(p) for p in list(inspect.signature(f).parameters.values())[1:])
        out += ["arm.%s%s" % (n, s), "    " + tr(d).replace("\n", "\n    ")]
    return "\n".join(out + ["", tr(inspect.getdoc(Item)), "", tr("【範例】"), EMPTY % tr("新任務 %d") % 1])


# ---------- 任務能用的功能 ----------
def color_of(name):
    """顏色的名稱，中文、英文都可以，才不會切換語言後任務就不能用。"""
    from .handeye import COLORS, NAMES
    for k in (NAMES, ("red", "orange", "yellow", "green", "blue", "purple", "pink", "black", "grey", "white")):
        if name in k:
            return COLORS[k.index(name)]
    raise ValueError(tr("沒有「%s」這個顏色") % name)


class Item:
    """找到的物體。x y 是中心 (mm)，size 是長短邊 (mm)，angle 是方向 (度)，tries 是夾過幾次都還在原地。"""

    def __init__(self, thing, tries=0):
        self.thing, self.tries = thing, tries
        self.color, self.x, self.y = thing.color, thing.x * 1000, thing.y * 1000
        self.size, self.angle = thing.size, thing.angle

    def near(self, other, mm=12):
        """是不是同一個位置的同一種東西。"""
        return self.color == other.color and ((self.x - other.x) ** 2 + (self.y - other.y) ** 2) ** .5 < mm


class Arm:
    CannotPick, Unreachable = CannotPick, Unreachable

    def __init__(self, robot, stop, say, vision=None, xy=None, height=24.0, scale=None):
        self._r, self._stop, self._say, self._v, self._xy, self._h = robot, stop, say, vision, xy, height
        self._scale, self._last, self._gone, self.missed = scale or (lambda k: None), None, [], 0
        self._power = robot.enabled                 # 馬達沒開就只能用鏡頭。中途才開的也不算，因為沒有先問過周圍淨空
        self._file, self._line = None, 0            # 現在執行到哪一行，給面板顯示

    # ---------- 移動 ----------
    def _alive(self):
        """每個動作前後都會來這裡：按了中止就離開，動手臂的任務馬達斷電也要停。"""
        if self._stop.is_set():
            raise Stopped()
        if self._power and not self._r.enabled:
            raise RuntimeError(self._r.fault or tr("馬達已停用，任務中止"))
        f = sys._getframe(1)
        while f and f.f_code.co_filename != self._file:
            f = f.f_back
        self._line = f.f_lineno if f else self._line

    def _do(self, fn, *a, **k):
        """執行一個動作。按了中止就離開整個任務。"""
        self._alive()
        try:
            out = fn(*a, **k)
        except Exception:
            if self._stop.is_set():
                raise Stopped()
            raise
        self._alive()
        return out

    def _go(self, fn, *a, **k):
        """執行一個手臂會動的動作。"""
        if not self._power:
            raise RuntimeError(tr("這一步要動手臂，請先按上方的「馬達」開啟再執行"))
        self._r.speed = 1.0
        return self._do(fn, *a, **k)

    def _way(self, q):
        """走到 q，中間會碰到桌面或桌上的東西就先抬高。"""
        v = self._v
        if v and v.ready and v.cal and v.H:
            from .tags import travel
            try:
                way = travel(self._r.command(), q, v.obstacles(), v.eye())
            except Unreachable:
                way = route(self._r.command(), q)
        else:
            way = route(self._r.command(), q)
        for k in way:
            self._go(self._r.move_joints, k)

    def home(self):
        """回原點姿勢 (站直)。"""
        self._way(list(C.HOME_POSE))

    def joints(self, a1, a2, a3, a4, a5):
        """五個關節一起走到這些角度。"""
        self._go(self._r.move_joints, [a1, a2, a3, a4, a5])

    def move(self, x, y, z, ry=None, rx=0.0):
        """指尖到 X Y Z。ry = 夾爪俯仰 (90 朝下、0 水平，不填就自動選)，rx = 夾爪自轉。走的不是直線。"""
        self._way(ik(x / 1000, y / 1000, z / 1000, None if ry is None else -ry, rx))

    def line(self, x, y, z, ry=None, rx=None):
        """指尖走直線到 X Y Z。ry、rx 不填就是夾爪角度不變。"""
        self._go(self._r.move_line, x / 1000, y / 1000, z / 1000, None if ry is None else -ry, rx)

    def close(self):
        """夾緊。"""
        self._go(self._r.gripper, True)

    def open(self):
        """打開。"""
        self._go(self._r.gripper, False)

    def grab(self, x, y, z, ry, rx=0.0):
        """夾固定位置的東西，不用鏡頭：到正上方、打開、直直下去、夾緊、直直上來。X Y Z 是夾的時候指尖的位置。"""
        if self._r.grip:
            raise RuntimeError(tr("夾爪現在是夾著的。有東西就先放下，再按「FALSE 打開」"))
        self._visit(self.open, self.close, x, y, z, ry, rx)

    def put(self, x, y, z, ry, rx=0.0):
        """放到固定的位置：到正上方、直直下去、打開、直直上來。X Y Z 是放的時候指尖的位置。"""
        self._visit(lambda: None, self.open, x, y, z, ry, rx)

    def _visit(self, before, there, x, y, z, ry, rx):
        q = S.above(x / 1000, y / 1000, z / 1000, ry, rx)
        self._way(q)
        before()
        self.line(x, y, z, ry, rx)
        there()
        self.line(x, y, fk(q)[2] * 1000, ry, rx)

    def table(self, x, y):
        """底板移到 X Y (counts)。"""
        if self._xy is None or not self._xy.homed:
            raise RuntimeError(tr("底板還沒歸零") if self._xy else tr("現在不能動底板，請先切到底板或用模擬"))
        self._go(self._xy.move, [x, y], self._stop)

    def run(self, text):
        """執行一段路徑程式 (PTP、LIN 那種寫法)。"""
        self._go(P.run, self._r, text, self._stop)

    def speed(self, percent):
        """之後的動作用百分之幾的速度。上限是面板上設的速度，不會比它快。"""
        self._scale(min(100.0, max(1.0, float(percent))) / 100)

    def wait(self, sec):
        """等幾秒。不要用 time.sleep，那樣按中止要等它睡完。"""
        end = time.monotonic() + sec
        while time.monotonic() < end:
            self._alive()
            time.sleep(min(.02, max(0, end - time.monotonic())))
        self._alive()

    def say(self, text):
        """在面板上顯示文字。"""
        if self._stop.is_set():
            raise Stopped()
        self._say(str(text))

    @property
    def position(self):
        """指尖現在的 (X, Y, Z, RX, RY)。"""
        q = self._r.fb
        x, y, z, p = fk(q)
        return x * 1000, y * 1000, z * 1000, q[4], -p

    @property
    def angles(self):
        """五個關節現在的角度。"""
        return tuple(self._r.fb)

    @property
    def stopped(self):
        """按了中止就是 True。自己寫很長的計算時可以看它。"""
        return self._stop.is_set()

    # ---------- 鏡頭 ----------
    def _eyes(self, *roles, cal=True):
        self._alive()
        if not self._v:
            raise RuntimeError(tr("這裡沒有鏡頭可以用"))
        self._v.usable(*roles, pose=cal)
        if cal and not self._v.cal:
            raise RuntimeError(tr("還沒算座標，請先在「任務」的「手動夾取」做「算座標」"))
        return self._v

    def photo(self, camera="out"):
        """拍一張：numpy 陣列，高 x 寬 x RGB。camera = "out" 外面鏡頭，"hand" 手臂鏡頭。"""
        return self._do(self._eyes(camera, cal=False).look, camera)

    def to_table(self, px, py, camera="out", height=0.0):
        """照片上的一點 (像素) -> 桌面座標 (X, Y) mm。height = 那一點離桌面多高 (mm)。手臂拍完還沒移動時才對。"""
        v = self._eyes(camera)
        p = v.H.to_table(v.H.camera(v.cal, camera, list(self._r.fb)), v.lens[camera], v.cal, [[px, py]], height / 1000)[0]
        return float(p[0]) * 1000, float(p[1]) * 1000

    def find(self, color=None, height=None):
        """用外面鏡頭找物體，大的在前面。color = 只要這個顏色，height = 物體高度 (mm)。手臂擋到鏡頭會先回原點姿勢。"""
        v = self._eyes("out")
        color = color and color_of(color)
        self._clear(v)
        self._do(v.look_out, (self._h if height is None else height) / 1000)
        return [t for t in self._seen() if color in (None, t.color)]

    def _clear(self, v):
        """手臂擋到外面鏡頭就先回原點姿勢。"""
        if v.blocking(self._r.fb):
            if not self._power:
                raise RuntimeError(tr("手臂擋到外面鏡頭。請先把手臂移開，或開馬達讓它自己移開"))
            self.home()

    def see(self, color=None, height=None):
        """外面鏡頭拍一張，把看到的物體和位置寫出來。手臂不會動，馬達不用開。"""
        v = self._eyes("out")
        color = color and color_of(color)
        if v.blocking(self._r.fb):
            self.say(tr("手臂擋到鏡頭的一部分，可能會漏看"))
        self._do(v.look_out, (self._h if height is None else height) / 1000)
        out = [t for t in self._seen() if color in (None, t.color)]
        self.say(tr("看到 %d 個物體") % len(out))
        for t in out:
            self.say(tr("%s　X %.0f Y %.0f　%.0f x %.0f mm　%.0f°") % (t.color, t.x, t.y, *t.size, t.angle))
        return out

    def collect(self, color=None, to=None, count=None, height=None, check=True):
        """用外面鏡頭找物體，一個一個夾起來放好，直到沒有了，回傳放好幾個。
        color = 只要這個顏色。to = (X, Y) 放到那裡，不填就放到那個顏色的放置點，False = 夾著不放 (只夾一個)。
        count = 最多幾個。check = 夾之前用手臂鏡頭再量一次，比較準。沒夾到的會再試一次，不能夾的會跳過。"""
        skip, done, old, told = [], 0, self.missed, False
        while True:
            seen = [t for t in self.find(color, height) if t.tries < 2 and not any(t.near(s) for s in skip)]
            todo = [t for t in seen if to is not None or self.spot(t.color)]
            if len(todo) < len(seen) and not told:
                told = tr("還沒設定放置點，所以不夾：%s。在「任務」的「手動夾取」按「放置點」設定") % tr("、").join(sorted({t.color for t in seen if t not in todo}))
                if not todo and not done:
                    raise RuntimeError(told)
                self.say(told)
            got = done - (self.missed - old)
            if not todo or count and got >= count:
                break
            t = todo[0]
            self.say(tr("%s　X %.0f Y %.0f，還有 %d 個") % (t.color, t.x, t.y, len(todo)))
            try:
                if check:
                    self.check(t)
                self.pick(t, to)
                if to is False:
                    return 1
                done += 1
            except CannotPick as e:
                self.say(tr("跳過 %s：%s") % (t.color, e))
                skip.append(t)
        self.say(tr("放好 %d 個，跳過 %d 個，沒夾到 %d 次") % (got, len(skip), self.missed - old))
        return got

    def _seen(self):
        """剛才看到的物體。順便看上次夾的有沒有夾走。"""
        v = self._v
        out = [Item(t) for t in v.found]
        if self._last:                          # 剛才夾的那個還在原地，就是沒夾到
            item, put = self._last
            self._last = None
            if any(t.near(item) for t in out):
                self.missed += 1
                self._gone.append(item)
                if put:
                    v.places.undo(item.color, put)
                self.say(tr("%s色的沒夾到，還在原地") % item.color)
        for t in out:
            t.tries = sum(t.near(g) for g in self._gone)
        v.later.append(v.list)
        return out

    def matlab(self, file, color="", height=None, size=(24, 24)):
        """用同資料夾的 MATLAB 程式找物體：拍一張外面鏡頭的照片給它，它回傳位置，用法和 arm.find 一樣。
        color = 找到的算什麼顏色 (會放到那個顏色的放置點)，height = 物體高度 (mm)，size = 不知道大小時用的長短邊 (mm)。"""
        v = self._eyes("out")
        color, h = color and color_of(color), (self._h if height is None else height) / 1000
        self._clear(v)
        img = self._do(v.look, "out")
        self.say(tr("%s 計算中，第一次開 MATLAB 要等一下") % file)
        at, mask = matlab.call(os.path.join(FOLDER, file), img, self._stop.is_set)
        self._alive()
        self._do(v.told, img, at, mask, h, size, color)
        return self._seen()

    def item(self, x, y, size=(24, 24), angle=0.0, height=None, color=""):
        """自己的辨識程式找到的物體，做成可以給 arm.pick 用的。x y = 中心 (mm)，size = 長短邊 (mm)，angle = 長邊的方向 (度)，height = 高度 (mm)。"""
        from .places import block
        a, b = size
        h = self._h if height is None else height
        if not (a > 0 and b > 0 and h > 0):
            raise ValueError(tr("物體的長、寬、高都要大於 0"))
        t = block(x / 1000, y / 1000, a, b, angle, h / 1000)
        t.color = color and color_of(color)
        return Item(t)

    def check(self, item):
        """手臂鏡頭靠近再量一次，位置會更準。"""
        v = self._eyes("hand")
        v.sel, v.good = item.thing, None
        try:
            self._go(v.measure, item.thing, v.watch_from(item.thing))
        except (Unreachable, v.Unseen) as e:
            raise CannotPick(str(e))
        v.later.append(v.list)

    def spot(self, color):
        """這個顏色的放置點 (X, Y) mm，沒設定是 None。"""
        v = self._eyes()
        at = v.places.spot.get(color_of(color))
        return at and (at[0] * 1000, at[1] * 1000)

    def pick(self, item, to=None):
        """夾起來，放到這個顏色的放置點，再退開。to = (X, Y) 改放那裡，to = False 夾著不放。
        沒有放置點也是夾著不放。不能夾的時候丟 arm.CannotPick，手臂不會動。"""
        v = self._eyes()
        if self._r.grip:
            raise RuntimeError(tr("夾爪現在是夾著的。有東西就先放下，再按「FALSE 打開」"))
        if v.sel is not item.thing:
            v.sel, v.good = item.thing, None
        v.to = to if to in (None, False) else (to[0] / 1000, to[1] / 1000)
        try:
            v.plan(v.more if v.good else ())
            if not v.way_there:
                raise CannotPick(v.why)
            if v.found:
                v.later.append(v.list)
            put = self._go(v.fetch)
        finally:
            v.to = None
        self._last = item, put
