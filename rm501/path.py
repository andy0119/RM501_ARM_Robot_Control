"""路徑程式：寫法接近 KUKA KRL，一行一個動作。角度是度，長度是 mm。; 後面是註解。

【移動】
HOME                          回原點 (上臂和前臂直立、夾爪水平朝前)
PTP A1 -20, A2 -40            關節移動，沒寫到的軸不動
PTP X 320, Y 0, Z 100         指尖移到座標，路線不是直線
LIN X 320, Y 50, Z 100        指尖走直線，只能用 X Y Z RX RY
PTP_REL A1 10 / LIN_REL Z 50  從目前位置再移動多少
  RY = 夾爪俯仰：0 水平、90 朝下、-90 朝上。不寫會自動找
  RX = 夾爪自轉，等於 A5。RZ 由 X、Y 決定，五軸手臂不能單獨指定
  (以前的寫法 P 也可以，P = -RY)
  V = 速度：PTP 是 1~100 %，LIN 是 1~50 mm/s。例如 LIN Z 50, V 30
  CONT = 不停下來，圓滑通過。例如 LIN X 320 CONT，或 CONT 20 (提早 20 mm 轉彎)
第一個移動必須是 HOME，或寫滿 A1~A5，或寫滿 X Y Z RX RY 的 PTP。

【座標系】
BASE = {X 300, Y 0, Z 20, A 30}  工件座標：之後的 X Y Z 從這裡算起，A = 繞 Z 軸轉
TOOL = {Z 30}                    工具比指尖長 30 mm (短的話用負數)
BASE = 0 / TOOL = 0              取消

【其他動作】
TABLE X 500, Y -200           底板 XY (counts)
GRIP TRUE / GRIP FALSE        夾爪夾緊 / 打開，動作完自動斷電
GRIP OFF                      夾爪立刻斷電
WAIT 1.5                      等待 (秒)

【變數和點位】
N = 3
H = 50 + N * 10
P1 = {X 320, Y 0, Z 100, RX 0, RY 80}
PTP P1                        移到點位
LIN P1, Z 50                  用 P1，但 Z 改成 50
LIN X 300 + N * 20            數字的地方都可以寫算式

【邏輯】
FOR I = 1 TO 3                重複，I 依序是 1 2 3。可加 STEP 2
  ...
ENDFOR
LOOP                          一直重複，按「中止」才停。只能放在主程式最後面
  ...
ENDLOOP
WHILE N > 0 ... ENDWHILE
IF I == 2 THEN ... ELSE ... ENDIF      比較用 == <> > < >= <=，可用 AND OR NOT
DEF PICK() ... END            副程式，寫 PICK() 呼叫"""
from .lang import tr
import ast
import json
import re
import time
import unicodedata
from math import cos, isfinite, radians, sin
from . import config as C
from .kinematics import check_clearance, check_limits, fk, ik, line
from .track import Segment, Track
from .xy import check_xy

JOINTS = ("A1", "A2", "A3", "A4", "A5")
CART = ("X", "Y", "Z", "P")
MOVES = ("PTP", "LIN", "PTP_REL", "LIN_REL")
WORDS = set(MOVES) | set(JOINTS) | set(CART) | set(
    "V A B C RX RY RZ HOME CONT C_DIS C_PTP BASE TOOL TABLE GRIP WAIT SEC FOR TO STEP ENDFOR WHILE ENDWHILE IF THEN ELSE ENDIF "
    "DEF END AND OR NOT MOD TRUE FALSE LOOP ENDLOOP".split())
LIN_MAX = C.LIN_VMAX * 1000
MAX_MOVES, MAX_LOOPS = 2000, 20000
NAME = r"[A-Z_][A-Z0-9_]*"
# A1 後面要有空格或符號，A15 才不會被當成 A1 = 5；P1 是點位名稱，所以 P 也一樣
KEY = re.compile(r"(?<![\w.])(?:(A[1-5]|R[XYZ]|P|A|B|C)(?=[\s=:+\-(])|([XYZV])(?=[\s=:+\-(.\d]))(?!\s*(?:==|<>))")


HELP_EN = """Path program: similar to KUKA KRL, one move per line. Angles in degrees, lengths in mm. Text after ; is a comment.

[Moves]
HOME                          Go home (upper arm and forearm vertical, gripper horizontal forward)
PTP A1 -20, A2 -40            Joint move; axes not written stay where they are
PTP X 320, Y 0, Z 100         Move the tip to a position; the route is not a straight line
LIN X 320, Y 50, Z 100        Move the tip in a straight line; only X Y Z RX RY
PTP_REL A1 10 / LIN_REL Z 50  Move relative to the current position
  RY = gripper pitch: 0 horizontal, 90 down, -90 up. Found automatically if not written
  RX = gripper roll, same as A5. RZ is set by X and Y; a 5-axis arm cannot set it alone
  (the old form P also works, P = -RY)
  V = speed: PTP 1~100 %, LIN 1~50 mm/s. e.g. LIN Z 50, V 30
  CONT = do not stop, pass smoothly. e.g. LIN X 320 CONT, or CONT 20 (turn 20 mm early)
The first move must be HOME, or a PTP with all of A1~A5, or all of X Y Z RX RY.

[Frames]
BASE = {X 300, Y 0, Z 20, A 30}  Work frame: later X Y Z are measured from here, A = rotation about Z
TOOL = {Z 30}                    The tool is 30 mm longer than the tip (negative if shorter)
BASE = 0 / TOOL = 0              Cancel

[Other actions]
TABLE X 500, Y -200           Table XY (counts)
GRIP TRUE / GRIP FALSE        Close / open the gripper, power cut automatically afterwards
GRIP OFF                      Cut gripper power now
WAIT 1.5                      Wait (seconds)

[Variables and points]
N = 3
H = 50 + N * 10
P1 = {X 320, Y 0, Z 100, RX 0, RY 80}
PTP P1                        Move to a point
LIN P1, Z 50                  Use P1 but with Z = 50
LIN X 300 + N * 20            Any number can be an expression

[Logic]
FOR I = 1 TO 3                Repeat, I = 1 2 3. STEP 2 can be added
  ...
ENDFOR
LOOP                          Repeat forever until "Stop". Only at the end of the main program
  ...
ENDLOOP
WHILE N > 0 ... ENDWHILE
IF I == 2 THEN ... ELSE ... ENDIF      Compare with == <> > < >= <=, AND OR NOT allowed
DEF PICK() ... END            Subprogram, call it with PICK()"""


def help_text():
    from .lang import LANG
    return HELP_EN if LANG == "en" else __doc__


class PathError(ValueError):
    line = None


def _fail(n, e):
    x = PathError(tr("第 %d 行: %s") % (n, e))
    x.line = n
    return x


# ---------- 算式 ----------
_BIN = {ast.Add: lambda a, b: a + b, ast.Sub: lambda a, b: a - b, ast.Mult: lambda a, b: a * b, ast.Div: lambda a, b: a / b, ast.Mod: lambda a, b: a % b}
_CMP = {ast.Eq: lambda a, b: abs(a - b) < 1e-9, ast.NotEq: lambda a, b: abs(a - b) >= 1e-9, ast.Lt: lambda a, b: a < b, ast.LtE: lambda a, b: a <= b,
        ast.Gt: lambda a, b: a > b, ast.GtE: lambda a, b: a >= b}


def expr(s):
    """算式文字 -> 語法樹。只允許數字、變數、四則運算和比較。"""
    s = s.strip()
    bad = PathError(tr("看不懂「%s」，寫法像 A1 50 或 X 10，中間用逗號分開") % s)
    if not s or len(s) > 200 or re.search(r"(?<![A-Z_\d.])[\d.]+[A-Z_]", s) or re.search(r"[^\w\s.+\-*/()<>=!]", s, re.A):
        raise bad
    t = re.sub(r"(?<![\w.])0+(?=\d)", "", s).replace("<>", "!=")
    for a, b in (("AND", " and "), ("OR", " or "), ("NOT", " not "), ("MOD", " % "), ("TRUE", "1"), ("FALSE", "0")):
        t = re.sub(r"\b%s\b" % a, b, t)
    try:
        e = ast.parse(t.strip(), mode="eval").body
    except (SyntaxError, ValueError, RecursionError, MemoryError):
        raise bad
    for n in ast.walk(e):
        if isinstance(n, ast.Name):
            if n.id in WORDS:
                raise bad
        elif not isinstance(n, (ast.BinOp, ast.UnaryOp, ast.Compare, ast.BoolOp, ast.Constant, ast.Load, ast.USub, ast.UAdd, ast.Not, ast.And, ast.Or)
                            + tuple(_BIN) + tuple(_CMP)):
            raise bad
    return e


def value(e, env):
    if isinstance(e, ast.Constant):
        return float(e.value)
    if isinstance(e, ast.Name):
        if e.id not in env:
            raise PathError(tr("%s 還沒有設定") % e.id)
        if isinstance(env[e.id], dict):
            raise PathError(tr("%s 是點位，不是數字") % e.id)
        return env[e.id]
    if isinstance(e, ast.UnaryOp):
        v = value(e.operand, env)
        return float(not v) if isinstance(e.op, ast.Not) else -v if isinstance(e.op, ast.USub) else v
    if isinstance(e, ast.BoolOp):
        v = [value(x, env) for x in e.values]
        return float(all(v) if isinstance(e.op, ast.And) else any(v))
    if isinstance(e, ast.Compare):
        a, ok = value(e.left, env), True
        for op, x in zip(e.ops, e.comparators):
            b = value(x, env)
            ok, a = ok and _CMP[type(op)](a, b), b
        return float(ok)
    a, b = value(e.left, env), value(e.right, env)
    if isinstance(e.op, (ast.Div, ast.Mod)) and b == 0:
        raise PathError(tr("不能除以 0"))
    r = _BIN[type(e.op)](a, b)
    if not isfinite(r) or abs(r) > 1e12:
        raise PathError(tr("算出來的數字太大"))
    return r


def _pairs(s, allowed):
    """「X 10, Y N*2」-> {"X": 算式, "Y": 算式}"""
    s = s.strip()
    if s.startswith("{") and s.endswith("}"):
        s = s[1:-1].strip()
    ks = list(KEY.finditer(s))
    if not ks or s[:ks[0].start()].strip():
        raise PathError(tr("看不懂「%s」，寫法像 A1 50 或 X 10，中間用逗號分開") % (s[:ks[0].start()] if ks else s).strip())
    out = {}
    for i, m in enumerate(ks):
        k = m.group(1) or m.group(2)
        v = s[m.end():ks[i + 1].start() if i + 1 < len(ks) else len(s)].strip()
        v = re.sub(r"^[=:]", "", v[:-1] if v.endswith(",") and i + 1 < len(ks) else v)
        if k == "RZ":
            raise PathError(tr("RZ 由 X、Y 決定，五軸手臂不能單獨指定"))
        e, k = expr(v), {"RX": "A5", "RY": "P"}.get(k, k)
        if m.group(1) == "RY":                  # 內部用俯仰角 P，朝下是 -90；RY 朝下是 90
            e = ast.UnaryOp(ast.USub(), e)
        if k not in allowed:
            raise PathError(tr("這裡不能用 %s") % (m.group(1) or k))
        if k in out:
            raise PathError(tr("%s 寫了兩次") % (m.group(1) or k))
        out[k] = e
    return out


# ---------- 文字 -> 語法 ----------
def clean(s):
    s = unicodedata.normalize("NFKC", s).replace("−", "-").replace("–", "-").replace("、", ",")   # 全形也可以
    return re.split(r";|//|#", s)[0].strip().upper()


def _move(op, rest):
    c = dict(op=op, cont=None, base=None, v={})
    m = re.search(r"[,\s]+(?:CONT|C_DIS|C_PTP)(?:\s+(\d+\.?\d*))?\s*$", " " + rest)
    if m:
        c["cont"], rest = float(m.group(1) or 10), (" " + rest)[:m.start()].strip()
        if not 1 <= c["cont"] <= 100:
            raise PathError(tr("CONT 後面的數字要在 1 ~ 100"))
    m = re.match(r"(%s)\s*(?:,\s*|:\s*|$)" % NAME, rest)
    if m and (m.group(1) == "HOME" or m.group(1) not in WORDS and not re.fullmatch(r"[AXYZV]\d+", m.group(1))):
        if op.endswith("_REL") or op == "LIN" and m.group(1) == "HOME":
            raise PathError(tr("%s 後面不能用 %s") % (op, m.group(1)))
        c["base"], rest = m.group(1), rest[m.end():]
        if not rest.strip() and m.group(0).rstrip().endswith((",", ":")):
            raise PathError(tr("逗號後面沒有東西"))
    if rest.strip():
        c["v"] = _pairs(rest, JOINTS + CART + ("V",))
    v = [k for k in c["v"] if k != "V"]
    if not v and not c["base"]:
        raise PathError(tr("%s 後面要有 A1~A5 或 X Y Z，或點位名稱") % op)
    if op.startswith("LIN") and any(k in JOINTS[:4] for k in v):
        raise PathError(tr("LIN 只能用 X Y Z RX RY。A1~A4 請用 PTP"))
    if any(k in v for k in CART) and any(k in v for k in JOINTS[:4]):
        raise PathError(tr("同一行有 X Y Z RX RY 時，不能再寫 A1~A4，它們會由座標算出來。請分成兩行"))
    return c


def statement(s):
    """一行 (已整理成大寫) -> 語法 dict。"""
    m = re.match(r"\$?(%s)\s*=(?!=)\s*(.+)$" % NAME, s)
    if m and m.group(1) != "GRIP":
        k, r = m.groups()
        if k in ("BASE", "TOOL"):
            return dict(op=k, v={} if r.strip(" {}") in ("0", "$NULLFRAME") else _pairs(r, ("X", "Y", "Z", "A", "B", "C")))
        if k in WORDS or re.fullmatch(r"[AXYZV]\d+", k):
            raise PathError(tr("%s 是保留字，請換一個變數名稱") % k)
        if r.startswith("{"):
            v = _pairs(r, JOINTS + CART)
            if any(x in v for x in CART) and any(x in v for x in JOINTS[:4]):
                raise PathError(tr("點位有 X Y Z RX RY 時，不能再寫 A1~A4"))
            return dict(op="POINT", name=k, v=v)
        return dict(op="LET", name=k, v=expr(r))
    m = re.match(r"(%s)\s*(.*)$" % NAME, s)
    op, r = m.groups() if m else ("", "")
    if op in MOVES:
        return _move(op, r)
    if op == "HOME":
        return _move("PTP", "HOME" + (", " + r if r and not re.match(r"CONT|C_", r) else " " + r))
    if op in ("DECL", "INT", "REAL", "BOOL"):
        return dict(op="NOP")
    if op in ("BASE", "TOOL"):
        raise PathError(tr("座標系寫成 BASE = {X 100, Y 0, Z 0}。要移動底板請改用 TABLE X 500") if op == "BASE" else tr("工具寫成 TOOL = {Z 30}"))
    if op == "TABLE":
        return dict(op=op, v=_pairs(r, ("X", "Y")))
    if op == "GRIP":
        v = {"TRUE": True, "FALSE": False, "OFF": None, "B": True, "A": False}      # A、B 是舊寫法
        r = r.lstrip("= ")
        if r not in v:
            raise PathError(tr("夾爪寫 GRIP TRUE (夾緊)、GRIP FALSE (打開) 或 GRIP OFF (斷電)"))
        return dict(op=op, close=v[r])
    if op == "WAIT":
        return dict(op=op, v=expr(re.sub(r"^SEC\b", "", r) or "?"))
    if op == "FOR":
        m = re.match(r"(%s)\s*=\s*(.+?)\s+TO\s+(.+?)(?:\s+STEP\s+(.+))?$" % NAME, r)
        if not m or m.group(1) in WORDS:
            raise PathError(tr("迴圈寫成 FOR I = 1 TO 3"))
        return dict(op=op, name=m.group(1), a=expr(m.group(2)), b=expr(m.group(3)), c=expr(m.group(4) or "1"))
    if op == "WHILE":
        return dict(op=op, v=expr(r))
    if op == "IF":
        m = re.match(r"(.+?)\s*\bTHEN$", r)
        if not m:
            raise PathError(tr("條件寫成 IF I == 2 THEN"))
        return dict(op=op, v=expr(m.group(1)))
    if op in ("ELSE", "ENDIF", "ENDFOR", "ENDWHILE", "ENDLOOP", "END") and not r:
        return dict(op=op)
    if op == "DEF":
        m = re.fullmatch(r"(%s)\s*\(\s*\)" % NAME, r)
        if not m or m.group(1) in WORDS:
            raise PathError(tr("副程式寫成 DEF PICK()，最後用 END 結束"))
        return dict(op=op, name=m.group(1))
    if op == "LOOP" and not r:
        return dict(op=op)
    if op and op not in WORDS and re.fullmatch(r"\(\s*\)", r):
        return dict(op="CALL", name=op)
    raise PathError(tr("看不懂這一行。動作要用 PTP、LIN、HOME、TABLE、GRIP 或 WAIT 開頭"))


CLOSE = {"ENDFOR": "FOR", "ENDWHILE": "WHILE", "ENDIF": "IF", "ENDLOOP": "LOOP", "END": "DEF"}


def parse(text):
    """回傳 (主程式, 副程式)。"""
    main, defs, stack = [], {}, []
    cur = main
    for n, s in enumerate(text.splitlines(), 1):
        try:
            s = clean(s)
            if not s:
                continue
            c = statement(s)
            c["line"], op = n, c["op"]
            if op == "DEF":
                if stack:
                    raise PathError(tr("DEF 不能寫在別的 DEF、FOR 或 IF 裡面"))
                if c["name"] in defs:
                    raise PathError(tr("副程式 %s 寫了兩次") % c["name"])
                c["body"] = defs[c["name"]] = []
            elif op in ("FOR", "WHILE", "IF", "LOOP"):
                if op == "LOOP" and any(k[0]["op"] != "DEF" for k in stack):
                    raise PathError(tr("LOOP 只能放在主程式最外層，裡面的重複請用 FOR"))
                c["body"], c["other"] = [], []
                cur.append(c)
            elif op == "ELSE":
                if not stack or stack[-1][0]["op"] != "IF" or stack[-1][0].get("has_else"):
                    raise PathError(tr("ELSE 沒有對應的 IF"))
                stack[-1][0]["has_else"], cur = True, stack[-1][0]["other"]
                continue
            elif op in CLOSE:
                if not stack or stack[-1][0]["op"] != CLOSE[op]:
                    raise PathError(tr("%s 沒有對應的 %s") % (op, CLOSE[op]) + (tr("，裡面的 %s 還沒結束") % stack[-1][0]["op"] if stack else ""))
                cur = stack.pop()[1]
                continue
            else:
                if op != "NOP":
                    cur.append(c)
                continue
            stack.append((c, cur))
            cur = c["body"]
        except ValueError as e:
            raise _fail(n, e)
    if stack:
        c = stack[-1][0]
        raise _fail(c["line"], tr("%s 沒有結束，少了 %s") % (c["op"], {v: k for k, v in CLOSE.items()}[c["op"]]))
    if not main and defs:
        main = next(iter(defs.values()))        # KUKA 習慣把主程式也寫在 DEF 裡
    if not main:
        raise PathError(tr("程式是空的"))
    return main, defs


# ---------- 展開、計算、檢查 ----------
def _snap(q):
    """剛好停在極限上時，感測誤差不要被當成超出極限。"""
    return [min(h, max(l, v)) if l - .5 < v < h + .5 else v for v, l, h in zip(q, C.QMIN, C.QMAX)]


def to_base(x, y, z, base):
    """世界座標 -> 工件座標 (m)。"""
    a, dx, dy = radians(base[3]), x - base[0], y - base[1]
    return dx * cos(a) + dy * sin(a), -dx * sin(a) + dy * cos(a), z - base[2]


def to_world(x, y, z, base):
    a = radians(base[3])
    return base[0] + x * cos(a) - y * sin(a), base[1] + x * sin(a) + y * cos(a), base[2] + z


class Runner:
    """照順序把程式走一遍，得到每個實際動作。沒有讀取感測器，所以執行前就能全部算完。"""

    def __init__(self, defs, q, xy):
        self.defs, self.q, self.xy = defs, _snap(q), list(xy)
        self.env, self.out, self.depth, self.count, self.first = {}, [], 0, 0, True
        self.base, self.tool = (0.0, 0.0, 0.0, 0.0), 0.0
        self.loop = None                        # 主程式最後的 LOOP

    def block(self, cmds):
        for c in cmds:
            self.count += 1
            try:
                if self.loop:
                    raise PathError(tr("前面的 LOOP 會一直重複，這行不會執行到"))
                if self.count > MAX_LOOPS or len(self.out) > MAX_MOVES:
                    raise PathError(tr("程式展開後太長，可能是迴圈停不下來"))
                self.one(c)
            except PathError as e:
                raise e if e.line else _fail(c["line"], e)
            except ValueError as e:
                raise _fail(c["line"], e)

    def one(self, c):
        op, val = c["op"], lambda e: value(e, self.env)
        if op == "LET":
            self.env[c["name"]] = val(c["v"])
        elif op == "POINT":
            self.env[c["name"]] = {k: val(e) for k, e in c["v"].items()}
        elif op == "FOR":
            i, end, d = val(c["a"]), val(c["b"]), val(c["c"])
            if d == 0:
                raise PathError(tr("STEP 不能是 0"))
            while i <= end + 1e-9 if d > 0 else i >= end - 1e-9:
                self.env[c["name"]] = i
                self.count += 1
                self.block(c["body"])
                if self.count > MAX_LOOPS:
                    raise PathError(tr("迴圈次數太多"))
                i += d
        elif op == "WHILE":
            while val(c["v"]):
                self.count += 1
                if self.count > MAX_LOOPS:
                    raise PathError(tr("迴圈停不下來，裡面要改變條件的變數"))
                self.block(c["body"])
        elif op == "LOOP":
            if self.depth:
                raise PathError(tr("LOOP 只能放在主程式，不能放在副程式"))
            self.loop = c
        elif op == "IF":
            self.block(c["body"] if val(c["v"]) else c["other"])
        elif op == "CALL":
            if c["name"] not in self.defs:
                raise PathError(tr("找不到副程式 %s") % c["name"])
            if self.depth >= 10:
                raise PathError(tr("副程式呼叫太多層"))
            self.depth += 1
            self.block(self.defs[c["name"]])
            self.depth -= 1
        elif op == "BASE":
            v = {k: val(e) for k, e in c["v"].items()}
            if v.get("B") or v.get("C"):
                raise PathError(tr("五軸手臂的 BASE 只能繞 Z 軸轉 (A)，B 和 C 要是 0"))
            self.base = tuple(v.get(k, 0.0) / 1000 for k in "XYZ") + (v.get("A", 0.0),)
            self.add(c, "set")
        elif op == "TOOL":
            v = {k: val(e) for k, e in c["v"].items()}
            if any(v.get(k) for k in "XYABC"):
                raise PathError(tr("TOOL 目前只支援長度，寫成 TOOL = {Z 30}"))
            if not -100 <= v.get("Z", 0) <= 200:
                raise PathError(tr("TOOL 長度要在 -100 ~ 200 mm"))
            self.tool = v.get("Z", 0.0) / 1000
            self.add(c, "set")
        elif op == "TABLE":
            self.xy = [val(c["v"][k]) if k in c["v"] else d for k, d in zip("XY", self.xy)]
            check_xy(self.xy)
            self.add(c, "xy", xy=self.xy)
        elif op == "GRIP":
            self.add(c, "grip", close=c["close"])
        elif op == "WAIT":
            t = val(c["v"])
            if not 0 <= t <= 600:
                raise PathError(tr("等待時間寫 0 ~ 600 秒，例如 WAIT 1.5"))
            self.add(c, "wait", sec=t)
        else:
            self.move(c, val)

    def add(self, c, kind, **k):
        self.out.append(dict(k, line=c["line"], type=kind, end=list(self.q), end_xy=list(self.xy), base=self.base, tool=self.tool))

    def move(self, c, val):
        lin, rel, q = c["op"].startswith("LIN"), c["op"].endswith("_REL"), self.q
        v = {}
        if c["base"] == "HOME":
            v = dict(zip(JOINTS, C.HOME_POSE))
        elif c["base"]:
            v = self.env.get(c["base"])
            if not isinstance(v, dict):
                raise PathError(tr("點位 %s 還沒有設定，先寫 %s = {X 320, Y 0, Z 100}") % (c["base"], c["base"]))
        v = dict(v, **{k: val(e) for k, e in c["v"].items()})
        if any(k in v for k in CART) and any(k in v for k in JOINTS[:4]):
            raise PathError(tr("點位是關節角度，後面不能再加 X Y Z RX RY"))
        if lin and any(k in v for k in JOINTS[:4]):
            raise PathError(tr("LIN 只能用 X Y Z 的點位。關節角度的點位請用 PTP"))
        hi = LIN_MAX if lin else 100
        speed = v.pop("V", hi)
        if not 1 <= speed <= hi:
            raise PathError(tr("V 要在 1 ~ %g (%s)") % (hi, tr("LIN 是 mm/s") if lin else tr("PTP 是 %")))
        if self.first and (rel or lin or not (all(k in v for k in JOINTS) or all(k in v for k in CART + ("A5",)))):
            raise PathError(tr("第一個移動必須是 HOME，或寫滿 A1~A5 (或 X Y Z RX RY) 的 PTP"))
        self.first = False
        x, y, z, p = fk(q, self.tool)
        x, y, z = to_base(x, y, z, self.base)
        now = dict(zip(CART + JOINTS, (x * 1000, y * 1000, z * 1000, p) + tuple(q)))
        if rel:
            v = {k: now[k] + d for k, d in v.items()}
        t = [v.get(k, now[k]) for k in JOINTS]
        if lin or any(k in v for k in CART):
            w = to_world(*[v.get(k, now[k]) / 1000 for k in "XYZ"], self.base)
            t = line(q, *w, v.get("P"), t[4], self.tool)[-1] if lin else ik(*w, v.get("P"), t[4], self.tool)
        check_limits(t)
        if not lin:
            check_clearance(q, t, tool=self.tool)
        self.q = t
        self.add(c, "lin" if lin else "move", q=t, start=q, speed=speed, cont=c["cont"])


def _tracks(steps):
    """把直線、以及用 CONT 接起來的移動排成軌跡。夾爪、等待、底板會讓手臂停下來。"""
    i = 0
    while i < len(steps):
        s = steps[i]
        if s["type"] not in ("move", "lin"):
            i += 1
            continue
        j = i
        while steps[j]["cont"] and j + 1 < len(steps) and steps[j + 1]["type"] in ("move", "lin"):
            j += 1
        if j > i or s["type"] == "lin":
            g = steps[i:j + 1]
            try:
                s["track"] = Track([Segment("lin", k["start"], k["q"], k["speed"], k["tool"], k["line"]) if k["type"] == "lin" else
                                    Segment("ptp", k["start"], k["q"], k["speed"] / 100, k["tool"], k["line"]) for k in g], [k["cont"] or 0 for k in g])
            except ValueError as e:
                raise _fail(s["line"], e)
            for k in g[1:]:
                k["joined"] = True
        i = j + 1
    return steps


def _round(r):
    """執行 LOOP 裡面的內容一次，回傳這一圈的動作。"""
    c, r.loop, r.out, r.count = r.loop, None, [], 0
    r.block(c["body"])
    r.loop = c
    if not any(s["type"] in ("move", "lin", "xy", "grip", "wait") for s in r.out):
        raise _fail(c["line"], tr("LOOP 裡面沒有任何動作"))
    return _tracks(r.out)


def _state(r):
    return repr((r.q, r.xy, r.base, r.tool, sorted(r.env.items(), key=lambda t: t[0])))


def start(prog, q, xy=(0, 0)):
    """走完 LOOP 之前的部分。回傳 (Runner, 動作)。"""
    r = Runner(prog[1], q, xy)
    r.block(prog[0])
    if not r.loop and not any(s["type"] != "set" for s in r.out):
        raise PathError(tr("程式裡沒有任何動作"))
    return r, _tracks(r.out)


def resolve(prog, q, xy=(0, 0)):
    """從姿勢 q 開始走一遍程式 (LOOP 只算一圈)。回傳 (動作, 最後的 q, 最後的 xy)。"""
    r, steps = start(prog, q, xy)
    if r.loop:
        before = _state(r)
        steps = steps + _round(r)
        if _state(r) != before:
            _round(r)                           # 第二圈的起點不同，也先檢查一次
    return steps, r.q, r.xy


def check(text, q, xy=(0, 0)):
    return resolve(parse(text), q, xy)[0]


def frame_at(text, n, q):
    """第 n 行當時的 (BASE, TOOL)，記錄位置時要用同一個座標系。"""
    base, tool = (0.0, 0.0, 0.0, 0.0), 0.0
    if re.search(r"(?mi)^\s*\$?(BASE|TOOL)\s*=", unicodedata.normalize("NFKC", text)):
        for s in check(text, q):
            if s["line"] <= n:
                base, tool = s["base"], s["tool"]
    return base, tool


# ---------- 產生文字 ----------
def _n(v, d):
    s = "%.*f" % (d, v)
    s = s.rstrip("0").rstrip(".") if "." in s else s
    return "0" if s == "-0" else s


def ptp_text(q):
    return "PTP " + ", ".join("%s %s" % (k, _n(v, 2)) for k, v in zip(JOINTS, _snap(q)))


def tip_text(q, base=(0.0, 0.0, 0.0, 0.0), tool=0.0):
    x, y, z, p = fk(q, tool)
    x, y, z = to_base(x, y, z, base)
    return "LIN X %s, Y %s, Z %s, RX %s, RY %s" % (_n(x * 1000, 1), _n(y * 1000, 1), _n(z * 1000, 1), _n(q[4], 2), _n(-p, 1))


def save(name, text):
    with open(name, "w", encoding="utf-8") as f:
        f.write(text.rstrip() + "\n")


def load(name):
    """讀文字程式。最早版本的 .json 路徑會自動轉成文字。"""
    try:
        with open(name, encoding="utf-8-sig") as f:
            t = f.read()
    except UnicodeDecodeError:
        raise PathError(tr("不是文字檔，或編碼不是 UTF-8"))
    if not t.lstrip().startswith("{"):
        return t
    try:
        out = []
        for s in json.loads(t)["steps"]:
            if s["type"] == "move":
                out.append(ptp_text(s["q"]) + (", V %s" % _n(s["speed"] * 100, 0) if s["speed"] < 1 else ""))
            elif s["type"] == "xy":
                out.append("TABLE X %s, Y %s" % tuple(_n(v, 0) for v in s["xy"]))
            elif s["type"] == "grip":
                out.append("GRIP " + (("TRUE" if s["dir"] else "FALSE") if s["on"] else "OFF"))
            else:
                out.append("WAIT " + _n(s["sec"], 2))
        return "\n".join(out) + "\n"
    except (ValueError, KeyError, TypeError, IndexError) as e:
        raise PathError(tr("不是有效的路徑檔: %s") % e)


# ---------- 執行 ----------
def run(robot, text, stop, on_line=lambda line, n: None):
    """依序執行。stop 是 threading.Event，設定後會減速停住。算完、檢查完才開始動。on_line(行號, 第幾圈)。"""
    if not robot.enabled:
        raise PathError(robot.fault or tr("請先啟用馬達"))
    prog = parse(text)
    r, first = start(prog, robot.command(), robot.xy.pos() if robot.xy else [0, 0])

    def usable(steps):
        if any(s["type"] == "xy" for s in steps):
            if robot.xy is None:
                raise PathError(tr("目前的 FPGA 檔不含底板，手臂和底板要合併編譯後才能放在同一個程式"))
            if not robot.xy.homed:
                raise PathError(tr("底板還沒歸零"))
        return steps

    def rounds():
        """先給 LOOP 之前的動作，再一圈一圈給。每圈的起點相同時就不用重算。"""
        if not r.loop:
            yield usable(first)
            return
        before = _state(r)
        steps = usable(_round(r))               # 第一圈有問題的話，現在就擋下來
        usable(first)
        yield first
        while True:
            yield steps
            now = _state(r)
            if now != before:
                before, steps = now, usable(_round(r))

    def alive():
        if stop.is_set():
            robot.stop()
            raise PathError(tr("路徑已中止"))
        if not robot.enabled:
            raise PathError(robot.fault or tr("馬達已停用，路徑中止"))

    for n, steps in enumerate(rounds()):
        for s in steps:
            alive()
            if s.get("joined") or s["type"] == "set":
                continue
            on_line(s["line"], n)
            if s["type"] in ("move", "lin"):
                t = s.get("track")
                robot.speed = 1.0 if t else s["speed"] / 100
                robot.start_track(t) if t else robot.start_joints(s["q"])
                if stop.is_set():
                    alive()
                robot.wait(poll=(lambda: on_line(t.line_now(), n)) if t else lambda: None)
            elif s["type"] == "xy":
                robot.xy.move(s["xy"], stop)
            elif s["type"] == "grip":
                robot.gripper(s["close"])
            else:
                end = time.monotonic() + s["sec"]
                while time.monotonic() < end:
                    alive()
                    time.sleep(0.02)
    alive()
