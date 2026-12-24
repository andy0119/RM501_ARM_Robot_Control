"""用按鈕建的任務：一步一行，存成普通的 .py，所以面板可以改，也可以自己打開檔案改。
run(arm) 裡只有下面 KINDS 的動作、數字都直接寫出來，面板才看得懂；其他寫法就當成自己寫的程式，面板不會去改它。"""
from .lang import tr
import ast
import io
import json
import tokenize
from . import config as C
from .kinematics import Unreachable, check_limits, fk, ik, line, route

NOTE = "用按鈕建的任務。"
MUST = object()                             # 這一格一定要填
_XYZ = [("x", "X mm", "num", MUST), ("y", "Y mm", "num", MUST), ("z", "Z mm", "num", MUST)]
_AT = _XYZ + [("ry", tr("RY 俯仰"), "num", MUST), ("rx", tr("RX 自轉"), "num", 0.0)]
_LOOK = [("height", tr("物體高度 mm (空白 = 鏡頭那一頁填的)"), "num", None)]
# 動作: [(參數, 名稱, 種類, 不填的話)]，要和 task.Arm 的參數一樣
KINDS = {
    "grab": _AT, "put": _AT, "move": _XYZ + [("ry", tr("RY 俯仰"), "num", None), ("rx", tr("RX 自轉"), "num", 0.0)],
    "line": _XYZ + [("ry", tr("RY 俯仰"), "num", None), ("rx", tr("RX 自轉"), "num", None)],
    "joints": [("a%d" % i, "A%d" % i, "num", MUST) for i in range(1, 6)],
    "home": [], "close": [], "open": [], "wait": [("sec", tr("幾秒"), "num", MUST)], "speed": [("percent", tr("速度 %"), "num", MUST)],
    "collect": [("color", tr("顏色"), "color", None), ("to", tr("放到"), "to", None), ("count", tr("最多幾個 (空白 = 全部)"), "count", None)] + _LOOK
    + [("check", tr("夾之前用手臂鏡頭再量一次"), "yes", True)],
    "see": [("color", tr("顏色"), "color", None)] + _LOOK,
}
STILL = {"wait", "speed", "see"}            # 手臂不會動的步驟


class Step:
    def __init__(self, name, line=0, **v):
        self.name, self.line = name, line
        self.v = {k: v.get(k, d) for k, _, _, d in KINDS[name]}

    def code(self):
        """寫成一行程式。和預設一樣的就不寫。"""
        a = []
        for k, _, _, d in KINDS[self.name]:
            v = self.v[k]
            if d is MUST:
                a.append(_n(v))
            elif v != d:
                a.append("%s=%s" % (k, _n(v)))
        return "arm.%s(%s)" % (self.name, ", ".join(a))

    def text(self):
        """顯示在清單裡的說明。"""
        n, v = self.name, self.v
        if n in ("grab", "put", "move", "line"):
            t = {"grab": tr("夾起來"), "put": tr("放下"), "move": tr("移到"), "line": tr("走直線到")}[n] + "　X %g  Y %g  Z %g" % (v["x"], v["y"], v["z"])
            return t + "".join("  %s %g°" % (k.upper(), v[k]) for k in ("ry", "rx") if v[k])
        if n == "joints":
            return tr("移到關節角度") + "　" + "  ".join("%g" % k for k in v.values())
        if n == "wait":
            return tr("等 %g 秒") % v["sec"]
        if n == "speed":
            return tr("之後的速度 %g%%") % v["percent"]
        c = tr(v["color"]) if v.get("color") else ""
        if n == "see":
            return tr("鏡頭看一下有哪些%s物體 (手臂不動)") % (c and tr("%s色的") % c)
        if n == "collect":
            to = tr("夾著不放") if v["to"] is False else tr("放到 X %g Y %g") % tuple(v["to"]) if v["to"] else tr("放到放置點")
            return tr("鏡頭找%s物體來夾，%s，%s") % (c and tr("%s色的") % c, tr("最多 %d 個") % v["count"] if v["count"] else tr("全部都夾"), to)
        return {"home": tr("回原點"), "close": tr("夾緊"), "open": tr("打開")}[n]


def _n(v):
    """數字寫短一點：400.0 -> 400。"""
    if isinstance(v, (tuple, list)):
        return "(%s)" % ", ".join(_n(k) for k in v)
    if isinstance(v, str):
        return json.dumps(v, ensure_ascii=False)
    return str(int(v)) if isinstance(v, float) and v == int(v) else repr(v)


class Plan:
    """整個任務。times = 重複幾次，0 = 一直重複到按中止。"""

    def __init__(self, name, note=NOTE, steps=(), times=1):
        self.name, self.note, self.steps, self.times = name, note, list(steps), times

    def text(self):
        out = ['"""%s"""' % self.note if not set('"\\') & set(self.note) else json.dumps(self.note, ensure_ascii=False),
               "NAME = " + json.dumps(self.name, ensure_ascii=False), "", "", "def run(arm):"]
        pad = "    "
        if self.steps and self.times != 1:
            out.append(pad + ("for _ in range(%d):" % self.times if self.times else "while True:"))
            pad += "    "
        return "\n".join(out + [pad + s.code() for s in self.steps] + ([] if self.steps else [pad + "pass"])) + "\n"

    def save(self, file):
        with open(file, "w", encoding="utf-8") as f:
            f.write(self.text())
        got = read(self.text())                                 # 行號要重新算
        self.steps, self.times = got.steps, got.times


def read(text):
    """檔案內容 -> Plan。不是按鈕建得出來的寫法 (自己寫的程式) 就是 None。"""
    b = ast.parse(text).body
    note = name = ""
    if b and isinstance(b[0], ast.Expr) and isinstance(b[0].value, ast.Constant) and isinstance(b[0].value.value, str):
        note = b.pop(0).value.value
    if b and isinstance(b[0], ast.Assign) and [getattr(t, "id", "") for t in b[0].targets] == ["NAME"] and isinstance(b[0].value, ast.Constant):
        name = str(b.pop(0).value.value)
    if len(b) != 1 or not isinstance(b[0], ast.FunctionDef) or b[0].name != "run" or [a.arg for a in b[0].args.args] != ["arm"] or b[0].decorator_list:
        return None
    if any(t.type == tokenize.COMMENT for t in tokenize.generate_tokens(io.StringIO(text).readline)):
        return None                                             # 有註解的是自己寫的，重寫會不見
    b, times = b[0].body, 1
    if len(b) == 1 and isinstance(b[0], (ast.For, ast.While)) and not b[0].orelse:
        times, b = _times(b[0]), b[0].body
        if times is None:
            return None
    if len(b) == 1 and isinstance(b[0], ast.Pass):
        return Plan(name, note)
    steps = [_step(s) for s in b]
    return None if None in steps else Plan(name, note, steps, times)


def _times(b):
    if isinstance(b, ast.While):
        return 0 if isinstance(b.test, ast.Constant) and b.test.value is True else None
    c = b.iter
    if isinstance(c, ast.Call) and getattr(c.func, "id", "") == "range" and len(c.args) == 1 and isinstance(c.args[0], ast.Constant) and not c.keywords:
        n = c.args[0].value
        return n if type(n) is int and n > 0 else None
    return None


def _step(s):
    c = s.value if isinstance(s, ast.Expr) else None
    if not isinstance(c, ast.Call) or not isinstance(c.func, ast.Attribute) or getattr(c.func.value, "id", "") != "arm" or c.func.attr not in KINDS:
        return None
    k = KINDS[c.func.attr]
    if len(c.args) > len(k):
        return None
    try:
        v = {n[0]: ast.literal_eval(a) for n, a in zip(k, c.args)}
        for a in c.keywords:
            if a.arg in v:
                return None
            v[a.arg] = ast.literal_eval(a.value)
    except ValueError:                                          # 不是直接寫出來的數字
        return None
    if set(v) - {n[0] for n in k} or any(not good(kind, v[n]) if n in v else d is MUST for n, _, kind, d in k):
        return None
    return Step(c.func.attr, s.lineno, **v)


def good(kind, v):
    num = lambda n: type(n) in (int, float) and abs(n) < 1e6
    if v is None:
        return True
    return {"num": num(v), "count": type(v) is int and v > 0, "yes": type(v) is bool, "color": type(v) is str,
            "to": v is False or isinstance(v, (tuple, list)) and len(v) == 2 and all(map(num, v))}[kind]


# ---------- 位置 ----------
def here(name, q):
    """手臂現在的姿勢變成一步。同一個座標會彎成別的樣子時，移動就改記關節角度。"""
    x, y, z, p = fk(q)
    v = dict(x=round(x * 1000, 1), y=round(y * 1000, 1), z=round(z * 1000, 1), ry=round(-p, 1), rx=round(q[4], 1))
    if name == "move":
        try:
            same = max(abs(a - b) for a, b in zip(ik(v["x"] / 1000, v["y"] / 1000, v["z"] / 1000, -v["ry"], v["rx"]), q)) < 1
        except Unreachable:
            same = False
        if not same:
            return Step("joints", **{"a%d" % (i + 1): round(a, 1) for i, a in enumerate(q)})
    return Step(name, **v)


def above(x, y, z, ry, rx=0.0):
    """夾和放之前先停的地方：正上方，可以直直下去。單位 m 和度，盡量高，到不了就低一點。"""
    first = None
    for up in (.08, .06, .045, .03, .02):
        try:
            q = ik(x, y, z + up, -ry, rx)
            route(line(q, x, y, z, -ry, rx)[-1], q)
            return q
        except Unreachable as e:
            first = first or e
    raise first


def check(steps):
    """還沒執行就先算每一步到不到得了，回傳 {第幾步: 原因}。鏡頭來夾之後的姿勢不知道，就從下一個知道的位置接著算。"""
    bad, q = {}, None
    for i, s in enumerate(steps):
        v, n = s.v, s.name
        try:
            if n == "home":
                to = list(C.HOME_POSE)
            elif n == "joints":
                to = list(v.values())
                check_limits(to)
            elif n in ("grab", "put", "move", "line"):
                x, y, z = v["x"] / 1000, v["y"] / 1000, v["z"] / 1000
                if n in ("grab", "put"):
                    to = above(x, y, z, v["ry"], v["rx"])
                elif n == "move":
                    to = ik(x, y, z, None if v["ry"] is None else -v["ry"], v["rx"])
                else:
                    to = line(q, x, y, z, None if v["ry"] is None else -v["ry"], v["rx"])[-1] if q else ik(x, y, z, None if v["ry"] is None else -v["ry"], v["rx"] or 0.0)
            else:
                if n not in STILL and n not in ("open", "close"):
                    q = None
                continue
            if q and n != "line":
                route(q, to)
            q = to
        except ValueError as e:                                 # Unreachable 也是 ValueError
            bad[i], q = str(e), None
    return bad
