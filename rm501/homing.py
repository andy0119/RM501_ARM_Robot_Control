"""自動校正原點：每軸慢慢走到感測器觸發，退開，再更慢地碰兩次，用觸發點算出真正的角度。

觸發角度由 5_sensor_test.py 量出來，存在 homing.json。手臂要先大致擺在原點姿勢 (差 MARGIN 度以內)，
這樣角度極限和桌面檢查才有意義。只碰感測器，不會去撞機械極限。"""
from .lang import tr
import json
import os
import time
from . import config as C
from .core import counts_to_deg, deg_to_counts
from .kinematics import check_clearance, check_limits
from .sensors import coords

FILE = os.path.join(C._HERE, "homing.json")
MARGIN = 10.0               # 原點最多可以差幾度，也是找感測器時最多多走幾度
BEFORE = 15.0               # 先快走到觸發點前幾度，再開始慢慢找
BACK = 3.0                  # 碰到後退開幾度
FAST, SLOW = 2.0, 0.5       # 第一次、之後碰感測器的速度 (度/秒)
TRAVEL = 0.2                # 其他移動最快的速度比例 (真機)
QUICK, QUICK_TRAVEL = 5.0, 0.4      # 感測器位置記住之後，第一次碰和其他移動改用的速度
LEAST = 0.2                 # 校正時移動的最低速度比例 (2 度/秒)。面板速度調很低時，整個校正要十幾分鐘
# 真機量到：5 號開關是 A4 的，A5 轉到哪裡都在同一個 A4 角度觸發。4 號開關是 A5 的：手腕放到最低時，
# 只有 A5 在約 3~21 度之間才碰得到，其他角度手腕頂到底也不會觸發。
# 所以先用 5 號校正 A4，再把 A4 停在 5 號觸發點附近，左右轉 A5，取 4 號觸發範圍的中間當作 A5 的位置
ROLL, NEAR, ROLL_SPEED = 40.0, 25.0, 6.0    # 找的時候、記住之後左右各掃幾度，幾度/秒
HEIGHTS = (0.25, 0.1, -0.05, -0.2)      # A4 命令比 5 號觸發點高幾度，由高往低試。再低 1 度就頂到底了
WIDE, SAME = 30.0, 4.0                  # 觸發範圍最寬幾度 (真機約 19)、左右兩次的中間點最多差幾度 (齒輪間隙，真機約 2)
ALIGNED = 1.5               # 找 A5 前，A4 和上次對準的位置最多差幾度；差太多代表歸零時沒對準，A5 也不可信
WRIST = 3.0                 # 手腕摩擦大，第一次碰最快幾度/秒，太快會跟不上而斷電 (真機遇過)
AGREE = 0.5                 # 兩次慢碰的位置最多差幾度
FIND = 30.0                 # 手腕沒有擺好時，最多往下找幾度。開關沒訊號時會頂到底，誤差超過 2 度就斷電
AGAIN, REST = 3, 5          # 連線卡住而斷電時，最多接著做幾次、先等幾秒讓人離開

# 每個角度增加 1 度時，A1~A5 各變幾度。4、5 號馬達在差動機構上，轉一顆會同時動到 A4 和 A5
UNIT = {"A%d" % (i + 1): [float(i == j) for j in range(5)] for i in range(5)}
UNIT["M4"], UNIT["M5"] = [0, 0, 0, -1.0, -1.0], [0, 0, 0, 1.0, -1.0]

# 模擬練習用的感測器位置，不是真機的數字
DEMO = {"1": dict(coord="A1", dir=1, angle=140.0, pose=[140, 0, 0, -90, 0]),
        "2": dict(coord="A2", dir=1, angle=8.0, pose=[0, 8, 0, -90, 0]),
        "3": dict(coord="A3", dir=-1, angle=-85.0, pose=[0, 0, -85, -90, 0]),
        "4": dict(coord="A4", dir=1, angle=80.0, pose=[0, 0, 0, 80, 0]),
        "5": dict(coord="A5", dir=1, angle=165.0, pose=[0, 0, 0, -90, 165])}


class HomingError(RuntimeError):
    pass


def coord(q, name):
    return coords(deg_to_counts(q))[name]


def at(pose, name, v):
    """把 pose 沿著 name 移到角度 v。"""
    d = v - coord(pose, name)
    return [a + u * d for a, u in zip(pose, UNIT[name])]


def load():
    """讀 homing.json：{感測器編號: 觸發資料}。沒有檔案就回傳空的。"""
    try:
        with open(FILE, encoding="utf-8") as f:
            data = json.load(f)
    except FileNotFoundError:
        return {}
    except ValueError as e:
        raise HomingError(tr("homing.json 讀不懂：%s") % e)
    try:
        for k, e in data.items():
            if (k not in ("1", "2", "3", "4", "5") and (k, e["coord"]) != ("A5", "A5")) or (k == "A5" and not e.get("rough") and not abs(float(e["height"])) < 1) or e["coord"] not in UNIT or e["dir"] not in (1, -1) or len(e["pose"]) != 5:
                raise ValueError(k)
            float(e["angle"]), [float(v) for v in e["pose"]]
    except (KeyError, TypeError, ValueError, AttributeError) as e:
        raise HomingError(tr("homing.json 讀不懂：%s") % e)
    return data


def save(new):
    """只更新這次量到的感測器，其他保留。"""
    data = load()
    data.update(new)
    with open(FILE, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=1, sort_keys=True)


def practice(sim, skew=None):
    """模擬環境：裝上感測器。skew = 手臂實際上和原點差幾度，用來練習校正。"""
    if skew is not None or not any(sim.switch):
        sim.org = deg_to_counts([a + b for a, b in zip(C.HOME_POSE, skew or [0.0] * 5)])
    for k, e in DEMO.items():
        sim.switch[int(k) - 1] = lambda enc, e=e: (coords(enc)[e["coord"]] - e["angle"]) * e["dir"] > 0


def forget(k):
    data = load()
    if data.pop(k, None):
        with open(FILE, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=1, sort_keys=True)


class Homing:
    def __init__(self, robot, table, stopped=lambda: False, say=lambda t: None, real=True, margin=MARGIN):
        self.r, self.table, self.stopped, self.say, self.real, self.margin = robot, table, stopped, say, real, margin
        self.fast, self.travel = FAST, TRAVEL

    def _go(self, q, speed, watch=None, trace=None):
        """走到 q。trace = 清單，沿路記下 (A5, 4 號開關)。watch = 感測器 (0~4)，觸發就停並回傳那時的編碼器，沒觸發回傳 None。"""
        r = self.r
        with r._lock:
            if not r.enabled:
                raise HomingError(r.fault or tr("馬達已關閉，校正中止"))
            if self.stopped():
                raise HomingError(tr("已停止"))
            check_clearance(r.core.ref, q)
            r.fixed, r.watch, r.hit, r.other = speed, watch, None, None
            r.core.loose, r.core.follow = self.margin + 1, None if watch is None else 3.0 if watch < 3 or r.any else 2.0
            r.core.plan(q)
            r.tgt, r.go, r.core.moving = list(q), True, True
        still = 0
        while still < 5:
            time.sleep(C.PERIOD)
            with r._lock:
                if not r.enabled:
                    raise HomingError(r.fault or tr("馬達已關閉，校正中止"))
                if r.hit is not None:
                    return r.hit or None
                if self.stopped() or not r.go:
                    raise HomingError(tr("已停止"))
                still = 0 if r.core.moving else still + 1
                if trace is not None:
                    a, on, b = r.hw.read(), r.hw.sensors()[3], r.hw.read()
                    trace.append(((coords(a)["A5"] + coords(b)["A5"]) / 2, on))
        return None

    def _travel(self, q):
        check_limits(q[:3] + [max(q[3], C.QMIN[3])] + q[4:])       # 手腕開關在 A4 極限外一點點，_go 只放寬 MARGIN 度
        self._go(q, min(max(self.r.override, LEAST), self.travel) if self.real else self.r.override)

    def _remove(self, i, on):
        with self.r._lock:
            self.r.hw.remove[i].write(bool(on or C.IGNORE_SENSOR[i]))

    def _pressed(self, i):
        with self.r._lock:
            return self.r.hw.sensors()[i]

    def _axis(self, i, e, learn=False):
        r, name, d = self.r, e["coord"], e["dir"]
        near = at(e["pose"], name, e["angle"] - d * BEFORE)
        far = at(e["pose"], name, e["angle"] + d * self.margin)
        check_clearance(near, far)          # 出發前就先確認整段都安全
        if i > 2:       # 手腕兩顆馬達要一起動，另一個開關先碰到時不能讓 FPGA 切掉它的馬達
            self._remove(7 - i, True)
        self._remove(i, self._pressed(i))   # 一開始就壓著的話，要先略過才退得開
        self._travel(near)
        if self._pressed(i):
            raise HomingError(tr("感測器 %d 在不該觸發的地方觸發。原點可能差太多，或感測器有問題") % (i + 1))
        self._remove(i, False)
        got = []
        for v in (self.fast, SLOW, SLOW):
            hit = self._go(far, v / C.VMAX[i], i)
            if hit is None:
                raise HomingError(tr("走到底都沒有碰到感測器 %d。原點可能差超過 %.0f 度，或感測器沒有訊號") % (i + 1, self.margin))
            got.append(coords(hit)[name])
            # 觸發時控制迴圈已經開啟略過，否則 FPGA 斷電，這一軸退不開
            self._go(at(r.command(), name, got[-1] - d * BACK), self.fast / C.VMAX[i])
            if self._pressed(i):
                raise HomingError(tr("退開後感測器 %d 還是觸發，校正中止") % (i + 1))
            self._remove(i, False)
        if abs(got[1] - got[2]) > AGREE or abs(got[0] - got[1]) > 2 * AGREE:
            raise HomingError(tr("感測器 %d 每次觸發的位置不一樣 (%.2f、%.2f、%.2f 度)，校正中止") % (i + 1, *got))
        err = e["angle"] - (got[1] + got[2]) / 2
        if learn:
            e["pose"] = [round(v, 2) for v in at(e["pose"], name, e["angle"] - err)]
            e["angle"] = round(e["angle"] - err, 3)
            e.pop("rough", None)
        else:
            r.shift([u * err for u in UNIT[name]])
        return name, err

    def _sweep(self, a4, mid, roll):
        """A4 停在 a4，A5 左右各掃一次。回傳 (觸發範圍的中間, 要不要再低一點)；太寬或左右不一致時中間是 None。"""
        ends, got = [mid - roll, mid + roll], []
        self._go([0.0, 0.0, 0.0, a4, ends[1]], ROLL_SPEED / C.VMAX[4])
        for e in ends:
            t = []
            self._go([0.0, 0.0, 0.0, a4, e], ROLL_SPEED / C.VMAX[4], trace=t)
            got.append([a for a, on in t if on])
        if any(len(g) < 3 for g in got):
            return None, True
        c = [(min(g) + max(g)) / 2 for g in got]
        wide = max(max(g) - min(g) for g in got) > WIDE
        return (None, False) if wide or abs(c[0] - c[1]) > SAME else (sum(c) / 2, False)

    def _roll(self, e, learn):
        """用 4 號開關找 A5。A4 必須剛用 5 號開關校正過。learn：試不同高度並記住。找不到回傳 None (learn) 或中止。"""
        if self.table.get("5", {}).get("coord") != "A4":
            raise HomingError(tr("A5 要先有 5 號開關的資料"))
        top = self.table["5"]["angle"]
        self._remove(3, True)           # 沿路會碰到開關，不能讓 FPGA 切斷馬達。A4 停在 5 號觸發點附近，還沒頂到底
        self._remove(4, True)
        mid = None
        for h in HEIGHTS if learn else (e["height"],):
            mid, more = self._sweep(top + h, *((0.0, ROLL) if learn else (e["angle"], NEAR)))
            if mid is not None or not more:
                break
        self._go(C.HOME_POSE, ROLL_SPEED / C.VMAX[4])
        self._remove(3, False)
        self._remove(4, False)
        if learn and (mid is not None or more):     # 有觸發但不清楚時不算「沒有開關」，走下面的中止
            return None if mid is None else dict(coord="A5", sensor=4, dir=1, height=h, angle=round(mid, 3), pose=[0.0, 0.0, 0.0, round(top + h, 2), round(mid, 2)])
        if mid is None:
            raise HomingError(tr("A5 自轉時 4 號開關的觸發位置不清楚，校正中止"))
        self.r.shift([0.0, 0.0, 0.0, 0.0, e["angle"] - mid])
        return "A5", e["angle"] - mid

    def run(self, learn=False):
        """回傳 [(感測器編號, 角度名稱, 修正了幾度)]。結束時手臂在原點姿勢，馬達開著。
        learn=True：手臂已經精準歸零。不改原點，只去量還是概略值 (rough) 的感測器並記住位置，量過的跳過。量到一個就存一個。"""
        r, res = self.r, []
        if not self.table:
            raise HomingError(tr("還沒有感測器資料，請先執行 5_sensor_test.py"))
        try:
            self._travel(C.HOME_POSE)
            for k in sorted(self.table):
                rough = learn and bool(self.table[k].get("rough"))
                need = k == "5" and self.table.get("A5", {}).get("rough")      # 找 A5 之前，A4 要先用 5 號開關校準
                if learn and not rough and not need:
                    continue            # 量過的不用重跑
                # 位置已在真機上量過才加快。最後兩次慢碰不變，準度才不會變差
                self.fast, self.travel = (FAST, TRAVEL) if rough else (QUICK, QUICK_TRAVEL)
                if k in ("4", "5", "A5"):
                    self.fast = min(self.fast, WRIST)
                if k == "A5":
                    self.say(tr("自動校正：A5 自轉找開關"))
                    e = self._roll(self.table[k], rough)
                    if not rough:
                        res.append((k, *e))
                        self._travel(C.HOME_POSE)
                    elif e:
                        self.table[k] = e
                        save({k: e})
                        res.append((k, "A5", e["angle"]))
                    else:                               # 找過了沒有，之後不再找
                        del self.table[k]
                        forget(k)
                    continue
                self.say(tr("自動校正：感測器 %s") % k)
                i = int(k) - 1
                res.append((int(k), *self._axis(i, self.table[k], rough)))
                if learn and need and abs(res[-1][2]) > ALIGNED:
                    raise HomingError(tr("手腕和上次對準的位置差 %.1f 度。請關閉馬達，重新對準原點標記並歸零") % abs(res[-1][2]))
                if learn:
                    save({k: self.table[k]})        # 量到一個就存一個
                self._travel(C.HOME_POSE)
                if i > 2:
                    self._remove(7 - i, False)
        finally:
            with r._lock:
                r.go = False
                r.fixed = r.watch = r.hit = r.core.follow = None
                r.core.loose = 0.0
                for i in range(5):
                    r.hw.remove[i].write(bool(C.IGNORE_SENSOR[i]))
        return res


def wrist(table):
    """手腕開關就在原點旁邊的話回傳它的編號：手腕不用先擺好，自己往下找得到。"""
    return next((k for k in ("5", "4") if k in table and table[k]["coord"] == "A4" and not table[k].get("rough")
                 and abs(table[k]["angle"] - C.HOME_POSE[3]) < MARGIN), None)


def _again(r, stopped, say):
    """連線卡住，馬達已經自動斷電。等幾秒再出力，手臂停在原地。"""
    for n in range(REST, 0, -1):
        say(tr("連線卡住，馬達已自動斷電。%d 秒後接著校正，請離開手臂") % n)
        t = time.monotonic() + 1
        while time.monotonic() < t and not stopped():
            time.sleep(0.05)
    with r._lock:                       # 和面板的「斷電」同一個鎖：按了斷電就不會再開
        if stopped():
            raise HomingError(tr("已停止"))
        r.enable()


def calibrate(r, table, stopped=lambda: False, say=lambda t: None, real=True, find=False):
    """整套校正，馬達要先開著。find=True：手腕沒有擺好，先往下找開關。連線卡住而斷電時，倒數後從那一軸接著做。
    回傳 [(角度名稱, 總共修正了幾度)]。結束時手臂在原點姿勢，馬達開著。"""
    todo, k = [((k,), MARGIN) for k in sorted(table) if k != "A5" and not (k == "5" and "A5" in table)], wrist(table)
    if "A5" in table:                   # 找 A5 之前，A4 要剛用 5 號開關校正過，所以一起做
        todo.append((("5", "A5"), MARGIN))
    if find and k:
        todo.insert(0, ((k,), FIND))
    was, tries = list(r.hw.offset), 0
    for keys, margin in todo:
        while True:
            with r._lock:
                for i, on in enumerate(r.hw.sensors()):
                    if on:              # 停在壓著開關的地方，要先略過才退得開
                        r.hw.remove[i].write(True)
            try:
                if margin == FIND:
                    say(tr("自動校正：手腕往下找開關"))
                Homing(r, {k: table[k] for k in keys if k in table}, stopped, (lambda t: None) if margin == FIND else say, real, margin).run()
                break
            except HomingError:
                if not r.jam or stopped() or tries == AGAIN:
                    raise
            tries += 1
            _again(r, stopped, say)
    left = missing(table)
    return [("A%d" % (i + 1), b - a) for i, (a, b) in enumerate(zip(counts_to_deg(was), counts_to_deg(r.hw.offset))) if "A%d" % (i + 1) not in left]


def missing(table):
    """哪些關節沒有感測器資料，只能靠手動對準。差動機構要兩顆馬達都校正才算。"""
    names = {e["coord"] for e in table.values()}
    out = [n for n in ("A1", "A2", "A3") if n not in names]
    if len(names & {"A4", "A5", "M4", "M5"}) < 2:
        out += [n for n in ("A4", "A5") if n not in names]
    return out
