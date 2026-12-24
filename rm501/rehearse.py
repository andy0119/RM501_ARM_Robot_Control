"""預演：讓一隻替身手臂把整個任務做一遍，記下每個時間點的樣子，給「3D 軌跡」播放。
   真的手臂不會動，也不用等：時間是算出來的。走法、速度、極限都用真的那一份程式算，所以到不了的地方、要花多久都和真的一樣。
   鏡頭只在一開始看一次桌面，之後記得哪些東西已經夾走。"""
from .lang import tr
import copy
import threading
import time
from bisect import bisect_right
from math import cos, hypot, inf, radians, sin
from types import SimpleNamespace
from . import config as C
from . import path as P
from . import task as K
from .core import Core, deg_to_counts
from .kinematics import check_clearance, check_limits, line, lowest, route
from .robot import RobotError
from .track import Segment, Track
from .view3d import joints
from .vision_tab import VisionTab
from .xy import check_xy

RGB = {"紅": (222, 62, 52), "橘": (240, 140, 40), "黃": (240, 205, 60), "綠": (60, 175, 95), "藍": (55, 120, 220), "紫": (150, 90, 205),
       "粉紅": (240, 140, 180), "黑": (62, 66, 72), "灰": (150, 156, 162), "白": (235, 238, 240)}
RGB = {**{tr(k): v for k, v in RGB.items()}, "": (190, 170, 130)}
SIZE = (24.0, 24.0, 24.0)       # 不知道夾的是什麼時，畫一個這麼大的方塊 (mm)
MOST, WAIT = 30000, 45.0        # 最多算幾步、最多算幾秒，一直重複的任務才會停


# ---------- 桌上的東西 (只是畫給人看的) ----------
def grip_at(q, xy):
    """指尖的位置，和夾爪的三個方向 (手指張開的方向、上、往前)。"""
    T, a, e, r = joints(q, xy)[3], radians(q[0]), radians(90 + q[1] + q[2] + q[3]), radians(q[4])
    u, n = (cos(a), sin(a), 0), (-sin(a), cos(a), 0)
    d, up = [u[k] * cos(e) + (k == 2) * sin(e) for k in range(3)], [-u[k] * sin(e) + (k == 2) * cos(e) for k in range(3)]
    return T, ([n[k] * cos(r) + up[k] * sin(r) for k in range(3)], [up[k] * cos(r) - n[k] * sin(r) for k in range(3)], d)


def box(x, y, a, b, turn, h, color="", xy=(0, 0)):
    """桌上的長方體：中心 x y (m)、長寬 a b (mm)、轉幾度、高 h (m)。回傳 (8 個角, 顏色)。xy = 看到它的時候底板在哪裡。"""
    o, p = joints([0] * 5, xy)[0], joints([0] * 5, (0, 0))[0]
    t, a, b = radians(turn), a / 2000, b / 2000
    return [(x + o[0] - p[0] + u * cos(t) - v * sin(t), y + o[1] - p[1] + u * sin(t) + v * cos(t), z)
            for z in (0, h) for u, v in ((-a, -b), (a, -b), (a, b), (-a, b))], RGB.get(color, RGB[""])


def boxes(things, xy=(0, 0)):
    return tuple(box(t.x, t.y, *t.size, t.angle, t.h, t.color, xy) for t in things)


def middle(b):
    return [sum(p[k] for p in b[0]) / 8 for k in range(3)]


def carry(b, at, back=False):
    """把長方體換成跟著夾爪走的座標。back = 換回來。"""
    T, A = at
    if back:
        return [tuple(T[k] + sum(p[i] * A[i][k] for i in range(3)) for k in range(3)) for p in b[0]], b[1]
    return [tuple(sum((p[k] - T[k]) * A[i][k] for k in range(3)) for i in range(3)) for p in b[0]], b[1]


# ---------- 替身 ----------
class Table:
    """替身的底板。"""
    homed, moving = True, False

    def __init__(self, ghost, at):
        self.g, self.at = ghost, [float(v) for v in at]

    def pos(self):
        return list(self.at)

    def move(self, to, stop=None):
        check_xy(to)
        a, far = self.at, max(abs(u - v) for u, v in zip(to, self.at))
        n = max(1, int(far / C.XY_SPEED / self.g.dt()))
        for k in range(1, n + 1):
            self.at = [u + (v - u) * k / n for u, v in zip(a, to)]
            self.g.tick(far / n / C.XY_SPEED / self.g.pace(1.0))
        self.g.pause(.4)


class Ghost:
    """替身手臂，用法和 Robot 一樣。"""
    fault, enabled, sensor = None, True, [False] * 5

    def __init__(self, q, xy, grip=None, override=1.0, halt=None):
        self.core = Core()
        self.core.sync([float(v) for v in q])
        self.speed, self.override, self.grip = 1.0, override, grip
        self.halt, self.user, self.full = threading.Event(), halt, False       # user = 面板的「中止」，full = 太長了，不再往下演
        self.t, self.low, self.end = 0.0, (inf, 0.0), time.monotonic() + WAIT
        self.line, self.boxes, self.held = 0, (), None
        self.xy = Table(self, xy)
        self.frames = []            # (時間, 角度, 底板, 夾爪, 桌上的東西, 夾著的東西, 第幾行)
        self.note()

    def note(self):
        q = list(self.core.ref)
        self.low = min(self.low, (lowest(q), self.t))
        self.frames.append((self.t, q, self.xy.pos(), self.grip, self.boxes, self.held, self.line))

    def tick(self, dt):
        """過了 dt 秒。"""
        self.t += dt
        self.note()
        if len(self.frames) > MOST or time.monotonic() > self.end:
            self.enough()
        if self.halt.is_set() or self.user and self.user.is_set():
            self.halt.set()
            raise RobotError(tr("移動被中止"))

    def enough(self):
        self.full = True
        self.halt.set()

    def pace(self, k=None):
        return min(1.0, max(.01, (self.speed if k is None else k) * self.override))

    def dt(self):
        return min(.2, C.PERIOD / self.pace())          # 走得慢就不用算那麼密

    def pause(self, sec, poll=lambda: None):
        poll()
        self.tick(sec)

    # ---------- 和 Robot 一樣的指令 ----------
    fb = property(lambda self: list(self.core.ref))

    def command(self):
        return list(self.core.ref)

    def stop(self):
        pass

    def start_joints(self, q):
        check_limits(q)
        check_clearance(self.fb, q)
        self.core.plan(q)
        self.tgt, self.core.moving = [float(v) for v in q], True

    def start_track(self, track):
        self.core.plan(track.qs[-1])
        track.begin(self.core.ref)
        self.core.line, self.tgt, self.core.moving = track, list(track.qs[-1]), True

    def wait(self, timeout=None, poll=lambda: None):
        while self.core.moving:
            dt = self.dt()
            self.core.step(deg_to_counts(self.core.ref), self.tgt, True, self.pace(), dt)
            if self.core.fault:
                raise RobotError(self.core.fault)
            poll()
            self.tick(dt)
        self.tick(.4)

    def move_joints(self, q, timeout=None):
        self.start_joints(q)
        self.wait()

    def move_line(self, x, y, z, pitch=None, roll=None, timeout=None):
        q = self.command()
        self.start_track(Track([Segment("lin", q, line(q, x, y, z, pitch, roll)[-1], C.LIN_VMAX * 1000)]))
        self.wait()

    def gripper(self, close, wait=True):
        if close is None:
            return
        self.grip, at = bool(close), grip_at(self.fb, self.xy.at)
        if close and not self.held:
            near = lambda b: max(hypot(*(u - v for u, v in zip(middle(b)[:2], at[0]))), abs(middle(b)[2] - at[0][2]) - .01)
            b = min(self.boxes, key=near, default=None)
            if b is None or near(b) > .03:
                a = [v / 2000 for v in SIZE]
                b, self.held = None, ([(x * a[0], y * a[1], z * a[2]) for z in (-1, 1) for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))], RGB[""])
            else:
                self.boxes, self.held = tuple(v for v in self.boxes if v is not b), carry(b, at)
        elif not close and self.held:
            self.boxes, self.held = self.boxes + (carry(self.held, at, True),), None
        self.tick(C.GRIP_SEC)


class Actor(K.Arm):
    """任務裡的 arm，換成替身。"""

    def _alive(self):
        super()._alive()
        self._r.line = self._line

    def wait(self, sec):
        self._alive()
        self._r.tick(float(sec))

    @property
    def stopped(self):
        return self._stop.is_set() or bool(self._r.user and self._r.user.is_set())


class Eyes(VisionTab):
    """替身用的鏡頭。和面板共用鏡頭和校正，其他的都是自己的，面板上看到的不會變。"""

    def __init__(self, v, ghost, pct):
        self.__dict__.update(v.__dict__)
        self.g, self.real, self.seen, self.gone = ghost, v.p.r, None, []
        self.p = SimpleNamespace(r=ghost, halt=ghost.halt, sim=v.p.sim, pct=pct, xy=ghost.xy, start=lambda: (ghost.command(), ghost.xy.pos()))
        self.later, self.follow, self.spots, self.draws, self.to = [], None, None, {}, None
        self.found, self.near, self.ways, self.more, self.around = list(v.found), list(v.near), list(v.ways), list(v.more), list(v.around)
        self.places = copy.copy(v.places)
        if self.places:
            self.places.keep, self.places.spot, self.places.put = False, dict(v.places.spot), {k: list(t) for k, t in v.places.put.items()}
        if self.room and not self.cal:                          # 練習的桌面：座標本來就知道，不用先算
            self.cal = dict(hand=self.room.true["hand"].tolist(), out=self.room.true["out"].tolist(), board=self.room.B().tolist(), up=[0, 0, 1])

    def left(self, things):
        return [t for t in things if all(hypot(t.x - g.x, t.y - g.y) > .012 for g in self.gone)]

    def clear_view(self):
        if not self.room and VisionTab.blocking(self, list(self.real.fb)):
            raise RuntimeError(tr("真的手臂現在擋到外面鏡頭，不能先看桌面。請先回原點再預演"))

    def look(self, role):
        show = self.room and self.room.show
        try:
            return super().look(role)
        finally:
            if show:
                self.room.show = show

    def look_out(self, h):
        if not self.seen or self.seen[2] != h:
            self.clear_view()
            super().look_out(h)
            self.seen = list(self.near), list(self.found), h
            if not self.gone:
                self.g.boxes = boxes(self.near + self.places.all(), self.g.xy.at)
        self.near, self.found = self.left(self.seen[0]), self.left(self.seen[1])
        self.sel, self.good, self.ways, self.why = None, None, [], ""
        self.g.tick(.5)

    def told(self, *a):
        super().told(*a)
        if not self.gone:
            self.g.boxes = boxes(self.near + self.places.all(), self.g.xy.at)
        self.near, self.found = self.left(self.near), self.left(self.found)
        self.g.tick(.5)

    def drive(self, q):
        self.p.r.speed = 1.0
        for k in route(self.p.r.command(), q):
            self.p.r.move_joints(k)
        self.g.tick(.8)

    def measure(self, s, q):
        self.good, self.ways = None, []
        self.drive(q)
        self.good = s
        self.plan()

    def fetch(self):
        t, room, self.room = self.sel, self.room, None          # 練習桌面上的方塊不要真的拿走
        try:
            return super().fetch()
        finally:
            self.room = room
            self.gone.append(t)


# ---------- 演完的結果 ----------
class Show:
    def __init__(self, ghost, why=""):
        self.frames, self.why, self.full, self.low = ghost.frames, why, ghost.full, ghost.low
        self.times, self.secs = [f[0] for f in ghost.frames], ghost.t

    def at(self, t):
        return self.frames[max(0, bisect_right(self.times, t) - 1)]

    @staticmethod
    def blocks(f):
        """這一格桌上和夾著的東西。"""
        return f[4] + ((carry(f[5], grip_at(f[1], f[2]), True),) if f[5] else ())

    def tips(self):
        """指尖走過的線。"""
        out = []
        for f in self.frames:
            p = joints(f[1], f[2])[3]
            if not out or hypot(*(a - b for a, b in zip(p, out[-1]))) > .0015:
                out.append(p)
        return out

    def summary(self):
        s = clock(self.secs)
        if self.why:
            return tr("預演到 %s 停下來：%s") % (s, self.why)
        return (tr("只演前面 %s，後面一直重複") if self.full else tr("預演完成，全部要 %s")) % s + tr("。手臂最低離桌面 %.0f mm") % (self.low[0] * 1000)


def clock(s):
    return "%d:%02d" % divmod(round(s), 60)


def act(ghost, fn):
    """讓替身做 fn，回傳 Show。出錯也演到出錯的地方。"""
    why = ""
    try:
        fn()
    except Exception as e:
        why = "" if ghost.full else str(e) or type(e).__name__
    return Show(ghost, why)


def program(ghost, text):
    """路徑程式。LOOP 只演一圈。"""
    def on_line(n, turn):
        ghost.line = n
        if turn > 1:                    # 第 0 圈是 LOOP 之前的動作
            ghost.enough()
    P.run(ghost, text, ghost.halt, on_line)
