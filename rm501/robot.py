"""Robot：背景執行控制迴圈，提供 enable / move_joints / move_xyz 等指令。"""
from .lang import tr
import atexit
import threading
import time
from . import config as C
from .core import Core, counts_to_deg, deg_to_counts
from .fpga import ArmFpga, open_session
from .track import Segment, Track
from .xy import XY, supported
from .kinematics import check_clearance, check_limits, fk, ik, line


class RobotError(RuntimeError):
    pass


class Dropout:
    """4、5 號編碼器斷訊：命令一直在走，計數卻只差 1、2 來回跳 (A、B 相少一相)。這時馬達其實在轉，要立刻斷電。
    手腕起步和反轉時，摩擦會讓它停約 0.5 秒，計數也可能來回跳，但那時命令還沒領先多少，所以領先夠多才開始數。"""
    TIME, FLIPS, MOVE, LEAD = 0.4, 4, 40, 100   # 看多久 (秒)、至少跳幾次、命令至少走幾 counts、領先幾 counts 才開始數

    def __init__(self):
        self.h = []

    def add(self, t, enc, ref):
        """回傳斷訊的馬達編號 (4 或 5)，正常是 None。"""
        self.h = [x for x in self.h if t - x[0] <= self.TIME] + [(t, enc[3:5], ref[3:5])]
        for k in (0, 1):
            e, c = [x[1][k] for x in self.h], [x[2][k] for x in self.h]
            if max(e) - min(e) > 2 or max(c) - min(c) < self.MOVE:
                continue
            way = 1 if c[-1] > c[0] else -1
            far = [a for a, b in zip(e, c) if (b - a) * way > self.LEAD]
            if sum(a != b for a, b in zip(far, far[1:])) >= self.FLIPS:
                return k + 4


class Robot:
    NEXT = 3.0      # 手腕兩個開關裝在一起，一個碰到後另一個最多再走幾度

    def __init__(self, simulate=False, session=None):
        if session is None:
            if simulate:
                from .sim import SimSession
                session = SimSession(xy=True)
            else:
                session = open_session(C.ARM_BITFILE)
        real = not simulate and type(session).__name__ != "SimSession"
        hw = None
        try:
            self.hw = hw = ArmFpga(session, watchdog=real)
            self.xy = XY(session) if supported(session) else None    # 合併後的 FPGA 檔才有
            self.fb = counts_to_deg(hw.read())
        except BaseException:                       # 開到一半失敗：連線要關掉，不然下次連不上
            (hw or session).close()
            raise
        self.core, self.speed, self.override = Core(), 1.0, 0.1   # 實際速度 = speed x override
        self.enabled = self.go = False
        self.tgt, self.pwm = list(self.fb), [0] * 5
        self.sensor, self.period = [False] * 5, 0.0
        self.fixed = self.watch = self.hit = None   # 自動校正用：固定速度、要看的感測器、觸發時的編碼器
        self.drop, self.other = Dropout(), None
        self.jam = False                            # 這次斷電只是連線卡住，手臂和位置都沒問題，可以接著做
        self.any, self.by = False, None             # 手腕兩個開關任一個都停、這次碰到的是哪個
        self.grip, self._grip_end = None, None     # True 夾緊 / False 打開 / None 還沒動過
        self._lock, self._stop = threading.RLock(), threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        atexit.register(self.close)

    # ---------- 控制迴圈 ----------
    def _loop(self):
        last, n = time.perf_counter(), 0
        while not self._stop.is_set():
            t0 = time.perf_counter()
            dt, last = t0 - last, t0
            try:
                with self._lock:
                    self._cycle(dt)
                    if self._grip_end is not None and (not self.enabled or t0 >= self._grip_end):
                        self._grip_end = None
                        self.hw.gripper(False, False)       # 時間到，馬達斷電
                    if n % 10 == 0:
                        self.sensor = self.hw.sensors()
                self.hw.feed()
            except Exception as e:
                with self._lock:
                    self.enabled = self.go = False
                    self.core.fault = self.core.fault or tr("通訊中斷: %s") % e
                try:
                    self.hw.off()
                except Exception:
                    pass
                time.sleep(0.2)
            n += 1
            self.period = 0.9 * self.period + 0.1 * dt
            time.sleep(max(0.0, C.PERIOD - (time.perf_counter() - t0)))

    def _cycle(self, dt):
        enc = self.hw.read()
        if not self.enabled:
            self.fb, self.pwm = counts_to_deg(enc), [0] * 5
            self.core.sync(self.fb)
            self.drop.h = []
            return
        if self.watch is not None and self.hit is None and self.go:
            s = self.hw.sensors()
            if s[self.watch]:
                self._touched(enc)
            elif self.watch > 2 and s[7 - self.watch]:      # 手腕另一個開關先碰到：再走一點點還沒碰到就停，不要頂到底
                q = counts_to_deg(enc)[3:]
                self.other = self.other or q
                if self.any:                                # 還不知道是哪個開關，碰到哪個算哪個
                    self.watch = 7 - self.watch
                    self._touched(enc)
                elif max(abs(a - b) for a, b in zip(q, self.other)) > self.NEXT:
                    self.go, self.hit, self.watch = False, [], None
        bad = self.drop.add(time.monotonic(), enc, deg_to_counts(self.core.ref))
        if bad:
            self.core.fault = tr("%d 號馬達的編碼器斷訊，已斷電。請檢查編碼器接頭和線") % bad
        if dt > C.MAX_GAP:
            self.jam = not bad
            self.core.fault = tr("控制迴圈中斷 %.2f 秒，電腦或網路太慢") % dt
        self.fb, self.pwm = self.core.step(enc, self.tgt, self.go,
                                          self.fixed or self.speed * self.override, min(dt, 0.05))
        if self.core.fault:
            self.enabled = self.go = False
            self.hw.off()
        else:
            self.hw.write(self.pwm)

    def _touched(self, enc):
        """碰到感測器：立刻停住。FPGA 已經切斷這顆馬達，要略過感測訊號才能撐住和退開。"""
        i, fb = self.watch, counts_to_deg(enc)
        for j in (i,) if i < 3 else (3, 4):
            self.core.ref[j] = fb[j]
        self.core.vel, self.core.moving = [0.0] * 5, False
        self.tgt, self.go, self.hit, self.watch, self.by = list(self.core.ref), False, list(enc), None, i
        self.hw.remove[i].write(True)

    # ---------- 指令 ----------
    @property
    def fault(self):
        return self.core.fault

    @property
    def xyz(self):
        return fk(self.fb)

    def enable(self):
        """啟用馬達，手臂停在原地。"""
        with self._lock:
            if self.enabled:
                return
            if self._stop.is_set():                 # 控制迴圈已經結束，開了也沒有人在控制
                raise RobotError(tr("連線已經關閉，請重新連線"))
            self.core.fault, self.jam = None, False
            self.fb = counts_to_deg(self.hw.read())
            self.core.sync(self.fb)
            self.tgt, self.go = list(self.fb), False
            self.hw.power(True)
            self.enabled = True

    def disable(self):
        """馬達斷電。手臂可能下墜，先扶住或回到安全姿勢。"""
        with self._lock:
            self.enabled = self.go = False
            self.hw.off()

    def stop(self):
        """減速停住，馬達仍然出力。"""
        with self._lock:
            self.go = False

    def zero(self):
        """把目前姿勢當成原點 (config.HOME_POSE)。手臂要先對準原點標記。"""
        with self._lock:
            if self.enabled:
                raise RobotError(tr("請先停用馬達再歸零"))
            self.hw.zero()
            self.fb = counts_to_deg(self.hw.read())
            if max(abs(a - b) for a, b in zip(self.fb, C.HOME_POSE)) > 1:
                raise RobotError(tr("歸零失敗，編碼器沒有歸零"))
            self.core.sync(self.fb)
            self.tgt = list(self.fb)

    def shift(self, dq):
        """修正角度讀數，手臂不動。"""
        with self._lock:
            if self.core.moving:
                raise RobotError(tr("還在移動中"))
            a, b = deg_to_counts(self.core.ref), deg_to_counts([u + v for u, v in zip(self.core.ref, dq)])
            d = [round(v - u) for u, v in zip(a, b)]
            self.hw.offset = [o + v for o, v in zip(self.hw.offset, d)]
            self.core.ref = counts_to_deg([u + v for u, v in zip(a, d)])
            self.tgt, self.go, self.fb = list(self.core.ref), False, counts_to_deg(self.hw.read())

    def start_joints(self, q):
        """開始移動，不等待。"""
        check_limits(q)
        with self._lock:
            if not self.enabled:
                raise RobotError(self.fault or tr("請先啟用馬達"))
            q = [float(v) for v in q]
            check_clearance(self.fb, q)
            self.core.plan(q)
            self.tgt, self.go = q, True
            self.core.moving = True

    def start_track(self, track):
        """開始走算好的直線或圓滑路徑，不等待。"""
        with self._lock:
            if not self.enabled:
                raise RobotError(self.fault or tr("請先啟用馬達"))
            if self.core.moving:
                raise RobotError(tr("還在移動中"))
            if max(abs(a - b) for a, b in zip(self.core.ref, track.qs[0])) > 1:
                raise RobotError(tr("手臂不在這段路線的起點"))
            self.core.plan(track.qs[-1])
            track.begin(self.core.ref)
            self.core.line = track
            self.tgt, self.go = list(track.qs[-1]), True
            self.core.moving = True

    def wait(self, timeout=None, poll=lambda: None):
        """等到停下來。速度 1% 時轉一圈要一小時，所以預設不限時間；卡住會由追隨誤差擋下來。"""
        t0, still = time.monotonic(), 0
        while still < 5:
            time.sleep(C.PERIOD)
            poll()
            with self._lock:
                if self.fault:
                    raise RobotError(self.fault)
                if not self.go:
                    raise RobotError(tr("移動被中止"))
                still = 0 if self.core.moving else still + 1
                tgt, fb = self.tgt, self.fb
            if timeout is not None and time.monotonic() - t0 > timeout:
                self.stop()
                raise RobotError(tr("移動逾時，已停住"))
        time.sleep(0.3)
        fb = self.fb
        for i in range(5):
            if abs(fb[i] - tgt[i]) > C.ARRIVE_TOL[i]:
                self.stop()
                raise RobotError(tr("第 %d 軸沒有到位：目標 %.1f，實際 %.1f") % (i + 1, tgt[i], fb[i]))

    def pause(self, sec, poll=lambda: None):
        """停在原地等 sec 秒。"""
        end = time.monotonic() + sec
        while time.monotonic() < end:
            poll()
            time.sleep(.02)

    def command(self):
        """目前的命令角度 (停用時為實際角度)。"""
        with self._lock:
            return list(self.core.ref if self.enabled else self.fb)

    def jog(self, i, sign):
        """連續微動：往一個方向一直走，直到 stop()、極限，或快碰到桌面。"""
        if not self.enabled:
            raise RobotError(self.fault or tr("請先啟用馬達"))
        q, end, best = self.command(), C.QMAX[i] if sign > 0 else C.QMIN[i], None    # 計算時不能鎖住控制迴圈

        def go(v):
            t = q[:i] + [v] + q[i + 1:]
            check_limits(t)
            check_clearance(q, t)
            return t
        v = q[i]
        try:
            best = go(end) if v != end else None        # 大多可以直接到極限
        except ValueError:
            try:
                while v != end:                         # 不行才一度一度找
                    v = min(end, v + 1) if sign > 0 else max(end, v - 1)
                    best = go(v)
            except ValueError:
                pass
        if best is None:
            raise RobotError(tr("A%d 已到極限或太靠近桌面") % (i + 1))
        self.speed = 1.0
        self.start_joints(best)

    def move_joints(self, q, timeout=None):
        self.start_joints(q)
        self.wait(timeout)

    def move_xyz(self, x, y, z, pitch=None, roll=0.0, timeout=None):
        """指尖移到座標 (m)。走的是關節路徑，不是直線，也沒有避障。"""
        self.move_joints(ik(x, y, z, pitch, roll), timeout)

    def move_line(self, x, y, z, pitch=None, roll=None, timeout=None):
        """指尖走直線到座標 (m)。"""
        q = self.command()
        self.start_track(Track([Segment("lin", q, line(q, x, y, z, pitch, roll)[-1], C.LIN_VMAX * 1000)]))
        self.wait(timeout)

    def gripper(self, close, wait=True):
        """True = 夾緊，False = 打開，None = 斷電。通電 GRIP_SEC 秒後自動斷電。"""
        with self._lock:
            if close is None:
                self._grip_end = None
                self.hw.gripper(False, False)
                return
            if not self.enabled:
                raise RobotError(self.fault or tr("請先開啟馬達"))
            self.hw.gripper(True, bool(close) != C.GRIP_REVERSE)
            self.grip = bool(close)
            end = time.perf_counter() + C.GRIP_SEC
            self._grip_end = None if close and C.GRIP_HOLD else end
        while wait and time.perf_counter() < end + 0.05:
            time.sleep(0.02)
            if not self.enabled:
                raise RobotError(self.fault or tr("夾爪動作被中止"))

    def close(self):
        if self._stop.is_set():
            return
        self._stop.set()
        self._thread.join(2)
        self.enabled = False
        try:
            if self.xy:
                self.xy.off()
        finally:
            self.hw.close()

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()
