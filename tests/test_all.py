"""python tests/test_all.py   全部在模擬環境執行"""
import io, os, sys, threading, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from rm501 import config as C, watchdog
from rm501.kinematics import Unreachable, fk, ik
from rm501.robot import Robot, RobotError
from rm501.sim import SimSession

C.VMAX, C.AMAX = [18.0] * 5, [80.0] * 5     # 加快測試
C.XY_LIMIT, C.XY_TRAVEL, _xy = [2000, 2000], [90000, 100000], (C.XY_LIMIT, C.XY_TRAVEL, C.XY_SPEED)
bad = 0


def ok(n, c, x=""):
    global bad
    bad += not c
    print("PASS" if c else "FAIL", n, x)


def err(n, f, kind=RobotError, has=""):
    try:
        f()
    except kind as e:
        ok(n, has in str(e), str(e)[:60])
    else:
        ok(n, False, "沒有擋下來")


def new(**k):
    s = SimSession(**k)
    r = Robot(session=s)
    r.override = 1.0
    return s, r


def out(s):
    R = s.registers
    return [R["pwm%d" % i].read() if R["emergency button%d" % i].read() else 0 for i in range(1, 6)]


for q in ([-5.85, -68.17, -40.11, -57.71, 0], [0, -55.56, -65.84, -58.58, 0]):
    ok("原程式夾取點落在桌面 ", abs(fk(q)[2]) < .004)
err("超出範圍", lambda: ik(.7, 0, 0), Unreachable)
s, r = new(counts=(1600, -3200, -1600, 900, 300))
err("未啟用不能動", lambda: r.move_joints([0] * 5))
a = list(r.fb); r.enable(); time.sleep(.4)
ok("啟用瞬間不動", max(abs(x - y) for x, y in zip(a, r.fb)) < .1)
err("啟用中不能歸零", r.zero)
r.disable(); r.zero(); ok("歸零後是原點姿勢", max(abs(a - b) for a, b in zip(r.fb, C.HOME_POSE)) < .1); r.enable()
r.move_xyz(.32, -.05, .10); ok("移到座標", max(abs(x - y) for x, y in zip(r.xyz, (.32, -.05, .10))) < .004, r.xyz[:3])
r.move_joints([10, -40, -50, -30, 15]); ok("五軸同動", max(abs(x - y) for x, y in zip(r.fb, [10, -40, -50, -30, 15])) < .5)
err("角度極限", lambda: r.move_joints([200, 0, 0, 0, 0]), Unreachable)
err("無效數字", lambda: r.move_joints([float("nan"), 0, 0, 0, 0]), ValueError)
r.start_joints([-50, -40, -50, -30, 15]); time.sleep(.5); r.stop(); time.sleep(.6); p = r.fb[0]; time.sleep(.3)
ok("減速停住", abs(r.fb[0] - p) < .1 and -59 < p < 9, round(p, 1))
r.start_joints([0] * 5); time.sleep(.3); r.disable(); ok("斷電", not any(out(s)) and not s.registers["emergency button1"].read())
r.close()
for i in range(5):
    s, r = new(); r.enable(); s.stuck[i] = True
    t = [0.0] * 5; t[i] = 25 if i == 3 else -25
    err("第 %d 馬達卡住" % (i + 1), lambda: r.move_joints(t), has="跟不上"); ok("  已斷電", not any(out(s))); r.close()
    s, r = new(); r.enable(); s.sign[i] = -1
    err("第 %d 馬達反接" % (i + 1), lambda: r.move_joints(t), has="跟不上"); ok("  已斷電", not any(out(s))); r.close()
s, r = new(); r.enable(); s.registers["Mod2/Encoder Index "].write(True)
err("感測器觸發", lambda: r.move_joints([0, -25, 0, 0, 0]), has="第 2 軸")
s.registers["Mod2/Encoder Index "].write(False); r.enable(); r.move_joints([0, -5, 0, 0, 0]); ok("故障後可恢復", True); r.close()
s, r = new(); r.enable(); r.start_joints([-30, 0, 0, 0, 0]); time.sleep(.2)
e = r.hw.enc[0]; old = e.read
def boom(): raise IOError("cable")
e.read = boom; time.sleep(.3); ok("讀取失敗 -> 故障並斷電", "通訊中斷" in (r.fault or "") and not r.enabled and not s.registers["emergency button1"].read()); e.read = old; r.close()
s, r = new(); r.enable(); r.start_joints([-30, 0, 0, 0, 0]); time.sleep(.2)
f = r.hw.enc[0].read
def slow(): r.hw.enc[0].read = f; time.sleep(.5); return f()
r.hw.enc[0].read = slow; time.sleep(1); ok("迴圈卡頓 -> 故障並斷電", r.fault is not None and not any(out(s)), r.fault); r.close()
# --- 通訊斷掉時的收尾 ---
def cable(*a): raise IOError("cable")
class Closing(SimSession):
    closed = False
    def close(self): self.closed = True
class DeadDog:                                          # 看門狗已經不在
    stdin = type("P", (), dict(close=cable, write=lambda s, b: 0, flush=lambda s: 0))()
    def poll(self): return None
    def wait(self, t): pass
s = Closing(); r = Robot(session=s, simulate=True); r.hw.dog = DeadDog(); s.registers["pwm1"].write = cable
err("通訊斷掉時關閉會說出來", r.close, IOError); ok("  連線還是有關掉", s.closed)
err("  關閉後不能再開馬達", r.enable, has="重新連線"); ok("  馬達沒有開", not r.enabled)
s = Closing(); del s.registers["pwm1"]; err("連線到一半失敗", lambda: Robot(session=s, simulate=True), KeyError); ok("  連線有關掉", s.closed)
s, r = new(); r.enable(); r.move_joints([0, -5, 0, 0, 0]); import rm501.robot as RM
class Fast:                                             # 時鐘快 2000 倍：很慢的長距離移動不能被當成逾時
    monotonic = staticmethod(lambda: time.monotonic() * 2000); perf_counter, sleep = time.perf_counter, time.sleep
RM.time = Fast
try: r.move_joints([20, -5, 0, 0, 0]); ok("慢速長距離不會逾時", abs(r.fb[0] - 20) < .5)
except RobotError as e: ok("慢速長距離不會逾時", False, e)
RM.time = time
for i in range(5):
    for d in (1, -1) if i != 1 else (1,):                 # A2 往負的方向會先碰到桌面，下面另外測
        r.jog(i, d); t = list(r.tgt); r.stop(); time.sleep(.3)
        ok("按住微動走到極限 A%d %+d" % (i + 1, d), t[i] == (C.QMAX if d > 0 else C.QMIN)[i], t)
r.move_joints([0, -80, -40, 0, 0]); r.jog(1, -1); t = r.tgt; r.stop(); ok("按住微動在桌面前停", C.QMIN[1] < t[1] < -80 and fk(t)[2] > -.011, (t[1], fk(t)[2])); r.close()
from rm501 import path as P
import tempfile
s, r = new(); r.enable(); r.override = .03; r.start_joints([0, -20, 0, -90, 0]); time.sleep(1.5); v0 = r.fb[1]; time.sleep(1); ok("速度 3%", .4 < v0 - r.fb[1] < .7, round(v0 - r.fb[1], 2))
r.override = 1.0; r.wait(); ok("移動中改 100%", abs(r.fb[1] + 20) < .5)
r.jog(1, -1); time.sleep(.6); r.stop(); time.sleep(.5); a = r.fb[1]; time.sleep(.2); ok("放開後命令停在原地", abs(r.command()[1] - a) < 1, round(r.command()[1], 1)); ok("按住微動、放開停住", -60 < a < -21 and abs(a - r.fb[1]) < .1, round(a, 1))
r.move_joints([0, -45, -60, -50, 0]); r.jog(1, -1); r.wait(); ok("微動不會撞桌面", fk(r.fb)[2] > -.012, [round(r.fb[1], 1), round(fk(r.fb)[2], 3)]); r.close()
x, y, z, p = fk([0, 0, 0, -90, 0]); ok("論文原點：夾爪水平朝前，指尖在前方 206 mm (論文圖 4.17)", abs(x - .206) < 1e-9 and abs(y) < 1e-9 and abs(z - C.H - .38) < 1e-9 and abs(p) < 1e-9)
from rm501.view3d import joints, plan_frames
import random
random.seed(2)
ok("3D 模型指尖與運動學一致", all(max(abs(a - b) for a, b in zip(joints(q)[3], fk(q))) < 1e-9 for q in [[random.uniform(a, b) for a, b in zip(C.QMIN, C.QMAX)] for _ in range(500)]))
S1, S2 = "PTP A1 0, A2 -30, A3 -60, A4 -60, A5 0\n", "PTP A1 10, A2 -45, A3 -55, A4 -70, A5 5\n"
Q2 = [10, -45, -55, -70, 5]
near = lambda a, b, t: max(abs(x - y) for x, y in zip(a, b)) < t
Z = [0.0] * 5
s, r = new(); r.enable(); seen = []; ev = threading.Event()
r.start_joints(Q2); mx = 0
while r.core.moving:
    with r._lock: f = [(a - h) / (b - h) for a, b, h in zip(r.core.ref, Q2, C.HOME_POSE)]
    mx = max(mx, max(f) - min(f)); time.sleep(.02)
ok("5 軸同時到位", mx < .03, round(mx, 3))
P.run(r, S1 + "; 註解\nGRIP TRUE\nWAIT 0.2\n" + S2 + "GRIP OFF", ev, lambda i, n: seen.append(i))
ok("程式執行，行號正確", seen == [1, 3, 4, 5, 6] and near(r.fb, Q2, .5))
P.run(r, "PTP X 320, Y -50, Z 100, P -75, A5 0", ev)


def track(text, a, b, speed=1.0, at=None):
    """執行時記錄指尖離直線多遠。"""
    far, done, r.override, e = [0.0], [], speed, threading.Event()
    def go():
        try: P.run(r, P.ptp_text(r.command()) + "\n" + text, e)
        except Exception as x: done.append(str(x))
        else: done.append("")
    h = threading.Thread(target=go); h.start(); t0 = time.time()
    while h.is_alive():
        p = fk(r.fb); L = sum((y - x) ** 2 for x, y in zip(a, b)); f = sum((p[i] - a[i]) * (b[i] - a[i]) for i in range(3)) / L
        far.append(sum((p[i] - a[i] - f * (b[i] - a[i])) ** 2 for i in range(3)) ** .5)
        if at and time.time() - t0 > at: e.set(); r.stop(); at = None
        time.sleep(.02)
    r.override = 1.0
    return max(far) * 1000, done[0]


a, b, c = (.32, -.05, .1), (.32, .05, .1), (.32, .05, .03)
d, m = track("LIN Y 50", a, b); ok("LIN 水平直線，偏差 < 3 mm", d < 3 and m == "" and near(r.xyz, b, .003), "%.1f mm" % d)
d, m = track("LIN Z 30", b, c); ok("LIN 垂直往下，偏差 < 3 mm", d < 3 and m == "" and near(r.xyz, c, .003), "%.1f mm" % d)
d, m = track("LIN Z 100", c, b, at=1.2); time.sleep(.6); p0 = r.fb; time.sleep(.5); ok("LIN 中止：停在線上、馬達仍出力", d < 3 and "中止" in m and r.enabled and near(p0, r.fb, .4) and .035 < r.xyz[2] < .09, (round(r.xyz[2], 3), m))
P.run(r, "PTP X 320, Y -50, Z 100, P -75, A5 0", ev); t0 = time.time(); track("LIN Y 0, V 25", a, b, .5); ok("LIN 速度倍率 (12.5 mm/s)", 3.5 < time.time() - t0 < 6, round(time.time() - t0, 1))
r.move_line(.32, 0, .08); ok("move_line", near(r.xyz, (.32, 0, .08), .003))
P.run(r, P.ptp_text(r.command()) + "\nLIN A5 20", ev); ok("LIN 只轉 A5，指尖不動", near(r.xyz, (.32, 0, .08), .003) and abs(r.fb[4] - 20) < .5)
P.run(r, "HOME", ev); ok("HOME 回原點", near(r.fb, C.HOME_POSE, .5))
s.stuck[1] = True; err("LIN 途中卡住會停", lambda: P.run(r, "HOME\nPTP X 320, Y 0, Z 100\nLIN Z 50", ev), Exception, "跟不上"); r.close()
s, r = new(); r.enable(); P.run(r, "PTP X 320, Y -50, Z 100, P -75, A5 0", ev); s.stuck[0] = True
err("LIN 本身卡住會停", lambda: P.run(r, P.ptp_text(r.command()) + "\nLIN Y 50", ev), Exception, "第 1 軸"); ok("  已斷電", not any(out(s))); r.close()
s, r = new(); r.enable(); r.move_joints(Q2); ev = threading.Event()
threading.Timer(.4, ev.set).start(); threading.Timer(.41, r.stop).start()
err("程式中止 (移動中)", lambda: P.run(r, S1, ev), Exception, "中止"); time.sleep(.5); ok("  馬達仍出力、已停住", r.enabled and not r.core.moving)
ev = threading.Event(); threading.Timer(.3, ev.set).start(); err("程式中止 (等待中)", lambda: P.run(r, "WAIT 5", ev), P.PathError, "中止")
ev = threading.Event(); threading.Timer(.4, r.disable).start(); err("程式中斷電", lambda: P.run(r, S1 + S2 + S1, ev), Exception, "中止")
err("未啟用", lambda: P.run(r, S1, threading.Event()), P.PathError, "啟用"); r.close()
ok("沒寫到的軸不動", near(P.check("HOME\nPTP A2 -40, A5 3\nPTP A1 -20", Z)[2]["q"], [-20, -40, 0, -90, 3], 1e-9))
ok("大小寫、全形、沒空格都可以", near(P.check("home\nptp x320 ，Y＝20、z 100 ；說明", Z)[1]["q"], ik(.32, .02, .1), 1e-9))
for t, h in (("PTP A15", "看不懂"), ("PTP A1 5 X 10", "A1~A4"), ("LIN X 1O", "看不懂"), ("PTP A1 1, A1 2", "兩次"), ("PTP", "後面要有"), ("MOVE X 1", "看不懂"), ("WAIT -1", "等待"),
             ("GRIP C", "夾爪"), ("PTP A1 1, V 0", "V"), ("PTP A1 50, A2 60", "極限"), ("LIN X 650, Y 0, Z 100", "PTP"), ("TABLE X 9999", "底板"), ("LIN A1 5", "PTP"), ("LIN Z 50, V 80", "mm/s"),
             ("BASE X 500", "TABLE"), ("BASE = {B 5}", "Z 軸"), ("TOOL = {X 5}", "長度"), ("PTP P9", "還沒有設定"), ("PTP A1 1/0", "除以 0"), ("ENDFOR", "對應"), ("FOR I = 1 TO 3", "ENDFOR"),
             ("WAIT 2**99", "看不懂"), ("WAIT __import__('os')", "看不懂"), ("WAIT (1).real", "看不懂"), ("FOO()", "找不到"), ("X1 = 3", "保留字"), ("LOOP", "ENDLOOP"), ("PTP X 320, RZ 5", "RZ"), ("LIN RY 95, P 3", "兩次"), ("HOME CONT 500", "CONT")):
    err("擋下 " + t, lambda: P.check("HOME\n" + t, Z), P.PathError, "第 2 行"); err("  說明清楚", lambda: P.check("HOME\n" + t, Z), P.PathError, h)
for t in ("PTP A1 5", "LIN X 320", "PTP X 320, Y 0, Z 100", "PTP_REL A1 5"): err("第一個移動不完整: " + t, lambda: P.check(t, Z), P.PathError, "HOME")
L = lambda t: [(c["line"], c["type"]) for c in P.check(t, Z)]
E = lambda t: P.check(t, Z)[-1]["end"]
ok("FOR + IF + 算式", [c["sec"] for c in P.check("HOME\nN = 2\nFOR I = 1 TO 3\nIF I == N THEN\nWAIT 9\nELSE\nWAIT I*2+1\nENDIF\nENDFOR", Z)[1:]] == [3, 9, 7])
ok("FOR STEP 負數、巢狀", [c["sec"] for c in P.check("HOME\nFOR I=3 TO 1 STEP -2\nFOR J=1 TO 2\nWAIT I*10+J\nENDFOR\nENDFOR", Z)[1:]] == [31, 32, 11, 12])
ok("WHILE", len(L("HOME\nN=3\nWHILE N > 0 AND NOT N == 1\nWAIT N\nN = N - 1\nENDWHILE")) == 3)
err("停不下來的迴圈", lambda: P.check("HOME\nWHILE 1\nN = 1\nENDWHILE", Z), P.PathError, "迴圈停不下來")
err("自己呼叫自己", lambda: P.check("HOME\nR()\nDEF R()\nR()\nEND", Z), P.PathError, "太多層")
ok("副程式、整個寫在 DEF 裡", L("DEF MAIN()\nHOME\nPK()\nPK()\nEND\nDEF PK()\nGRIP TRUE\nEND") == [(2, "move"), (7, "grip"), (7, "grip")])
ok("點位和改寫", near(E("HOME\nP1 = {X 320, Y 0, Z 100, P -80}\nPTP P1\nLIN P1, Z 60"), ik(.32, 0, .06, -80), 1e-6))
ok("PTP_REL / LIN_REL", near(E("HOME\nPTP X 320, Y 0, Z 100, P -80\nLIN_REL Z -40, Y 10\nPTP_REL A5 5"), ik(.32, .01, .06, -80, 5), 1e-6))
ok("BASE 平移加旋轉", near(fk(E("HOME\nBASE = {X 300, Y 0, Z 20, A -90}\nPTP X 40, Y 10, Z 80"))[:3], (.31, -.04, .1), 1e-9))
ok("BASE = 0 取消", near(E("HOME\nBASE = {X 300}\nBASE = 0\nPTP X 320, Y 0, Z 100"), ik(.32, 0, .1), 1e-9))
q = E("HOME\nTOOL = {Z 30}\nPTP X 320, Y 0, Z 100"); ok("TOOL：工具尖端到位，指尖少 30 mm", near(fk(q, .03)[:3], (.32, 0, .1), 1e-9) and abs(sum((a - b) ** 2 for a, b in zip(fk(q), (.32, 0, .1))) - .0009 - (fk(q)[3] ** 2 if 0 else 0)) < 1e-6)
err("TOOL 變長會碰桌面", lambda: P.check("HOME\nTOOL = {Z 100}\nPTP A1 0, A2 -55.56, A3 -65.84, A4 -58.58, A5 0", Z), P.PathError, "桌面")
b, t = P.frame_at("HOME\nBASE = {X 300, A 20}\nTOOL = {Z 10}\nWAIT 1", 4, Z); ok("在 BASE/TOOL 裡記錄位置再走回來", near(E("HOME\nBASE = {X 300, A 20}\nTOOL = {Z 10}\n" + P.tip_text(Q2, b, t).replace("LIN", "PTP")), Q2, .1))
from rm501.track import Track
from rm501.core import Core, deg_to_counts
SQ = "HOME\nPTP X 320, Y -40, Z 100, P -80\nLIN Y 40%s\nLIN X 350%s\nLIN Y -40%s\nLIN X 320"
ok("CONT 會把幾段接成一條", [sum("track" in c for c in P.check(SQ % ((k,) * 3), Z)) for k in ("", " CONT")] == [4, 1])
tr = [c["track"] for c in P.check(SQ % ((" CONT 15",) * 3), Z) if "track" in c][0]; c = Core(); c.ref = list(tr.qs[0]); c.line = tr; c.moving = True; pv, mv, ma, slow, near_c = [0] * 5, 0, 0, 9, 9
while c.moving:
    c.step(deg_to_counts(c.ref), tr.qs[-1], True, 1.0, .02); mv = max(mv, max(abs(a) / b for a, b in zip(c.vel, C.VMAX))); ma = max(ma, max(abs(a - b) / .02 / d for a, b, d in zip(c.vel, pv, C.AMAX))); pv = list(c.vel)
    near_c = min(near_c, sum((a - b) ** 2 for a, b in zip(fk(c.ref), (.32, .04, .1))) ** .5); slow = min(slow, tr.v) if .1 < tr.u / tr.T < .9 else slow
ok("CONT 轉角不停、不超速、只切掉幾 mm", mv < 1.02 and ma < 2.6 and slow > .05 and .001 < near_c < .0075, (round(mv, 2), round(ma, 2), round(slow, 2), round(near_c * 1000, 1)))
s, r = new(); r.enable(); seen = []; P.run(r, SQ % ((" CONT",) * 3), threading.Event(), lambda i, n: seen.append(i) if seen[-1:] != [i] else None)
ok("CONT 實際執行，行號跟著走", seen == [1, 2, 3, 4, 5, 6] and near(r.xyz, (.32, -.04, .1), .003), seen); r.close()
err("途中會撞桌面 PTP", lambda: P.check("HOME\nPTP A2 -60, A3 -80, A4 50\nPTP A2 -70, A3 -60, A4 -50", Z), P.PathError, "桌面")
err("途中會撞桌面 LIN", lambda: P.check("HOME\nPTP X 320, Y 0, Z 50\nLIN Z -40", Z), P.PathError, "第 3 行")
err("空程式", lambda: P.check("\n; 只有註解", Z), P.PathError)
fn = os.path.join(tempfile.mkdtemp(), "路徑.txt"); P.save(fn, S1 + S2); ok("存檔讀檔", P.load(fn) == S1 + S2)
import json
open(fn, "w").write(json.dumps({"steps": [dict(type="move", q=[10, -45, -55, -70, 5], speed=.5), dict(type="xy", xy=[5, -6]), dict(type="grip", on=True, dir=True), dict(type="wait", sec=1.5)]}))
ok("舊版 json 轉成文字", P.load(fn).split("\n")[:4] == ["PTP A1 10, A2 -45, A3 -55, A4 -70, A5 5, V 50", "TABLE X 5, Y -6", "GRIP TRUE", "WAIT 1.5"])
open(fn, "w").write("{bad"); err("壞掉的檔案", lambda: P.load(fn), P.PathError)
ok("記錄的位置可以再走回來", P.ptp_text([-10, -50, -60, -70, 0]) == "PTP A1 -10, A2 -50, A3 -60, A4 -70, A5 0" and near(P.check(P.ptp_text(Q2) + "\n" + P.tip_text(Q2), Z)[1]["q"], Q2, .1))
ok("真機夾爪方向是反的，設定要開著", C.GRIP_REVERSE); C.GRIP_REVERSE = False; C.GRIP_SEC = .4; s, r = new(); G = lambda: (s.registers["Mod6/Motor"].read(), s.registers["開關"].read())
err("夾爪：未啟用不能動", lambda: r.gripper(True), RobotError, "開啟馬達"); r.enable()
r.gripper(True, wait=False); time.sleep(.1); a = G(); time.sleep(.5); ok("GRIP TRUE：通電、方向 TRUE、時間到斷電", a == (True, True) and not G()[0] and r.grip is True, a)
r.gripper(False, wait=False); time.sleep(.1); ok("GRIP FALSE：方向 FALSE", G() == (True, False)); r.disable(); ok("  停止時夾爪立刻斷電", not G()[0]); r.enable()
C.GRIP_REVERSE = True; r.gripper(True, wait=False); ok("GRIP_REVERSE 方向相反", G() == (True, False)); C.GRIP_REVERSE = False
C.GRIP_HOLD = True; P.run(r, "HOME\nGRIP TRUE\nWAIT .3", threading.Event()); ok("GRIP_HOLD 夾緊後保持通電", G() == (True, True)); P.run(r, "HOME\nGRIP OFF", threading.Event()); ok("  GRIP OFF 斷電", not G()[0]); C.GRIP_HOLD = False
ok("GRIP 各種寫法", [P.statement(P.clean(t))["close"] for t in ("GRIP TRUE", "grip = false", "GRIP OFF", "GRIP B")] == [True, False, None, True]); r.close()
ok("原廠範圍與原點", near(E("HOME\nPTP A1 140\nPTP A1 -50, A5 -180\nHOME"), C.HOME_POSE, 1e-9) and C.HOME_POSE == [0, 0, 0, -90, 0] and near(fk(C.HOME_POSE), (C.D5, 0, C.H + .38, 0), 1e-9) and C.QMIN[0] > -57.4 and C.QMAX[1] < 6.28 and C.QMIN[2] > -86.0)      # 不能超過真機量到的極限開關
err("  超出會擋", lambda: P.check("HOME\nPTP A1 -160", Z), P.PathError, "極限"); err("  桌面檢查仍有效", lambda: P.check("HOME\nPTP A2 -115", Z), P.PathError, "桌面")
err("手臂伸直不能走直線", lambda: P.check("PTP A1 0, A2 0, A3 0, A4 0, A5 0\nLIN Z 500", Z), P.PathError, "PTP")
err("HOME 是伸直的，不能直接走直線", lambda: P.check("HOME\nLIN Z 130", Z), P.PathError, "PTP")
def web(t, d1, d5):
    c, s_ = lambda a: cos(radians(a)), lambda a: sin(radians(a)); r_ = .22 * c(t[1]) + .16 * c(t[1] + t[2]) - d5 * s_(sum(t[1:4]))
    return c(t[0]) * r_, s_(t[0]) * r_, d1 - .22 * s_(t[1]) - .16 * s_(t[1] + t[2]) - d5 * c(sum(t[1:4]))
from math import cos, radians, sin
ok("與 IIT 公布的 RM-501 正運動學一致", all(near(web([q[0], -90 - q[1], -q[2], -90 - q[3]], C.H, C.D5), fk(q)[:3], 1e-9) for q in [[random.uniform(-170, 170) for _ in range(5)] for _ in range(500)]))
from rm501 import camview
cp, rt, dn, fw = camview.pose("hand", [0, 0, -90, -90, 0], (0, 0)); h = camview.hit("hand", [0, 0, -90, -90, 0], (0, 0))
ok("手臂相機：夾爪朝下時朝正下方，在夾爪前方", near(fw, (0, 0, -1), 1e-9) and near(cp[:2], (.16 + C.CAMERAS["hand"]["up"], 0), 1e-9) and near(h[0], (cp[0], 0, 0), 1e-9))
ok("手臂相機：方向互相垂直", all(abs(camview.dot(a, b)) < 1e-9 for q in ([20, -50, -40, -70, 35],) for c in (camview.pose("hand", q, (0, 0)),) for a, b in ((c[1], c[2]), (c[1], c[3]), (c[2], c[3]))))
h = camview.hit("out", C.HOME_POSE, (0, 0)); ok("外面相機：視野大小", near((abs(h[1][1] - h[2][1]), abs(h[2][0] - h[3][0])), (658 * .0056 / 25 * .666, 492 * .0056 / 25 * .666), 1e-6))
ok("相機朝上時不會誤判", camview.hit("hand", [0] * 5, (0, 0)) is None and camview.describe("hand", [0] * 5, (0, 0))[1] is False)
err("LIN 終點太遠", lambda: P.check("HOME\nPTP X 320, Y 0, Z 100\nLIN X 650", Z), P.PathError, "到不了")
ok("RX RY 和 P A5 一樣", near(E("HOME\nPTP X 320, Y 0, Z 100, RX 10, RY 80"), E("HOME\nPTP X 320, Y 0, Z 100, A5 10, P -80"), 1e-9) and near(E("PTP X 320, Y 0, Z 100, RX 0, RY 80\nLIN_REL RY 5"), ik(.32, 0, .1, -85), 1e-6))
LP = "HOME\nN = 0\nLOOP\nN = N + 1\nPTP A1 N*2\nWAIT 0.05\nENDLOOP"
ok("LOOP 檢查時只展開一圈", [c["line"] for c in P.check(LP, Z)] == [1, 5, 6])
s, r = new(); r.enable(); ev = threading.Event(); seen = []
def lap(i, n):
    seen.append((n, i))
    if n == 4: ev.set(); r.stop()
err("LOOP 一直重複到按中止", lambda: P.run(r, LP, ev, lap), Exception, "中止"); ok("  變數每圈都會變", [x for x in seen if x[1] == 5][:3] == [(1, 5), (2, 5), (3, 5)] and abs(r.core.ref[0] - 6) < 2.1, (seen[-1], round(r.core.ref[0], 1)))
ev = threading.Event(); n0 = [0]
def lap2(i, n):
    n0[0] = n
    if n == 6: ev.set()
err("LOOP 固定內容", lambda: P.run(r, "HOME\nLOOP\nWAIT 0.02\nGRIP OFF\nENDLOOP", ev, lap2), P.PathError, "中止"); ok("  有一直跑", n0[0] == 6); r.close()
for t, h in (("HOME\nLOOP\nWAIT 1\nENDLOOP\nHOME", "不會執行到"), ("HOME\nFOR I = 1 TO 2\nLOOP\nWAIT 1\nENDLOOP\nENDFOR", "最外層"), ("HOME\nLOOP\nN = 1\nENDLOOP", "沒有任何動作"), ("HOME\nSUB()\nDEF SUB()\nLOOP\nWAIT 1\nENDLOOP\nEND", "主程式"),
             ("HOME\nLOOP\nPTP_REL A1 100\nENDLOOP", "極限")): err("LOOP 擋下: " + h, lambda: P.check(t, Z), P.PathError, h)
ok("LOOP 寫在主程式 DEF 裡也可以", len(P.check("DEF M()\nHOME\nLOOP\nWAIT 1\nENDLOOP\nEND", Z)) == 2)
from rm501.xy import XY
C.XY_SPEED = 3000.0
XYS = lambda a, b: "TABLE X %d, Y %d\n" % (a, b)
s = SimSession(xy=True); r = Robot(session=s); r.override = r.xy.override = 1.0; r.enable(); ev = threading.Event()
err("底板未歸零", lambda: P.run(r, XYS(100, 100), ev), P.PathError, "歸零"); r.xy.zero()
P.run(r, S1 + XYS(1500, -800) + S2 + XYS(0, 0) + 'TABLE X 300\nTABLE Y 1200', ev); ok("手臂＋底板同一條路徑", max(abs(a - b) for a, b in zip(r.xy.pos(), (300, 1200))) < C.XY_TOL and abs(r.fb[0] - 10) < .5, r.xy.pos())
err("底板超出極限", lambda: r.xy.move([9999, 0]), ValueError); err("底板無效數字", lambda: r.xy.move([float("nan"), 0]), ValueError)
ev = threading.Event(); threading.Timer(.2, ev.set).start(); err("底板中止", lambda: r.xy.move([-1900, 0], ev), RuntimeError, "中止"); p0 = r.xy.pos(); time.sleep(.3); ok("  停在原地並維持出力", abs(r.xy.pos()[0] - p0[0]) < 200 and s.registers["gains"].read()["proportional gain"] > 0)
for i in (0, 1):
    for a, n in ((s.xstuck, "卡住"), (s.xsign, "反接")):
        r.xy.zero(); old = a[i]; a[i] = True if n == "卡住" else -1; t = [0, 0]; t[i] = 1800
        err("底板%s%s" % ("XY"[i], n), lambda: r.xy.move(t), RuntimeError, "底板"); ok("  輸出 0 V", s.registers["gains"].read()["proportional gain"] == 0 == s.registers["gains 2"].read()["proportional gain"]); a[i] = old
r.close()
# --- 底板自動校正 ---
import rm501.xy as X
X.BACK = 5000
def base(**k):
    s = SimSession(arm=False, xy=True); x = XY(s)
    s.xorg = [-20000.0, 30000.0]                    # 開機時不在正中間
    for a, b in k.items(): setattr(s, a, b)
    return s, x
def volts(s): return [s.registers[g].read()["proportional gain"] for g in ("gains", "gains 2")]
real = lambda s: [a + b for a, b in zip(s.xp, s.xorg)]
s, x = base(); say = []; n = x.home(say=say.append)
ok("底板自動校正：停在正中間並設為 0", x.homed and max(map(abs, x.pos())) < 200 and max(map(abs, real(s))) < 400, (x.pos(), real(s)))
ok("  量到的行程", abs(n[0] - 90000) < 400 and abs(n[1] - 100000) < 400 and len(say) == 6, n)
s, x = base(); x.home(threading.Event()); C.XY_SPEED, C.XY_LIMIT = _xy[2], [40000, 45000]; x.override = 1.0; x.move([39000, -44000]); ok("  全速走到範圍邊緣", max(abs(a - b) for a, b in zip(real(s), (39000, -44000))) < 500, real(s))
C.XY_SPEED, C.XY_LIMIT = 3000.0, [2000, 2000]
s, x = base(); f = x.pos
def slow():                                         # 真機通訊偶爾會慢 0.15 秒，不能當成走不動
    if int(time.perf_counter() * 3) != slow.t: slow.t = int(time.perf_counter() * 3); time.sleep(.15)
    return f()
slow.t = 0; x.pos = slow; n = x.home(); ok("  通訊會慢也不會誤判", abs(n[0] - 90000) < 1500 and abs(n[1] - 100000) < 1500, n)
for t, k, h in (("馬達沒電", dict(xstuck=[True, False]), "S6"), ("方向接反", dict(xsign=[-1, 1]), "XY_REVERSE"), ("行程不對", dict(xend=[(-30000, 45000), (-50000, 50000)]), "行程"), ("找不到限位", dict(xend=[(-9e9, 45000), (-50000, 50000)]), "沒有碰到")):
    s, x = base(**k); err("底板自動校正：" + t, x.home, RuntimeError, h); ok("  沒有歸零、輸出 0 V", not x.homed and volts(s) == [0, 0], volts(s))
s, x = base(); ev = threading.Event(); threading.Timer(1.5, ev.set).start(); err("底板自動校正：按中止", lambda: x.home(ev), RuntimeError, "中止"); a = x.pos(); time.sleep(.3)
ok("  停住並維持出力", max(abs(p - q) for p, q in zip(a, x.pos())) < 1100 and volts(s) == [C.XY_KP] * 2 and not x.homed, (a, x.pos()))
s, x = base(); threading.Timer(1.5, x.off).start(); err("底板自動校正：斷電", x.home, RuntimeError, "斷電"); ok("  輸出 0 V", volts(s) == [0, 0])
ok("底板範圍比限位小", all(1000 < t / 2 - l < .1 * t for l, t in zip(*_xy[:2])), _xy)
s, x = base(); x.zero(); x.move([100, 100]); g = s.registers["gains"]; g.write = cable
err("底板斷電：X 寫入失敗", x.off, IOError); ok("  Y 還是有斷電", volts(s)[1] == 0, volts(s))
s, x = base(); s.xp = [7000.0, 0.0]; x.restore([7000.0, 0.0]); ok("底板接著用上次的位置：計數還留著也不會加兩次", max(abs(a - b) for a, b in zip(x.pos(), (7000, 0))) < 5 and x.homed, x.pos())
s, r = new(); r.enable(); err("未合併時不能同一條路徑", lambda: P.run(r, S1 + XYS(0, 0), threading.Event()), P.PathError, "合併"); r.close()
rd, wr = os.pipe(); s = SimSession()
for i in range(1, 6): s.registers["emergency button%d" % i].write(True); s.registers["pwm%d" % i].write(200)
th = threading.Thread(target=watchdog.guard, args=(s, os.fdopen(rd, "rb", 0)), daemon=True); th.start()
for _ in range(20): os.write(wr, b"."); time.sleep(.03)
ok("看門狗：正常時不介入", all(out(s))); time.sleep(.45); ok("看門狗：主程式卡住 -> 斷電", not any(out(s)))
for i in range(1, 6): s.registers["emergency button%d" % i].write(True); s.registers["pwm%d" % i].write(200)
os.close(wr); time.sleep(.2); ok("看門狗：主程式消失 -> 斷電", not any(out(s)))
# --- XYZ 自動找夾爪角度：到得了的位置都要算得出來 ---
from rm501.kinematics import nearest, reach
for t in ((.32, 0, .545), (.206, .1, .545), (.2, 0, .1), (.5, 0, .2), (.45, 0, .4)):
    ok("XYZ %s" % (t,), max(abs(a - b) for a, b in zip(fk(ik(*t)), t)) < 1e-6)
ok("可填範圍", reach(.32, 0, .4, 0)[1] >= 400 and reach(.32, 0, .4, 1)[1] >= 100, [reach(.32, 0, .4, i) for i in range(3)])
ok("  A2 往後仰會壓到開關的位置不算可到", reach(.206, 0, .545, 0)[0] > 210)
ok("最近到得了的點", ik(*nearest(.9, .3, .1)) and True); ok("  A1 兩邊不一樣大時選近的那頭", nearest(-.4, -.01, .3)[1] > 0 > nearest(.1, -.4, .3)[1])
import random
from rm501.kinematics import check_clearance, route
random.seed(9); q, fail = list(C.HOME_POSE), 0
for _ in range(400):                        # 隨便填 X Y Z，到不了就改去最近的點，都要走得到
    t = [random.uniform(-.7, .7), random.uniform(-.7, .7), random.uniform(0, .8)]
    try: g = ik(*t, near=fk(q)[3])
    except Unreachable: g = ik(*nearest(*t), near=fk(q)[3])
    try:
        w = route(q, g)
        for a, b in zip([q] + w, w): check_clearance(a, b)
        q = g
    except Unreachable: fail += 1
ok("隨便填 400 組 XYZ 都走得到", fail == 0, fail)
# --- 匯入 3D 模型、鏡頭校正 ---
import struct, tempfile
from rm501 import scene
scene.FOLDER = tempfile.mkdtemp(); d = tempfile.mkdtemp()
V = [(x, y, z) for z in (0, 10) for x, y in ((0, 0), (20, 0), (20, 30), (0, 30))]
T = [(q[0], q[i], q[i + 1]) for q in ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)) for i in (1, 2)]
with open(os.path.join(d, "b.stl"), "wb") as f:
    f.write(b"solid".ljust(80) + struct.pack("<I", 12) + b"".join(struct.pack("<12fH", 0, 0, 0, *V[a], *V[b], *V[c], 0) for a, b, c in T))
with open(os.path.join(d, "b.obj"), "w") as f:
    f.write("".join("v %d %d %d\n" % v for v in V) + "".join("f %d %d %d\n" % tuple(i + 1 for i in t) for t in T))
for n in ("b.stl", "b.obj"):
    p = scene.add(os.path.join(d, n)); ok("匯入 " + n, len(p.tris) == 12 and p.size == [20, 30, 10])
p.pos = [.1, .2, 0]; scene.save(); scene.load(); ok("模型位置記得住", len(scene.parts) == 2 and scene.parts[1].pos == [.1, .2, 0])
err("STEP 說明怎麼轉", lambda: scene.add("x.step"), ValueError, "STL"); scene.parts.clear()
try:
    from rm501 import charuco
except ImportError:
    print("略過鏡頭校正測試 (沒有 opencv-python)")
else:
    cam = charuco.FakeCamera("out", 1); cal = charuco.Calibrator("out", (cam.w, cam.h))
    for n in range(16):
        cam.n, cam.t0 = -1, time.monotonic() - n * 1.2 - .1; cam.step(); v = cal.look(cam.frame)
        if cal.why_not(v) is None: cal.add(v)
    cal.solve(); ok("校正焦距誤差 < 0.5%", abs(cal.K[0, 0] / cam.K[0, 0] - 1) < .005 and cal.result["error_px"] < .3, cal.result["error_px"])
# --- 鏡頭座標轉換：模擬的相機位置故意和 config.py 不同，要算得回來 ---
try:
    import numpy as np
    from rm501 import handeye as HE
except ImportError:
    print("略過鏡頭座標測試 (沒有 opencv-python)")
else:
    from math import atan2, cos, degrees, radians, sin
    from rm501 import camview
    q = [12, -20, -60, -70, 25]; T = HE.hand(q) @ HE.nominal("hand"); p = camview.pose("hand", q, (0, 0))
    ok("手腕座標和 3D 圖一致", np.abs(T[:3] - np.column_stack([p[1], p[2], p[3], p[0]])).max() < 1e-9)
    room = HE.Room(); see = lambda role, q: HE.Q.find(room.view(role, q)); todo = HE.poses(HE.nominal("hand"), room.B(), room.size, C.HOME_POSE)
    shots = [HE.Shot(s, a, room.cams["hand"]) for a in todo for s in [see("hand", a)] if s and len(s.ids) >= HE.Q.MIN]; outs = [HE.Shot(see("out", q), q, room.cams["out"])]
    cal = HE.solve(shots, outs); gap = lambda a, b: np.linalg.norm((np.array(a) - b)[:3, 3]) * 1000
    ok("自動拍的姿勢都看得到校正板", len(shots) == len(todo) == 14, len(shots))
    ok("  算出兩台相機的位置", gap(cal["hand"], room.true["hand"]) < .2 and gap(cal["out"], room.true["out"]) < .5, (cal["error_mm"], cal["out_error_mm"]))
    rng = np.random.default_rng(0); rough = HE.solve([HE.Shot(see("hand", a), [v + rng.normal(0, .1) for v in a], room.cams["hand"]) for a in todo], outs)
    ok("  手臂角度有 0.1 度誤差", gap(rough["hand"], room.true["hand"]) < 5 and gap(rough["board"], room.B()) < 5, rough["error_mm"])
    room.show = "none"; empty = room.view("out", q); room.show = "cubes"; want = room.cubes[0]
    t = HE.things(room.view("out", q), HE.camera(cal, "out", q), room.cams["out"], cal, .024, empty)
    ok("外面鏡頭找到方塊 (被切到的不算)", sorted(v.color for v in t) == ["紅", "綠"], [(v.color, v.x, v.y) for v in t]); t = [v for v in t if v.color == "紅"]
    ok("  紅色方塊的位置", len(t) == 1 and max(abs(t[0].x - want[0]), abs(t[0].y - want[1])) < .001 and abs(t[0].size[0] - 24) < 1, t and (t[0].x, t[0].y, t[0].size))
    room.take(t[0].x, t[0].y); left = HE.things(room.view("out", q), HE.camera(cal, "out", q), room.cams["out"], cal, .024, empty); room.fill(); ok("  夾走後剩綠色", [v.color for v in left] == ["綠"])
    a = HE.look(np.array(cal["hand"]), t[0].x, t[0].y, t[0].z - .012, C.HOME_POSE)
    g = HE.things(room.view("hand", a), HE.camera(cal, "hand", a), room.cams["hand"], cal, .024)
    g = [v for v in g if v.color == "紅"]
    ok("手臂鏡頭斜著看也量得準", g and max(abs(g[0].x - want[0]), abs(g[0].y - want[1])) < .001 and abs(g[0].angle - want[2]) < 1, g and (g[0].x, g[0].y, g[0].angle))
    from rm501 import grasp as GR
    def block(x, y, w, d, turn, h=.024):
        n = radians(turn); p = np.array([(x + a * cos(n) - b * sin(n), y + a * sin(n) + b * cos(n)) for a, b in ((-w, -d), (w, -d), (w, d), (-w, d))])
        return HE.Thing(p, np.column_stack([p, [h] * 4]), np.column_stack([p, [0] * 4]), h)
    v = GR.grasps(block(.40, .05, .012, .012, 25), [], C.HOME_POSE); f = HE.hand(v[0].q)[:3, 0]; n = radians(25)
    ok("夾法：手指和方塊的邊平行、一樣高", min(abs(f[:2] @ np.array(a)) for a in ((cos(n), sin(n)), (-sin(n), cos(n)))) < .1 and abs(f[2]) < .36 and max(abs(a - b) for a, b in zip(fk(v[0].q), (.40, .05, v[0].z))) < .003, (v[0].roll, v[0].pitch, v[0].score))
    ok("  分數高的在前面，每種都不一樣", len(v) > 1 and [a.score for a in v] == sorted((a.score for a in v), reverse=True) and len({(a.turn, a.x) for a in v}) == len(v), [round(a.score) for a in v])
    ok("  先停在後面再直直伸過去", all(a.pre and fk(a.pre)[2] > a.z + .02 and abs(fk(a.pre)[3] - a.pitch) < .01 for a in v))
    v = GR.grasps(block(.38, 0, .025, .010, 0), [], C.HOME_POSE)[0]; ok("  長條夾短邊、靠近中間", abs(v.width - 20) < 1.5 and abs(v.turn - 90) < 1 and abs(v.x - .38) < .006, (v.width, v.turn, v.x))
    wall = [block(.38, s * .022, .030, .004, 0) for s in (-1, 1)]; v = GR.grasps(block(.38, 0, .012, .012, 0), wall, C.HOME_POSE)[0]
    ok("  兩邊有東西就換方向夾", min(v.turn, 180 - v.turn) < 20, v.turn)
    err("  太寬夾不下", lambda: GR.grasps(block(.38, 0, .030, .030, 0), [], C.HOME_POSE), Unreachable, "只能張開"); err("  四周都有東西", lambda: GR.grasps(block(.38, 0, .012, .012, 0), wall + [block(.38 + s * .022, 0, .004, .030, 0) for s in (-1, 1)], C.HOME_POSE), Unreachable, "太近")
    t, box = block(.40, 0, .012, .012, 0), block(.30, .12, .030, .012, 0, .06); g = GR.grasps(t, [box], C.HOME_POSE)[0]
    w = GR.journey([30, -25, -65, -88, 0], g, t, [box]); ok("自動路徑：到物體前面", max(abs(a - b) for a, b in zip(w[-1], g.pre)) < 1e-9, len(w))
    low = [30, -62, -48, -60, 0]; tall = [block(.36, .10, .012, .012, 0, .05)]; w2 = GR.journey(low, GR.grasps(t, [], low)[0], t, tall)
    ok("  中間有高的東西會先抬高", len(w2) > 1 and len(GR.journey(low, GR.grasps(t, [], low)[0], t)) == 1, [[round(a) for a in q] for q in w2])
    from rm501 import places as PL, tags as TG
    b = PL.block(.45, -.05, 24, 20, 30, .024); b.color = "紅"; v = GR.grasps(b, [], C.HOME_POSE)[0]; spot = (.38, .22); put = []
    for i in range(3):
        d = GR.place(b, v, spot, put, [(.33, .33)]); way = GR.journey(v.pre, d, None, put, None, GR.hang(b, v))
        M = HE.hand(d.q) @ np.linalg.inv(HE.hand(v.q)); at = np.column_stack([b.low, [1] * 4]) @ M[:3].T        # 夾爪帶著方塊走，實際會到哪裡
        ok("放置：第 %d 個放平、位置和算的一樣" % (i + 1), np.ptp(at[:, 2]) < 1e-4 and abs(at[0, 2] - GR.GAP) < 1e-4 and np.abs(at[:, :2] - d.thing.low[:, :2]).max() < 1e-3 and way, at.tolist()); put.append(d.thing)
    b2 = PL.block(.484, .047, 24, 24, 25, .024); far = GR.grasps(b2, [], C.HOME_POSE)[0]; near = GR.grasps(b2, [], C.HOME_POSE, fits=GR.reaches(b2, (.38, .20)))[0]; d = GR.place(b2, near, (.38, .20))
    err("  這種夾法搆不到放置點就不放，不會換地方", lambda: GR.place(b2, far, (.30, .20)), Unreachable, "放不到"); err("    太近的地方所有夾法都不行", lambda: GR.grasps(b2, [], C.HOME_POSE, fits=GR.reaches(b2, (.30, .20))), Unreachable); ok("    換一種搆得到的夾法", np.hypot(d.thing.x - .38, d.thing.y - .20) < 1e-5, (far.pitch, near.pitch))
    ok("  第一個在放置點上，其他往旁邊排開", np.hypot(put[0].x - .38, put[0].y - .22) < 1e-5 and min(np.hypot(m.x - n.x, m.y - n.y) for m in put for n in put if m is not n) > .05, [(p.x, p.y) for p in put])
    ok("  不會佔到別的顏色的位置", min(np.hypot(p.x - .33, p.y - .33) for p in put) > .05)
    err("  放滿了會說", lambda: [put.append(GR.place(b, v, spot, put).thing) for _ in range(12)], Unreachable, "放滿"); err("  太遠放不到", lambda: GR.place(b, v, (.70, 0)), Unreachable, "放不到")
    fp = os.path.join(tempfile.mkdtemp(), "calib", "places.json"); s1 = PL.Places(fp); s1.set({"紅": (.38, .22), "藍": (.33, .33)}); s1.add("紅", put[0]); s2 = PL.Places(fp)
    ok("  放置點存檔再讀回來", s2.spot == s1.spot and s2.has(put[0]) and abs(s2.put["紅"][0].size[0] - 24) < .1, s2.spot); s2.clear("紅"); ok("  收走了", not PL.Places(fp).all())
    err("  兩個放置點太近", lambda: s1.set({"紅": (.38, .22), "藍": (.38, .24)}), ValueError, "太近"); err("  放置點太遠", lambda: s1.set({"紅": (.9, 0)}), ValueError, "放不到"); ok("  不行就維持原本的", s1.spot["藍"] == (.33, .33))
    sw = TG.sweeps(room.cams["hand"], cal); sp = sorted(TG._span(a, room.cams["hand"], cal) for a in sw)
    ok("標籤：掃描範圍沒有空隙", sp[0][0] <= TG.REACH[0] and sp[-1][1] >= .5 and all(m[1] >= n[0] for m, n in zip(sp, sp[1:])), sp)
    a = HE.look(np.array(cal["hand"]), .384, .215, 0, C.HOME_POSE); f = [TG.find(room.view("hand", a), HE.camera(cal, "hand", a), room.cams["hand"], cal, k) for k in (False, True)]
    ok("  讀得到編號和位置", all(list(k) == ["紅"] and np.hypot(k["紅"][0] - .38, k["紅"][1] - .22) < .001 for k in f), f); ok("  每個編號一種顏色", len({TG.color(k) for k in C.TAGS}) == len(C.TAGS) == 10 and TG.color(33) is None and TG.number("藍") == 2)
    ok("  看得出顏色", [HE.color_name(HE.cv2.cvtColor(np.uint8([[c]]), HE.cv2.COLOR_RGB2LAB)[0, 0]) for c in ((200, 40, 30), (30, 110, 60), (35, 60, 170), (215, 200, 40), (20, 20, 20), (240, 240, 240))] == ["紅", "綠", "藍", "黃", "黑", "白"])
    e = HE.Tracker(block(.40, 0, .012, .012, 0), 0.0); rng = np.random.default_rng(1)
    for i in range(1, 31):          # 兩個一樣的方塊，一個每秒 60 mm 往 Y 走，另一個停在旁邊
        s = i / 30; e.feed([block(.40 + rng.normal(0, 1e-4), .06 * s, .012, .012, 0), block(.43, .03, .012, .012, 0)][::1 if i % 2 else -1], s)
    ok("追蹤：認得同一個，速度也對", abs(e.thing.y - .06) < .001 and abs(e.speed()[1] - .06) < .003 and abs(e.at(1.1)[1] - .066) < .001, (e.thing.y, e.speed().tolist()))
    ok("  不見了不會認成別的", e.feed([block(.43, .0, .012, .012, 0)], 1.03) is None and e.lost == 1)
    err("  太遠看不到", lambda: HE.look(HE.nominal("hand"), 1.2, 0, 0, C.HOME_POSE), Unreachable, "看不到")
    err("照片太少", lambda: HE.solve(shots[:5], outs), ValueError, "至少"); err("姿勢都一樣", lambda: HE.solve(shots[:1] * 9, outs), ValueError, "太少")
    HE.FILE = os.path.join(tempfile.mkdtemp(), "h.json"); HE.Q.FOLDER = os.path.dirname(HE.FILE); ok("沒有檔案", HE.load() is None and HE.lens("hand") is None)
    HE.save(cal); ok("存檔再讀回來", HE.load() == cal)
# --- 感測器測試的判斷 ---
from rm501.core import deg_to_counts
from rm501.sensors import Recorder
def sense(moves, hit, step=.1):
    """moves = 依序推到的姿勢，hit(角度, 編碼器) = 5 個感測器的狀態。"""
    rec, q, t = Recorder(), list(C.HOME_POSE), 0.0
    for m in moves:
        n = max(1, int(max(abs(a - b) for a, b in zip(m, q)) / step)); q0 = q
        for j in range(1, n + 1):
            q = [a + (b - a) * j / n for a, b in zip(q0, m)]; e = [round(v) for v in deg_to_counts(q)]
            t += .01; rec.add(t, e, hit(q, e))
    return rec
H0 = C.HOME_POSE
def pose(i, v, **k): return [v if j == i else k.get("a%d" % (j + 1), H0[j]) for j in range(5)]
sw = lambda q, e: [q[0] > 40, False, True, q[3] > -20, False]
rec = sense([pose(0, v) for v in (45, 30) * 3] + [pose(1, -30), H0], sw)
k, _, n, g = rec.judge(0); ok("感測器：穩定的極限開關", k == "good" and len(g) == 1 and abs(g[0][1][0] - 40) < .2 and len(g[0][1]) == 3, (k, g))
ok("感測器：沒觸發、一直 True、沒推動", [rec.judge(i)[0] for i in (1, 2, 4)] == ["never", "always", "still"])
ok("感測器：次數不夠", sense([pose(0, 45)], sw).judge(0)[0] == "few")
ok("感測器：推太快", sense([pose(0, v) for v in (45, 30) * 3], sw, 1.3).judge(0)[0] == "fast")
ok("感測器：每圈一次的訊號", sense([pose(0, 50), pose(0, 0)] * 3, lambda q, e: [e[0] % 1600 < 100] + [False] * 4).judge(0)[0] == "many")
w = [pose(3, v, a5=r) for r in (0, 30, -40) for v in (-60, -10, -60)]
rec = sense(w, sw); k, _, n, g = rec.judge(3); ok("感測器：差動機構找出是 A4", (k, n) == ("good", "A4") and abs(g[0][1][0] + 20) < .2, (k, n, g))
rec = Recorder(); [rec.add(t, [c, 0, 0, 0, 0], [s] + [False] * 4) for t, c, s in ((0, 0, 0), (.01, 40, 1), (.02, 42, 0), (.03, 44, 1))]
ok("感測器：接點彈跳只算一次", rec.bounces[0] == 1 and sum(len(v) for _, v in rec.groups(0, "A1")) == 1)
# --- 自動校正原點 ---
from rm501 import homing
import tempfile
from rm501.core import counts_to_deg
_h = homing.FAST, homing.SLOW, C.VMAX, C.AMAX
homing.FAST, homing.SLOW, C.VMAX, C.AMAX = 8.0, 3.0, [18.0] * 5, [80.0] * 5
_demo = homing.DEMO
homing.DEMO = dict(_demo, **{"1": dict(_demo["1"], angle=30.0, pose=[30, 0, 0, -90, 0]), "5": dict(_demo["5"], angle=30.0, pose=[0, 0, 0, -90, 30])})   # 近一點，測試比較快
def cal(skew, table=homing.DEMO, change=None):
    """手臂實際偏 skew 度時自動校正，回傳 (sim, robot, 修正結果, 實際角度的誤差)。"""
    s, r = new(); homing.practice(s, skew); r.zero(); r.enable()
    if change: change(s, r)
    try:
        res = homing.Homing(r, table, real=False).run()
    except Exception as e:
        res = e
    from rm501.core import counts_to_deg
    with r._lock: true = counts_to_deg([a + b for a, b in zip(s.pos, s.org)])
    return s, r, res, max(abs(a - b) for a, b in zip(true, r.fb))
s, r, res, e = cal([5, -4, 3, -5, 6])
ok("自動校正：五軸偏掉都修回來", isinstance(res, list) and len(res) == 5 and e < .3, (res, e))
ok("  結束在原點、馬達還開著、設定有還原", r.enabled and max(abs(a - b) for a, b in zip(r.fb, C.HOME_POSE)) < .5 and r.core.loose == 0 and r.fixed is None and not any(x.read() for x in r.hw.remove))
r.move_joints([10, -40, -50, -30, 15]); ok("  校正後正常移動", abs(r.fb[1] + 40) < .5)
r.disable(); r.zero(); ok("  重新歸零會清掉修正", r.hw.offset == [0] * 5 and abs(r.fb[0]) < .1); r.close()
A1 = {"1": homing.DEMO["1"]}
_f, homing.FILE = homing.FILE, os.path.join(tempfile.mkdtemp(), "homing.json")
s, r = new(); homing.practice(s, [0.0] * 5); r.zero(); r.enable(); near1 = {"1": dict(homing.DEMO["1"], angle=26.0, pose=[26, 0, 0, -90, 0], rough=True)}
homing.Homing(r, near1, real=False).run(learn=True); k = homing.load()["1"]
ok("手臂自己碰感測器記住位置，原點不變", abs(k["angle"] - 30) < .2 and "rough" not in k and r.hw.offset == [0] * 5 and abs(k["pose"][0] - 30) < .2, k); r.close(); homing.FILE = _f
homing.FILE = os.path.join(tempfile.mkdtemp(), "homing.json"); s, r = new(); homing.practice(s, [0.0] * 5)
for i in (3, 4): s.switch[i] = lambda e, i=i: counts_to_deg(e)[3] < -96 - (i - 3) * .4       # 真機：手腕兩個開關裝在同一處，在原點下方
r.zero(); r.enable(); wr = {k: dict(coord="A4", dir=-1, angle=-91.0, pose=[0, 0, 0, -91, 0], rough=True) for k in "45"}; homing.Homing(r, wr, real=False).run(learn=True); k = homing.load()
ok("手腕：兩個開關各自碰、各自記住", abs(k["4"]["angle"] + 96) < .3 and abs(k["5"]["angle"] + 96.4) < .3 and abs(r.fb[3] + 90) < .5 and r.enabled and not any(x.read() for x in r.hw.remove), k); r.close()
os.remove(homing.FILE); s, r = new(); homing.practice(s, [0.0] * 5); s.switch[3], s.switch[4] = (lambda e: counts_to_deg(e)[3] < -93), None; r.zero(); r.enable(); low = [0]
_w = r.hw.write; r.hw.write = lambda p: (_w(p), low.__setitem__(0, min(low[0], r.fb[3])))
for k in wr.values(): k.update(rough=True, angle=-91.0)
try: homing.Homing(r, wr, real=False).run(learn=True); e = None
except homing.HomingError as x: e = x
k = homing.load(); ok("手腕：另一個開關沒訊號，超過 3 度就停，已量到的有存", e and "感測器 5" in str(e) and list(k) == ["4"] and -97.5 < low[0] < -95, (e, low)); r.close(); homing.FILE = _f
def wrist4(c, at=12.0, up=1.0, half=9.5):
    """真機量到的樣子：A5 在 at 度附近時，4 號開關在 A4 約 -93.3 度觸發，其他角度手腕頂到底也碰不到。"""
    q = counts_to_deg(c); return abs(q[4] - at) < half and q[3] < -94.3 + up
W5 = {"5": dict(coord="A4", dir=-1, angle=-93.64, pose=[0, 0, 0, -93.64, 0])}
def roll(skew=(0,) * 5, **kw):
    """讓手臂自己找 A5。回傳 (存檔的資料, 有沒有回到原點且馬達開著)。"""
    homing.FILE = os.path.join(tempfile.mkdtemp(), "homing.json"); s, r = new(); homing.practice(s, list(skew)); t = dict({k: dict(v) for k, v in W5.items()}, A5=dict(coord="A5", dir=1, angle=0.0, pose=[0, 0, 0, -90, 0], rough=True))
    s.switch[3], s.switch[4] = (lambda e: wrist4(e, **kw)), (lambda e: counts_to_deg(e)[3] < -93.64)
    homing.save(t); r.zero(); r.enable(); homing.Homing(r, t, real=False).run(learn=True); back = r.enabled and max(abs(a - b) for a, b in zip(r.fb, C.HOME_POSE)) < .5 and not any(x.read() for x in r.hw.remove); r.close()
    return homing.load(), back, t
_v, homing.ROLL_SPEED = homing.ROLL_SPEED, 14.0
k5, back, _ = roll((0, 0, 0, .3, 0)); ok("A5：轉到 4 號開關觸發的地方找到", back and not any("rough" in v for v in k5.values()) and abs(k5["A5"]["angle"] - 12) < .7, k5["A5"])
s, r, res, e = cal([0, 0, 0, 2, 5], k5, lambda s, r: s.switch.__setitem__(slice(3, 5), [wrist4, lambda c: counts_to_deg(c)[3] < -93.64])); ok("  之後 A5 會自動校正", isinstance(res, list) and e < .6, (res, e)); r.close()
k, back, t = roll(up=0); ok("A5 沒有影響開關時會說明並回原點", back and "A5" not in k and "A5" in homing.missing(t), k)
def fails(**kw):
    """找 A5 時中止的原因，以及 A5 有沒有還留在檔案裡等下次再找。"""
    try: roll(**kw); return "", False
    except homing.HomingError as x: return str(x), homing.load()["A5"].get("rough")
m, left = fails(skew=(0, 0, 0, 3, 0)); ok("A5：歸零時手腕沒對準會中止，不會記錯", "重新對準" in m and left, m)
m, left = fails(half=18); ok("A5：觸發範圍太寬會中止，不會當成沒有開關", "不清楚" in m and left, m)
homing.ROLL_SPEED, homing.FILE = _v, _f
s, r = new(); r.zero(); r.enable(); R = s.registers["encoder position 5"]; _rd = R.read; n5 = [0]
def dead():
    n5[0] += 1; return n5[0] // 2 % 2
R.read = dead
try: r.move_joints([0, 0, 0, -60, 0]); e = None
except Exception as x: e = x
ok("5 號編碼器斷訊會立刻斷電", e and "斷訊" in str(e) and not r.enabled and abs(s.pos[4]) < 800, (e, s.pos[4])); R.read = _rd; r.close()
def pause(stop, lead):
    """手腕反轉：命令以 320 counts/秒往回走，計數停在格線上來回跳，命令領先 stop counts 後才動。lead = 反轉前落後多少。"""
    d = Dropout()
    for j in range(200):
        c = -6.4 * j; e = lead * -1 + j % 2 if c > -lead - stop else c + stop
        if d.add(j * .02, [0, 0, 0, 0, e], [0, 0, 0, 0, c]): return j * .02
from rm501.robot import Dropout
ok("手腕反轉時摩擦讓編碼器停一下，不算斷訊", pause(80, 120) is None, pause(80, 120))
ok("一直沒動就是斷訊，領先夠多後 0.4 秒內抓到", pause(1e9, 0) and pause(1e9, 0) < .5, pause(1e9, 0))
def dead(s, r): s.switch[0] = lambda c: False
s, r, res, e = cal([0] * 5, A1, dead); ok("自動校正：感測器沒訊號會停", "沒有碰到" in str(res) and not r.go and r.fixed is None, res); r.close()
def held(s, r): s.switch[0] = lambda c: True
s, r, res, e = cal([0] * 5, A1, held); ok("自動校正：感測器一直觸發會停", "不該觸發" in str(res), res); r.close()
def noisy(s, r):
    k = [0, False]
    def f(c):
        on = counts_to_deg(c)[0] > 30 + 3 * k[0]; k[0] += k[1] and not on; k[1] = on
        return on
    s.switch[0] = f
s, r, res, e = cal([0] * 5, A1, noisy); ok("自動校正：觸發位置飄掉會停", "不一樣" in str(res), res); r.close()
s, r, res, e = cal([0] * 5, A1, lambda s, r: threading.Timer(.6, r.disable).start()); ok("自動校正：急停會中止", isinstance(res, Exception) and not any(out(s)), res); r.close()
s, r, res, e = cal([0] * 5, A1, lambda s, r: s.stuck.__setitem__(0, True)); ok("自動校正：卡住會斷電", "跟不上" in str(res) and not any(out(s)), res); r.close()
M = {"4": dict(coord="M4", dir=1, angle=30.0, pose=[0, 0, 0, -40, 20]), "5": dict(coord="M5", dir=1, angle=40.0, pose=[0, 0, 0, -40, -20])}
def motors(s, r):
    for i, k in ((3, "4"), (4, "5")): s.switch[i] = lambda c, i=i, a=M[k]["angle"]: c[i] / 213.33 > a
s, r, res, e = cal([0, 0, 0, 4, -5], M, motors); ok("自動校正：感測器裝在差動的馬達上", isinstance(res, list) and e < .3, (res, e)); r.close()
REAL5 = {"1": homing.DEMO["1"], "5": W5["5"], "A5": k5["A5"]}
def whole(skew, table=REAL5, jam=(), stop=None, find=True, dead=False, start=None):
    """整套校正 (手腕自己找、連線卡住接著做)。jam = 依序在碰到哪個開關時連線卡住 (-1 = 每次都卡)。回傳 (結果, 誤差, 說過的話, robot)。"""
    s, r = new(); homing.practice(s, list(skew)); said, todo = [], list(jam)
    s.switch[3], s.switch[4] = wrist4, (lambda c: not dead and counts_to_deg(c)[3] < -93.64)
    r.zero()
    if start:
        with s.lock: s.pos[:] = [float(v) for v in deg_to_counts(start)]
        time.sleep(.1)
    r.enable(); rd, was, now = r.hw.read, r._touched, []
    def touched(enc):
        was(enc)
        if todo and todo[0] in (-1, r.by):
            if todo[0] >= 0: todo.pop(0)
            now.append(1)
    def read():
        if now: now.clear(); time.sleep(.3)
        return rd()
    r.hw.read, r._touched = read, touched
    try: res = homing.calibrate(r, table, lambda: bool(stop and stop(said)), said.append, False, find)
    except Exception as x: res = x
    with r._lock: true = counts_to_deg([a + b for a, b in zip(s.pos, s.org)])
    return res, max(abs(a - b) for a, b in zip(true, r.fb)), said, r
_r, homing.REST = homing.REST, 1
ok("手腕開關在原點旁邊才自己找", homing.wrist(REAL5) == "5" and homing.wrist(homing.DEMO) is None and homing.wrist({"5": dict(W5["5"], rough=True)}) is None)
for v, t in ((20, "太高 20 度"), (-4.2, "垂下來壓著開關")):
    res, e, said, r = whole((2, 0, 0, v, 3)); ok("手腕%s：自己找到並校正" % t, isinstance(res, list) and e < .6 and abs(dict(res)["A4"] - v) < .3 and [n for n, _ in res] == ["A1", "A4", "A5"], (res, e))
    ok("  結束在原點、設定有還原", r.enabled and max(abs(a - b) for a, b in zip(r.fb, C.HOME_POSE)) < .5 and r.core.loose == 0 and not any(x.read() for x in r.hw.remove)); r.close()
res, e, said, r = whole((0, 0, 0, 20, 0), find=False); ok("沒有要找手腕時，差超過 10 度會停", "10" in str(res) and isinstance(res, homing.HomingError), res); r.close()
res, e, said, r = whole((0, 0, 0, 0, -8), dead=True); ok("手腕開關沒訊號：找 30 度就停", "沒有碰到" in str(res) and not r.go, res); r.close()
res, e, said, r = whole((3, 0, 0, 2, 3), jam=(0, 4)); n = sum("連線卡住" in t for t in said); ok("連線卡住兩次：斷電後自己接著做完", isinstance(res, list) and n == 2 and e < .6 and abs(dict(res)["A1"] - 3) < .3, (res, e, n)); r.close()
res, e, said, r = whole((3, 0, 0, 2, 3), jam=(-1,)); n = sum("連線卡住" in t for t in said); ok("一直卡住：接 3 次就停，馬達斷電", isinstance(res, homing.HomingError) and n == 3 and r.jam and not r.enabled, (res, n)); r.close()
res, e, said, r = whole((3, 0, 0, 2, 3), jam=(0,), stop=lambda t: any("連線卡住" in x for x in t)); ok("倒數時按停止：馬達不會再開", "已停止" in str(res) and not r.enabled and not any(out(r.hw.s)), res); r.close()
res, e, said, r = whole((1, 0, 0, 1, 3), start=[40, 0, 0, -92, 0]); ok("從半路接著校正：自己回原點，不會把半路當原點", isinstance(res, list) and e < .6, (res, e)); r.close()
homing.REST = _r
ok("自動校正：找出沒資料的軸", homing.missing({"2": homing.DEMO["2"], "4": M["4"]}) == ["A1", "A3", "A4", "A5"] and not homing.missing(homing.DEMO))
homing.FAST, homing.SLOW, C.VMAX, C.AMAX = _h; homing.DEMO = _demo
rec = sense(w, sw); k = rec.entry(3); ok("感測器資料可以給自動校正用", k["coord"] == "A4" and k["dir"] == 1 and abs(k["angle"] + 20) < .2, k)
rec = sense([pose(3, v) for v in (-60, -10) * 3], sw); ok("A5 沒轉過就分不出來", rec.entry(3) == "?", rec.entry(3))
def wrist(m4, m5=0): return [H0[0], H0[1], H0[2], H0[3] - m4 + m5, -m4 - m5]     # 4、5 號馬達各轉幾度
rec = sense([wrist(0, 18)] + [wrist(m, 18) for m in (30, -10) * 3], lambda q, e: [False] * 4 + [e[3] / 213.33 > 20])
ok("沒動的 5 號馬達不會被當成穩定 (真機遇過)", rec.judge(4)[2] in ("A4", "A5") and rec.entry(4) == "?", (rec.judge(4)[2:], rec.entry(4)))
_f, homing.FILE = homing.FILE, os.path.join(d, "homing.json"); homing.save({"4": k}); homing.save(A1); ok("資料存檔會合併", set(homing.load()) == {"1", "4"})
open(homing.FILE, "w").write("{}x"); err("壞掉的檔案", homing.load, homing.HomingError, "讀不懂"); homing.FILE = _f
# --- 任務：匯入別的程式 ---
import tempfile
from rm501 import task as K, path as TP
_kf, K.FOLDER = K.FOLDER, os.path.join(tempfile.mkdtemp(), "tasks"); out_dir = tempfile.mkdtemp(); halt, said = threading.Event(), []
def put_task(name, text):
    p = os.path.join(out_dir, name); open(p, "w", encoding="utf-8").write(text); return p
def go_task(p, r):
    halt.clear(); said.clear(); K.start(K.Task(p), K.Arm(r, halt, said.append, scale=lambda k: said.append(k)))
f = K.bring(put_task("a.py", '"""說明"""\nNAME = "甲"\nimport helper_x\ndef run(arm):\n    print("hi", helper_x.V)\n    arm.speed(50)\n    arm.joints(10, -10, -20, -80, 0)\n    arm.close()\n    print(*["%.0f" % v for v in arm.angles])\n'))
open(os.path.join(K.FOLDER, "_skip.py"), "w").write("x = 1\n"); open(os.path.join(K.FOLDER, "helper_x.py"), "w").write("V = 7\n")
ok("任務：匯入後列得出名稱和說明", [(t.name, t.note) for t in K.listing() if not t.bad] == [("甲", "說明")] and len(K.listing()) == 2, [(t.name, t.bad) for t in K.listing()])
err("  同名要先問", lambda: K.bring(put_task("a.py", "def run(arm):\n    arm.home()\n")), FileExistsError); K.bring(os.path.join(out_dir, "a.py"), True); ok("  舊的有留著", "helper_x" in open(f + ".bak", encoding="utf-8").read()); os.replace(f + ".bak", f)
err("  沒有 run(arm) 不能匯入", lambda: K.bring(put_task("b.py", "def go():\n    pass\n")), ValueError, "run(arm)"); err("  寫錯會說第幾行", lambda: K.bring(put_task("c.py", "x = 1\ndef run(arm)\n")), ValueError, "第 2 行"); err("  別種檔案", lambda: K.bring(put_task("d.exe", "")), ValueError, ".py")
r = Robot(simulate=True); r.zero(); r.enable(); go_task(f, r)
ok("  執行、呼叫同資料夾的檔案、print 顯示在面板", said == ["hi 7", .5, "10 -10 -20 -80 0"] and r.grip is True, said)
open(os.path.join(K.FOLDER, "helper_x.py"), "w").write("V = 12345\n"); go_task(f, r); ok("  同資料夾的檔案改了也會用新的", said[0] == "hi 12345", said)
err("  出錯會說第幾行", lambda: go_task(put_task("e.py", "def run(arm):\n    x = 900\n    arm.move(x, 0, 0)\n"), r), RuntimeError, "第 3 行"); err("  用按鈕建的說第幾步", lambda: go_task(put_task("e2.py", "def run(arm):\n    arm.home()\n    arm.move(900, 0, 0)\n"), r), RuntimeError, "第 2 步")
w = put_task("w.py", "def run(arm):\n    while True:\n        try: arm.wait(60)\n        except Exception: pass\n"); threading.Timer(.5, halt.set).start(); t0 = time.time(); err("  中止時任務自己攔不住", lambda: go_task(w, r), RuntimeError, "已停止"); ok("    馬上停", time.time() - t0 < 1.5 and r.enabled, time.time() - t0)
w = put_task("m.py", "def run(arm):\n    arm.joints(60, 0, 0, -90, 0)\n    arm.joints(0, 0, 0, -90, 0)\n"); threading.Timer(.8, lambda: (halt.set(), r.stop())).start(); err("  移動中也能中止", lambda: go_task(w, r), RuntimeError, "已停止"); ok("    沒有走完", r.fb[0] < 55, r.fb[0])
p = put_task("t.txt", "PTP A1 5, A2 -10, A3 -20, A4 -80, A5 0\nGRIP FALSE\n"); halt.clear(); P.run(r, P.load(p), halt); ok("  路徑程式也能當任務", abs(r.fb[0] - 5) < .3 and r.grip is False and not K.Task(p).bad and not K.Task(p).py, r.fb)
g = K.new("左/右 1", path=True); ok("  新的路徑程式，檔名不能用的字會換掉", os.path.basename(g) == "左_右 1.txt" and P.load(g) == "HOME\n" and os.path.basename(K.new(path=True)) == "path_1.txt", g); err("    同名會擋", lambda: K.new("左/右 1", path=True), ValueError, "已經有叫"); err("    空的名稱會擋", lambda: K.new("..", path=True), ValueError, "不能用")
g = K.rename(K.Task(g), "新的"); ok("    改名", K.Task(g).name == "新的" and not os.path.exists(os.path.join(K.FOLDER, "左_右 1.txt"))); err("    改成已經有的會擋", lambda: K.rename(K.Task(g), "path_1"), ValueError, "已經有叫"); os.remove(g); os.remove(os.path.join(K.FOLDER, "path_1.txt"))
g = K.bring(put_task("old.json", '{"steps":[{"type":"wait","sec":1}]}')); ok("    舊的 .json 匯入會變成文字", os.path.basename(g) == "old.txt" and P.load(g) == "WAIT 1\n", P.load(g)); os.remove(g); open(os.path.join(out_dir, "big5.txt"), "wb").write("; 中文".encode("big5")); err("    編碼不對會說", lambda: K.bring(os.path.join(out_dir, "big5.txt")), ValueError, "UTF-8")
_ex = K.Task(os.path.join(_kf, "example_program.txt")); ok("    附的路徑程式檢查得過", not _ex.bad and len(P.check(P.load(_ex.file), C.HOME_POSE)) > 10)
try: import cv2 as _cv
except ImportError: pass
else:
    m = K.Arm(r, halt, said.append).item(450, -10, (30, 20), 20, 24, "紅"); ok("  自己的辨識結果可以拿去夾", abs(m.x - 450) < .01 and abs(m.size[0] - 30) < .1 and abs(m.angle - 20) < .1 and m.color == "紅" and abs(m.thing.h - .024) < 1e-9, (m.x, m.size, m.angle))
    err("  大小不對會說", lambda: K.Arm(r, halt, said.append).item(450, 0, (0, 20)), ValueError, "大於 0")
from rm501 import matlab as ML
g = K.bring(put_task("find_x.m", "% 說明\nfunction p = find_x(img)\n  m = img(:,:,1) > 150;\n  s = regionprops(m, 'Centroid'); p = cat(1, s.Centroid);\nend\n")); ok("  匯入 .m 會多一個呼叫它的任務", os.path.basename(g) == "find_x_m.py" and not K.Task(g).bad and 'arm.matlab("find_x.m"' in open(g, encoding="utf-8").read(), g)
open(g, "a", encoding="utf-8").write("# 我改過\n"); K.bring(os.path.join(out_dir, "find_x.m"), True); ok("    再匯入一次不會蓋掉改過的任務", "我改過" in open(g, encoding="utf-8").read())
err("  .m 不是 function 會說怎麼改", lambda: K.bring(put_task("s1.m", "x = 1;\n")), ValueError, "function p = s1(img)"); err("    輸入不對", lambda: K.bring(put_task("s2.m", "function p = s2(a, b)\nend\n")), ValueError, "一個輸入"); err("    檔名不對", lambda: K.bring(put_task("找.m", "function p = a(b)\nend\n")), ValueError, "檔名")
ok("  新舊 MATLAB 的開法", ML.command("matlab", "C:\\R2023b\\bin\\matlab.exe")[1:] == ["-batch", "go"] and "-r" in ML.command("matlab", "C:\\R2016a\\bin\\matlab.exe"))
try: import cv2, numpy as np; ML.program()
except (ImportError, RuntimeError): print("SKIP 沒有 MATLAB 或 Octave，不測執行 .m")
else:
    _im = np.zeros((492, 658, 3), np.uint8) + 60; _im[100:140, 200:260] = 220, 30, 30; _im[300:340, 400:440] = 220, 30, 30; _go = lambda n, t: ML.call(put_task(n, t), _im)
    v, m = ML.call(os.path.join(K.FOLDER, "find_x.m"), _im); ok("  .m 算出的位置從 0 開始數", m is None and np.allclose(v, [[229.5, 119.5], [419.5, 319.5]]), v)
    v, m = _go("m1.m", "function [BW, k] = m1(img)\n  BW = img(:,:,1) > 150; k = img;\nend\n"); ok("  .m 也可以輸出遮罩", v is None and m.sum() == 4000)
    err("  .m 出錯會說原因", lambda: _go("m2.m", "function p = m2(img)\n  p = nope(img);\nend\n"), RuntimeError, "nope"); err("    位置在照片外面", lambda: _go("m3.m", "function p = m3(img)\n  p = [9000 1];\nend\n"), RuntimeError, "外面")
    t0 = time.time(); v = ML.call(put_task("m4.m", "function p = m4(img)\n  pause(30); p = [1 1];\nend\n"), _im, lambda: time.time() - t0 > 1); ok("  .m 算到一半也能中止", v == (None, None) and time.time() - t0 < 5, time.time() - t0)
r.disable(); err("  馬達關了不會動", lambda: go_task(f, r), RuntimeError, "馬達"); r.close(); K.FOLDER = _kf
# 用按鈕建的任務
import inspect as _in, types as _ty
from rm501.kinematics import route
from rm501 import steps as ST
_sig = lambda n: [(k, ST.MUST if v.default is v.empty else v.default) for k, v in list(_in.signature(getattr(K.Arm, n)).parameters.items())[1:]]
ok("步驟的格子和 arm 的參數一樣", all(_sig(n) == [(k, d) for k, _, _, d in v] for n, v in ST.KINDS.items()) and set(ST.KINDS) - ST.STILL <= K.MOVES)
_pl = ST.Plan('甲"乙', "說明", [ST.Step("home"), ST.Step("grab", x=400.0, y=0, z=15, ry=70), ST.Step("collect", color="紅", to=(380, 200), count=2, check=False), ST.Step("move", x=300, y=0, z=200.5), ST.Step("wait", sec=.5)], 3)
_rt = ST.read(_pl.text()); ok("  存檔再讀一樣", _rt.text() == _pl.text() and (_rt.name, _rt.times, len(_rt.steps)) == ('甲"乙', 3, 5) and [_pl.text().split("\n")[s.line - 1].strip() for s in _rt.steps] == [s.code() for s in _rt.steps], _pl.text().split("\n")[6:9])
_pl.times = 0; ok("  一直重複、沒有步驟也可以", ST.read(_pl.text()).times == 0 and ST.read(ST.Plan("空").text()).steps == [])
_own = ["arm.home()  # 註解", "x = 1", "arm.move(a, 0, 0)", "arm.pick(1)", "arm.home(1)", "arm.move(1, 2)", "arm.wait('a')", "arm.wait(1, sec=2)", "arm.collect(count=0)", "for i in range(3):\n        arm.home()\n    arm.home()", "while 1 > 0:\n        arm.home()", "print('a')"]
_not = [t for t in _own if ST.read("def run(arm):\n    %s\n" % t)]; ok("  自己寫的程式不會去改", not _not and ST.read("import os\ndef run(arm):\n    arm.home()\n") is None, _not)
_bad = ST.check([ST.Step("home"), ST.Step("grab", x=900, y=0, z=15, ry=70), ST.Step("put", x=300, y=200, z=17, ry=70), ST.Step("line", x=300, y=200, z=600), ST.Step("joints", a1=0, a2=90, a3=0, a4=0, a5=0)]); ok("  到不了的步驟先說", sorted(_bad) == [1, 3, 4], _bad)
_kf, K.FOLDER = K.FOLDER, tempfile.mkdtemp(); halt, said = threading.Event(), []
r = Robot(simulate=True); r.override = 1.0; r.zero(); r.enable(); q = ik(.4, .05, .015, -70, 20); [r.move_joints(k) for k in route(r.command(), q)]
_h = [ST.here(n, r.fb) for n in ("grab", "move", "line")]; ok("記下位置再算回去是同一個姿勢", all(max(abs(a - b) for a, b in zip(ik(*[s.v[k] / 1000 for k in "xyz"], -s.v["ry"], s.v["rx"]), r.fb)) < .5 for s in _h), _h[0].code())
f = K.new("甲"); ST.Plan("甲", steps=[ST.Step("grab", x=400, y=0, z=15, ry=70), ST.Step("put", x=320, y=150, z=17, ry=70, rx=30), ST.Step("home")]).save(f); _g, _seen, _pt = r.gripper, [], K.Task(f)
r.gripper = lambda c, **k: (_seen.append((c, [round(v * 1000) for v in fk(r.fb)[:3]], round(r.fb[4]))), _g(c, **k)); a = K.Arm(r, halt, said.append); K.start(_pt, a); r.gripper = _g
ok("固定位置夾放：上方打開、下去夾、過去放", [c for c, _, _ in _seen] == [False, True, False] and _seen[0][1][2] > 60 and max(abs(u - v) for u, v in zip(_seen[1][1] + _seen[2][1], [400, 0, 15, 320, 150, 17])) <= 1 and _seen[2][2] == 30, _seen)
ok("  知道現在做到哪一步", a._line == K.Task(f).plan.steps[-1].line, a._line)
K.start(_pt, K.Arm(r, halt, said.append), _pt.plan.steps[0].line); ok("  只跑一步", r.grip is True and fk(r.fb)[2] > .06 and abs(r.fb[0]) < 1); err("  夾著東西不會再夾", lambda: K.start(_pt, K.Arm(r, halt, said.append)), RuntimeError, "第 1 步")
r.gripper(False); r.disable(); a = K.Arm(r, halt, said.append); r.enable(); q = list(r.fb); err("馬達沒開時按執行，中途才開也不會動", a.home, RuntimeError, "馬達"); err("  夾爪也是", a.close, RuntimeError, "馬達"); a.wait(.05); r.disable()
_eye = lambda **k: _ty.SimpleNamespace(**dict(dict(usable=lambda *a, **k: None, cal=1, ready=False, blocking=lambda q: False, look_out=lambda h: None, found=[], list=None, later=[], places=None), **k))
from rm501.places import block as _bk
_t = _bk(.4, 0, 24, 24, 0, .024); _t.color = K.color_of("紅"); said.clear(); a = K.Arm(r, halt, said.append, _eye(found=[_t])); ok("看物體不用開馬達", len(a.see()) == 1 and len(a.see("綠")) == 0 and len(a.find()) == 1 and "X 400" in said[1], said[:2])
a = K.Arm(r, halt, said.append, _eye(blocking=lambda q: True)); err("  手臂擋到鏡頭會說", a.find, RuntimeError, "擋到"); ok("  擋到還是可以看", a.see() == [])
_vt = __import__("rm501.vision_tab", fromlist=["x"]).VisionTab; _nr = _ty.SimpleNamespace(ready=True, H=1, cams=dict(out=1, hand=1), lens=dict(out=1, hand=1), arm_ok=lambda: (_ for _ in ()).throw(RuntimeError("手臂")), room=1)
_vt.usable(_nr, "out"); err("  外面鏡頭不管手臂的狀態，手臂鏡頭才要", lambda: _vt.usable(_nr, "hand"), RuntimeError, "手臂")
_nr = _ty.SimpleNamespace(ready=True, H=1, cams=dict(out=1, hand=1), lens=dict(out=1, hand=1), arm_ok=lambda: None, blind=True); _nr.posed = lambda: _vt.posed(_nr)
_vt.usable(_nr, "out"); _vt.usable(_nr, "hand", pose=False); err("真鏡頭配模擬手臂：手臂鏡頭只能拍照，不能量位置", lambda: _vt.usable(_nr, "hand"), RuntimeError, "模擬")
class _Fake(K.Arm):
    """桌上有三個，第二個第一次會沒夾到，第三個不能夾。"""
    def find(self, color=None, height=None): return [K.Item(t, self.tr.get(i, 0)) for i, t in self.on.items() if color in (None, t.color)]
    def check(self, item): self.log.append("check")
    def spot(self, color): return self.sp
    def pick(self, item, to=None):
        i = next(k for k, t in self.on.items() if t is item.thing); self.log.append((i, to))
        if i == 2: raise K.CannotPick("不能")
        if i == 1 and not self.tr.get(1): self.tr[1] = 1; self.missed += 1; return
        self.on.pop(i)
def _fk(sp=(1, 1)):
    a = _Fake(r, halt, said.append); a.log, a.tr, a.sp, a.on = [], {}, sp, {i: _bk(.35 + .05 * i, 0, 24, 24, 0, .024) for i in range(3)}
    for i, c in enumerate("紅紅綠"): a.on[i].color = K.color_of(c)
    return a
a = _fk(); ok("全部夾完：沒夾到再試、不能夾就跳過", a.collect() == 2 and a.log == ["check", (0, None), "check", (1, None), "check", (1, None), "check", (2, None)], a.log)
a = _fk(); ok("  最多幾個", a.collect(count=1, check=False) == 1 and a.log == [(0, None)], a.log); a = _fk(None); ok("  指定位置、夾著不放", a.collect(to=False) == 1 and a.log == ["check", (0, False)] and _fk(None).collect(to=(380, 200)) == 2)
err("  沒有放置點會說", _fk(None).collect, RuntimeError, "放置點"); r.close(); K.FOLDER = _kf
_own2 = [K.Task(os.path.join(K.FOLDER, n)) for n in ("pick_and_place.py", "sort_colors.py")]; ok("  附的任務都能用", all(not t.bad and t.plan and not ST.check(t.plan.steps) for t in _own2), [t.bad or t.name for t in _own2])
import inspect as _ins, json as _js
_en2 = _js.load(open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "rm501", "lang_en.json"), encoding="utf-8"))
_no = [n for n, v in vars(K.Arm).items() if n[0] != "_" and _ins.getdoc(v) and n not in ("CannotPick", "Unreachable") and _ins.getdoc(v) not in _en2]; ok("  說明都有英文", not _no and "arm.pick" in K.help_text(), _no)
# --- NI 驅動的相機 (假的 niimaqdx.dll) ---
try:
    import cv2, numpy as np
except ImportError:
    print("略過 NI 相機測試 (沒有 opencv-python)")
else:
    import ctypes as _ct
    from rm501 import camera as _cam, nicam as NI
    class _Dll:
        """記得每個設定的值，畫面是左紅右藍的 Bayer。"""
        def __init__(self, model, kind, **bad):
            self.set = {b"PixelFormat": kind, b"Width": 64, b"Height": 48, b"PayloadSize": 64 * 48 + 8, b"ExposureAuto": b"Off", b"ExposureTime": 3000.0, b"AcquisitionMode": b"Continuous",
                        b"AcquisitionFrameRate": 100.0, b"AcquisitionFrameRateEnable": 0, NI.BAND.encode(): 1000.0, b"PacketSize": 1024}
            self.model, self.bad, self.log, self.open = model, bad, [], 0
        def __getattr__(self, name):
            if not name.startswith("IMAQdx"): raise AttributeError(name)
            return lambda *a: self.log.append(name[6:]) or self.bad.get(name[6:]) or getattr(self, "_" + name[6:], lambda *a: 0)(*a) or 0
        def _EnumerateCameras(self, a, n, on):
            if a is not None: a[0].Name, a[0].Model, a[0].Low = b"cam10", self.model, 7
            n._obj.value = 1
        def _OpenCamera(self, *a): self.open += 1
        def _CloseCamera(self, *a): self.open -= 1
        def _GetAttributeType(self, sid, n, t):
            if n not in self.set: return 0xBFF6900F
            t._obj.value = {float: 2, bytes: 4, int: 1}[type(self.set[n])]
        def _GetAttribute(self, sid, n, k, b): b._obj.value = self.set[n]
        def _GetAttributeMinimum(self, sid, n, k, b): b._obj.value = 1.0
        def _GetAttributeMaximum(self, sid, n, k, b): b._obj.value = 1e6
        def _SetAttribute(self, sid, n, k, v): self.set[n] = v.value
        def _GetErrorString(self, c, b, n): b.value = b"error %X" % c.value
        def _GetImageData(self, sid, buf, size, mode, n, got):
            time.sleep(.01); a = np.zeros((48, 64), np.uint8); r, b = ((0, 0), (1, 1)) if self.set[b"PixelFormat"] == b"Bayer RG 8" else ((1, 1), (0, 0))
            a[r[0]::2, r[1]:32:2] = 200; a[b[0]::2, 32 + b[1]::2] = 200; _ct.memmove(buf, a.tobytes(), a.size)
    def nic(*a, **bad): NI._dll = _Dll(*a, **bad); return NI._dll
    def seen(c, f=lambda c: c.frame is not None or c.error):
        t = time.time() + 3
        while not f(c) and time.time() < t: time.sleep(.01)
        return c
    for m, k in ((b"acA1440-220uc", b"Bayer RG 8"), (b"acA640-120gc", b"Bayer BG 8")):
        d = nic(m, k); was = dict(d.set); c = seen(_cam.start(NI.devices()[0])); f = c.frame; on = d.set[b"ExposureAuto"], d.set[NI.BAND.encode()]; c.close()
        ok("NI 驅動讀相機 %s：左紅右藍" % m.decode(), f is not None and f.shape == (48, 64, 3) and list(f[24, 10]) == [200, 0, 0] and list(f[24, 50]) == [0, 0, 200], c.error)
        ok("  自動曝光、限制傳送速度，關掉後設定還原", on == (b"Continuous", 90.0) and d.set == was and d.open == 0, d.set)
    class _Dev:
        GetModelName, GetSerialNumber = lambda s: "acA640-120gc", lambda s: "1"
    _o = _cam.Camera._open
    def _no(self, dev): raise RuntimeError("pylon 壞了")
    _cam.Camera._open = _no
    nic(b"acA640-120gc", b"Bayer BG 8"); c = seen(_cam.start(_Dev())); ok("pylon 開不起來就改用 NI 的驅動", isinstance(c, NI.NiCamera) and c.frame is not None, c.error); c.close()
    nic(b"acA1440-220uc", b"Bayer RG 8"); err("  NI 也沒有這台，就說 pylon 的原因", lambda: _cam.start(_Dev()), RuntimeError, "pylon 壞了"); _cam.Camera._open = _o
    d = nic(b"acA1440-220uc", b"Bayer RG 8", OpenCamera=NI.IN_USE); err("相機被 LabVIEW 用著會說", lambda: _cam.start(NI.devices()[0]), RuntimeError, "LabVIEW")
    d = nic(b"acA1440-220uc", b"Bayer RG 8", GetImageData=NI.TIMEOUT); c = seen(_cam.start(NI.devices()[0]), lambda c: c.error); a = c.error; d.bad.clear(); seen(c, lambda c: c.count > 2); ok("沒有影像會說，恢復後自己接著收", "收不到" in a and c.error is None and c.count > 2, (a, c.error)); c.close()
    d = nic(b"acA1440-220uc", b"Bayer RG 8"); c = seen(_cam.start(NI.devices()[0])); d.bad["GetImageData"] = 0xBFF6900C; seen(c, lambda c: c.error); ok("相機線掉了會說", "中斷" in (c.error or ""), c.error); c.close(); NI._dll = None
    ok("沒有裝 NI 驅動：就是沒有相機", os.name == "nt" or NI.devices() == [])

# --- 預演：替身手臂先做一遍 ---
from rm501 import rehearse as RH, task as K, path as P
import tempfile, threading
def film(what, q=C.HOME_POSE, speed=1.0, eyes=None, user=None):
    """what = 路徑程式的文字，或 def run(arm) 的檔案內容。回傳 (Show, 說過的話)。"""
    g, said = RH.Ghost(q, [0, 0], None, speed, user), []
    if "def run" not in what: return RH.act(g, lambda: RH.program(g, what)), said
    f = os.path.join(tempfile.mkdtemp(), "x.py"); open(f, "w", encoding="utf-8").write(what)
    return RH.act(g, lambda: K.start(K.Task(f), RH.Actor(g, g.halt, said.append, eyes and eyes(g), g.xy, 24.0, lambda k: setattr(g, "override", speed * k)))), said
_t = "PTP A1 20, A2 -30, A3 -60, A4 -60, A5 10\nLIN X 330, Y 100, Z 100\nGRIP TRUE\nWAIT 0.5\nTABLE X 1500, Y 0\n"
r = Robot(simulate=True); r.zero(); r.enable(); r.override = r.xy.override = 1.0; r.xy.homed = True; t0 = time.time(); P.run(r, _t, threading.Event()); t0 = time.time() - t0
v, _ = film(_t); ok("預演：時間和真的跑一次差不多", not v.why and abs(v.secs - t0) < .08 * t0 + .3, (v.secs, t0)); ok("  停在同一個地方", max(abs(a - b) for a, b in zip(v.frames[-1][1], r.fb)) < .3 and v.frames[-1][2] == [1500, 0] and v.frames[-1][3] is True, v.frames[-1]); r.close()
ok("  速度一半，時間大約兩倍", 1.6 < film("HOME\nPTP A1 40, A2 0, A3 0, A4 -90, A5 0\n", speed=.5)[0].secs / film("HOME\nPTP A1 40, A2 0, A3 0, A4 -90, A5 0\n")[0].secs < 2.1)
v, _ = film("LOOP\nPTP A1 5, A2 0, A3 0, A4 -90, A5 0\nHOME\nENDLOOP"); ok("  LOOP 只演一圈", v.full and not v.why and max(f[1][0] for f in v.frames) > 4.9 and abs(v.frames[-1][1][0]) < .1, v.summary())
_m, RH.MOST = RH.MOST, 3000; v, _ = film("def run(arm):\n    while True:\n        arm.joints(5, 0, 0, -90, 0)\n        arm.joints(0, 0, 0, -90, 0)\n"); ok("  一直重複的任務會自己停", v.full and not v.why, v.summary()); RH.MOST = _m
v, w = film("def run(arm):\n    arm.move(320, 0, 100)\n    arm.wait(2)\n    print('好')\n    x = 900\n    arm.move(x, 0, 100)\n"); ok("  走不到的地方會停下來說原因", "第 6 行" in v.why and w == ["好"] and v.secs > 3, (v.why, v.secs))
_e = threading.Event(); _e.set(); ok("  按中止就停", len(film(_t, user=_e)[0].frames) <= 2)
v, _ = film("def run(arm):\n    arm.grab(400, 0, 15, 70)\n    arm.put(300, 200, 17, 70)\n"); a, b = [f for f in v.frames if f[5]], v.blocks(v.frames[-1])
ok("  夾著的東西跟著夾爪走，放下後留在那裡", len(a) > 50 and len(b) == 1 and max(abs(p - k) for p, k in zip(RH.middle(b[0]), (.3, .2, .017))) < .002, (v.why, b and RH.middle(b[0])))
try: from rm501 import handeye as _he, places as _pl
except ImportError: print("(沒有 opencv，跳過鏡頭任務的預演)")
else:
    from types import SimpleNamespace as _NS
    from rm501 import vision_tab as _vt
    _r, _rm = Robot(simulate=True), _he.Room(); _pan = _NS(r=_r, sim=True, pct=100); _v = _vt.VisionTab.__new__(_vt.VisionTab)
    _v.__dict__.update(p=_pan, H=_he, room=_rm, lens=dict(_rm.cams), ready=True, cal=None, empty=None, found=[], near=[], ways=[], more=[], around=[], sel=None, good=None, places=_pl.Places(None), cams={k: _vt.SimCam(_rm, k, _pan) for k in ("out", "hand")})
    _v.places.set({_he.COLORS[0]: (.38, .22), _he.COLORS[3]: (.40, -.20)}); _was = list(_rm.cubes)
    v, w = film("def run(arm):\n    print(arm.collect())\n", eyes=lambda g: RH.Eyes(_v, g, 100))
    ok("  鏡頭任務：每個都夾、都放好", not v.why and w[-1] == "2" and sum(1 for a, b in zip(v.frames, v.frames[1:]) if b[5] and not a[5]) == 2, (v.why, w))
    ok("  面板的鏡頭、方塊、放置點都沒變，真的手臂沒動", _rm.cubes == _was and _rm.show == "board" and not _v.cal and not _v.found and not any(_v.places.put.values()) and _r.fb == list(C.HOME_POSE) and not _r.enabled, (_rm.cubes, _rm.show)); _r.close()

# --- 英文翻譯：每一句顯示的中文都要有英文 ---
import ast as _ast, glob as _glob, json as _json, re as _re
_en = _json.load(open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "rm501", "lang_en.json"), encoding="utf-8"))
_miss, _fmt = [], []
for _f in _glob.glob(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "*.py")) + _glob.glob(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tasks", "*.py")) + _glob.glob(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "rm501", "*.py")):
    for _n in _ast.walk(_ast.parse(open(_f, encoding="utf-8").read())):
        if isinstance(_n, _ast.Call) and getattr(_n.func, "id", "") == "tr" and _n.args and isinstance(_n.args[0], _ast.Constant):
            _k = _n.args[0].value
            if _re.search(r"[\u4e00-\u9fff]", _k) and _k not in _en:
                _miss.append(_k)
            elif _k in _en and _re.findall(r"%[-+ #0-9.]*[a-zA-Z]", _k.replace("%%", "")) != _re.findall(r"%[-+ #0-9.]*[a-zA-Z]", _en[_k].replace("%%", "")) and "5%" not in _k:
                _fmt.append(_k)
ok("每句中文都有英文", not _miss, _miss[:3])
ok("英文的 %s %d 和中文一致", not _fmt, _fmt[:3])
print("\n失敗 %d 項" % bad); sys.exit(bad > 0)
