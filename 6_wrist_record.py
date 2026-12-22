"""手腕記錄：控制面板連著真機、已歸零、馬達關閉時同時執行。只讀不寫，不會改變歸零。
用手轉手腕，記下感測器 4、5 的觸發位置，並檢查編碼器有沒有斷訊。結果在 sensor_logs/wrist_*。"""
import csv
import os
import sys
import time
from collections import deque
from rm501 import config as C
from rm501.fpga import find, open_session
from rm501.sensors import Recorder

FLIPS, WINDOW = 20, 1.0     # 1 秒內跳動這麼多次、位置卻只差 1，就是 A、B 相少了一相


class Dropout:
    """軸在轉但計數加不上去：一直差 1 來回跳。"""

    def __init__(self):
        self.h = deque()

    def add(self, t, v):
        self.h.append((t, v))
        while t - self.h[0][0] > WINDOW:
            self.h.popleft()
        vs = [x for _, x in self.h]
        return max(vs) - min(vs) <= 2 and sum(abs(a - b) for a, b in zip(vs, vs[1:])) >= FLIPS


def record(session, folder, seconds=900, show=print, wait=1800):
    R = session.registers
    each = lambda n: [find(R, n % i) for i in range(1, 6)]
    enc, idx, power = each("encoder position %d"), each("Mod%d/Encoder Index"), each("emergency button%d")
    rec, drop, bad, was = Recorder(), [Dropout() for _ in range(5)], [], [False] * 5
    os.makedirs(folder, exist_ok=True)
    name = os.path.join(folder, "wrist_" + time.strftime("%Y%m%d_%H%M%S"))
    if any(p.read() for p in power):
        show("馬達還開著。請先扶好手臂，再按面板上方的「馬達」關閉，關了就會自動開始。", flush=True)
        end = time.time() + wait
        while any(p.read() for p in power):
            if time.time() > end:
                show("等太久，結束。")
                return rec, bad
            time.sleep(0.2)
    show("開始記錄，請慢慢轉手腕。", flush=True)
    t0 = shown = time.time()
    last = None
    try:
        with open(name + "_raw.csv", "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["time_s"] + ["enc%d" % i for i in range(1, 6)] + ["s%d" % i for i in range(1, 6)] + ["dropout"])
            while time.time() - t0 < seconds:
                if any(p.read() for p in power):
                    show("\n馬達已啟用，停止記錄。")
                    break
                e, s, t = [int(x.read()) for x in enc], [bool(x.read()) for x in idx], time.time() - t0
                for v in rec.add(t, e, s):
                    if v["on"] and not v["bounce"]:
                        show("\n感測器 %d 觸發  A4=%.1f  A5=%.1f" % (v["sensor"], v["pos"]["A4"], v["pos"]["A5"]))
                now = [d.add(t, v) for d, v in zip(drop, e)]
                for i in range(5):
                    if now[i] and not was[i]:
                        bad.append((round(t, 1), i + 1))
                        show("\n*** %d 號編碼器斷訊！請記下剛才碰到哪條線 ***" % (i + 1))
                was = now
                if (e, s, now) != last:
                    last = (e, s, now)
                    w.writerow(["%.3f" % t] + e + [int(x) for x in s] + ["".join(str(i + 1) for i in range(5) if now[i])])
                if time.time() - shown > 0.5:
                    shown = time.time()
                    f.flush()
                    c = rec.last[1]
                    show("\r%5.0f 秒  A4=%7.1f  A5=%7.1f  感測器4=%d 5=%d   " % (t, c["A4"], c["A5"], s[3], s[4]), end="", flush=True)
    except KeyboardInterrupt:
        pass
    with open(name + "_events.csv", "w", newline="", encoding="utf-8-sig") as f:
        csv.writer(f).writerows(rec.rows())
    show("\n" + "\n".join(rec.report()))
    show("編碼器斷訊：" + ("  ".join("%.1f 秒 %d 號" % b for b in bad) or "沒有"))
    return rec, bad


def main():
    if "--sim" in sys.argv:
        from rm501.sim import SimSession
        session = SimSession()
    else:
        session = open_session(C.ARM_BITFILE, run=False)      # 只附加，不啟動也不重設
    print("只讀不寫，馬達請保持關閉。慢慢轉手腕，碰到感測器就退開，再碰。按 Ctrl+C 結束。\n")
    try:
        record(session, os.path.join(C._HERE, "sensor_logs"))
    finally:
        if hasattr(session, "close"):
            session.close()


if __name__ == "__main__":
    main()
