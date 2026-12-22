"""全程記錄：控制面板操作真機時同時執行。只讀不寫，不影響面板和歸零。
記下編碼器、輸出、感測器，馬達開著時每 2 秒用 USB 相機拍一張。結果在 sensor_logs/live_*，30 分鐘後自動結束。"""
import csv
import os
import sys
import threading
import time
from rm501 import config as C
from rm501.fpga import find, open_session


def camera(folder, on, stop, every=2.0):
    try:
        import cv2
        cap = cv2.VideoCapture(0, cv2.CAP_DSHOW) if os.name == "nt" else cv2.VideoCapture(0)
        cap.set(3, 1280), cap.set(4, 720)
    except Exception as e:
        print("沒有相機，只記錄數字：", e)
        return
    last = 0.0
    while not stop.is_set():
        good, img = cap.read()
        if not good:
            time.sleep(0.5)
        elif on.is_set() and time.time() - last > every:
            last = time.time()
            good, data = cv2.imencode(".jpg", img)
            with open(os.path.join(folder, time.strftime("%H%M%S.jpg")), "wb") as f:
                f.write(data.tobytes())
    cap.release()


def log(session, folder, seconds=1800, cam=True):
    R = session.registers
    each = lambda n: [find(R, n % i) for i in range(1, 6)]
    regs = [each(n) for n in ("encoder position %d", "pwm%d", "Mod%d/Encoder Index", "emergency button%d", "remove%d")]
    os.makedirs(folder)
    on, stop = threading.Event(), threading.Event()
    if cam:
        threading.Thread(target=camera, args=(folder, on, stop), daemon=True).start()
    t0 = shown = time.time()
    last = None
    try:
        with open(os.path.join(folder, "log.csv"), "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["clock", "time_s"] + ["%s%d" % (n, i) for n in ("enc", "pwm", "s", "on", "remove") for i in range(1, 6)])
            while time.time() - t0 < seconds:
                v = [int(r.read()) for g in regs for r in g]
                (on.set if any(v[15:20]) else on.clear)()
                if v != last:
                    last = v
                    w.writerow([time.strftime("%H:%M:%S"), "%.3f" % (time.time() - t0)] + v)
                if time.time() - shown > 1:
                    shown = time.time()
                    f.flush()
                    print("\r記錄中 %5.0f 秒  馬達%s  編碼器 %s      " % (shown - t0, "開" if on.is_set() else "關", v[:5]), end="", flush=True)
                time.sleep(0.005)
    except KeyboardInterrupt:
        pass
    stop.set()
    time.sleep(0.5)


if __name__ == "__main__":
    print("只讀不寫。現在可以操作控制面板。按 Ctrl+C 結束。\n")
    s = open_session(C.ARM_BITFILE, run=False)      # 只附加，不啟動也不重設
    try:
        log(s, os.path.join(C._HERE, "sensor_logs", time.strftime("live_%Y%m%d_%H%M%S")))
    finally:
        s.close()
