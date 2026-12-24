"""相機畫面：看兩台相機、調亮度、對焦、存照片。不會動到手臂。
   先安裝 Basler pylon 軟體 (含驅動)，再執行: python -m pip install pypylon numpy"""
from rm501.lang import tr
import os
import sys
import time
import tkinter as tk
from rm501 import camera as K

BG, CARD, TXT, DIM, KEY, ON, GREEN, BAD = "#1c2127", "#272e36", "#eef2f5", "#93a1ae", "#3a4550", "#e8812a", "#2e9e5b", "#ff8f8f"
F = "Microsoft JhengHei UI"
W, H = 560, 420
FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "photos")


class Panel:
    """一台相機的畫面和按鈕。"""

    def __init__(self, parent, role, title, model):
        self.role, self.title, self.model, self.cam, self.seen, self.best = role, title, model, None, -1, 0.0
        f = self.f = tk.Frame(parent, bg=CARD, padx=10, pady=8)
        f.pack(side="left", padx=6, pady=6, anchor="n")
        self.head = tk.Label(f, text=title, bg=CARD, fg=ON, font=(F, 13, "bold"))
        self.head.pack(anchor="w")
        self.c = tk.Canvas(f, width=W, height=H, bg="#0d1014", highlightthickness=0)
        self.c.pack(pady=6)
        self.img = None
        r = tk.Frame(f, bg=CARD)
        r.pack(fill="x")
        tk.Label(r, text=tr("曝光 (毫秒)"), bg=CARD, fg=DIM, font=(F, 10)).pack(side="left")
        self.exp = tk.Scale(r, from_=0.1, to=100, resolution=0.1, orient="horizontal", bg=CARD, fg=TXT, troughcolor=KEY, highlightthickness=0, bd=0,
                            activebackground=ON, font=(F, 9), command=self.set_exp)
        self.exp.pack(side="left", fill="x", expand=True, padx=6)
        self.auto = tk.BooleanVar(value=False)
        tk.Checkbutton(r, text=tr("自動"), variable=self.auto, command=self.set_auto, bg=CARD, fg=TXT, selectcolor=BG, activebackground=CARD,
                       activeforeground=TXT, font=(F, 10)).pack(side="left")
        r = tk.Frame(f, bg=CARD)
        r.pack(fill="x", pady=4)
        for t, c, col in ((tr("存照片"), self.save, GREEN), (tr("白平衡 (對白紙)"), lambda: self.cam and self.cam.white(), KEY), (tr("對焦重新計算"), self.reset, KEY)):
            tk.Button(r, text=t, command=c, bg=col, fg="white", activebackground=ON, relief="flat", font=(F, 10)).pack(side="left", padx=(0, 6), ipadx=6, ipady=2)
        self.bar = tk.Canvas(f, width=W, height=24, bg=BG, highlightthickness=0)
        self.bar.pack(pady=(4, 0))
        self.info = tk.Label(f, text="", bg=CARD, fg=DIM, font=(F, 10), justify="left", anchor="w", wraplength=W)
        self.info.pack(fill="x", pady=(4, 0))

    def attach(self, cam):
        self.cam = cam
        self.head.configure(text=tr("%s　%s") % (self.title, cam.model))
        self.auto.set(True)                 # 剛接上時是自動曝光
        self.exp.set(round(cam.exposure(), 1))

    def set_exp(self, v):
        if self.cam and not self.auto.get():
            self.try_(lambda: self.cam.exposure(float(v)))

    def set_auto(self):
        if self.cam:
            self.try_(lambda: self.cam.auto(self.auto.get()))

    def reset(self):
        self.best = 0.0

    def try_(self, fn):
        try:
            fn()
        except Exception as e:
            self.info.configure(text=str(e), fg=BAD)

    def save(self):
        def do():
            if not self.cam or self.cam.frame is None:
                raise RuntimeError(tr("還沒有畫面"))
            os.makedirs(FOLDER, exist_ok=True)
            n = "%s_%s.png" % (self.role, time.strftime("%Y%m%d_%H%M%S"))
            K.save_png(os.path.join(FOLDER, n), self.cam.frame)
            self.saved = (time.monotonic(), tr("已存到 photos\\") + n)
        self.try_(do)

    saved = (-9, "")

    def tick(self, dist):
        c = self.cam
        if not c:
            return
        if c.frame is None or c.error:
            self.info.configure(text=c.error or tr("等待影像…"), fg=BAD if c.error else DIM)
            return
        if c.count == self.seen:
            return
        self.seen, a = c.count, c.frame
        self.img = tk.PhotoImage(data=K.ppm(K.shrink(a, W, H)))
        self.c.delete("all")
        self.c.create_image(W / 2, H / 2, image=self.img)
        for p in ((W / 2 - 14, H / 2, W / 2 + 14, H / 2), (W / 2, H / 2 - 14, W / 2, H / 2 + 14)):
            self.c.create_line(*p, fill="#39ff88")
        iw, ih = self.img.width() / 4, self.img.height() / 4
        self.c.create_rectangle(W / 2 - iw, H / 2 - ih, W / 2 + iw, H / 2 + ih, outline="#39d98a", dash=(4, 4))
        s = K.sharpness(a)
        self.best = max(self.best, s)
        k = s / max(self.best, 1e-6)
        self.bar.delete("all")
        self.bar.create_rectangle(0, 0, W * k, 24, fill=GREEN if k > .95 else ON, width=0)
        self.bar.create_text(8, 12, anchor="w", fill="white", font=(F, 10), text=tr("清晰度 %.0f　最好 %.0f%s") % (s, self.best, tr("　← 目前最清楚") if k > .95 else ""))
        if self.auto.get():
            self.exp.set(round(c.exposure(), 1))
        m = a.mean()
        light = tr("太暗，曝光調大或光圈數字調小") if m < 40 else tr("太亮，曝光調小") if m > 215 or (a > 250).mean() > .05 else tr("亮度正常")
        v = c.view_mm(dist)
        t = tr("%d x %d　%.0f fps　%s") % (a.shape[1], a.shape[0], c.fps, light)
        if v:
            t += tr("\n25mm 鏡頭在 %.0f cm 處約看到 %.1f x %.1f cm") % (dist / 10, v[0] / 10, v[1] / 10)
        if time.monotonic() - self.saved[0] < 5:
            t += "\n" + self.saved[1]
        self.info.configure(text=t, fg=DIM)


class App:
    def __init__(self, root):
        self.root, self.alive = root, True
        root.title(tr("RM-501 相機"))
        root.configure(bg=BG)
        t = tk.Frame(root, bg=BG)
        t.pack(fill="x", padx=12, pady=(10, 0))
        tk.Button(t, text=tr("重新尋找相機"), command=self.scan, bg=KEY, fg="white", activebackground=ON, relief="flat", font=(F, 11)).pack(side="left", ipadx=8, ipady=3)
        tk.Label(t, text=tr("鏡頭到物體的距離 (cm)"), bg=BG, fg=DIM, font=(F, 10)).pack(side="left", padx=(16, 4))
        self.dist = tk.StringVar(value="50")
        tk.Entry(t, textvariable=self.dist, width=6, bg=CARD, fg=TXT, insertbackground=TXT, relief="flat", justify="right", font=("Consolas", 12)).pack(side="left", ipady=2)
        self.msg = tk.Label(t, text="", bg=BG, fg=BAD, font=(F, 10), justify="left")
        self.msg.pack(side="left", padx=14)
        b = tk.Frame(root, bg=BG)
        b.pack(padx=6, pady=4)
        self.panels = [Panel(b, *r) for r in K.ROLES]
        tk.Label(root, text=tr("對焦：慢慢轉對焦環，讓綠條到最長，再鎖緊鏡頭的小螺絲。綠框是計算清晰度的範圍"), bg=BG, fg=DIM, font=(F, 10)).pack(pady=(0, 10))
        root.protocol("WM_DELETE_WINDOW", self.quit)
        self.scan()
        self.tick()

    def scan(self):
        for p in self.panels:
            if p.cam:
                p.cam.close()
                p.cam = None
        err = []
        try:
            found = K.find()
        except ImportError:
            found = {}
            err.append(tr("還沒安裝相機套件，請執行: python -m pip install pypylon numpy"))
        except Exception as e:
            found = {}
            err.append(tr("找不到 pylon: %s") % e)
        for p in self.panels:
            if p.role in found:
                try:
                    p.attach(K.start(found[p.role]))
                    continue
                except Exception as e:
                    p.info.configure(text=tr("開不起來。先關掉 pylon Viewer 或 MATLAB，同一台相機不能兩邊同時用\n%s") % str(e)[:200], fg=BAD)
            else:
                p.info.configure(text=tr("找不到 %s。%s") % (p.model, tr("檢查 USB 3.0 線 (接藍色插孔)") if p.role == "hand" else
                                                       tr("檢查網路線和電源，並用 pylon IP Configurator 設定 IP")), fg=BAD)
            p.head.configure(text=p.title)
        self.msg.configure(text="\n".join(err))

    def tick(self):
        if not self.alive:
            return
        try:
            d = float(self.dist.get()) * 10
        except ValueError:
            d = 0.0
        for p in self.panels:
            p.tick(d)
        self.root.after(60, self.tick)

    def quit(self):
        self.alive = False
        for p in self.panels:
            if p.cam:
                p.cam.close()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
    sys.exit(0)
