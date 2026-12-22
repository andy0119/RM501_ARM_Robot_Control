"""鏡頭校正：拿著印好的 ChArUco 板在鏡頭前換角度，程式自動拍照、標註，再算出鏡頭參數。不會動到手臂。
   先執行: python -m pip install opencv-python numpy pypylon     板子: charuco_A4.pdf，用「實際大小 100%」列印"""
from rm501.lang import tr
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox
try:
    from rm501 import charuco as Q
except ImportError as e:
    sys.exit(tr("缺少套件 (%s)，請執行: python -m pip install opencv-python numpy pypylon") % e.name)
from rm501 import camera as K

BG, CARD, TXT, DIM, KEY, ON, GREEN, BAD, AMBER = "#1c2127", "#272e36", "#eef2f5", "#93a1ae", "#3a4550", "#e8812a", "#2e9e5b", "#ff8f8f", "#f2b134"
F = "Microsoft JhengHei UI"
W, H = 760, 570


class App:
    def __init__(self, root):
        self.root, self.alive, self.cam, self.cal, self.role = root, True, None, None, None
        self.lock, self.seen, self.out, self.flash, self.err = threading.Lock(), None, None, 0.0, None
        self.why, self.busy = "", False
        root.title(tr("RM-501 鏡頭校正"))
        root.configure(bg=BG)
        t = tk.Frame(root, bg=BG)
        t.pack(fill="x", padx=12, pady=(10, 4))
        self.pick = {}
        for r, n, m in K.ROLES:
            self.pick[r] = self.btn(t, tr("%s鏡頭") % n, lambda r=r: self.open(r))
        self.sim = self.btn(t, tr("沒有相機，先練習"), lambda: self.open(self.role or "out", True))
        self.head = tk.Label(t, text="", bg=BG, fg=DIM, font=(F, 10))
        self.head.pack(side="left", padx=10)
        b = tk.Frame(root, bg=BG)
        b.pack(padx=12, pady=4)
        self.c = tk.Canvas(b, width=W, height=H, bg="#0d1014", highlightthickness=0)
        self.c.pack(side="left")
        s = tk.Frame(b, bg=CARD, padx=12, pady=10)
        s.pack(side="left", fill="y", padx=(10, 0))
        self.num = tk.Label(s, text=tr("0 張"), bg=CARD, fg=TXT, font=(F, 22, "bold"))
        self.num.pack(anchor="w")
        self.todo = tk.Label(s, text="", bg=CARD, fg=TXT, font=(F, 11), justify="left", anchor="nw", width=24, height=8)
        self.todo.pack(anchor="w", pady=6)
        self.auto = tk.BooleanVar(value=True)
        tk.Checkbutton(s, text=tr("停住時自動拍"), variable=self.auto, bg=CARD, fg=TXT, selectcolor=BG, activebackground=CARD, activeforeground=TXT,
                       font=(F, 11)).pack(anchor="w")
        for n, c, col in ((tr("拍這張"), self.shoot, KEY), (tr("刪掉上一張"), self.undo, KEY), (tr("重來"), self.reset, KEY), (tr("計算"), self.solve, GREEN), (tr("存檔"), self.save, GREEN)):
            self.btn(s, n, c, col, pack=False).pack(fill="x", pady=3, ipady=3)
        r = tk.Frame(s, bg=CARD)
        r.pack(anchor="w", pady=(8, 0))
        tk.Label(r, text=tr("紙上 100 mm 的尺量到"), bg=CARD, fg=DIM, font=(F, 9)).pack(side="left")
        self.ruler = tk.StringVar(value="100")
        tk.Entry(r, textvariable=self.ruler, width=6, bg=BG, fg=TXT, insertbackground=TXT, relief="flat", justify="right", font=("Consolas", 11)).pack(side="left", padx=4)
        self.res = tk.Label(s, text="", bg=CARD, fg=TXT, font=(F, 10), justify="left", anchor="nw", wraplength=230)
        self.res.pack(anchor="w", pady=8)
        self.msg = tk.Label(root, text="", bg=CARD, fg=TXT, font=(F, 14, "bold"), anchor="w", padx=12, pady=8)
        self.msg.pack(fill="x", padx=12, pady=(4, 2))
        tk.Label(root, text=tr("綠點＝抓到的角點　黃框＝板子　紅綠藍＝板子的 XYZ 方向　藍色區塊＝畫面那一區還沒拍夠"), bg=BG, fg=DIM, font=(F, 10)).pack(anchor="w", padx=14, pady=(0, 8))
        root.bind("<space>", lambda e: self.shoot())
        root.protocol("WM_DELETE_WINDOW", self.quit)
        threading.Thread(target=self.loop, daemon=True).start()
        self.open("out")
        self.tick()

    def btn(self, p, t, c, col=KEY, pack=True):
        b = tk.Button(p, text=t, command=c, bg=col, fg="white", activebackground=ON, relief="flat", font=(F, 11), takefocus=0)
        if pack:
            b.pack(side="left", padx=(0, 6), ipadx=8, ipady=3)
        return b

    def open(self, role, sim=False):
        if self.cal and self.cal.views and not messagebox.askyesno(tr("換鏡頭"), tr("已經拍的照片會清掉，確定嗎？")):
            return
        old, self.cam = self.cam, None
        if old:
            old.close()
        self.role, self.cal, self.seen, self.out, self.err = role, None, None, None, None
        for r, b in self.pick.items():
            b.configure(bg=ON if r == role else KEY)
        self.sim.configure(bg=ON if sim else KEY)
        self.res.configure(text="")
        self.c.delete("all")
        try:
            if sim:
                self.cam = Q.FakeCamera(role)
            else:
                d = K.find()
                if role not in d:
                    raise RuntimeError(tr("找不到這台相機。先用 3_camera.py 確認有畫面，或按「沒有相機，先練習」"))
                self.cam = K.Camera(d[role])
            self.head.configure(text=self.cam.model)
        except ImportError:
            self.err = tr("還沒安裝相機套件: python -m pip install pypylon")
        except Exception as e:
            self.err = str(e)[:150]

    def loop(self):
        """背景找角點，畫面才不會卡。"""
        seen = None
        while self.alive:
            c = self.cam
            if c is None:
                time.sleep(.05)
                continue
            try:
                if isinstance(c, Q.FakeCamera):
                    c.step()
                    time.sleep(.05)
                if c.frame is None or (id(c), c.count) == seen:
                    time.sleep(.01)
                    continue
                seen, img = (id(c), c.count), c.frame
                with self.lock:
                    if c is not self.cam:
                        continue
                    if self.cal is None:
                        self.cal = Q.Calibrator(self.role, (img.shape[1], img.shape[0]))
                    cal = self.cal
                    s = cal.look(img)
                    why, calm = cal.why_not(s), cal.steady(s)
                    if self.auto.get() and why is None and calm and not self.busy and cal.result is None:
                        cal.add(s)
                        self.flash, why = time.monotonic(), tr("拍好了")
                    elif why is None:
                        why = tr("可以拍，停住不要動")
                    self.seen, self.why = s, why
                    self.out = Q.annotate(img, cal, s, W, H)
            except Exception as e:
                self.why = tr("處理畫面時出錯: %s") % str(e)[:100]
                time.sleep(.2)

    def shoot(self):
        with self.lock:
            if self.cal:
                w = self.cal.why_not(self.seen)
                if w is None:
                    self.cal.add(self.seen)
                    self.flash = time.monotonic()
                self.why = w or tr("拍好了")

    def undo(self):
        with self.lock:
            if self.cal and self.cal.views:
                self.cal.views.pop()
                self.cal.result = None

    def reset(self):
        if self.cal and self.cal.views and messagebox.askyesno(tr("重來"), tr("清掉全部照片？")):
            with self.lock:
                self.cal = None
            self.res.configure(text="")

    def solve(self):
        if self.busy or not self.cal:
            return
        self.busy, cal = True, self.cal
        self.res.configure(text=tr("計算中…"), fg=TXT)

        def go():
            try:
                with self.lock:
                    r = cal.solve()
                e = r["error_px"]
                t = tr("平均誤差 %.2f 像素　%s\n焦距 %.2f mm (±%.2f)\n用了 %d 張%s") % (
                    e, tr("很好") if e < Q.GOOD else tr("可以用") if e < Q.OKAY else tr("偏大，建議重拍"), r["focal_mm"], r["focal_uncertainty_mm"], r["photos"],
                    tr("，丟掉 %d 張不準的") % r["dropped"] if r["dropped"] else "")
                self.done = (t + tr("\n滿意就按「存檔」"), TXT if e < Q.OKAY else AMBER)
            except Exception as x:
                self.done = (str(x), BAD)
            self.busy = False
        threading.Thread(target=go, daemon=True).start()

    done = None

    def scale(self):
        v = float(self.ruler.get())
        if not 80 <= v <= 120:
            raise ValueError(tr("尺的長度應該接近 100 mm"))
        return v / 100

    def save(self):
        try:
            if not self.cal or not self.cal.result:
                raise ValueError(tr("請先按「計算」"))
            if isinstance(self.cam, Q.FakeCamera):
                raise ValueError(tr("這是練習，不存檔，才不會蓋掉真的結果"))
            self.cal.save(self.scale())
            self.res.configure(text=tr("已存到 calib\\%s.json") % self.role, fg="#5fd38d")
        except Exception as e:
            self.res.configure(text=str(e), fg=BAD)

    def tick(self):
        if not self.alive:
            return
        if self.done:
            self.res.configure(text=self.done[0], fg=self.done[1])
            self.done = None
        out, cal, s = self.out, self.cal, self.seen
        if out is not None:
            self.img = tk.PhotoImage(data=K.ppm(out))
            self.c.delete("all")
            self.c.create_image(W / 2, H / 2, image=self.img)
            if time.monotonic() - self.flash < .35:
                self.c.create_rectangle(4, 4, W - 4, H - 4, outline="#39ff88", width=8)
            if s is not None and s.err is not None:
                try:
                    k = self.scale()
                except ValueError:
                    k = 1.0
                t = tr("%d 個角點　距離 %.0f mm　左右斜 %.0f°　上下斜 %.0f°") % (len(s.ids), s.dist() * k, s.nx, s.ny)
                if cal and cal.result:
                    t += tr("　誤差 %.2f 像素") % float((s.err ** 2).sum(1).mean() ** .5)
                self.c.create_rectangle(0, 0, W, 26, fill="#0d1014", width=0)
                self.c.create_text(8, 13, anchor="w", text=t, fill=TXT, font=(F, 11))
        e = self.err or (self.cam.error if self.cam else None)
        left = cal.left() if cal else [(t, n) for _, t, n in Q.NEED]
        if e:
            self.msg.configure(text=e, fg=BAD)
        elif cal is None:
            self.msg.configure(text=tr("等待影像…"), fg=DIM)
        elif cal.result:
            self.msg.configure(text=tr("算好了。移動板子看看，上方的「誤差」應該都在 1 像素以下"), fg="#5fd38d")
        elif not left and (cal.cover() >= 15).all():
            self.msg.configure(text=tr("拍夠了，按「計算」"), fg="#5fd38d")
        else:
            hint = tr("把板子轉成「%s」，斜 20 ~ 40 度") % left[0][0] if left and left[0][0] != tr("正對鏡頭") else tr("板子正對鏡頭") if left else tr("把板子移到藍色區塊")
            self.msg.configure(text=tr("%s　｜　下一步：%s") % (self.why, hint), fg=AMBER if self.why != tr("拍好了") else "#5fd38d")
        self.num.configure(text=tr("%d 張") % (len(cal.views) if cal else 0))
        short = dict(left)
        self.todo.configure(text="\n".join((tr("☐ %s　還要 %d") % (t, short[t])) if t in short else tr("☑ ") + t for _, t, _ in Q.NEED)
                            + (tr("\n☐ 藍色區塊補滿") if cal is None or (cal.cover() < 15).any() else tr("\n☑ 整個畫面都拍到")))
        self.root.after(60, self.tick)

    def quit(self):
        self.alive = False
        if self.cam:
            self.cam.close()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
