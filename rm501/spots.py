"""「放置點」視窗：每種顏色要放到哪裡。可以用 ArUco 標籤、填數字，或用手臂現在的位置。"""
from .lang import tr
import os
import time
import tkinter as tk
from . import config as C
from .kinematics import fk

BG, CARD, KEY, ON, GREEN, TXT, DIM, AMBER = "#1c2127", "#272e36", "#3a4550", "#e8812a", "#2e9e5b", "#eef2f5", "#93a1ae", "#e0a526"
F = "Microsoft JhengHei UI"


class Spots:
    def __init__(self, tab):
        from . import tags
        self.v, self.p, self.G = tab, tab.p, tags
        w = self.w = tk.Toplevel(self.p.root, bg=BG, padx=14, pady=12)
        w.title(tr("放置點"))
        w.transient(self.p.root)                                # 不要被主畫面蓋住
        w.bind("<Escape>", lambda e: self.p.kill())             # Esc 在哪個視窗都是停止
        t = tk.Frame(w, bg=BG)
        t.pack(fill="x")
        for n, f, c in ((tr("自動找標籤"), self.scan, GREEN), (tr("讀眼前的標籤"), self.read, KEY), (tr("印標籤"), self.sheet, KEY)):
            self.key(t, n, f, c).pack(side="left", padx=2, ipadx=6, ipady=2)
        g = tk.Frame(w, bg=CARD, padx=12, pady=8)
        g.pack(fill="both", expand=True, pady=10)
        for i, n in enumerate((tr("標籤"), tr("顏色"), "X mm", "Y mm", tr("已放"))):
            tk.Label(g, text=n, bg=CARD, fg=DIM, font=(F, 10)).grid(row=0, column=i, padx=6)
        self.rows = {}
        for i, k in enumerate(C.TAGS, 1):
            c = tags.color(k)
            tk.Label(g, text=str(k), bg=CARD, fg=ON, font=(F, 12, "bold")).grid(row=i, column=0, padx=6)
            tk.Label(g, text=c, bg=CARD, fg=TXT, font=(F, 12)).grid(row=i, column=1, padx=6)
            xy = tk.StringVar(), tk.StringVar()
            for j, s in enumerate(xy):
                e = self.p.entry(g, s, 7)
                e.grid(row=i, column=2 + j, padx=3, pady=2, ipady=2)
                e.bind("<Return>", lambda ev: self.go(self.store))
            n = tk.Label(g, text="", bg=CARD, fg=DIM, font=(F, 11), width=4)
            n.grid(row=i, column=4)
            self.key(g, tr("用手臂位置"), lambda c=c: self.here(c)).grid(row=i, column=5, padx=2, ipadx=4)
            self.key(g, tr("收走了"), lambda c=c: self.took(c)).grid(row=i, column=6, padx=2, ipadx=4)
            self.rows[c] = xy + (n,)
        self.key(w, tr("存好"), self.store, GREEN).pack(fill="x", ipady=3)
        self.msg = tk.Label(w, text="", bg=BG, fg=TXT, font=(F, 10), anchor="w", justify="left", wraplength=560)
        self.msg.pack(fill="x", pady=(8, 0))
        self.fill(tr("X 是手臂前方，Y 是左右 (站在手臂後面，左邊是正的)。空白 = 夾好後停在原地，不放。\n同一種顏色放第二個時，會自動往旁邊排開"))

    def key(self, p, text, cmd, color=KEY):
        return self.p.btn(p, text, lambda: self.go(cmd), color, 10, pady=2)

    def go(self, fn):
        """按了按鈕。不行的話，原因也要寫在這個視窗裡。"""
        try:
            self.p.say("")
            fn()
        except Exception as e:
            self.p.say(str(e), "#ff8f8f")
            if self.w.winfo_exists():
                self.msg.configure(text=str(e), fg=AMBER)

    def fill(self, text=None, bad=False):
        """把放置點寫到畫面上。"""
        if not self.w.winfo_exists():
            return
        d = self.v.places
        for c, (x, y, n) in self.rows.items():
            at = d.spot.get(c)
            x.set("%.0f" % (at[0] * 1000) if at else "")
            y.set("%.0f" % (at[1] * 1000) if at else "")
            n.configure(text=str(len(d.put[c])) if d.put.get(c) else "")
        if text is not None:
            self.msg.configure(text=text, fg=AMBER if bad else TXT)

    def store(self):
        """存畫面上填的數字。沒改過的保留原本的小數。"""
        self.p.idle()
        old, new = self.v.places.spot, {}
        for c, (x, y, _) in self.rows.items():
            a, b = x.get().strip(), y.get().strip()
            if not a and not b:
                continue
            try:
                at = float(a) / 1000, float(b) / 1000
            except ValueError:
                raise ValueError(tr("%s：X 和 Y 都要填數字 (mm)，或兩格都空白") % c)
            was = old.get(c)
            new[c] = was if was and max(abs(u - v) for u, v in zip(was, at)) < .0006 else at
        self.v.places.set(new)
        self.changed(tr("存好了"))

    def here(self, c):
        """指尖現在的正下方就是放置點。"""
        self.p.idle()
        self.v.arm_ok()
        if not self.p.sure():
            return
        x, y = fk(self.p.r.fb)[:2]
        self.v.places.set({**self.v.places.spot, c: (x, y)})
        self.changed(tr("%s放到 X %.0f Y %.0f") % (c, x * 1000, y * 1000))

    def took(self, c):
        self.p.idle()
        self.v.places.clear(c)
        self.changed(tr("%s的都收走了，下一個從放置點開始放") % c)

    def changed(self, text, bad=False):
        self.fill(text, bad)
        if self.v.sel and not self.v.follow:                    # 放的地方變了，路徑要重新算
            self.v.plan(self.v.more)
            self.v.list()

    def sheet(self):
        n = os.path.join(C._HERE, "aruco_tags_A4.pdf")
        try:
            os.startfile(n)                 # Windows
        except AttributeError:
            import webbrowser
            webbrowser.open("file://" + n)

    # ---------- 標籤 ----------
    def keep(self, got):
        """把看到的標籤變成放置點，回傳要告訴人的話和有沒有問題。"""
        d, good, bad = self.v.places, [], []
        for c, at in got.items():
            put = d.put.get(c, [])
            d.put[c] = [t for t in put if (t.x - at[0]) ** 2 + (t.y - at[1]) ** 2 > .03 ** 2]         # 標籤露出來了，上面的一定收走了
        try:
            d.set({**d.spot, **got})
            good = list(got)
        except ValueError:                  # 有一個不行的話，就一個一個試
            for c, at in got.items():
                try:
                    d.set({**d.spot, c: at})
                    good.append(c)
                except ValueError as e:
                    bad.append(str(e))
        t = tr("找到 %d 張標籤：%s") % (len(good), tr("、").join(good)) if good else tr("沒有找到能用的標籤")
        return "\n".join([t] + bad), bool(bad) or not good

    def read(self):
        """手臂不動，兩台鏡頭現在看得到的標籤。"""
        v = self.v
        use = [r for r in ("out", "hand") if r in v.cams and v.lens.get(r) and v.cal and (r == "hand" or v.cal["out"])]
        v.need_cal(*(use or ["hand"]))
        box = []

        def go():
            q, got = list(self.p.r.fb), {}
            for r in use:                                       # 手臂鏡頭比較近，所以用它的結果
                got.update(self.G.find(v.snap(r), v.H.camera(v.cal, r, q), v.lens[r], v.cal))
            box.append(self.keep(got))

        def done():
            v.later.append(lambda: self.changed(*box[0]))
            return box[0][0].split("\n")[0]
        self.p.work(tr("拍照中"), go, done)

    def scan(self):
        """手臂鏡頭左右掃過桌面，看到標籤就停在上面量準。"""
        v, p, G = self.v, self.p, self.G
        v.need_cal("hand")
        a, b = C.TAG_SWEEP
        todo = G.sweeps(v.lens["hand"], v.cal)
        secs = len(todo) * ((b - a) / C.VMAX[0] + 6) / (p.pct / 100)
        if not v.ready_to_move(tr("手臂會左右轉 (A1 從 %.0f 到 %.0f 度) 找標籤，鏡頭離桌面大約 30 ~ 40 cm，大約 %.0f 秒。\n這個範圍裡不能有人、支架或比較高的東西。都找到了可以按「中止」，找到的會留著") % (a, b, secs)):
            return
        p.idle()
        box = []

        def go():
            got = {}
            try:
                self.sweep(todo, got)
            finally:
                if got or not p.halt.is_set():
                    box.append(self.keep(got))
                    v.later.append(lambda: self.changed(*box[0]))
        p.work(tr("找標籤中"), go, lambda: box[0][0].split("\n")[0])

    def sweep(self, todo, got):
        v, p, G, H, cam = self.v, self.p, self.G, self.v.H, self.v.lens["hand"]
        import numpy as np
        from . import grasp
        X, c, r = np.array(v.cal["hand"]), v.cams["hand"], p.r
        eye = [k[3] for k in v.cal["out"][:3]] if v.cal["out"] else None
        around = (list(v.near) if v.found else []) + v.places.all()

        def go_to(q):
            for k in G.travel(r.command(), q, around, eye):
                if p.halt.is_set():
                    raise RuntimeError(tr("已停止"))
                r.move_joints(k)
        for i, q in enumerate(todo):
            ends = sorted(C.TAG_SWEEP, key=lambda e: abs(e - r.command()[0]))
            a, b = [[e] + list(q[1:]) for e in ends]
            if grasp._hits(a, b, None, around, np.zeros(3), eye):               # 會碰到東西，這一圈跳過
                continue
            p.homing_step(tr("找標籤 %d / %d　已找到：%s") % (i + 1, len(todo), tr("、").join(got) or "-"))
            r.speed, seen, last = 1.0, {}, [None]
            go_to(a)

            def watch():
                if not v.room:
                    if c.count == last[0]:
                        return
                    last[0] = c.count
                fb = list(r.fb)
                for n, at in G.find(c.view() if v.room else c.frame, H.camera(v.cal, "hand", fb), cam, v.cal, True).items():
                    if n not in got:
                        seen[n] = at
            r.start_joints(b)
            r.wait(poll=watch)
            for n, at in sorted(seen.items(), key=lambda k: abs(k[1][1] - fk(r.fb)[1])):
                go_to(H.look(X, *at, 0.0, r.command()))
                time.sleep(.2 if v.room else .8)                                # 等手臂不晃
                fb = list(r.fb)
                at = G.find(v.snap("hand"), H.camera(v.cal, "hand", fb), cam, v.cal).get(n)
                if at:
                    got[n] = at
                    p.homing_step(tr("找標籤 %d / %d　已找到：%s") % (i + 1, len(todo), tr("、").join(got)))
