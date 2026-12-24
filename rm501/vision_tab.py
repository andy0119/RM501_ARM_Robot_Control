"""面板的「鏡頭」分頁：拍校正板算座標、外面鏡頭找物體、手臂鏡頭靠近確認。計算在 handeye.py。
   模擬時用電腦畫的桌面練習。手臂要動的時候都會先問。"""
from .lang import tr
import os
import re
import subprocess
import sys
import time
import tkinter as tk
from tkinter import messagebox
from . import config as C
from . import path as P
from .kinematics import fk, ik, route

BG, CARD, KEY, ON, GREEN, TXT, DIM, AMBER, BAD = "#1c2127", "#272e36", "#3a4550", "#e8812a", "#2e9e5b", "#eef2f5", "#93a1ae", "#e0a526", "#ff8f8f"
F = "Microsoft JhengHei UI"
ROLES = ("out", "hand")
ABOVE = .05                                 # 「移到上方」停在物體上面多高 (m)
FAR = 10.0                                  # 兩台鏡頭看到的位置差超過幾 mm 要提醒


class VisionTab:
    def __init__(self, panel, box):
        self.p, self.box, self.H = panel, box, None
        self.cams, self.lens, self.room = {}, {}, None
        self.shots, self.outs = [], []
        self.cal, self.empty, self.found, self.sel, self.good = None, None, [], None, None
        self.draws, self.due, self.imgs, self.ready, self.later = {}, 0.0, {}, False, []
        btn, row = panel.btn, self.row
        v = tk.Frame(box, bg=CARD)
        v.pack(fill="x", pady=(2, 0))
        self.head, self.cv = {}, {}
        for r, n in (("out", tr("外面鏡頭")), ("hand", tr("手臂鏡頭"))):
            f = tk.Frame(v, bg=CARD)
            f.pack(side="left", padx=2)
            self.head[r] = tk.Label(f, text=n, bg=CARD, fg=ON, font=(F, 10, "bold"), anchor="w")
            self.head[r].pack(fill="x")
            self.cv[r] = tk.Canvas(f, width=290, height=217, bg="#0d1014", highlightthickness=0)
            self.cv[r].pack()
        self.cv["out"].bind("<Button-1>", self.click)
        self.num = row(tr("準備"))
        self.link = self.add(tr("接上鏡頭"), self.connect, GREEN)
        self.add(tr("鏡頭校正"), self.open_lens)
        self.add(tr("安裝套件"), self.install)
        self.count = row(tr("1 算座標"))
        for t, f, c in ((tr("拍這個姿勢"), self.shoot, KEY), (tr("自動拍"), self.auto, GREEN), (tr("計算"), self.solve, GREEN), (tr("重來"), self.reset, KEY)):
            self.add(t, f, c)
        self.where = row(tr("2 找物體"))
        tk.Label(self.line, text=tr("高度 mm"), bg=CARD, fg=DIM, font=(F, 10)).pack(side="left", padx=(2, 2))
        self.tall = tk.StringVar(value="24")
        panel.entry(self.line, self.tall, 5).pack(side="left")
        self.add(tr("拍空桌面"), self.shoot_empty)
        self.add(tr("找物體"), self.search, GREEN)
        self.sure = row(tr("3 確認"))
        for t, f, c in ((tr("手臂鏡頭確認"), self.confirm, GREEN), (tr("移到上方"), self.above, KEY), (tr("寫進程式"), self.write, KEY)):
            self.add(t, f, c)
        self.note = tk.Label(box, text="", bg=CARD, fg=TXT, font=(F, 10), anchor="nw", justify="left", wraplength=580)
        self.note.pack(fill="both", expand=True, padx=4, pady=4)

    # ---------- 畫面 ----------
    def row(self, name):
        f = self.line = tk.Frame(self.box, bg=CARD)
        f.pack(fill="x", pady=(4, 0))
        tk.Label(f, text=name, bg=CARD, fg=ON, font=(F, 11, "bold"), width=8, anchor="w").pack(side="left")
        s = tk.Label(f, text="", bg=CARD, fg=DIM, font=(F, 10), anchor="e")
        s.pack(side="right", padx=4)
        return s

    def add(self, text, cmd, color=KEY):
        b = self.p.btn(self.line, text, lambda: self.p.try_(cmd), color, 10, pady=2)
        b.pack(side="left", padx=2, ipadx=4)
        return b

    def tell(self, text, color=TXT):
        self.note.configure(text=text, fg=color)

    def open(self):
        """第一次切到這一頁：載入計算程式，模擬時直接接上練習用的鏡頭。"""
        if self.ready:
            return
        self.load()
        self.ready = True
        if self.p.sim:
            self.connect()
        else:
            self.tell(tr("先按「接上鏡頭」。每台鏡頭第一次都要先做「鏡頭校正」"))

    def load(self):
        if self.H is None:
            try:
                from . import handeye
            except ImportError as e:
                raise RuntimeError(tr("還沒安裝影像套件，請按「安裝套件」(%s)") % e)
            import cv2
            cv2.setNumThreads(2)            # 留一點電腦速度給手臂的控制迴圈
            self.H, self.cal = handeye, None if self.p.sim else handeye.load()
        return self.H

    def tick(self):
        """由面板定時呼叫。只有這一頁開著才更新畫面。出錯不能影響面板其他部分。"""
        try:
            while self.later:               # 背景做完後要更新畫面的事，只能在這裡做
                self.later.pop(0)()
            self.draw()
        except Exception as e:
            self.tell(str(e), BAD)

    def draw(self):
        now = time.monotonic()
        if not self.ready or not self.box.winfo_ismapped() or now < self.due:
            return
        self.due = now + (.6 if self.room else .15)
        self.count.configure(text=tr("手臂 %d 張、外面 %d 張") % (len(self.shots), len(self.outs)) + (tr("　已算好") if self.cal else ""),
                             fg="#5fd38d" if self.cal else DIM)
        for r in ROLES:
            c, cv = self.cams.get(r), self.cv[r]
            if not c:
                continue
            img = c.view() if self.room else c.frame
            if img is None or not self.room and c.error:
                cv.delete("all")
                cv.create_text(145, 108, text=(not self.room and c.error) or tr("等待影像…"), fill=AMBER, width=270)
                continue
            self.paint(r, img)

    def paint(self, r, img):
        from .camera import ppm, shrink
        cv, k = self.cv[r], min(290 / img.shape[1], 217 / img.shape[0])
        self.imgs[r] = tk.PhotoImage(data=ppm(shrink(img, 290, 217)))
        cv.delete("all")
        cv.create_image(0, 0, image=self.imgs[r], anchor="nw")
        if r == "out":
            for i, t in enumerate(self.found):
                col = "#39ff88" if t is self.sel else "#ffd23c"
                if len(t.edge) > 2:
                    cv.create_polygon(*[float(v) * k for v in t.edge[::max(1, len(t.edge) // 60)].ravel()], fill="", outline=col, width=2)
                x, y = t.edge.mean(0) * k
                cv.create_text(x, y, text=str(i + 1), fill=col, font=(F, 12, "bold"))
        elif self.good and self.draws.get("q") and max(abs(a - b) for a, b in zip(self.p.r.fb, self.draws["q"])) < .3:
            cv.create_polygon(*[float(v) * k for v in self.good.edge[::max(1, len(self.good.edge) // 60)].ravel()], fill="", outline="#39ff88", width=2)

    # ---------- 準備 ----------
    def connect(self):
        self.p.idle()
        if self.cams and not self.room:
            self.release()
            return
        H = self.load()
        if self.p.sim:                      # 手臂是模擬的，鏡頭也要是模擬的，座標才對得起來
            self.room = H.Room()
            self.cams, self.lens = {r: SimCam(self.room, r, self.p) for r in ROLES}, dict(self.room.cams)
            self.num.configure(text=tr("模擬鏡頭"))
            self.tell(tr("這是練習。按「自動拍」讓手臂換姿勢拍校正板，再按「計算」"))
            return
        self.p.close_cams()
        self.lens = {r: H.lens(r) for r in ROLES}
        box = {}

        def go():
            from . import camera
            found = camera.find()
            for r in ROLES:
                if r in found:
                    try:
                        box[r] = camera.Camera(found[r])
                    except Exception as e:
                        box["bad"] = tr("相機開不起來，請先關掉 pylon Viewer、MATLAB 或 3_camera.py (%s)") % str(e)[:80]

        def done():
            bad = box.pop("bad", None)
            self.later.append(lambda: self.attach(box))
            if not box:
                raise RuntimeError(bad or tr("找不到相機，請按上方「連線」檢查"))
            return bad or tr("鏡頭已接上")
        self.p.work(tr("連接相機中…"), go, done)

    def attach(self, box):
        if not self.p.alive:
            for c in box.values():
                c.close()
            return
        self.cams = box
        if not box:
            return
        self.link.configure(text=tr("放開鏡頭"))
        need = [n for r, n in (("out", tr("外面鏡頭")), ("hand", tr("手臂鏡頭"))) if r in box and not self.lens[r]]
        self.tell(tr("還沒做鏡頭校正：%s。按「鏡頭校正」，每台大約拍 15 張") % tr("、").join(need) if need else tr("把校正板平放在桌上，兩台鏡頭都要看得到，之後不要再動它"), AMBER if need else TXT)

    def release(self):
        """放開相機，讓別的視窗可以用。"""
        if self.room:
            return
        for c in self.cams.values():
            c.close()
        self.cams = {}
        self.link.configure(text=tr("接上鏡頭"))

    def open_lens(self):
        """鏡頭校正在另一個視窗做，所以要先放開相機。"""
        self.p.idle()
        self.p.close_cams()
        self.release()
        subprocess.Popen([sys.executable, os.path.join(C._HERE, "4_calibrate.py")], cwd=C._HERE)
        self.tell(tr("在新的視窗校正鏡頭，兩台都存檔後關掉它，再按「接上鏡頭」"))

    def install(self):
        from . import links
        box = []

        def go():
            box.append(links.install("numpy", "opencv-python", "pypylon"))

        def done():
            ok, t = box[0]
            if not ok:
                raise RuntimeError(tr("安裝失敗: ") + t)
            return tr("安裝完成")
        self.p.work(tr("正在安裝 %s，可能要幾分鐘…") % "opencv-python, pypylon", go, done)

    # ---------- 拍照 ----------
    def arm_ok(self):
        if self.p.r.fault:
            raise RuntimeError(self.p.r.fault)
        if not hasattr(type(self.p.r), "command"):
            raise RuntimeError(tr("現在是底板模式，請先切回手臂"))

    def need(self, *roles):
        self.p.idle()
        self.open()
        self.arm_ok()
        for r in roles:
            n = tr("外面鏡頭") if r == "out" else tr("手臂鏡頭")
            if r not in self.cams:
                raise RuntimeError(tr("%s還沒接上，請按「接上鏡頭」") % n)
            if not self.lens.get(r):
                raise RuntimeError(tr("%s還沒做鏡頭校正，請按「鏡頭校正」") % n)

    def snap(self, role):
        """拍一張新的 (不是剛才留下來的)。"""
        c = self.cams[role]
        if self.room:
            return c.view()
        n, end = c.count, time.monotonic() + 3
        while c.count < n + 2:
            if c.error or time.monotonic() > end:
                raise RuntimeError(c.error or tr("收不到影像"))
            time.sleep(.02)
        img, (w, h) = c.frame, self.lens[role][2]
        if img.shape[:2] != (h, w):
            raise RuntimeError(tr("影像大小和鏡頭校正時不同，請重做鏡頭校正"))
        return img

    def board(self, role, q):
        """拍校正板。看不到或角點太少回傳 None。"""
        from . import charuco as Q
        s = Q.find(self.snap(role))
        return self.H.Shot(s, q, self.lens[role]) if s and len(s.ids) >= Q.MIN else None

    def take(self):
        """目前姿勢兩台各拍一張，回傳 (手臂拍到嗎, 外面拍到嗎)。"""
        q = list(self.p.r.fb)
        got = []
        for r, keep in (("hand", self.shots), ("out", self.outs)):
            s = self.board(r, q) if r in self.cams and self.lens.get(r) else None
            if s:
                keep.append(s)
            got.append(bool(s))
        del self.outs[:-5]                  # 外面鏡頭和板子都不動，留幾張就夠
        return got

    def fresh(self):
        """開始拍新的校正板：桌面改回校正板 (模擬)。"""
        if self.room:
            self.room.show = "board"

    def shoot(self):
        self.need("hand")
        self.fresh()
        box = []

        def done():
            a, b = box[0]
            return tr("手臂鏡頭：%s　外面鏡頭：%s") % tuple(tr("拍到了") if v else tr("看不到板子") for v in (a, b))
        self.p.work(tr("拍照中"), lambda: box.append(self.take()), done)

    def ready_to_move(self, why):
        """手臂要動之前的檢查和詢問。"""
        if not self.p.r.enabled:
            raise RuntimeError(self.p.r.fault or tr("請先按上方的「馬達」開啟"))
        return self.p.sure() and messagebox.askyesno(tr("手臂要動了"), why + tr("\n\n速度 %d%%。手臂和鏡頭周圍淨空，有人守在急停旁？") % self.p.pct)

    def drive(self, q):
        """在背景走到 q，會碰到桌面就先抬高。"""
        r = self.p.r
        r.speed = 1.0
        for k in route(r.command(), q):
            if self.p.halt.is_set():
                raise RuntimeError(tr("已停止"))
            r.move_joints(k)
        end = time.monotonic() + (.2 if self.room else .8)          # 等手臂不晃
        while time.monotonic() < end:
            if self.p.halt.is_set():
                raise RuntimeError(tr("已停止"))
            time.sleep(.02)

    def auto(self):
        """手臂自己換姿勢拍校正板。要先看得到板子，才知道板子在哪裡。"""
        self.need("hand")
        self.fresh()
        H, p = self.H, self.p
        if not self.ready_to_move(tr("手臂會換 14 個姿勢拍校正板，夾爪會左右自轉 90 度，相機線要夠長。\n1. 校正板平放在桌上，外面鏡頭看得到\n2. 夾爪上沒有夾東西")):
            return
        p.idle()

        def go():
            import numpy as np
            X = np.array(self.cal["hand"]) if self.cal else H.nominal("hand")
            q = p.r.command()
            see = self.board("hand", list(p.r.fb))
            if see:
                B = H.hand(see.q) @ X @ see.T
            else:                           # 手臂鏡頭還沒看到，就用外面鏡頭估計板子的位置
                s = self.board("out", q) if "out" in self.cams and self.lens.get("out") else None
                if not s:
                    raise RuntimeError(tr("兩台鏡頭都看不到校正板。請把板子移到外面鏡頭下面，或把手臂鏡頭移到板子上方"))
                see, B = s, (np.array(self.cal["out"]) if self.cal and self.cal["out"] else H.nominal("out")) @ s.T
            size = tuple(H.Q.SIZES[see.board][k] * H.Q.SIZES[see.board][2] / 1000 for k in (0, 1))
            # 還沒校正時估得不準，板子一定平放在桌面，所以只留位置和方向
            z = B[:3, 0] * (1, 1, 0)
            B2 = np.eye(4)
            B2[:3, 0] = z / np.linalg.norm(z)
            B2[:3, 2] = (0, 0, -1)
            B2[:3, 1] = np.cross(B2[:3, 2], B2[:3, 0])
            mid = np.array([size[0] / 2, size[1] / 2, 0])
            B2[:3, 3] = (B[:3, :3] @ mid + B[:3, 3]) * (1, 1, 0) - B2[:3, :3] @ mid
            todo = H.poses(X, B2, size, q)
            if len(todo) < H.LEAST:
                raise RuntimeError(tr("這個位置能拍的姿勢太少。請把校正板移到手臂前方 35 ~ 48 cm"))
            self.shots, self.outs = [], []
            for i, t in enumerate(todo):
                p.homing_step(tr("拍校正板 %d / %d　(手臂拍到 %d 張，外面 %d 張)") % (i + 1, len(todo), len(self.shots), len(self.outs)))
                self.drive(t)
                self.take()
        p.work(tr("自動拍校正板"), go, lambda: tr("拍完了：手臂 %d 張、外面 %d 張。按「計算」") % (len(self.shots), len(self.outs)))

    def reset(self):
        self.p.idle()
        self.shots, self.outs, self.found, self.sel, self.good = [], [], [], None, None
        self.fresh()
        self.tell(tr("已清掉照片。上次算好的座標還在，重新「計算」才會換掉") if self.cal else tr("已清掉照片"))

    def solve(self):
        self.p.idle()
        H, box = self.load(), []

        def done():
            c = self.cal = box[0]
            self.found, self.sel, self.good, self.empty = [], None, None, None
            if not self.room:
                H.save(c)
            ok = c["error_mm"] <= H.OKAY
            t = tr("手臂鏡頭平均誤差 %.1f mm (%s)，用了 %d 張%s") % (c["error_mm"], tr("很好") if c["error_mm"] <= H.GOOD else tr("可以用") if ok else tr("偏大，請重拍"),
                                                      c["photos"], tr("，丟掉 %d 張不準的") % c["dropped"] if c["dropped"] else "")
            t += tr("\n外面鏡頭誤差 %.1f mm") % c["out_error_mm"] if c["out"] else tr("\n外面鏡頭沒有拍到板子，還不能用來找物體")
            t += tr("\n這是練習，沒有存檔") if self.room else tr("\n已存檔。鏡頭、外面的支架或底板動過，就要重新拍")
            self.later.append(lambda: self.tell(t, TXT if ok else AMBER))
            return tr("座標算好了")
        self.p.work(tr("計算中…"), lambda: box.append(H.solve(list(self.shots), list(self.outs))), done)

    # ---------- 找物體 ----------
    def height(self):
        try:
            v = float(self.tall.get())
        except ValueError:
            v = -1
        if not 0 <= v <= 200:
            raise ValueError(tr("物體高度填 0 ~ 200 mm"))
        return v / 1000

    def need_cal(self, *roles):
        self.need(*roles)
        if not self.cal:
            raise RuntimeError(tr("還沒算座標，請先做「1 算座標」"))

    def shoot_empty(self):
        self.need("out")
        if self.room:
            self.room.show = "none"

        def go():
            self.empty = self.snap("out").copy()
        self.p.work(tr("拍照中"), go, tr("已記住空桌面。放上物體後按「找物體」。拍的時候手臂不要擋到畫面"))

    def search(self):
        self.need_cal("out")
        h, H = self.height(), self.H
        if self.room:
            self.room.show = "cubes"

        def go():
            q = list(self.p.r.fb)
            self.found = H.things(self.snap("out"), H.camera(self.cal, "out", q), self.lens["out"], self.cal, h, self.empty)
            self.sel, self.good = self.found[0] if self.found else None, None

        def done():
            self.later.append(self.list)
            return tr("找到 %d 個物體") % len(self.found)
        self.p.work(tr("找物體中"), go, done)

    def list(self):
        if not self.found:
            self.tell(tr("沒有找到完整的物體。只露出一部分的不算。先拿走物體按「拍空桌面」會比較準"), AMBER)
            return
        say = lambda t: "X %.0f  Y %.0f  %.0f x %.0f mm  %.0f°" % (t.x * 1000, t.y * 1000, *t.size, t.angle)
        t = "\n".join("%s %d　%s" % ("▶" if v is self.sel else "　", i + 1, say(v)) for i, v in enumerate(self.found[:5]))
        if self.good:
            d = self.gap()
            t += tr("\n手臂鏡頭確認：%s　(和外面鏡頭差 %.1f mm)") % (say(self.good), d)
            if d > FAR:
                t += tr("\n差太多了。物體可能被移動過，或要重新算座標")
        else:
            t += tr("\n點左邊畫面可以選別的物體，再按「手臂鏡頭確認」")
        self.tell(t, AMBER if self.good and self.gap() > FAR else TXT)

    def gap(self):
        return ((self.good.x - self.sel.x) ** 2 + (self.good.y - self.sel.y) ** 2) ** .5 * 1000

    def click(self, e):
        """點外面鏡頭的畫面選物體。"""
        if self.p.busy or not self.found:
            return
        img = self.imgs.get("out")
        k = img.width() / self.lens["out"][2][0]
        self.sel = min(self.found, key=lambda t: (t.edge.mean(0)[0] * k - e.x) ** 2 + (t.edge.mean(0)[1] * k - e.y) ** 2)
        self.good = None
        self.list()

    # ---------- 確認、移動 ----------
    def confirm(self):
        """手臂鏡頭移到物體前面再量一次。只看到一部分時會往那邊移，再拍一次。"""
        self.need_cal("hand")
        if not self.sel:
            raise RuntimeError(tr("請先按「找物體」"))
        H, s, p = self.H, self.sel, self.p
        import numpy as np
        X, h = np.array(self.cal["hand"]), s.h
        first = H.look(X, s.x, s.y, s.z - h / 2, p.r.command())             # 到不了的話現在就說
        if not self.ready_to_move(tr("手臂鏡頭會移到物體前面，離桌面大約 30 cm")):
            return
        p.idle()

        def go():
            self.good, t, q = None, s, first
            for again in (True, False):
                self.drive(q)
                now = list(p.r.fb)
                img, T = self.snap("hand"), H.camera(self.cal, "hand", now)
                near = lambda v: (v.x - s.x) ** 2 + (v.y - s.y) ** 2
                got = H.things(img, T, self.lens["hand"], self.cal, h)
                got = [v for v in got if near(v) < .03 ** 2]
                if got:
                    self.draws["q"], self.good = now, min(got, key=near)
                    return
                part = H.things(img, T, self.lens["hand"], self.cal, h, cut=True)
                if not (again and part):
                    break
                t = min(part, key=near)
                q = H.look(X, t.x, t.y, t.z - h / 2, p.r.command())
            raise RuntimeError(tr("手臂鏡頭沒有看到完整的物體。物體太大，或位置差太多"))

        def done():
            self.later.append(self.list)
            return tr("確認完成")
        p.work(tr("手臂鏡頭確認中"), go, done)

    def target(self):
        t = self.good or self.sel
        if not t:
            raise RuntimeError(tr("請先按「找物體」"))
        return t

    def above(self):
        """夾爪移到物體正上方 5 cm，並轉到夾得到短邊的方向。"""
        self.need_cal()
        t = self.target()
        q = ik(t.x, t.y, t.z + ABOVE, None, t.roll())
        if self.ready_to_move(tr("夾爪會移到物體上方 %.0f cm") % (ABOVE * 100) + ("" if self.good else tr("。還沒用手臂鏡頭確認過，位置可能差幾 mm"))):
            self.p.move(q)

    def write(self):
        """把物體的位置寫成點位，路徑程式可以直接用。高度是物體的一半。"""
        p, t = self.p, self.target()
        z = t.z - t.h / 2
        q = ik(t.x, t.y, z, None, t.roll())                                 # 到不了的話現在就說
        base, _ = P.frame_at(p.text(), p.cur_line(), p.start()[0])
        x, y, z = P.to_base(t.x, t.y, z, base)
        n = 1 + max([int(m) for m in re.findall(r"(?mi)^\s*P(\d+)\s*=", p.text())] or [0])
        p.insert("P%d = {X %.1f, Y %.1f, Z %.1f, RX %.1f, RY %.1f}" % (n, x * 1000, y * 1000, z * 1000, q[4], -fk(q)[3]))
        p.say(tr("已寫進程式：P%d") % n)


class SimCam:
    """模擬鏡頭：照手臂現在的姿勢畫出看到的桌面。"""
    error = None

    def __init__(self, room, role, panel):
        self.room, self.role, self.p = room, role, panel

    def view(self):
        with self.room.lock:
            return self.room.view(self.role, self.p.r.fb)
