"""面板的「鏡頭」分頁 (接上鏡頭、鏡頭校正) 和「任務」裡的「手動夾取」 (算座標、找物體、夾取)。計算在 handeye.py。
   模擬時先用電腦畫的桌面練習，也可以接上真的鏡頭看。手臂要動的時候都會先問。"""
from .lang import tr
import importlib.util
import os
import re
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox
from . import config as C
from . import path as P
from .kinematics import fk, route
from .look import AMBER, BAD, CARD, DIM, F, KEY, MOVE, OK, ON, SCREEN, TXT, wrap

ROLES = ("out", "hand")
NAME = {"out": tr("外面鏡頭"), "hand": tr("手臂鏡頭")}
RATES = (10, 15, 30, 60)                    # 追蹤時可以選的每秒張數
STILL = .003                                # 移動得比這慢就當成停著 (m/s)
FAR = 10.0                                  # 兩台鏡頭看到的位置差超過幾 mm 要提醒


class VisionTab:
    class Unseen(RuntimeError):
        """手臂鏡頭沒有看到物體。"""

    def __init__(self, panel, box):
        self.p, self.H = panel, None
        self.cams, self.lens, self.room = {}, {}, None
        self.shots, self.outs = [], []
        self.cal, self.empty, self.found, self.sel, self.good = None, None, [], None, None
        self.near, self.ways, self.pick, self.why, self.around = [], [], 0, "", []      # 旁邊的東西、夾法、選第幾種、不能夾的原因
        self.way_there, self.steps, self.secs = [], [], 0.0       # 自動產生的路徑
        self.to = None                      # 這一次改放到哪裡 (x, y) m。False = 夾著不放，None = 照放置點
        self.places, self.drop, self.way_drop, self.more, self.spots = None, None, [], [], None       # 放置點、放下的姿勢、去放的路徑
        self.fps, self.follow, self.stat, self.moving = C.TRACK_FPS, None, (0.0, 0.0, 0.0), 0.0
        self.draws, self.due, self.imgs, self.ready, self.later = {}, 0.0, {}, False, []
        self.pw, self.ph = (400, 300) if box.winfo_screenwidth() >= 1600 and box.winfo_screenheight() >= 1000 else (290, 217)      # 畫面大小
        self.drawn = None, (), []
        self.sets = []                      # [(哪一頁, {角色: 標題}, {角色: 畫面})]，兩頁都有畫面，只更新看得到的那一頁
        self.eyes(box)
        self.num = self.row(tr("準備"))
        self.link = self.add(tr("接上鏡頭"), self.connect)
        self.add(tr("鏡頭校正"), self.open_lens)
        self.setup = self.add(tr("安裝套件"), self.install)
        self.offer()
        self.note = self.words(box)

    def finder(self, box):
        """「任務」裡的「手動夾取」。"""
        self.page = box
        self.eyes(box)
        self.sets[1][2]["out"].bind("<Button-1>", self.click)
        self.count = self.row(tr("1 算座標"))
        for t, f, c in ((tr("拍這個姿勢"), self.shoot, KEY), (tr("自動拍"), self.auto, MOVE), (tr("計算"), self.solve, KEY), (tr("重來"), self.reset, KEY)):
            self.add(t, f, c)
        self.where = self.row(tr("2 找物體"))
        tk.Label(self.line, text=tr("高度 mm"), bg=CARD, fg=DIM, font=(F, 10)).pack(side="left", padx=(2, 2))
        self.tall = tk.StringVar(value="24")
        self.p.entry(self.line, self.tall, 5).pack(side="left")
        self.add(tr("拍空桌面"), self.shoot_empty)
        self.color = self.add("", self.ask_color)
        self.choose_color(None)
        self.add(tr("找物體"), self.search)
        self.chase = self.add(tr("追蹤"), self.toggle_follow)
        self.speed = self.add("%d fps" % self.fps, self.next_rate)
        self.row(tr("3 確認"))
        self.add(tr("手臂鏡頭確認"), self.confirm, MOVE)
        self.row(tr("4 夾取"))
        for t, f, c in ((tr("換夾法"), self.next_way, KEY), (tr("移到前面"), self.above, MOVE), (tr("放置點"), self.open_spots, KEY), (tr("去夾"), self.pickup, MOVE), (tr("寫進程式"), self.write, KEY)):
            self.add(t, f, c)
        self.news = self.words(box)

    # ---------- 畫面 ----------
    def eyes(self, box):
        """兩台鏡頭的畫面。"""
        v, head, cv = tk.Frame(box, bg=CARD), {}, {}
        v.pack(fill="x", pady=(2, 0))
        for r in ROLES:
            f = tk.Frame(v, bg=CARD)
            f.pack(side="left", padx=2)
            head[r] = tk.Label(f, text=NAME[r], bg=CARD, fg=TXT, font=(F, 10, "bold"), anchor="w")
            head[r].pack(fill="x")
            cv[r] = tk.Canvas(f, width=self.pw, height=self.ph, bg=SCREEN, highlightthickness=0)
            cv[r].pack()
        self.sets.append((box, head, cv))

    def words(self, box):
        n = wrap(tk.Label(box, text="", bg=CARD, fg=TXT, font=(F, 10), anchor="nw", justify="left", wraplength=580))
        n.pack(fill="both", expand=True, padx=4, pady=4)
        return n

    def row(self, name):
        f = self.line = tk.Frame(self.sets[-1][0], bg=CARD)
        f.pack(fill="x", pady=(4, 0))
        tk.Label(f, text=name, bg=CARD, fg=TXT, font=(F, 11, "bold"), width=8, anchor="w").pack(side="left")
        s = tk.Label(f, text="", bg=CARD, fg=DIM, font=(F, 10), anchor="e")
        s.pack(side="right", padx=4)
        return s

    def add(self, text, cmd, color=KEY):
        b = self.p.btn(self.line, text, lambda: self.p.try_(cmd), color, 10, pady=2)
        b.pack(side="left", padx=2, ipadx=4)
        return b

    def tell(self, text, color=TXT):
        """「鏡頭」那一頁下面的說明。"""
        self.note.configure(text=text, fg=color)

    def show(self, text, color=TXT):
        """「手動夾取」下面的說明。"""
        self.news.configure(text=text, fg=color)

    def hint(self):
        """打開「手動夾取」時，先說要做什麼。"""
        if self.found or self.follow:
            return
        bare = [NAME[r] for r in ROLES if r in self.cams and not self.lens.get(r)]
        t = (tr("還沒接上鏡頭，請先到「鏡頭」按「接上鏡頭」") if not self.cams else tr("還沒做鏡頭校正：%s。請先到「鏡頭」按「鏡頭校正」") % tr("、").join(bare) if bare else
             tr("填物體高度，先拿走物體按「拍空桌面」，再放上物體按「找物體」") if self.cal else
             tr("鏡頭是真的，手臂還是模擬的。要先算座標，請按上方「連線」接上真機") if self.blind else
             tr("第一次要先算座標，程式才知道畫面上的東西在手臂的哪裡。\n校正板平放在桌上，兩台鏡頭都要看得到，之後不要再動它。按「自動拍」，再按「計算」"))
        self.show(t, TXT if self.cams and not bare and (self.cal or not self.blind) else AMBER)

    def open(self):
        """切到這一頁：第一次先載入計算程式。模擬時先接上練習用的鏡頭。"""
        self.load()
        if self.p.sim and not self.cams:
            self.practice()
        if not self.ready and not self.p.sim:
            self.tell(tr("先按「接上鏡頭」。每台鏡頭第一次都要先做「鏡頭校正」"))
        self.ready = True

    def load(self):
        if self.H is None:
            try:
                from . import handeye
            except ImportError as e:
                raise RuntimeError(tr("還沒安裝影像套件，請到「鏡頭」按「安裝套件」(%s)") % e)
            import cv2
            cv2.setNumThreads(2)            # 留一點電腦速度給手臂的控制迴圈
            self.H = handeye
            self.use(None)
        return self.H

    def use(self, room):
        """換成練習鏡頭 (room) 或真鏡頭 (None)。座標、放置點、照片都是各自的，不能混在一起。"""
        from . import places
        self.room, self.cams, self.lens = room, {}, {}
        self.cal = None if room else self.H.load()
        self.places = places.Places(None if room else places.FILE, keep=not self.p.sim)        # 手臂是模擬的，就不改存檔
        self.shots, self.outs, self.empty = [], [], None
        self.found, self.near, self.sel, self.good, self.ways, self.way_there, self.why = [], [], None, None, [], [], ""

    def practice(self):
        """接上練習用的鏡頭：電腦畫的桌面。"""
        room = self.load().Room()
        self.use(room)
        self.cams, self.lens = {r: SimCam(room, r, self.p) for r in ROLES}, dict(room.cams)
        self.tell(tr("這是電腦畫的練習畫面。要看真的鏡頭就按「接上鏡頭」，手臂不用接，馬達也不用開"))

    @property
    def blind(self):
        """鏡頭是真的，手臂是模擬的：不知道真的手臂在哪裡，所以也不知道手臂鏡頭在哪裡。"""
        return self.p.sim and not self.room

    def posed(self):
        if self.blind:
            raise RuntimeError(tr("現在的手臂是模擬的，不知道真的手臂在哪裡。請先按上方「連線」接上真機，馬達可以不用開"))

    def tick(self):
        """由面板定時呼叫。只有這一頁開著才更新畫面。出錯不能影響面板其他部分。"""
        try:
            while self.later:               # 背景做完後要更新畫面的事，只能在這裡做
                self.later.pop(0)()
            self.draw()
        except Exception as e:
            self.tell(str(e), BAD)
            self.show(str(e), BAD)

    def draw(self):
        now, on = time.monotonic(), next((k for k in self.sets if k[0].winfo_ismapped()), None)
        if not self.ready or not on or now < self.due:
            return
        self.due = now + (.6 if self.room else .15)
        self.num.configure(text=tr("模擬鏡頭") if self.room else "")
        self.count.configure(text=tr("手臂 %d 張、外面 %d 張") % (len(self.shots), len(self.outs)) + (tr("　已算好") if self.cal else ""),
                             fg=OK if self.cal else DIM)
        if self.follow:
            self.show_follow()
        for r in ROLES:
            c, cv = self.cams.get(r), on[2][r]
            on[1][r].configure(text=(tr("%s　模擬畫面") if self.room else tr("%s　實際畫面") if c else "%s") % NAME[r], fg=TXT)
            img = None if not c else c.view() if self.room else c.frame
            if img is None or not self.room and c.error:
                cv.delete("all")
                cv.create_text(self.pw / 2, self.ph / 2, text=tr("還沒接上") if not c else (not self.room and c.error) or tr("等待影像…"), fill=AMBER, width=self.pw - 20)
                continue
            self.paint(r, img, cv, on is self.sets[1])

    def paint(self, r, img, cv, marks):
        """marks = 要不要畫出找到的物體。"""
        from .camera import ppm, shrink
        k = min(self.pw / img.shape[1], self.ph / img.shape[0])
        self.imgs[r] = tk.PhotoImage(data=ppm(shrink(img, self.pw, self.ph)))
        cv.delete("all")
        cv.create_image(0, 0, image=self.imgs[r], anchor="nw")
        if not marks:
            return
        if r == "out":
            for i, t in enumerate(self.found):
                col = "#39ff88" if t is self.sel else "#ffd23c"
                if len(t.edge) > 2:
                    cv.create_polygon(*[float(v) * k for v in t.edge[::max(1, len(t.edge) // 60)].ravel()], fill="", outline=col, width=2)
                x, y = t.edge.mean(0) * k
                cv.create_text(x, y, text=str(i + 1), fill=col, font=(F, 12, "bold"))
            if self.ways and not self.follow and self.cal["out"] and self.lens.get("out"):
                import numpy as np
                g, T = self.ways[self.pick], np.array(self.cal["out"])
                for f in g.fingers():                   # 兩隻手指會放在哪裡
                    p = self.H.to_pixel(T, self.lens["out"], np.column_stack([f, [g.z] * 4])) * k
                    cv.create_polygon(*[float(v) for v in p.ravel()], fill="", outline="#5ab8ff", width=2)
        elif self.good and self.draws.get("q") and max(abs(a - b) for a, b in zip(self.p.r.fb, self.draws["q"])) < .3:
            cv.create_polygon(*[float(v) * k for v in self.good.edge[::max(1, len(self.good.edge) // 60)].ravel()], fill="", outline="#39ff88", width=2)

    # ---------- 準備 ----------
    def connect(self):
        """接上真的鏡頭，再按一次放開。模擬手臂時也可以接。"""
        self.p.idle()
        if self.cams and not self.room:
            self.release()
            if self.p.sim:
                self.practice()
            return
        self.load()
        self.p.close_cams()
        box, bad = {}, []

        def go():
            from . import camera
            found = camera.find()
            for r in ROLES:
                if r in found:
                    try:
                        box[r] = camera.start(found[r])
                    except Exception as e:
                        bad.append(tr("%s開不起來，請先關掉 LabVIEW、NI MAX、pylon Viewer、MATLAB 或 3_camera.py (%s)") % (NAME[r], str(e)[:80]))
                else:
                    bad.append(tr("找不到%s，請檢查線和供電") % NAME[r])

        def done():
            self.later.append(lambda: self.attach(box))
            if not box:
                raise RuntimeError("\n".join(bad))
            return "　".join(bad) or tr("鏡頭已接上")
        self.p.work(tr("連接相機中…"), go, done, False)

    def attach(self, box):
        if not self.p.alive:
            for c in box.values():
                c.close()
            return
        if not box:
            return
        if self.room:
            self.use(None)
        self.cams, self.lens, self.empty = box, {r: self.H.lens(r) for r in ROLES}, None
        self.link.configure(text=tr("放開鏡頭"))
        need = [NAME[r] for r in ROLES if r in box and not self.lens[r]]
        self.tell(tr("還沒做鏡頭校正：%s。按「鏡頭校正」，每台大約拍 15 張") % tr("、").join(need) if need else
                  tr("鏡頭校正已經做過了。動過焦距或光圈才要重做"), AMBER if need else TXT)
        self.hint()

    def release(self):
        """放開相機，讓別的視窗可以用。"""
        if self.room:
            return
        self.unfollow()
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

    def offer(self):
        """電腦缺套件時才顯示「安裝套件」。"""
        if all(importlib.util.find_spec(n) for n in ("numpy", "cv2", "pypylon")):
            self.setup.pack_forget()

    def install(self):
        from . import links
        box = []

        def go():
            box.append(links.install("numpy", "opencv-python", "pypylon"))

        def done():
            ok, t = box[0]
            if not ok:
                raise RuntimeError(tr("安裝失敗: ") + t)
            importlib.invalidate_caches()
            self.later.append(self.offer)
            return tr("安裝完成")
        self.p.work(tr("正在安裝 %s，可能要幾分鐘…") % "opencv-python, pypylon", go, done, False)

    # ---------- 拍照 ----------
    def arm_ok(self):
        if self.p.r.fault:
            raise RuntimeError(self.p.r.fault)
        if not hasattr(type(self.p.r), "command"):
            raise RuntimeError(tr("現在是底板模式，請先切回手臂"))

    def need(self, *roles):
        self.p.idle()
        self.unfollow()
        self.open()
        self.usable(*roles)

    def usable(self, *roles, pose=True):
        """這幾台鏡頭現在能不能用。任務在背景執行時也會用到，所以不能碰視窗。pose=False：只要照片，不用知道手臂在哪裡。"""
        if not self.ready or self.H is None:
            raise RuntimeError(tr("鏡頭還沒準備好，請先打開「鏡頭」那一頁"))
        if roles != ("out",):               # 外面鏡頭不用管手臂在哪裡，馬達斷電、底板模式都能拍
            self.arm_ok()
        for r in roles:
            n = NAME[r]
            if r not in self.cams:
                raise RuntimeError(tr("%s還沒接上，請到「鏡頭」按「接上鏡頭」") % n)
            if not self.lens.get(r):
                raise RuntimeError(tr("%s還沒做鏡頭校正，請到「鏡頭」按「鏡頭校正」") % n)
            if pose and r == "hand":
                self.posed()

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
        self.p.work(tr("拍照中"), lambda: box.append(self.take()), done, False)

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
        self.unfollow()
        self.shots, self.outs, self.found, self.sel, self.good, self.ways = [], [], [], None, None, []
        self.fresh()
        self.show(tr("已清掉照片。上次算好的座標還在，重新「計算」才會換掉") if self.cal else tr("已清掉照片"))

    def solve(self):
        self.p.idle()
        self.posed()
        self.unfollow()
        H, box = self.load(), []

        def done():
            c = self.cal = box[0]
            self.found, self.sel, self.good, self.empty, self.ways = [], None, None, None, []
            if not self.room:
                H.save(c)
            ok = c["error_mm"] <= H.OKAY
            t = tr("手臂鏡頭平均誤差 %.1f mm (%s)，用了 %d 張%s") % (c["error_mm"], tr("很好") if c["error_mm"] <= H.GOOD else tr("可以用") if ok else tr("偏大，請重拍"),
                                                      c["photos"], tr("，丟掉 %d 張不準的") % c["dropped"] if c["dropped"] else "")
            t += tr("\n外面鏡頭誤差 %.1f mm") % c["out_error_mm"] if c["out"] else tr("\n外面鏡頭沒有拍到板子，還不能用來找物體")
            t += tr("\n這是練習，沒有存檔") if self.room else tr("\n已存檔。鏡頭、外面的支架或底板動過，就要重新拍")
            self.later.append(lambda: self.show(t, TXT if ok else AMBER))
            return tr("座標算好了")
        self.p.work(tr("計算中…"), lambda: box.append(H.solve(list(self.shots), list(self.outs))), done, False)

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
            raise RuntimeError(tr("還沒算座標，請先在「任務」的「手動夾取」做「算座標」"))

    def shoot_empty(self):
        self.need("out")
        if self.room:
            self.room.show = "none"
            self.room.fill()
            self.places.put.clear()

        def go():
            if not self.room:
                self.settle(self.cams["out"])
            self.empty = self.H.Small(self.snap("out"))
        self.p.work(tr("拍照中"), go, tr("已記住空桌面。放上物體後按「找物體」。拍的時候手臂不要擋到畫面"))

    def settle(self, c):
        """等自動曝光調好就固定住。之後是和空桌面相減來找物體，亮度變了會看錯。"""
        c.auto(True)
        old = 0.0
        for _ in range(12):
            time.sleep(.3)
            now = c.exposure()
            if abs(now - old) < .03 * now:
                break
            old = now
        c.auto(False)

    def search(self):
        self.need_cal("out")
        h = self.height()

        def go():
            self.look_out(h)
            self.sel = self.wanted()
            self.plan()

        def done():
            self.later.append(self.list)
            return tr("找到 %d 個物體") % len(self.found)
        self.p.work(tr("找物體中"), go, done, False)

    def look(self, role):
        """拍一張桌上的物體。模擬時桌上可能還放著校正板，先換成方塊。"""
        if self.room:
            self.room.show = "cubes"
        return self.snap(role)

    def look_out(self, h):
        """外面鏡頭拍一張，找高度 h (m) 的物體。"""
        H = self.H
        self.near = H.things(self.look("out"), H.camera(self.cal, "out", list(self.p.r.fb)), self.lens["out"], self.cal, h, self.empty, cut=True)
        self.found = self.loose(self.near)
        self.sel, self.good, self.moving, self.ways, self.why = None, None, 0.0, [], ""

    def told(self, img, at, mask, h, size, color):
        """別的程式在 img 找到的物體：at = [[x, y, 角度 (可以沒有)], ...] 像素，或是遮罩。拍過空桌面的話，旁邊的東西也會避開。"""
        import numpy as np
        from .places import block
        H = self.H
        T, cam = H.camera(self.cal, "out", list(self.p.r.fb)), self.lens["out"]
        near = H.things(img, T, cam, self.cal, h, self.empty, cut=True) if self.empty is not None else []
        if mask is not None:
            out = H.shapes(mask, T, cam, self.cal, h)
        else:
            out = []
            for p in at:
                x, y = H.to_table(T, cam, self.cal, p[None, :2], h)[0, :2]
                same = min(near, key=lambda t: np.hypot(t.x - x, t.y - y), default=None)
                if len(p) < 3 and same and np.hypot(same.x - x, same.y - y) < .012:
                    out.append(same)                    # 沒說角度，就用面板自己量到的形狀
                    continue
                turn = 0.0
                if len(p) > 2:                          # 照片上的角度 (往右是 0、逆時針是正) 換成桌面上的
                    a = np.radians(p[2])
                    q = H.to_table(T, cam, self.cal, [p[:2] + 20 * np.array([np.cos(a), -np.sin(a)])], h)[0, :2]
                    turn = float(np.degrees(np.arctan2(q[1] - y, q[0] - x)))
                t = block(float(x), float(y), *size, turn, h)
                t.edge = H.to_pixel(T, cam, t.top)
                out.append(t)
        for t in out:
            t.color = color or t.color
        self.near = out + [t for t in near if all(t is not k and np.hypot(t.x - k.x, t.y - k.y) > .012 for k in out)]
        self.found = self.loose(out)
        self.sel, self.good, self.moving, self.ways, self.why = None, None, 0.0, [], ""

    def blocks(self, xy):
        """程式知道桌上有什麼，畫在 3D 圖上。沒有變就用上次算好的。"""
        t = self.obstacles() if self.places else []
        key = [id(v) for v in t], list(xy)
        if key != self.drawn[0]:
            from .rehearse import boxes
            self.drawn = key, boxes(t, xy), t
        return self.drawn[1]

    def eye(self):
        """外面鏡頭的位置 (m)，沒有就是 None。"""
        return [v[3] for v in self.cal["out"][:3]] if self.cal and self.cal["out"] else None

    def obstacles(self):
        """已經知道桌上有的東西。"""
        return (list(self.near) if self.found else []) + self.places.all()

    def blocking(self, q):
        """手臂在這個姿勢會不會擋到外面鏡頭。"""
        import numpy as np
        from .view3d import joints
        if not (self.cal and self.cal["out"] and self.lens.get("out")):
            return False
        T, cam, J = np.array(self.cal["out"]), self.lens["out"], np.array(joints(q))
        p = np.concatenate([np.linspace(a, b, 15) for a, b in zip(J, J[1:])])
        z = (p - T[:3, 3]) @ T[:3, 2]                               # 在鏡頭前面多遠
        p, z = p[z > .05], z[z > .05]
        if not len(p):
            return False
        uv, (w, h) = self.H.to_pixel(T, cam, p), cam[2]
        r = .075 * cam[0][0, 0] / z                                 # 手臂大約多粗
        return bool(((uv[:, 0] > -r) & (uv[:, 0] < w + r) & (uv[:, 1] > -r) & (uv[:, 1] < h + r)).any())

    def loose(self, near):
        """可以夾的：整個看得到，而且不是已經放好的。"""
        return [t for t in near if not t.part and not self.places.has(t)]

    def ask_color(self):
        """選要夾什麼顏色的選單。"""
        self.p.idle()
        m = tk.Menu(self.page, tearoff=0, bg=KEY, fg="white", activebackground=ON, font=(F, 12))
        for n in (None,) + self.load().COLORS:
            m.add_command(label=n or tr("都可以 (夾最大的)"), command=lambda n=n: self.p.try_(lambda: self.pick_color(n)))
        m.tk_popup(self.color.winfo_rootx(), self.color.winfo_rooty() + self.color.winfo_height())

    def choose_color(self, n):
        self.want = n
        self.color.configure(text=tr("顏色：%s") % (n or tr("都可以")), bg=ON if n else KEY)

    def pick_color(self, n):
        """換顏色。已經找過的話，馬上改選那個顏色的物體，不用重拍。"""
        self.p.idle()
        self.unfollow()
        self.choose_color(n)
        if self.found:
            self.sel, self.good = self.wanted(), None
            self.plan()
            self.list()

    def wanted(self):
        """找到的物體裡，選好的顏色中最大的那個。沒有就是 None，不會改夾別的顏色。"""
        return next((t for t in self.found if self.want in (None, t.color)), None)

    def missing(self):
        """為什麼現在沒有選到物體。"""
        return tr("沒有看到%s色的物體。換顏色，或點左邊畫面自己選") % self.want if self.found and self.want else tr("請先按「找物體」")

    def list(self):
        if not self.found:
            self.show(tr("沒有找到完整的物體。只露出一部分的不算。先拿走物體按「拍空桌面」會比較準"), AMBER)
            return
        say = lambda t: "X %.0f  Y %.0f  %.0f x %.0f mm  %.0f°" % (t.x * 1000, t.y * 1000, *t.size, t.angle)
        show = sorted(enumerate(self.found), key=lambda k: (k[1] is not self.sel, k[0]))[:3]        # 選到的一定要列出來
        t = "\n".join("%s %d　%s　%s" % ("▶" if v is self.sel else "　", i + 1, v.color, say(v)) for i, v in sorted(show, key=lambda k: k[0]))
        if self.good:
            d = self.gap()
            t += tr("\n手臂鏡頭確認：%s　(和外面鏡頭差 %.1f mm)") % (say(self.good), d)
            if d > FAR:
                t += tr("\n差太多了。物體可能被移動過，或要重新算座標")
        elif self.sel:
            t += tr("\n要夾別的就點左邊畫面，再按「手臂鏡頭確認」")
        if self.ways:
            g = self.ways[self.pick]
            t += tr("\n夾法 %d/%d　%.0f 分　寬 %.0f mm　RX %.0f°　RY %.0f°　兩指高低差 %.0f°") % (self.pick + 1, len(self.ways), g.score, g.width, g.roll, -g.pitch, abs(g.lean))
            if self.way_there:
                d = self.drop
                t += tr("\n路徑已算好：夾好後放到 X %.0f Y %.0f，大約 %.0f 秒。藍線在「3D 軌跡」，按「去夾」執行") % (d.thing.x * 1000, d.thing.y * 1000, self.secs) if d else (
                    tr("\n路徑已算好：夾好後停在原地，大約 %.0f 秒。要自動放就按「放置點」設定%s色放哪裡") % (self.secs, self.sel.color))
        if self.why:
            t += tr("\n不能夾：%s") % self.why
        if not self.sel:
            t += "\n" + self.missing()
        self.show(t, AMBER if not self.sel or self.good and self.gap() > FAR else TXT)

    def gap(self):
        return ((self.good.x - self.sel.x) ** 2 + (self.good.y - self.sel.y) ** 2) ** .5 * 1000

    def click(self, e):
        """點外面鏡頭的畫面選物體。"""
        if self.p.busy or not self.found:
            return
        img = self.imgs.get("out")
        if self.follow:
            self.unfollow()
        k = img.width() / self.lens["out"][2][0]
        self.sel = min(self.found, key=lambda t: (t.edge.mean(0)[0] * k - e.x) ** 2 + (t.edge.mean(0)[1] * k - e.y) ** 2)
        self.good = None
        self.plan()
        self.list()

    # ---------- 確認、移動 ----------
    def confirm(self):
        """手臂鏡頭移到物體前面再量一次。只看到一部分時會往那邊移，再拍一次。"""
        self.need_cal("hand")
        if not self.sel:
            raise RuntimeError(self.missing())
        self.still()
        s, p = self.sel, self.p
        first = self.watch_from(s)                                          # 到不了的話現在就說
        if not self.ready_to_move(tr("手臂鏡頭會移到物體前面，離桌面大約 30 cm")):
            return
        p.idle()

        def done():
            self.later.append(self.list)
            return tr("確認完成")
        p.work(tr("手臂鏡頭確認中"), lambda: self.measure(s, first), done)

    def watch_from(self, t):
        """手臂鏡頭看物體 t 的姿勢。"""
        import numpy as np
        return self.H.look(np.array(self.cal["hand"]), t.x, t.y, t.z - t.h / 2, self.p.r.command())

    def measure(self, s, q):
        """在背景：走到 q，用手臂鏡頭量 s。只看到一部分就往那邊移，再拍一次。"""
        H, p = self.H, self.p
        self.good, self.ways = None, []
        near = lambda v: (v.x - s.x) ** 2 + (v.y - s.y) ** 2
        for again in (True, False):
            self.drive(q)
            now = list(p.r.fb)
            part = H.things(self.snap("hand"), H.camera(self.cal, "hand", now), self.lens["hand"], self.cal, s.h, cut=True)
            got = [v for v in part if not v.part and near(v) < .03 ** 2]
            if got:
                self.draws["q"], self.good = now, min(got, key=near)
                self.plan([v for v in part if v is not self.good])
                return
            if not (again and part):
                break
            q = self.watch_from(min(part, key=near))
        raise self.Unseen(tr("手臂鏡頭沒有看到完整的物體。物體太大，或位置差太多"))

    # ---------- 夾法 ----------
    def plan(self, more=()):
        """算出怎麼夾最好。more = 手臂鏡頭看到旁邊還有什麼。"""
        from . import grasp
        t, self.more = self.good or self.sel, list(more)
        self.ways, self.pick, self.why, self.way_there = [], 0, "", []
        if not t:
            return
        mine = max(15, t.size[0] / 2) / 1000
        self.around = [v for v in self.near if v is not self.sel and (v.x - t.x) ** 2 + (v.y - t.y) ** 2 > mine ** 2] + self.more + self.places.all()
        try:
            at = self.target()
            try:
                self.ways = grasp.grasps(t, self.around, self.p.r.fb, fits=grasp.reaches(t, at) if at else None)
            except ValueError:
                if not at:
                    raise
                grasp.grasps(t, self.around, self.p.r.fb, 1)        # 夾不到就說為什麼夾不到，不然就是放不到
                raise ValueError(tr("夾得到，但是用同樣的角度放不到 X %.0f Y %.0f。請把放置點移近一點或遠一點") % (at[0] * 1000, at[1] * 1000))
        except ValueError as e:                 # Unreachable 也是 ValueError
            self.why = str(e)
            return
        for self.pick in range(len(self.ways)):         # 最好的夾法沒有路可以過去，就試下一種
            self.find_path()
            if self.way_there:
                return
        self.pick = 0

    def target(self):
        """選到的物體要放到哪裡 (x, y) m。沒有就是 None。"""
        return self.places.spot.get(self.sel.color) if self.to is None else self.to or None

    def find_path(self):
        """從手臂現在的姿勢，自動產生去夾的整段路徑，並檢查每一步。畫在 3D 軌跡 (藍線)。"""
        from . import grasp
        self.why, self.way_there, self.drop, self.way_drop = "", [], None, []
        q, xy = self.p.start()
        try:
            eye = self.eye()
            g, t = self.ways[self.pick], self.good or self.sel
            self.way_there = grasp.journey(q, g, t, self.around, eye)
            at = self.target()
            if at:                                  # 這個顏色有放置點，就接著算怎麼放
                self.drop = grasp.place(t, g, at, self.around, self.places.others(self.sel.color))
                self.drop.thing.color = self.sel.color
                self.way_drop = grasp.journey(g.pre, self.drop, None, self.around, eye, grasp.hang(t, g))
            steps = P.check(self.program(), q, xy)
        except ValueError as e:
            self.why, self.way_there, self.drop, self.way_drop = str(e), [], None, []
            return
        self.steps = [s for s in steps if s["type"] != "set"]
        self.secs = self.took(steps, q)
        self.later.append(lambda: self.p.view.set_plan(steps, q, xy))

    def took(self, steps, q):
        """大約要幾秒 (照現在的速度)。"""
        out = 0.0
        for s in steps:
            if s["type"] == "grip":
                out += C.GRIP_SEC
            elif s.get("track"):
                out += s["track"].T / (self.p.pct / 100)
            elif s["type"] == "move":
                out += max(abs(a - b) / v + v / k for a, b, v, k in zip(q, s["q"], C.VMAX, C.AMAX)) / (self.p.pct / 100)
            q = s.get("q", q)
        return out

    def program(self, base=(0.0, 0.0, 0.0, 0.0), tool=0.0, n=1):
        """整段路徑的程式：過去、直直伸過去、夾緊、直直退回來。有放置點的話再過去、放下、退開。"""
        g, d, out = self.ways[self.pick], self.drop, []
        for i, q in enumerate((g.pre, g.q) + ((d.pre, d.q) if d else ())):
            x, y, z, a = fk(q, tool)
            x, y, z = P.to_base(x, y, z, base)
            out.append("P%d = {X %.1f, Y %.1f, Z %.1f, RX %.1f, RY %.1f}" % (n + i, x * 1000, y * 1000, z * 1000, q[4], -a))
        via = [P.ptp_text(q) for q in self.way_there[:-1]]
        out += ["GRIP FALSE"] + via + ["PTP P%d" % n, "LIN P%d" % (n + 1), "GRIP TRUE", "LIN P%d" % n]
        if d:
            out += [P.ptp_text(q) for q in self.way_drop[:-1]] + ["PTP P%d" % (n + 2), "LIN P%d" % (n + 3), "GRIP FALSE", "LIN P%d" % (n + 2)]
        return "\n".join(out)

    def way(self):
        """現在選的夾法。"""
        if not self.sel:
            raise RuntimeError(self.missing())
        self.still()
        if not self.ways and not self.why:
            self.plan()
        if not self.ways:
            raise RuntimeError(self.why or tr("請先按「找物體」"))
        return self.ways[self.pick]

    def still(self):
        if self.moving > STILL:
            raise RuntimeError(tr("物體還在動 (每秒 %.0f mm)，等它停下來再按「找物體」") % (self.moving * 1000))

    def next_way(self):
        """換下一種夾法。畫面上藍色的框是兩隻手指的位置。"""
        self.p.idle()
        self.unfollow()
        if not self.ways:
            self.way()
        self.pick = (self.pick + 1) % len(self.ways)
        self.find_path()
        self.list()

    def path_now(self):
        """手臂可能已經動過，所以要動之前從現在的姿勢重新算一次。"""
        g = self.way()
        self.find_path()
        if not self.way_there:
            raise RuntimeError(self.why)
        return g

    def above(self):
        """夾爪移到夾之前的位置：角度已經轉好，直直伸過去就能夾。"""
        self.need_cal()
        g = self.path_now()
        x, y, z = fk(g.pre)[:3]
        far = ((x - g.x) ** 2 + (y - g.y) ** 2 + (z - g.z) ** 2) ** .5 * 100
        if not self.ready_to_move(tr("夾爪會停在離物體 %.0f cm 的地方，還不會夾") % far + self.unsure()):
            return
        way = list(self.way_there)

        def go():
            self.p.r.speed = 1.0
            for q in way:
                if self.p.halt.is_set():
                    raise RuntimeError(tr("已停止"))
                self.p.r.move_joints(q)
        self.p.work(tr("移動中"), go, tr("到位"))

    def unsure(self):
        return "" if self.good else tr("。還沒用手臂鏡頭確認過，位置可能差幾 mm")

    def pickup(self):
        """照自動產生的路徑去夾：過去、直直伸過去、夾緊、直直退回來。"""
        self.need_cal()
        if self.p.r.grip:                       # 路徑一開始會打開夾爪，夾著的東西會掉下來
            raise RuntimeError(tr("夾爪還夾著東西。先移到要放的地方，按「FALSE 打開」，再夾下一個"))
        g = self.path_now()
        p, d, color = self.p, self.drop, self.sel.color
        what = tr("手臂會自己走過去夾起來，再放到 X %.0f Y %.0f，大約 %.0f 秒。") % (d.thing.x * 1000, d.thing.y * 1000, self.secs) if d else tr("手臂會自己走過去夾起來，再退回物體前面，大約 %.0f 秒。") % self.secs
        if not self.ready_to_move(what + tr("\n鏡頭畫面以外的東西程式看不到，請先看路上有沒有東西擋住") + self.unsure()):
            return

        def done():
            if d:
                self.later.append(lambda: (self.spots and self.spots.fill(), self.show(tr("%s色的放好了，那裡有 %d 個。要夾下一個就再按「找物體」") % (color, len(self.places.put[color])))))
            else:
                self.later.append(lambda: self.show(tr("夾好了，停在物體原本位置的前面。先移到要放的地方，按「FALSE 打開」，再夾下一個")))
            return tr("路徑完成")
        p.view.trail.clear()
        p.work(tr("去夾物體"), self.fetch, done)

    def fetch(self):
        """在背景：照算好的路徑夾、放。回傳放好的物體，沒有放就是 None。"""
        g, d, color, text = self.ways[self.pick], self.drop, self.sel.color, self.program()
        last, put = len(text.splitlines()), []

        def on_line(line, n):
            if d and line >= last and not put:      # 已經放開了。就算之後中止，也要記得那裡有東西
                put.append(d.thing)
                self.places.add(color, d.thing)
                if self.room:
                    self.room.take(g.x, g.y, (d.thing.x, d.thing.y, d.thing.angle))
                if self.spots:
                    self.later.append(self.spots.fill)
        P.run(self.p.r, text, self.p.halt, on_line)
        if self.room and not d:
            self.room.take(g.x, g.y)
        self.near = [t for t in self.near if t is not self.sel]
        self.found, self.sel, self.good, self.ways, self.way_there = [], None, None, [], []         # 物體已經不在原位
        return put[0] if put else None

    def open_spots(self):
        """設定每種顏色放哪裡。"""
        from .spots import Spots
        self.open()
        if self.spots and self.spots.w.winfo_exists():
            self.spots.w.lift()
        else:
            self.spots = Spots(self)

    def write(self):
        """把自動產生的路徑寫進現在選的路徑程式，可以再改。"""
        self.p.idle()
        self.unfollow()
        self.path_now()
        p, b = self.p, self.p.tasks.paper()
        base, tool = P.frame_at(b.text(), b.cur_line(), p.start()[0])
        n = 1 + max([int(m) for m in re.findall(r"(?mi)^\s*P(\d+)\s*=", b.text())] or [0])
        b.insert(self.program(base, tool, n))
        p.say(tr("已寫進「%s」：P%d 是物體前面，P%d 是夾的位置") % (b.task.name, n, n + 1))

    # ---------- 追蹤 ----------
    def next_rate(self):
        """換追蹤時每秒拍幾張。"""
        self.fps = RATES[(RATES.index(self.fps) + 1) % len(RATES)] if self.fps in RATES else RATES[0]
        self.speed.configure(text="%d fps" % self.fps)
        if self.follow and not self.room:
            self.cams["out"].rate(self.fps)

    def toggle_follow(self):
        if self.follow:
            self.unfollow()
            self.plan()                         # 停在最新的位置，重新算怎麼夾
            self.list()
            return
        self.need_cal("out")
        if not self.sel:
            raise RuntimeError(self.missing())
        if self.room:
            self.room.show = "cubes"
        self.good, self.ways = None, []
        self.follow = stop = threading.Event()
        self.chase.configure(text=tr("停止追蹤"), bg=ON)
        if not self.room:
            self.cams["out"].rate(self.fps)
        threading.Thread(target=self.chasing, args=(stop, self.sel, self.sel.h), daemon=True).start()

    def unfollow(self):
        """停止追蹤，相機調回平常的速度。"""
        if not self.follow:
            return
        self.follow.set()
        self.follow = None
        self.chase.configure(text=tr("追蹤"), bg=KEY)
        self.where.configure(text="")
        c = self.cams.get("out")
        if c and not self.room:
            from .camera import SLOW_FPS
            c.rate(SLOW_FPS)

    def chasing(self, stop, thing, h):
        """背景：每來一張新的就找同一個物體在哪裡。"""
        H, c, last, rate = self.H, self.cams["out"], None, 0.0
        try:
            T, eye = H.camera(self.cal, "out", self.p.r.fb), H.Tracker(thing, time.monotonic())
            seen, quiet = c.count, time.monotonic()
            while not stop.is_set():
                if self.room:                   # 模擬：照選的張數畫
                    now = time.monotonic()
                    if last and now - last < 1 / self.fps:
                        stop.wait(1 / self.fps - now + last)
                    img, when = c.view(), time.monotonic()
                else:
                    if c.count == seen:
                        if c.error or time.monotonic() - quiet > 3:
                            raise RuntimeError(c.error or tr("收不到影像"))
                        stop.wait(.002)
                        continue
                    img, when, seen, quiet = c.frame, c.when, c.count, time.monotonic()
                found = H.things(img, T, self.lens["out"], self.cal, h, self.empty, cut=True)
                got = eye.feed([t for t in found if not t.part], when)
                if stop.is_set():
                    return
                v = eye.speed()
                self.moving = float((v[0] ** 2 + v[1] ** 2) ** .5)
                self.near, self.found = found, self.loose(found)
                if got:
                    self.sel = got
                rate = 1 / max(.001, when - last) if last and not rate else .9 * rate + .1 / max(.001, when - last) if last else 0.0
                last, self.stat = when, (rate, (time.monotonic() - when) * 1000, eye.lost)
        except Exception as e:
            m = str(e)
            self.later.append(lambda: (self.unfollow(), self.show(m, BAD)))

    def show_follow(self):
        """追蹤中的文字。"""
        fps, late, lost = self.stat
        self.where.configure(text=tr("%.0f 張/秒　慢 %.0f ms") % (fps, late))
        if lost > 5:
            self.show(tr("看不到物體了，把它放回畫面裡"), AMBER)
        else:
            self.show(tr("追蹤中　X %.0f  Y %.0f  %.0f°　每秒移動 %.0f mm\n停下來後按「停止追蹤」，會重新算怎麼夾") % (self.sel.x * 1000, self.sel.y * 1000, self.sel.angle, self.moving * 1000))


class SimCam:
    """模擬鏡頭：照手臂現在的姿勢畫出看到的桌面。"""
    error, count = None, 0

    def __init__(self, room, role, panel):
        self.room, self.role, self.p = room, role, panel

    def view(self):
        with self.room.lock:
            return self.room.view(self.role, self.p.r.fb)
