"""RM-501 教導器介面。直接執行 (VS Code 按 ▶) 一律是模擬，不會碰到真的手臂。
   要接真機：按上方「連線」→「連接真機」。
   python 2_control_panel.py --split   模擬目前的真機：手臂和底板要切換"""
from rm501 import lang
from rm501.lang import tr
import os
import random
import re
import subprocess
import sys
import threading
import time
import tkinter as tk
from math import hypot, isfinite
from tkinter import filedialog, messagebox
from rm501 import config as C
from rm501 import camview, homing, links, scene
from rm501 import path as P
from rm501.fpga import open_session
from rm501.kinematics import Unreachable, check_limits, fk, ik, line, nearest, reach, route
from rm501.robot import Robot
from rm501.track import Segment, Track
from rm501.view3d import View, joints, plan_frames
from rm501.task import help_text as task_help
from rm501.task_tab import TaskTab
from rm501.vision_tab import VisionTab
from rm501.xy import XY

BG, CARD, EDGE, TXT, DIM = "#1c2127", "#272e36", "#38424d", "#eef2f5", "#93a1ae"
KEY, ON, GREEN, RED, AMBER = "#3a4550", "#e8812a", "#2e9e5b", "#d13438", "#e0a526"
F = "Microsoft JhengHei UI"
SPEEDS = (1, 3, 5, 10, 20, 30, 50, 75, 100)
PATH_COL = {"show_plan": "#4aa8ff", "show_trail": "#ffc23c"}


class NoArm:
    """底板模式時代替手臂，所有手臂指令都會被擋下來。"""
    enabled, go, fault, period, xy, override = False, False, None, 0.0, None, 0.1
    fb, tgt, sensor = list(C.HOME_POSE), list(C.HOME_POSE), [False] * 5

    def disable(self):
        pass

    stop = close = disable

    def __getattr__(self, n):
        raise RuntimeError(tr("現在是底板模式，請先切回手臂"))


class Pendant:
    def __init__(self, root, robot, sim):
        self.root, self.r, self.sim, self.xy = root, robot, sim, robot.xy
        self.busy = self.jogging = False
        self.result = self.step_now = self.shown = self.memo = self.next = None
        self.note = self.homing_done = ""
        self.scale, self.at_tasks = 1.0, False      # 任務自己要放慢多少、現在是不是在「任務」那一頁
        self.halt, self.homed, self.seen, self.calc, self.due = threading.Event(), False, None, None, 0.0
        self.midway = False         # 自動校正停在半路：角度還是可信的，可以從這裡接著校正
        self.split = robot.xy is None               # 手臂和底板是兩份 FPGA 檔
        root.title(tr("RM-501 教導器") + (tr("  [模擬]") if sim else ""))
        root.configure(bg=BG)
        self.msg, self.msg_color = tk.StringVar(value=tr("就緒")), DIM
        self.top(root)
        mid = tk.Frame(root, bg=BG)
        mid.pack(fill="both", expand=True, padx=10)
        self.jog_card(mid)
        self.program_card(mid)
        self.bar = tk.Label(root, textvariable=self.msg, bg=CARD, fg=TXT, font=(F, 11), anchor="w", padx=12, pady=5)
        self.bar.pack(fill="x", padx=10, pady=8)
        root.bind("<Escape>", lambda e: self.kill())
        root.bind("<FocusOut>", lambda e: self.jog_end())
        root.bind_all("<ButtonRelease-1>", lambda e: self.jog_end(), add="+")
        root.protocol("WM_DELETE_WINDOW", self.quit)
        self.set_speed(5)
        self.alive = True
        self.tick()

    # ---------- 外觀 ----------
    def btn(self, p, text, cmd, color=KEY, size=11, **k):
        return tk.Button(p, text=text, command=cmd, bg=color, fg="white", activebackground=ON, activeforeground="white",
                         relief="flat", bd=0, font=(F, size), takefocus=0, **k)

    def card(self, p, title):
        c = tk.Frame(p, bg=CARD, highlightbackground=EDGE, highlightthickness=1, padx=10, pady=8)
        tk.Label(c, text=title, bg=CARD, fg=DIM, font=(F, 10)).pack(anchor="w")
        return c

    def entry(self, p, var, w=7):
        return tk.Entry(p, textvariable=var, width=w, bg=BG, fg=TXT, insertbackground=TXT, relief="flat", justify="right", font=("Consolas", 12))

    def top(self, root):
        t = tk.Frame(root, bg=BG)
        t.pack(fill="x", padx=10, pady=8)
        self.btn(t, tr("急停 EMS"), self.kill, RED, 17, width=10).pack(side="right", padx=(10, 0), ipady=5)
        self.lamp = {}

        def lamp(n, cmd=None, width=0):
            """狀態格。有 cmd 的可以按。"""
            b = tk.Frame(t, bg=KEY if cmd else CARD, padx=11, pady=9, cursor="hand2" if cmd else "")
            b.pack(side="left", padx=(0, 6))
            a = tk.Label(b, text=n, bg=b["bg"], fg=DIM, font=(F, 10))
            a.pack(side="left")
            v = tk.Label(b, text="", bg=b["bg"], fg=TXT, font=(F, 12, "bold"), width=width)
            v.pack(side="left", padx=(8, 0))
            for w in (b, a, v) if cmd else ():
                w.bind("<Button-1>", lambda e: cmd())
            self.lamp[n] = v
            return b
        lamp(tr("模式"))
        lamp(tr("馬達"), self.toggle_motor, 4)
        lamp(tr("原點"), self.zero)
        lamp(tr("狀態"), width=8)
        self.speedb = lamp(tr("速度"), self.toggle_speed, 6)
        self.btn(t, tr("連線"), self.connect, AMBER, 12, width=7).pack(side="left", padx=2, ipady=5)
        other = "en" if lang.LANG == "zh" else "zh"                 # 按鈕顯示要換成的語言
        self.btn(t, lang.NAMES[other], lambda: self.switch_lang(other), KEY, 12, width=7).pack(side="left", padx=2, ipady=5)
        # 按「速度」才出現的選單，蓋在畫面上面
        m = self.pop = tk.Frame(root, bg=EDGE, padx=12, pady=10, highlightbackground=ON, highlightthickness=1)
        r = tk.Frame(m, bg=EDGE)
        r.pack()
        self.sp = {}
        for n in SPEEDS:
            b = self.btn(r, "%d%%" % n, lambda n=n: (self.set_speed(n), self.toggle_speed(False)), KEY, 12, width=5)
            b.pack(side="left", padx=2, ipady=4)
            self.sp[n] = b
        self.slide = tk.Scale(m, from_=1, to=100, orient="horizontal", command=lambda x: self.set_speed(int(float(x))), bg=EDGE, fg=TXT,
                              troughcolor=BG, activebackground=ON, highlightthickness=0, bd=0, font=(F, 11), sliderlength=30, width=20)
        self.slide.pack(fill="x", pady=(8, 0))

    def toggle_speed(self, on=None):
        on = not self.pop.winfo_ismapped() if on is None else on
        if on:
            b = self.speedb
            x = min(b.winfo_rootx() - self.root.winfo_rootx(), self.root.winfo_width() - self.pop.winfo_reqwidth() - 10)
            self.pop.place(x=max(0, x), y=b.winfo_rooty() - self.root.winfo_rooty() + b.winfo_height() + 4)
            self.pop.lift()
        else:
            self.pop.place_forget()

    def toggle_motor(self):
        self.disable() if self.r.enabled else self.enable()

    def jog_card(self, p):
        c = self.card(p, tr("手動操作　按住 − / + 移動，放開就停"))
        c.pack(side="left", fill="y", padx=(0, 10))
        m = tk.Frame(c, bg=CARD)
        m.pack(anchor="w", pady=4)
        tk.Label(m, text=tr("微動量"), bg=CARD, fg=DIM, font=(F, 10)).pack(side="left", padx=(0, 6))
        self.inc, self.incb = None, {}
        for n in (None, 0.1, 1, 5, 10):
            b = self.btn(m, tr("連續") if n is None else "%g" % n, lambda n=n: self.set_inc(n), width=5, pady=1)
            b.pack(side="left", padx=2)
            self.incb[n] = b
        self.set_inc(None)
        g = tk.Frame(c, bg=CARD)
        g.pack()
        self.val, self.goal, self.sen = {}, {}, []
        self.box = {}
        row = 0

        def head(text, cmds):
            nonlocal row
            h = tk.Frame(g, bg=CARD)
            h.grid(row=row, column=0, columnspan=6, sticky="ew", pady=(5, 1))
            tk.Label(h, text=text, bg=CARD, fg=ON, font=(F, 11, "bold")).pack(side="left")
            for t, f in reversed(cmds):
                self.btn(h, t, f, size=9, pady=1).pack(side="right", padx=2, ipadx=4)
            row += 1

        def line(key, name, start, go=None):
            """一列：名稱、−、數值、+、目標。start=None 表示只能看。"""
            nonlocal row
            tk.Label(g, text=name, bg=CARD, fg=TXT, font=(F, 12, "bold"), width=4, anchor="w").grid(row=row, column=0)
            for j, (t, d) in enumerate(((tr("−"), -1), ("+", 1))) if start else ():
                b = self.btn(g, t, None, KEY, 11, width=5, pady=0)
                b.grid(row=row, column=1 + 2 * j, padx=2, pady=1)
                b.bind("<ButtonPress-1>", lambda e, d=d: self.try_(lambda: start(d)))
            v = tk.Label(g, text="0.00", bg=BG, fg=TXT, font=("Consolas", 12), width=9, anchor="e")
            v.grid(row=row, column=2, padx=2, ipady=1)
            self.val[key] = v
            s = tk.Label(g, text="", bg=CARD, fg=AMBER, font=(F, 9), width=4)
            s.grid(row=row, column=5)
            if go:
                self.goal[key] = tk.StringVar()
                e = self.box[key] = self.entry(g, self.goal[key])
                e.grid(row=row, column=4, padx=(8, 2), ipady=1)
                e.bind("<Return>", lambda _: go(key))
            row += 1
            return s
        tk.Label(c, text=tr("右邊空格填數字，按 Enter 只動那一軸。空白的軸不動"), bg=CARD, fg=DIM, font=(F, 9)).pack(anchor="w", pady=(6, 0))
        head(tr("關節 A1~A5 (度)"), ((tr("移到目標"), self.go_joints),))
        for i in range(5):
            self.sen.append(line("A%d" % (i + 1), "A%d" % (i + 1), lambda d, i=i: self.jog_joint(i, d), self.go_joints))
            tk.Label(g, text="%d ~ %d" % (C.QMIN[i], C.QMAX[i]), bg=CARD, fg=DIM, font=(F, 9), width=10, anchor="e").grid(row=row - 1, column=6)
        head(tr("XYZ 座標 (mm、度)"), ((tr("移到目標"), self.go_xyz),))
        for k in "XYZ":
            line(k, k, lambda d, k=k: self.jog_tip(k, d), self.go_xyz)
        line("RX", "RX", lambda d: self.jog_joint(4, d), self.go_xyz)
        line("RY", "RY", lambda d: self.jog_tip("RY", d), self.go_xyz)
        line("RZ", "RZ", None)
        for k, t in (("RX", tr("夾爪自轉")), ("RY", tr("90 = 朝下")), ("RZ", tr("由 X Y 決定"))):
            tk.Label(g, text=t, bg=CARD, fg=DIM, font=(F, 9), width=10, anchor="e").grid(row=row - 3 + ("RX", "RY", "RZ").index(k), column=6)
        self.can = []                               # X Y Z 旁邊顯示目前能填的範圍
        for j in range(3):
            self.can.append(tk.Label(g, text="", bg=CARD, fg=DIM, font=(F, 9), width=10, anchor="e"))
            self.can[j].grid(row=row - 6 + j, column=6)
        self.can_at = None
        for k in ("X", "Y", "Z", "RY"):             # 邊打字邊更新範圍
            self.goal[k].trace_add("write", lambda *_: setattr(self, "can_at", None))
        self.mode = tk.StringVar(value=tr("切到底板"))
        head(tr("底板 XY (counts)"), ((tr("自動校正"), self.home_xy), (tr("歸零"), self.zero_xy), (tr("移到目標"), self.go_xy)))
        for i in (0, 1):
            line("B%d" % i, "XY"[i], lambda d, i=i: self.jog_base(i, d), self.go_xy)
        if self.split:
            tk.Button(g, textvariable=self.mode, command=self.switch, bg=AMBER, fg="black", relief="flat", font=(F, 10)).grid(
                row=row, column=0, columnspan=6, sticky="ew", pady=4)
            row += 1
        h = tk.Frame(g, bg=CARD)
        h.grid(row=row, column=0, columnspan=6, sticky="ew", pady=(6, 0))
        tk.Label(h, text=tr("夾爪"), bg=CARD, fg=ON, font=(F, 11, "bold")).pack(side="left", padx=(0, 8))
        self.gripb = {}
        for t, a in ((tr("TRUE 夾緊"), True), (tr("FALSE 打開"), False)):
            self.gripb[a] = self.btn(h, t, lambda a=a: self.try_(lambda: self.r.gripper(a, wait=False)), width=13, pady=3)
            self.gripb[a].pack(side="left", padx=2)

    def program_card(self, p):
        o = self.card(p, "")
        o.pack(side="left", fill="both", expand=True)
        h = o.winfo_children()[0]
        h.destroy()
        h = tk.Frame(o, bg=CARD)
        h.pack(fill="x", pady=(0, 4))
        self.tab = {}
        for n in (tr("路徑程式"), tr("任務"), tr("3D 軌跡"), tr("鏡頭")):
            self.tab[n] = [self.btn(h, n, lambda n=n: self.show_tab(n), width=7, pady=2), tk.Frame(o, bg=CARD)]
            self.tab[n][0].pack(side="left", padx=2)
        r = self.runbar = tk.Frame(o, bg=CARD)
        r.pack(side="bottom", fill="x", pady=(4, 0))
        self.btn(r, tr("▶ 執行"), self.run_path, GREEN, 14).pack(side="left", fill="x", expand=True, padx=2, ipady=3)
        self.btn(r, tr("⌂ 回原點"), self.home, KEY, 14).pack(side="left", padx=2, ipady=3, ipadx=6)
        self.btn(r, tr("自動校正"), self.auto_home, KEY, 14).pack(side="left", padx=2, ipady=3, ipadx=6)
        self.btn(r, tr("■ 中止"), self.halt_path, AMBER, 14).pack(side="left", fill="x", expand=True, padx=2, ipady=3)
        for t, f in ((tr("說明"), self.help), (tr("存檔"), self.save), (tr("開啟檔案"), self.load)):
            self.btn(h, t, f, KEY, 10, pady=3).pack(side="right", padx=2, ipadx=6)
        self.view_tab(self.tab[tr("3D 軌跡")][1])
        self.vision = VisionTab(self, self.tab[tr("鏡頭")][1])
        self.tasks = TaskTab(self, self.tab[tr("任務")][1])
        c = self.tab[tr("路徑程式")][1]
        t = tk.Frame(c, bg=BG)
        t.pack(fill="both", expand=True, pady=4)
        mono = ("Consolas", 13)
        self.num = tk.Text(t, width=4, height=14, bg=CARD, fg=DIM, relief="flat", font=mono, state="disabled", takefocus=0, padx=4, pady=4, cursor="arrow")
        self.num.pack(side="left", fill="y")
        bar = tk.Scrollbar(t)
        bar.pack(side="right", fill="y")
        self.ed = tk.Text(t, width=46, height=14, bg=BG, fg=TXT, insertbackground="white", insertwidth=3, relief="flat", font=mono, undo=True,
                          wrap="none", padx=6, pady=4, selectbackground="#3d5a73")
        self.ed.pack(side="left", fill="both", expand=True)

        def moved(lo, hi):
            bar.set(lo, hi)
            self.num.yview_moveto(lo)
        self.ed.configure(yscrollcommand=moved)
        bar.configure(command=self.ed.yview)
        self.num.bind("<MouseWheel>", lambda e: "break")
        self.ed.bind("<Tab>", lambda e: (self.ed.insert("insert", "  "), "break")[1])
        self.ed.bind("<Return>", self.newline)
        for g, k in (("cur", dict(background="#262e36")), ("cmd", dict(foreground="#ffa95c")), ("key", dict(foreground="#7cc4ff")), ("log", dict(foreground="#d59bff")),
                     ("rem", dict(foreground="#7d8b98")), ("bad", dict(background="#5c2529")), ("now", dict(background="#8a4a17"))):
            self.ed.tag_configure(g, **k)
        self.ed.tag_raise("sel")
        self.info = tk.Label(c, text="", bg=CARD, fg=DIM, font=(F, 10), anchor="w", justify="left", height=2, wraplength=560)
        self.info.pack(fill="x")
        g = tk.Frame(c, bg=CARD)
        g.pack(fill="x", pady=4)
        B = ((tr("記錄位置 PTP"), lambda: self.teach(False), GREEN), (tr("記錄位置 LIN"), lambda: self.teach(True), GREEN),
             (tr("回原點 HOME"), lambda: self.insert("HOME"), KEY), (tr("移到此行"), self.goto, KEY),
             (tr("PTP 關節"), lambda: self.insert("PTP A1 0, A2 -30, A3 -60, A4 -60, A5 0"), KEY), (tr("PTP 座標"), lambda: self.insert("PTP X 320, Y 0, Z 100"), KEY),
             (tr("LIN 直線"), lambda: self.insert("LIN X 320, Y 0, Z 50, V 30"), KEY), (tr("CONT 圓滑"), self.toggle_cont, KEY), (tr("等待"), lambda: self.insert("WAIT 1"), KEY),
             ("GRIP TRUE", lambda: self.insert("GRIP TRUE"), KEY), ("GRIP FALSE", lambda: self.insert("GRIP FALSE"), KEY), 
             (tr("底板移動"), lambda: self.insert("TABLE X 0, Y 0"), KEY), (tr("點位 P1"), lambda: self.insert("P1 = {X 320, Y 0, Z 100}"), KEY),
             (tr("BASE 座標系"), lambda: self.insert("BASE = {X 300, Y 0, Z 0, A 0}"), KEY), (tr("TOOL 工具"), lambda: self.insert("TOOL = {Z 0}"), KEY),
             (tr("FOR 幾次"), lambda: self.insert("FOR I = 1 TO 3\n  \nENDFOR"), KEY), (tr("LOOP 一直重複"), lambda: self.insert("LOOP\n  \nENDLOOP"), KEY), (tr("IF 判斷"), lambda: self.insert("IF I == 2 THEN\n  \nELSE\n  \nENDIF"), KEY),
             (tr("副程式"), lambda: self.insert("DEF PICK()\n  \nEND"), KEY))
        for k, (t, f, col) in enumerate(B):
            self.btn(g, t, f, col, 10).grid(row=k // 5, column=k % 5, padx=2, pady=1, sticky="ew", ipady=1)
        for k in range(5):
            g.columnconfigure(k, weight=1, uniform="b")
        self.show_tab(tr("路徑程式"))

    def view_tab(self, c):
        h = tk.Frame(c, bg=CARD)
        h.pack(fill="x", pady=2)
        self.btn(h, tr("預演路徑"), self.preview_path, GREEN, 10, pady=2).pack(side="left", padx=2)
        self.btn(h, tr("清除軌跡"), self.clear_trail, size=10, pady=2).pack(side="left", padx=2)
        self.camb = self.btn(h, tr("鏡頭"), self.toggle_cams, AMBER, 10, pady=2)
        self.camb.pack(side="right", padx=1, ipadx=4)
        for n, k in ((tr("四視圖"), "four"), (tr("線框"), "wire")):
            self.btn(h, n, lambda k=k: self.view.toggle(k), size=10, pady=2).pack(side="right", padx=1, ipadx=4)
        for n in reversed(list(View.VIEWS)):
            self.btn(h, n, lambda n=n: self.view.look(n), size=10, width=3, pady=2).pack(side="right", padx=1)
        h = tk.Frame(c, bg=CARD)
        h.pack(fill="x", pady=(0, 2))
        self.btn(h, tr("匯入 3D 檔"), self.import_part, KEY, 10, pady=2).pack(side="left", padx=2)
        self.dragb = self.btn(h, tr("拖拉手臂"), self.toggle_drag, KEY, 10, pady=2)
        self.dragb.pack(side="left", padx=2)
        self.tool = tk.Label(h, text="", bg=CARD, fg=DIM, font=(F, 10))         # 選取的東西
        self.tool.pack(side="left", padx=6)
        self.partf, self.pv = tk.Frame(h, bg=CARD), {}
        for k in ("X", "Y", "Z", tr("轉"), tr("倍率")):
            tk.Label(self.partf, text=k, bg=CARD, fg=DIM, font=(F, 10)).pack(side="left", padx=(4, 1))
            self.pv[k] = tk.StringVar()
            e = self.entry(self.partf, self.pv[k], 5)
            e.pack(side="left", ipady=1)
            e.bind("<Return>", lambda _: self.set_part())
        self.btn(self.partf, tr("刪除"), self.delete_part, KEY, 10, pady=2).pack(side="left", padx=6)
        self.dragf = tk.Frame(h, bg=CARD)
        self.btn(self.dragf, tr("移到這裡"), lambda: self.go_drag(False), GREEN, 10, pady=2).pack(side="left", padx=2)
        self.btn(self.dragf, tr("走直線過去"), lambda: self.go_drag(True), GREEN, 10, pady=2).pack(side="left", padx=2)
        b = tk.Frame(c, bg=CARD)
        b.pack(fill="both", expand=True)
        self.view = View(b, width=520, height=400)
        self.view.pack(side="left", fill="both", expand=True)
        self.camf = tk.Frame(b, bg=CARD, padx=8)            # 兩台相機的畫面，按「鏡頭」才出現
        self.panes, self.cams = {}, {}
        for role, col in (("hand", "#46e0e0"), ("out", "#e58cff")):
            head = tk.Label(self.camf, text="", bg=CARD, fg=col, font=(F, 10, "bold"), anchor="w")
            head.pack(fill="x")
            p = camview.Pane(self.camf, role)
            p.pack()
            note = tk.Label(self.camf, text="", bg=CARD, fg=DIM, font=(F, 9), justify="left", anchor="w", height=2)
            note.pack(fill="x", pady=(0, 2))
            self.panes[role] = (head, p, note)
        self.realb = self.btn(self.camf, tr("換成真相機畫面"), self.real_cams, KEY, 10, pady=2)
        self.realb.pack(fill="x")
        h = tk.Frame(c, bg=CARD)
        h.pack(fill="x", pady=(2, 0))
        self.pathb = {}
        for k, n in (("show_plan", tr("預定路徑")), ("show_trail", tr("實際路徑"))):     # 點一下開關，暗掉 = 不顯示
            self.pathb[k] = self.btn(h, tr("● ") + n, lambda k=k: self.toggle_path(k), size=10, pady=1)
            self.pathb[k].configure(fg=PATH_COL[k], activeforeground=PATH_COL[k])
            self.pathb[k].pack(side="left", padx=2)
        tk.Label(h, text=tr("拖空白處旋轉、滾輪縮放　｜　外形為示意，不能判斷碰撞"), bg=CARD, fg=DIM, font=(F, 9)).pack(side="left", padx=6)
        self.frames = []
        self.view.on_drag = self.dragged
        bad = scene.load()
        if bad:
            self.msg.set(tr("這些 3D 模型讀不到，已略過: ") + tr("、").join(bad))

    # ---------- 3D 模型、拖拉 ----------
    def import_part(self):
        n = filedialog.askopenfilename(filetypes=[(tr("3D 模型 (STL、OBJ)"), "*.stl *.obj"), (tr("全部"), "*.*")])

        def do():
            self.stop_drag()
            self.view.part = scene.add(n)
            self.dragged(True)
            self.view.draw()
        if n:
            self.try_(do)

    def delete_part(self):
        p = self.view.part
        if p and messagebox.askyesno(tr("刪除模型"), tr("從畫面移除 %s？(models 資料夾裡的檔案會留著)") % p.file):
            scene.remove(p)
            self.view.part = None
            self.dragged(True)
            self.view.draw()

    def set_part(self):
        """用輸入的數字設定模型位置 (mm、度)。"""
        def do():
            p = self.view.part
            try:
                v = {k: float(t.get()) for k, t in self.pv.items()}
            except ValueError:
                raise ValueError(tr("模型的位置、角度、倍率都要填數字"))
            if not .001 <= v[tr("倍率")] <= 1000 or not all(abs(v[k]) <= 5000 for k in ("X", "Y", "Z", tr("轉"))):
                raise ValueError(tr("數字超出範圍"))
            p.pos, p.rot, p.scale = [v["X"] / 1000, v["Y"] / 1000, v["Z"] / 1000], v[tr("轉")], v[tr("倍率")]
            self.dragged(True)
            self.view.draw()
        self.try_(do)

    def toggle_drag(self):
        def do():
            if self.view.target is not None:
                self.stop_drag()
                return
            if isinstance(self.r, NoArm):
                raise RuntimeError(tr("現在是底板模式，請先切回手臂"))
            b = joints(self.r.fb, self.base_pos())[3]
            self.view.part, self.view.target, self.view.four = None, [round(v, 3) for v in b], False
            self.dragb.configure(bg=ON)
            self.dragged(True)
            self.view.draw()
        self.try_(do)

    def stop_drag(self):
        self.view.target = self.view.ghostq = None
        self.view.reach = True
        self.dragb.configure(bg=KEY)
        self.dragged(True)

    def drag_pose(self):
        """拖拉目標對應的關節角度。盡量保持目前的俯仰。"""
        o, b = joints([0] * 5, self.base_pos())[0], self.view.target
        t, q = (b[0] - o[0], b[1] - o[1], b[2]), self.r.fb
        return ik(*t, None, q[4], near=fk(q)[3])

    def dragged(self, done):
        """正在拖 (done=False)、或放開滑鼠/換選取時，更新旁邊的文字。"""
        v, p = self.view, self.view.part
        self.partf.pack_forget()
        self.dragf.pack_forget()
        if v.target is not None:
            try:
                v.ghostq, v.reach = self.drag_pose(), True
                t, col = "X %.0f  Y %.0f  Z %.0f" % tuple(a * 1000 for a in v.target), TXT
            except Unreachable as e:
                v.ghostq, v.reach = None, False
                t, col = tr("到不了：%s") % e, "#ff8f8f"
            self.tool.configure(text=t, fg=col)
            if v.reach:
                self.dragf.pack(side="left")
        elif p:
            for k, n in zip(("X", "Y", "Z", tr("轉"), tr("倍率")), [a * 1000 for a in p.pos] + [p.rot, p.scale]):
                self.pv[k].set("%g" % round(n, 3))
            self.tool.configure(text=p.file[:16], fg=TXT)
            self.partf.pack(side="left")
            if done:
                scene.save()
        else:
            self.tool.configure(text=tr("拖彩色箭頭移動。點模型可以選取") if scene.parts else "", fg=DIM)

    def go_drag(self, straight):
        def do():
            self.idle()
            if not self.r.enabled:
                raise RuntimeError(self.r.fault or tr("請先按上方的「馬達」開啟"))
            if not self.sure():
                return
            if not straight:
                self.move(self.drag_pose())
                return
            o, b, q = joints([0] * 5, self.base_pos())[0], self.view.target, self.r.command()
            t = Track([Segment("lin", q, line(q, b[0] - o[0], b[1] - o[1], b[2])[-1], C.LIN_VMAX * 1000)])
            self.r.speed = 1.0
            self.work(tr("走直線中"), lambda: (self.r.start_track(t), self.r.wait()), tr("到位"))
        self.try_(do)

    def clear_trail(self):
        self.view.trail.clear()
        self.view.draw()

    def toggle_path(self, k):
        """顯示或隱藏預定、實際路徑。隱藏時仍會記錄，再打開就看得到。"""
        on = not getattr(self.view, k)
        setattr(self.view, k, on)
        c = PATH_COL[k] if on else DIM
        self.pathb[k].configure(text=(tr("● ") if on else tr("○ ")) + self.pathb[k]["text"][2:], bg=KEY if on else BG, fg=c, activeforeground=c)
        self.view.draw()

    def toggle_cams(self):
        self.view.toggle("cams")
        if self.view.cams:
            self.camf.pack(side="right", fill="y")
        else:
            self.camf.pack_forget()
            self.close_cams()

    def close_cams(self):
        for c in self.cams.values():
            c.close()
        self.cams = {}
        self.realb.configure(text=tr("換成真相機畫面"), state="normal")

    def real_cams(self):
        """接上真相機 (在背景，視窗不會卡住)，再按一次換回模擬畫面。"""
        if self.cams:
            self.close_cams()
            return
        self.vision.release()                       # 同一台相機不能兩邊同時用
        self.realb.configure(text=tr("連接相機中…"), state="disabled")
        box = []

        def go():
            try:
                from rm501 import camera
                found, out, err = camera.find(), {}, ""
                for role, d in found.items():
                    try:
                        out[role] = camera.start(d)
                    except Exception as e:
                        err = tr("相機開不起來，請先關掉 pylon Viewer、MATLAB 或 3_camera.py (%s)") % str(e)[:80]
                box.append((out, err or ("" if found else tr("找不到相機，請按上方「連線」檢查"))))
            except ImportError:
                box.append(({}, tr("還沒安裝相機套件，請按上方「連線」安裝")))
            except Exception as e:
                box.append(({}, str(e)[:120]))

        def poll():
            if not box:
                self.root.after(100, poll)
                return
            out, err = box[0]
            if not self.alive or not self.view.cams:        # 等待時已經關掉
                for c in out.values():
                    c.close()
                if self.alive:
                    self.realb.configure(text=tr("換成真相機畫面"), state="normal")
                return
            self.cams = out
            self.realb.configure(text=tr("換回模擬畫面") if out else tr("換成真相機畫面"), state="normal")
            if err:
                self.say(err, "#ff8f8f")
        threading.Thread(target=go, daemon=True).start()
        poll()

    def update_cams(self, q, xy, grip):
        for role, (head, pane, note) in self.panes.items():
            c, name = self.cams.get(role), C.CAMERAS[role]["name"]
            if c and c.frame is not None and not c.error:
                head.configure(text=tr("%s　實際畫面") % name)
                pane.live(c.frame)
            elif c:
                head.configure(text=tr("%s　%s") % (name, c.error or tr("等待影像…")))
            else:
                head.configure(text=tr("%s　模擬畫面") % name)
                pane.render(q, xy, .5 if grip is None else 0.0 if grip else 1.0)
            t, ok = camview.describe(role, q, xy)
            note.configure(text=t, fg=DIM if ok else AMBER)

    def show_tab(self, n):
        for k, (b, f) in self.tab.items():
            b.configure(bg=ON if k == n else KEY)
            f.pack(fill="both", expand=True) if k == n else f.pack_forget()
        if n == tr("鏡頭"):
            self.try_(self.vision.open)
        self.at_tasks = n == tr("任務")
        if self.at_tasks:
            self.try_(self.tasks.open)

    def base_pos(self):
        try:
            return self.xy.pos() if self.xy else (self.memo or [0, 0])
        except Exception:
            return [0, 0]

    def preview_path(self):
        """只在畫面上演一次，手臂不動。"""
        def do():
            q, base = self.start()
            steps = P.check(self.text(), q, base)
            self.view.set_plan(steps, q, base)
            self.frames = plan_frames(steps, q, base)
            self.show_tab(tr("3D 軌跡"))
        self.idle_try(do)

    def idle_try(self, fn):
        self.try_(lambda: (self.idle(), fn()))

    # ---------- 共用 ----------
    def say(self, t, color=TXT):
        self.msg.set(t)
        self.bar.configure(fg=color)

    def try_(self, fn):
        try:
            self.say("")
            return fn()
        except Exception as e:
            self.say(str(e), "#ff8f8f")

    def work(self, text, fn, done):
        """長動作放到背景，視窗才不會卡住。"""
        if self.busy:
            self.say(tr("還在移動中"), AMBER)
            return
        self.halt.clear()
        self.busy, self.result = True, None
        self.say(text)

        def go():
            try:
                fn()
                m = (done() if callable(done) else done, TXT)
            except Exception as e:
                m = (str(e), "#ff8f8f")
            self.step_now, self.result, self.busy = None, m, False
        threading.Thread(target=go, daemon=True).start()

    def set_speed(self, n):
        self.pct = n
        self.r.override = n / 100 * self.scale
        if self.xy:
            self.xy.override = n / 100
        if self.slide.get() != n:
            self.slide.set(n)
        self.lamp[tr("速度")].configure(text=tr("%d%% ▾") % n)
        for k, b in self.sp.items():
            b.configure(bg=ON if k == n else KEY)

    def set_scale(self, k):
        """任務執行中自己要放慢。不會比面板設的速度快。"""
        self.scale = k
        self.r.override = self.pct / 100 * k

    def set_inc(self, n):
        self.inc = n
        for k, b in self.incb.items():
            b.configure(bg=ON if k == n else KEY)

    def filled(self, keys, only=None):
        """讀目標欄，只回傳有填的。only = 只看這一格 (在格子裡按 Enter)。"""
        out = {}
        for k in keys:
            t = self.goal[k].get().strip()
            if t and only in (None, k):
                try:
                    out[k] = float(t)
                    if not isfinite(out[k]):
                        raise ValueError
                except ValueError:
                    raise ValueError(tr("%s 的「%s」不是數字") % (k.replace("B0", tr("底板 X")).replace("B1", tr("底板 Y")), t))
        if not out:
            raise ValueError(tr("請先在右邊的空格填數字，沒填的軸不會動"))
        return out

    def used(self, keys):
        """開始移動後清掉目標欄，下次才不會不小心又動到別的軸。"""
        for k in keys:
            self.goal[k].set("")

    def idle(self):
        if self.busy:
            raise RuntimeError(tr("還在移動中"))

    def move(self, q):
        def go():
            self.r.speed = 1.0
            for k in way:
                if self.halt.is_set():
                    raise RuntimeError(tr("已停止"))
                self.r.move_joints(k)
        way = route(self.r.command(), q)            # 會碰到桌面就先抬高
        self.work(tr("移動中"), go, tr("到位"))

    def jog_joint(self, i, d):
        self.idle()
        if self.inc is None:
            self.r.jog(i, d)
            self.jogging = True
        else:
            q = self.r.command()        # 不能用 tgt：連續微動後它還停在極限
            q[i] = min(C.QMAX[i], max(C.QMIN[i], q[i] + d * self.inc))
            self.move(q)

    def jog_tip(self, k, d):
        """沿 X、Y、Z 直線移動，或原地改變俯仰 (RY)。按住會走到放開，或到不了為止。"""
        self.idle()
        if not self.r.enabled:
            raise RuntimeError(self.r.fault or tr("請先按上方的「馬達」開啟"))
        q = self.r.command()
        x, y, z, pitch = fk(q)
        far = (90, 60, 40, 25, 15, 8, 4, 2) if k == "RY" else (300, 200, 130, 90, 60, 40, 25, 15, 8, 4)
        err = None
        for n in far if self.inc is None else (self.inc,):
            t, p = dict(X=x, Y=y, Z=z), pitch
            if k == "RY":
                p -= d * n
            else:
                t[k] += d * n / 1000
            try:
                qs = line(q, t["X"], t["Y"], t["Z"], p)
                break
            except Unreachable as e:
                err = err or e
        else:
            raise RuntimeError(tr("手臂太直或太靠近底座，不能走直線。請先把 A2、A3 往負的方向動一點") if tr("不能開始走直線") in str(err) else
                               tr("不能再往這個方向移動，%s") % err)
        self.r.speed = 1.0
        self.r.start_track(Track([Segment("lin", q, qs[-1], C.LIN_VMAX * 1000)]))
        if self.inc is None:
            self.jogging = True
        else:
            self.work(tr("移動中"), self.r.wait, tr("到位"))

    def jog_base(self, i, d):
        self.idle()
        self.need_xy()
        t = self.xy.pos()
        if self.inc is None:
            t[i] = d * C.XY_LIMIT[i]
            self.jogging = True
        else:
            t[i] += d * self.inc * (C.XY_COUNTS_PER_MM[i] or C.XY_GUESS)      # 微動量的單位是 mm
        self.move_xy(t)

    def jog_end(self):
        if self.jogging:
            self.jogging = False
            self.halt.set()
            self.r.stop()

    def go_joints(self, only=None):
        keys = ("A1", "A2", "A3", "A4", "A5")

        def do():
            self.idle()
            v, q = self.filled(keys, only), self.r.command()
            q = [v.get(k, a) for k, a in zip(keys, q)]
            check_limits(q)
            self.move(q)
            self.used(v)
        self.try_(do)

    def other(self, t, pitch, roll, fixed):
        """到不了的時候，問要不要改去最接近的位置。回傳關節角度，不要就回傳 None。"""
        s = "X %.0f  Y %.0f  Z %.0f" % tuple(v * 1000 for v in t)
        if fixed:
            try:
                q = ik(*t, None, roll, near=pitch)
                if messagebox.askyesno(tr("這個角度做不到"), tr("%s 到得了，但 RY 不能是 %.0f，最接近的是 %.0f。\n\n用 RY %.0f 移過去嗎？") % (s, -pitch, -fk(q)[3], -fk(q)[3])):
                    return q
                self.say(tr("沒有移動"))
                return None
            except Unreachable:
                pass
        n = nearest(*t)
        r = hypot(t[0], t[1]) * 1000
        why = tr("太靠近底座") if r < 130 else tr("離底座太遠") if r > 580 else tr("超出手臂能彎的範圍")
        near = "X %.0f  Y %.0f  Z %.0f" % tuple(v * 1000 for v in n)
        if messagebox.askyesno(tr("手臂到不了這裡"), tr("%s %s。\n\n最近到得了的位置是\n%s\n\n移到那裡嗎？") % (s, why, near)):
            return ik(*n, None, roll, near=pitch)
        self.say(tr("%s %s，沒有移動") % (s, why), AMBER)
        return None

    def show_reach(self, tip):
        """X Y Z 旁邊的範圍。已經打進去的數字會算在內，到不了的格子變紅字。"""
        t, v = [a / 1000 for a in tip], {}
        for k in ("X", "Y", "Z", "RY"):
            try:
                v[k] = float(self.goal[k].get())
                if not isfinite(v[k]):
                    del v[k]
            except ValueError:
                pass
        for i, k in enumerate("XYZ"):
            if k in v and abs(v[k]) < 5000:
                t[i] = v[k] / 1000
        for i, k in enumerate("XYZ"):
            a = reach(*t, i, -v["RY"] if "RY" in v else None)
            self.can[i].configure(text="%d ~ %d" % tuple(a) if a else tr("到不了"), fg=DIM if a else "#ff8f8f")
            bad = k in v and (a is None or not a[0] - 10 < v[k] < a[1] + 10)
            self.box[k].configure(fg="#ff8f8f" if bad else TXT)

    def go_xyz(self, only=None):
        def do():
            self.idle()
            v = self.filled(("X", "Y", "Z", "RX", "RY"), only)
            q = self.r.command()
            x, y, z, p = fk(q)
            t = [v[k] / 1000 if k in v else d for k, d in zip("XYZ", (x, y, z))]
            roll = v.get("RX", q[4])
            try:                                    # 沒指定俯仰就盡量不變，不行才找最接近的
                new = ik(*t, -v["RY"], roll) if "RY" in v else ik(*t, None, roll, near=p)
            except Unreachable:
                new = self.other(t, -v["RY"] if "RY" in v else p, roll, "RY" in v)
                if new is None:
                    return
            self.move(new)
            self.used(v)
        self.try_(do)

    def sure(self):
        """這次開啟後還沒歸零過，角度不一定是真的。"""
        return self.homed or messagebox.askyesno(tr("原點還沒設定"), tr("這次還沒有點「原點」歸零，畫面上的角度可能不對。\n"
                                                 "手臂實際的姿勢和畫面上的數字、3D 圖一樣嗎？"))

    def home(self):
        def do():
            self.idle()
            if not self.r.enabled:
                raise RuntimeError(self.r.fault or tr("請先按上方的「馬達」開啟"))
            if self.sure():
                self.move(list(C.HOME_POSE))
        self.try_(do)

    def enable(self):
        self.try_(lambda: self.r.enable())

    def disable(self):
        if messagebox.askyesno(tr("關閉馬達"), tr("馬達會斷電，手臂可能下墜。已經扶住或在安全姿勢？")):
            self.halt.set()
            self.try_(self.r.disable)

    def zero(self):
        """告訴程式「手臂現在就在原點」。手臂不會動。"""
        def do():
            if self.r.enabled:
                raise RuntimeError(tr("要設定原點，請先按上方的「馬達」關閉"))
            if messagebox.askyesno(tr("設定原點 (歸零)"), tr("這不會移動手臂，只是告訴程式「手臂現在就在原點」。\n\n手臂已經擺到原點姿勢，並對準標記了嗎？\n\n原點姿勢：") + C.HOME_TEXT):
                self.r.zero()
                self.homed, self.midway = True, False
        self.try_(do)

    def auto_home(self):
        """自動校正。要切換 FPGA 檔的時候，先問要不要連底板一起做。"""
        if self.split and not isinstance(self.r, NoArm) and not self.r.enabled and not self.busy:
            a = messagebox.askyesnocancel(tr("自動校正"), tr("底板也要校正嗎？\n\n是：先校正底板，再切回來校正手臂\n否：只校正手臂"))
            if a is None:
                return
            if a:
                self.home_xy(True)
                return
        self.home_arm()

    def home_arm(self):
        """用感測器自動校正原點。真機要先用 5_sensor_test.py 量過觸發角度。"""
        def do():
            self.idle()
            if isinstance(self.r, NoArm):
                self.home_xy(True)
                return
            table = homing.DEMO if self.sim else homing.load()
            if not table:
                raise RuntimeError(tr("還沒有感測器資料，請先執行 5_sensor_test.py"))
            learn = any(e.get("rough") for e in table.values())      # 感測器位置還是概略值，先讓手臂自己量
            if learn and not self.homed:
                raise RuntimeError(tr("第一次要先記住感測器位置：請關閉馬達，把手臂精準對準原點標記，點「原點」歸零，再按「自動校正」"))
            on = self.r.enabled
            back = self.midway and not learn
            rough = not on and not learn and not back
            if not rough and not back and not self.homed:
                raise RuntimeError(tr("還沒設定原點。請先關閉馬達，把手臂大致擺到原點姿勢，再按「自動校正」"))
            left = homing.missing(table)
            ask = tr("手臂會一軸一軸自己動，慢慢去碰感測器，需要幾分鐘。\n\n1. 手臂周圍已經淨空\n2. 有人守在實體急停旁")
            if rough:
                ask += tr("\n3. 馬達電源已打開，手臂大致擺在原點姿勢 (差 %.0f 度以內)：") % homing.MARGIN + C.HOME_TEXT
                if homing.wrist(table):
                    ask += tr("\n   手腕的高低不用擺準，會自己往下找開關 (最多 %.0f 度)") % homing.FIND
            if back:
                ask += tr("\n3. 馬達電源已打開。上次停在半路，手臂會從現在的位置自己回到原點，不用重新擺")
            if not learn:
                ask += tr("\n\n連線卡住時會自動斷電，倒數 %d 秒後自己接著動。看到倒數不要靠近，要中止就按「急停」或 Esc") % homing.REST
            if learn:
                ask = tr("第一次執行：手臂會自己碰感測器，記住它們的位置，原點不變。\n剛才歸零時有精準對準標記嗎？之後的校正都以它為準。\n\n") + ask + tr("\n3. 馬達電源已打開")
            if table.get("A5", {}).get("rough"):
                ask += tr("\n4. 夾爪會自轉，左右各 %.0f 度找開關。相機線和夾爪線夠長、不會纏到") % homing.ROLL
            if left:
                ask += tr("\n\n這幾軸沒有感測器資料，不會校正：") + ", ".join(left)
            if not messagebox.askyesno(tr("自動校正"), ask + tr("\n\n開始？")):
                return
            self.idle()
            if self.r.enabled != on:
                raise RuntimeError(tr("馬達狀態變了，請再按一次"))
            self.homed = learn                  # 只是記住感測器，原點沒有變
            r, halt = self.r, self.halt

            def go():
                if self.sim:
                    homing.practice(r.hw.s, [random.uniform(-6, 6) for _ in range(5)] if rough else None)
                if rough:
                    r.zero()
                    if halt.is_set():
                        raise RuntimeError(tr("已停止"))
                if not r.enabled:
                    r.enable()
                if learn:
                    res = homing.Homing(r, table, halt.is_set, self.homing_step, not self.sim).run(learn)
                    self.homing_done = tr("已記住感測器位置：") + "  ".join("%s %.2f°" % (n, table[str(k)]["angle"]) for k, n, _ in res) + (
                        tr("  A5 沒有碰到開關，只能手動對準") if "A5" in homing.missing(table) else "")
                    return
                self.midway = False
                try:
                    res = homing.calibrate(r, table, halt.is_set, self.homing_step, not self.sim, rough or back)
                except Exception:
                    self.midway = halt.is_set() or r.jam        # 只是停下來，角度還是對的
                    raise
                self.homed = not (left and (rough or back))
                self.homing_done = tr("自動校正完成。修正：") + "  ".join("%s %+.2f°" % x for x in res) + (
                    tr("  沒校正：") + ", ".join(left) if left else "")
            self.homing_done = ""
            self.work(tr("自動校正中"), go, lambda: self.homing_done)
        self.try_(do)

    def homing_step(self, t):
        self.note = t               # 在背景執行，由 tick 顯示

    def kill(self):
        self.halt.set()
        self.jogging = False
        bad = None
        for off in (self.r.disable, self.xy.off) if self.xy else (self.r.disable,):
            try:
                off()
            except Exception as e:
                bad = e
        self.say(tr("斷電指令沒有送到！馬上按實體急停或關掉馬達電源 (%s)") % bad if bad else tr("已停止並斷電。手臂可能下墜"), "#ff8f8f")

    # ---------- 連線 ----------
    def connect(self):
        if getattr(self, "link", None) and self.link.w.winfo_exists():
            self.link.w.lift()
        else:
            self.link = Links(self)

    def change(self, robot, sim):
        """換成另一個手臂 (真機或模擬)，重建畫面，程式內容保留。"""
        text = self.text()
        self.close_cams()
        self.vision.release()
        self.alive = False
        self.halt.set()
        for w in self.root.winfo_children():
            w.destroy()
        p = Pendant(self.root, robot, sim)
        p.ed.insert("1.0", text)
        return p

    # ---------- 底板 ----------
    def need_xy(self):
        if not self.xy:
            raise RuntimeError(tr("手臂模式下不能動底板，請先按「切到底板」"))

    def move_xy(self, t):
        if self.try_(lambda: (self.need_xy(), self.xy.check(t), True)):
            self.work(tr("底板移動中"), lambda: self.xy.move(t, self.halt), tr("底板到位"))
        else:
            self.jogging = False

    def go_xy(self, only=None):
        def do():
            self.idle()
            v = self.filled(("B0", "B1"), only)
            self.need_xy()
            now = self.xy.pos()
            self.move_xy([v.get("B%d" % i, now[i]) for i in (0, 1)])
            self.used(v)
        self.try_(do)

    def zero_xy(self):
        def do():
            self.idle()
            self.need_xy()
            if messagebox.askyesno(tr("底板歸零"), tr("把底板目前的位置設為 0？\n請先把底板放在行程中間")):
                self.xy.zero()
        self.try_(do)

    def home_xy(self, arm=False):
        """底板兩軸各碰兩端的限位，把正中間當成 0。在手臂模式會先切過去。arm=True：做完切回手臂，接著校正手臂。"""
        def do():
            self.idle()
            if not self.xy and self.r.enabled:
                raise RuntimeError(tr("請先讓手臂回原點，再按上方的「馬達」關閉"))
            ask = tr("底板會自己走到四個方向的盡頭找限位，再停在正中間，大約 5 分鐘。\n\n1. 底板四周沒有東西擋住\n2. S2、S4 (Servo On) 已打開\n3. 有人守在 S6 (底板急停) 旁邊")
            if not self.xy:
                ask += tr("\n4. 會先切到底板，手臂會忘記位置、沒有出力，要站得穩或有東西支撐")
            if not messagebox.askyesno(tr("底板自動校正"), ask + tr("\n\n開始？")):
                return
            self.idle()
            if not self.xy:
                if self.r.enabled:
                    raise RuntimeError(tr("馬達狀態變了，請再按一次"))
                self.use_xy()
                self.set_speed(self.pct)
            x = self.xy

            def go():
                n = x.home(self.halt, self.homing_step)
                self.homing_done = tr("底板校正完成，現在在正中間。行程 X %d、Y %d counts") % tuple(n)
                if arm and self.split:
                    self.next = self.back_to_arm
            self.homing_done, self.next = "", None
            self.work(tr("底板自動校正中"), go, lambda: self.homing_done)
        self.try_(do)

    def back_to_arm(self):
        """底板校正完，切回手臂並接著校正。手臂要動之前一樣會先問。"""
        self.try_(self.use_arm)
        self.set_speed(self.pct)
        if not isinstance(self.r, NoArm):
            self.home_arm()

    def switch(self):
        """換 FPGA 檔時手臂一定會斷電並忘記位置，所以只准在原點、停用後切換。"""
        to_xy = not isinstance(self.r, NoArm)

        def do():
            self.idle()
            if to_xy and self.r.enabled:
                raise RuntimeError(tr("請先讓手臂回原點，再按上方的「馬達」關閉"))
            if to_xy and self.homed and max(abs(a - b) for a, b in zip(self.r.fb, C.HOME_POSE)) > 1.5:
                raise RuntimeError(tr("手臂不在原點，不能切換。切換後手臂會忘記位置"))
            q = (tr("手臂會斷電，移動底板時要有東西支撐。切換？") if to_xy else tr("切回後手臂要重新對準標記並歸零。切換？"))
            if messagebox.askyesno(tr("切換"), q):
                self.use_xy() if to_xy else self.use_arm()
        self.try_(do)
        self.set_speed(self.pct)

    def use_xy(self):
        try:
            self.r.close()
        finally:                        # 後面就算連不上，也可以按「切回手臂」再試
            self.r = NoArm()
            self.mode.set(tr("切回手臂"))
        if self.sim:
            from rm501.sim import SimSession
            s = SimSession(arm=False, xy=True)
        else:
            s = open_session(C.XY_BITFILE)
        try:
            x = XY(s)
            if self.memo:
                x.restore(self.memo)
        except BaseException:
            s.close()
            raise
        self.xy = x
        self.say(tr("底板模式。") + (tr("沿用剛才的底板位置") if self.memo else tr("請先按底板的「自動校正」")))

    def use_arm(self):
        x, self.xy = self.xy, None
        if x:
            self.memo = None
            try:
                if x.homed:
                    self.memo = x.pos()
                x.off()
            finally:
                x.s.close()
        if self.sim:
            from rm501.sim import SimSession
            self.r = Robot(session=SimSession())
        else:
            self.r = Robot()
        self.homed = self.midway = False
        self.mode.set(tr("切到底板"))
        self.say(tr("手臂模式。請對準標記後點上方的「原點」歸零") + (tr("。請關掉底板的 S2、S4，不然底板會慢慢飄") if self.memo else ""))

    # ---------- 路徑 ----------
    def text(self):
        return self.ed.get("1.0", "end-1c")

    def start(self):
        """程式從哪裡開始算：手臂和底板現在的位置。"""
        return (self.r.fb if isinstance(self.r, NoArm) else self.r.command()), self.base_pos()

    def cur_line(self):
        return int(self.ed.index("insert").split(".")[0])

    def newline(self, e):
        """換行時保持縮排。"""
        row = self.ed.get("insert linestart", "insert")
        pad = row[:len(row) - len(row.lstrip())]
        if re.match(r"(?i)\s*(FOR|LOOP|WHILE|IF|ELSE|DEF)\b", row):
            pad += "  "
        self.ed.insert("insert", "\n" + pad)
        self.ed.see("insert")
        return "break"

    def insert(self, t):
        """插在游標下一行；游標在空行就直接填入。縮排跟著目前這一行。"""
        if self.busy:
            self.say(tr("移動中不能修改程式"), AMBER)
            return
        n = self.cur_line()
        row = self.ed.get("%d.0" % n, "%d.end" % n)
        pad = row[:len(row) - len(row.lstrip())]
        self.ed.edit_separator()                    # 復原 (Ctrl+Z) 一次只退一步
        if row.strip():
            pad += "  " if re.match(r"(?i)\s*(FOR|LOOP|WHILE|IF|ELSE|DEF)\b", row) else ""
            self.ed.insert("%d.end" % n, "\n")
            n += 1
        else:
            self.ed.delete("%d.0" % n, "%d.end" % n)
        rows = [pad + x for x in t.split("\n")]
        self.ed.insert("%d.0" % n, "\n".join(rows))
        self.ed.edit_separator()
        blank = [i for i, x in enumerate(rows) if not x.strip()]
        self.ed.mark_set("insert", "%d.end" % (n + (blank[0] if blank else len(rows) - 1)))
        self.ed.see("insert")
        self.ed.focus_set()

    def toggle_cont(self):
        """在游標那一行加上或拿掉 CONT。"""
        if self.busy:
            return
        n = self.cur_line()
        row = self.ed.get("%d.0" % n, "%d.end" % n)
        m = re.match(r"([^;#]*?)(\s*)([;#].*)?$", row)
        code, gap, rem = m.group(1), m.group(2), m.group(3) or ""
        if not re.match(r"(?i)\s*(PTP|LIN|HOME)", code):
            self.say(tr("請把游標放在 PTP 或 LIN 那一行"), AMBER)
            return
        new = re.sub(r"(?i)[,\s]+(CONT|C_DIS|C_PTP)(\s+[\d.]+)?$", "", code)
        new = new if new != code else code + " CONT"
        self.ed.edit_separator()
        self.ed.replace("%d.0" % n, "%d.end" % n, new + (gap or " ") * bool(rem) + rem)
        self.ed.edit_separator()

    def teach(self, lin):
        """把手臂目前的位置寫成一行。LIN 會換算成那一行當時的 BASE 和 TOOL。"""
        def do():
            if isinstance(self.r, NoArm):
                raise RuntimeError(tr("底板模式下不能記錄手臂位置"))
            q = list(self.r.fb)
            self.insert(P.tip_text(q, *P.frame_at(self.text(), self.cur_line(), q)) if lin else P.ptp_text(q))
        self.try_(do)

    def update_editor(self):
        """行號、上色，並即時檢查程式、顯示游標那一行的結果。"""
        t, n = self.text(), self.cur_line()
        if (t, n) == self.seen:
            if self.calc is None:
                self.explain()
            return
        new_text = self.seen is None or self.seen[0] != t
        self.seen = (t, n)
        self.ed.tag_remove("cur", "1.0", "end")
        self.ed.tag_add("cur", "%d.0" % n, "%d.0" % (n + 1))
        if new_text:
            rows = t.split("\n")
            self.num.configure(state="normal")
            self.num.delete("1.0", "end")
            self.num.insert("1.0", "\n".join("%3d" % (i + 1) for i in range(len(rows))))
            self.num.configure(state="disabled")
            self.num.yview_moveto(self.ed.yview()[0])
            for g in ("cmd", "key", "log", "rem", "bad"):
                self.ed.tag_remove(g, "1.0", "end")
            for i, r in enumerate(rows, 1):
                k = re.search(r";|；|#|//", r)
                code = r[:k.start()] if k else r
                for g, rx in (("cmd", r"\b(PTP|LIN|PTP_REL|LIN_REL|HOME|TABLE|GRIP|WAIT|CONT|C_DIS|C_PTP|TRUE|FALSE|OFF)\b"), ("key", r"(?<!\w)(A[1-5](?!\d)|R[XYZ](?!\w)|[XYZPV](?![A-Za-z_]))"),
                              ("log", r"\b(FOR|TO|STEP|ENDFOR|LOOP|ENDLOOP|WHILE|ENDWHILE|IF|THEN|ELSE|ENDIF|DEF|END|AND|OR|NOT|BASE|TOOL)\b")):
                    for m in re.finditer(rx, code, re.I):
                        self.ed.tag_add(g, "%d.%d" % (i, m.start()), "%d.%d" % (i, m.end()))
                if k:
                    self.ed.tag_add("rem", "%d.%d" % (i, k.start()), "%d.end" % i)
            self.calc = None
            self.due = time.monotonic() + .4        # 停止打字後才檢查，長程式才不會卡
        self.explain()

    def explain(self):
        """檢查程式 (同樣的內容只算一次)，並說明游標那一行走完的位置。"""
        t, n = self.seen
        if not t.strip():
            self.info.configure(text=tr("直接打字，第一行寫 HOME，接著例如 PTP X 320, Y 0, Z 100 或 LIN Z 50, V 30\n按「說明」看全部寫法"), fg=DIM)
            return
        if self.calc is None:
            if time.monotonic() < self.due:
                return
            self.ed.tag_remove("bad", "1.0", "end")
            try:
                self.calc = P.check(t, *self.start())
            except P.PathError as e:
                self.calc = e
                if e.line:
                    self.ed.tag_add("bad", "%d.0" % e.line, "%d.0" % (e.line + 1))
        if isinstance(self.calc, Exception):
            self.info.configure(text=str(self.calc), fg="#ff8f8f")
            return
        here = [s for s in self.calc if s["line"] == n]
        acts = sum(s["type"] != "set" for s in self.calc)
        msg = tr("檢查通過，共 %d 個動作") % acts
        if here:
            s = here[0]
            x, y, z, p = fk(s["end"], s["tool"])
            x, y, z = P.to_base(x, y, z, s["base"])
            more = tr("　(這行會執行 %d 次，顯示第 1 次)") % len(here) if len(here) > 1 else ""
            fr = tr("　[BASE/TOOL 座標]") if any(s["base"]) or s["tool"] else ""
            msg = tr("第 %d 行結束時　A1~A5: %s%s\nX %.0f  Y %.0f  Z %.0f  RX %.0f  RY %.0f%s　底板 %.0f, %.0f") % (
                (n, "  ".join("%.1f" % v for v in s["end"]), more, x * 1000, y * 1000, z * 1000, s["end"][4], -p + 0.0, fr) + tuple(s["end_xy"]))
        self.info.configure(text=msg, fg="#5fd38d")

    def save(self):
        n = filedialog.asksaveasfilename(defaultextension=".txt", filetypes=[(tr("路徑程式"), "*.txt")])
        if n:
            self.try_(lambda: (P.save(n, self.text()), self.ed.edit_modified(False), self.say(tr("已存檔"))))

    def load(self):
        if self.busy:
            self.say(tr("移動中不能修改程式"), AMBER)
            return
        if self.ed.edit_modified() and self.text().strip() and not messagebox.askyesno(tr("開啟檔案"), tr("目前的程式還沒存檔，要蓋掉嗎？")):
            return
        n = filedialog.askopenfilename(filetypes=[(tr("路徑程式"), "*.txt *.json")])

        def do():
            t = P.load(n)
            self.ed.delete("1.0", "end")
            self.ed.insert("1.0", t)
            self.ed.edit_modified(False)
        if n:
            self.try_(do)

    def help(self):
        w = tk.Toplevel(self.root, bg=BG)
        w.title(tr("任務的寫法") if self.at_tasks else tr("路徑程式的寫法"))
        h = tk.Frame(w, bg=BG)
        h.pack(fill="x", padx=14, pady=(10, 0))
        self.btn(h, tr("開啟完整說明書"), self.manual, KEY, 11, pady=2).pack(side="left")
        t = tk.Text(w, width=78, height=34, bg=BG, fg=TXT, relief="flat", font=("Consolas", 12), padx=14, pady=10, wrap="word")
        b = tk.Scrollbar(w, command=t.yview)
        t.configure(yscrollcommand=b.set)
        b.pack(side="right", fill="y")
        t.pack(fill="both", expand=True)
        t.insert("1.0", task_help() if self.at_tasks else P.help_text() + tr("\n\n【可用範圍 (度)】\n") + "\n".join("A%d  %g ~ %g" % (i + 1, C.QMIN[i], C.QMAX[i]) for i in range(5)))
        t.configure(state="disabled")
        w.bind("<Escape>", lambda e: (self.kill(), w.destroy()))        # Esc 在哪個視窗都是停止

    def manual(self):
        """用電腦預設的程式開 README (中文或英文)。"""
        n = lang.readme()
        try:
            os.startfile(n)                 # Windows
        except AttributeError:
            import webbrowser
            webbrowser.open("file:///" + n.replace("\\", "/"))
        except OSError as e:
            self.say(str(e), AMBER)

    def goto(self):
        """直接移到游標那一行的終點，走關節路徑。"""
        def do():
            self.idle()
            n = self.cur_line()
            here = [s for s in P.check(self.text(), *self.start()) if s["line"] == n]
            if not here or here[0]["type"] not in ("move", "lin", "xy"):
                raise ValueError(tr("請把游標放在 PTP、LIN、HOME 或 TABLE 那一行"))
            if here[0]["type"] == "xy":
                self.move_xy(here[0]["xy"])
            elif self.sure():
                self.move(here[0]["q"])
        self.try_(do)

    def loops(self):
        return re.search(r"(?mi)^\s*LOOP\b", self.text()) is not None

    def run_path(self):
        if self.at_tasks:                       # 在「任務」那一頁，執行的是選到的任務
            self.try_(self.tasks.go)
            return

        def prep():
            self.idle()
            if not self.r.enabled:
                raise ValueError(self.r.fault or tr("請先按上方的「馬達」開啟"))
            q, base = self.start()
            return q, base, P.check(self.text(), q, base)
        got = self.try_(prep)
        if got and self.sure() and messagebox.askyesno(tr("執行路徑"), tr("%s共 %d 個動作，速度 %d%%。\n手臂周圍淨空，手在急停上？") % (
                tr("會一直重複，按「中止」才停。一圈") if self.loops() else "", sum(s["type"] != "set" for s in got[2]), self.pct)):
            q, base, steps = got
            text = self.text()
            self.frames = []
            self.view.set_plan(steps, q, base)
            self.view.trail.clear()
            self.ed.configure(state="disabled")         # 執行中不能改，畫面標示的行才會對
            self.work(tr("執行路徑中"), lambda: P.run(self.r, text, self.halt, lambda i, k: setattr(self, "step_now", i)), tr("路徑完成"))

    def halt_path(self):
        self.halt.set()
        self.r.stop()

    # ---------- 更新畫面 ----------
    def tick(self):
        if not self.alive:
            return
        try:
            self.refresh()
        except Exception as e:                      # 一次出錯不能讓畫面從此不更新
            self.say(tr("畫面更新出錯: %s") % e, "#ff8f8f")
        finally:
            self.root.after(100, self.tick)

    def refresh(self):
        r, arm = self.r, not isinstance(self.r, NoArm)
        if self.step_now != self.shown:
            self.shown = self.step_now
            self.ed.tag_remove("now", "1.0", "end")
            if self.shown is not None:
                self.ed.tag_add("now", "%d.0" % self.shown, "%d.0" % (self.shown + 1))
                self.ed.see("%d.0" % self.shown)
        if not self.busy and self.ed["state"] == "disabled":
            self.ed.configure(state="normal")
        if not self.busy and not self.jogging:
            self.update_editor()
        for a in (True, False):
            self.gripb[a].configure(bg=ON if arm and r.grip is a else KEY)
        tip = [v * 1000 for v in fk(r.fb)[:3]]
        for i in range(5):
            self.val["A%d" % (i + 1)].configure(text="%.2f" % r.fb[i] if arm else "--")
            self.sen[i].configure(text=tr("感測") if r.sensor[i] else "")
        for k, v in zip(("X", "Y", "Z", "RX", "RY", "RZ"), tip + [r.fb[4], -fk(r.fb)[3] + 0.0, r.fb[0]]):
            self.val[k].configure(text="%.1f" % v if arm else "--")
        if arm and not self.busy and not self.jogging and (self.can_at is None or max(abs(a - b) for a, b in zip(tip, self.can_at)) > 2):
            self.can_at = tip                       # 停下來才重新算
            self.show_reach(tip)
        pos = None
        if self.xy:
            try:
                pos = self.xy.pos()
            except Exception as e:
                self.say(tr("底板通訊中斷: %s") % e, "#ff8f8f")
        for i in (0, 1):
            self.val["B%d" % i].configure(text="%.0f" % pos[i] if pos else "--")
        base = pos or self.memo or [0, 0]
        if arm:
            self.view.record(r.fb, base)
        if self.frames and (self.busy or self.jogging):
            self.frames = []                        # 真的在動就結束預演
        if self.view.winfo_ismapped():
            if self.frames:
                k, q, b = self.frames.pop(0)
                self.view.show(q, b, True)
                shown = (q, b, None)
            else:
                self.view.show(r.fb, base, grip=getattr(r, "grip", None) if arm else None)
                shown = (r.fb, base, getattr(r, "grip", None) if arm else None)
            if self.view.cams:
                self.update_cams(*shown)
        mode = tr("底板") if not arm else tr("手臂") if self.split else tr("手臂＋底板")
        state = (tr("故障"), RED) if r.fault else (tr("執行路徑"), ON) if self.step_now is not None else (
            (tr("移動中"), ON) if self.busy or self.jogging else (tr("待機"), TXT))
        self.lamp[tr("模式")].configure(text=mode)
        self.lamp[tr("馬達")].configure(text="ON" if r.enabled else "OFF", fg="#5fd38d" if r.enabled else "#ff8f8f")
        self.lamp[tr("狀態")].configure(text=state[0], fg="#ff8f8f" if r.fault else state[1])
        self.lamp[tr("原點")].configure(text="--" if not arm else tr("已設定") if self.homed else tr("未設定"), fg=TXT if self.homed or not arm else AMBER)
        if r.fault and not r.jam:
            self.midway = False                     # 跟不上、編碼器斷訊：角度不能相信了
        if self.busy and self.note:
            if r.fault:                             # 斷電後倒數，等一下會自己接著動
                self.root.bell()
            self.say(self.note, AMBER if r.fault else TXT)
        self.note = ""
        if not self.busy and self.result:
            self.say(*self.result)
            self.result = None
            if self.next:
                f, self.next = self.next, None
                self.root.after(10, f)
        elif r.fault and not self.busy:
            self.say(r.fault, "#ff8f8f")
        self.vision.tick()
        self.tasks.tick()

    def switch_lang(self, new):
        """換語言要重新開啟程式。會回到模擬模式，所以馬達要先關。"""
        if self.r.enabled or self.busy:
            self.say(tr("請先停止移動，並按上方的「馬達」關閉"), AMBER)
            return
        ask = ("程式會重新開啟並切換成中文，回到模擬模式。沒存檔的路徑程式會不見。繼續？" if new == "zh" else
               "The program will restart in English and return to simulation. Unsaved path programs will be lost. Continue?")
        if not messagebox.askyesno(lang.NAMES[new], ask):
            return
        lang.save(new)
        self.quit()
        subprocess.Popen([sys.executable, os.path.abspath(sys.argv[0])] + sys.argv[1:])

    def quit(self):
        if self.r.enabled and not messagebox.askyesno(tr("關閉"), tr("關閉後馬達會斷電，手臂可能下墜。確定？")):
            return
        self.close_cams()
        self.vision.release()
        self.alive = False
        self.halt.set()
        if isinstance(self.r, NoArm) and self.xy:
            self.try_(self.xy.off)
            self.try_(self.xy.s.close)
        try:
            self.r.close()
        except Exception as e:          # 通訊斷了也要關得掉視窗，但要讓人知道馬達可能還有電
            messagebox.showerror(tr("關閉"), tr("斷電指令沒有送到！馬上按實體急停或關掉馬達電源 (%s)") % e)
        self.root.destroy()


class Links:
    """連線視窗：掃描設備，按按鈕連線。掃描和連線都在背景執行，視窗不會卡住。"""

    def __init__(self, pendant):
        self.p, self.jobs, self.rows = pendant, 0, {}
        w = self.w = tk.Toplevel(pendant.root, bg=BG, padx=14, pady=12)
        w.title(tr("連線"))
        w.bind("<Escape>", lambda e: pendant.kill())            # Esc 在哪個視窗都是停止
        t = tk.Frame(w, bg=BG)
        t.pack(fill="x")
        pendant.btn(t, tr("重新掃描"), self.scan, GREEN, 12).pack(side="left", ipadx=10, ipady=3)
        tk.Label(t, text=tr("cRIO 的 IP"), bg=BG, fg=DIM, font=(F, 10)).pack(side="left", padx=(18, 6))
        self.ip = tk.StringVar(value=C.IP)
        pendant.entry(t, self.ip, 16).pack(side="left", ipady=3)
        self.g = tk.Frame(w, bg=CARD, padx=12, pady=8)
        self.g.pack(fill="both", expand=True, pady=10)
        self.g.columnconfigure(2, weight=1)
        for k, n in (("crio", tr("cRIO (手臂、底板)")), ("ni", tr("NI 驅動")), ("hand", tr("相機　手臂上")), ("out", tr("相機　外面")), ("com", tr("COM 埠"))):
            self.row(k, n)
        self.act("crio", tr("改用模擬") if not pendant.sim else tr("連接真機"), self.go_sim if not pendant.sim else self.go_real)
        self.msg = tk.Label(w, text="", bg=BG, fg=TXT, font=(F, 11), anchor="w", justify="left", wraplength=760)
        self.msg.pack(fill="x")
        self.scan()

    def row(self, k, name):
        i = len(self.rows)
        lamp = tk.Label(self.g, text=tr("●"), bg=CARD, fg=DIM, font=(F, 14))
        lamp.grid(row=i, column=0, pady=5)
        tk.Label(self.g, text=name, bg=CARD, fg=TXT, font=(F, 11, "bold"), width=16, anchor="w").grid(row=i, column=1, padx=8)
        text = tk.Label(self.g, text="", bg=CARD, fg=DIM, font=(F, 10), width=56, anchor="w", justify="left", wraplength=450)
        text.grid(row=i, column=2, sticky="w")
        b = self.p.btn(self.g, "", None, KEY, 10, width=11)
        self.rows[k] = (lamp, text, b, i)

    def act(self, k, label, cmd):
        """設定這一列的按鈕，label=None 就收起來。"""
        b, i = self.rows[k][2:]
        if label:
            b.configure(text=label, command=cmd)
            b.grid(row=i, column=3, padx=(8, 0), ipady=2)
        else:
            b.grid_forget()

    def put(self, k, ok, text):
        lamp, label = self.rows[k][:2]
        lamp.configure(fg=DIM if ok is None else "#5fd38d" if ok else "#ff6b6b")
        label.configure(text=text, fg=TXT if ok else DIM)

    def job(self, fn, done):
        """fn 在背景跑，結果交給 done(結果, 錯誤)。"""
        box = []

        def go():
            try:
                box.append((fn(), None))
            except Exception as e:
                box.append((None, e))

        def poll():
            if not self.w.winfo_exists():
                if not box:
                    self.p.root.after(100, poll)
                elif hasattr(box[0][0], "close"):
                    box[0][0].close()                   # 視窗關掉後才連上，不能放著不管
                return
            if box:
                done(*box[0])
            else:
                self.p.root.after(100, poll)      # 不能用 self.w.after，視窗關掉就不會再執行
        threading.Thread(target=go, daemon=True).start()
        poll()

    def save_ip(self):
        if self.ip.get().strip() != C.IP:
            C.set_ip(self.ip.get())

    def scan(self):
        self.save_ip()
        for k in self.rows:
            self.put(k, None, tr("掃描中…"))
        self.job(links.crio, lambda r, e: self.put("crio", *(r or (False, str(e)))))
        self.job(links.driver, self.show_driver)
        self.job(links.cameras, self.show_cameras)
        self.job(links.com_ports, lambda r, e: self.put("com", None, (tr("、").join("%s (%s)" % x for x in r) if r else tr("沒有")) + tr("　※ 手臂和相機都不用 COM 埠")))

    def show_driver(self, r, e):
        ok, t = r or (False, str(e))
        self.put("ni", ok, t)
        need = not ok and "pip install nifpga" in t
        self.act("ni", tr("安裝 nifpga") if need else None, lambda: self.install("ni", "nifpga"))

    def show_cameras(self, r, e):
        if isinstance(e, ImportError):
            for k in ("hand", "out"):
                self.put(k, False, tr("還沒安裝相機套件 (pypylon、numpy)"))
            self.act("hand", tr("安裝套件"), lambda: self.install("hand", "pypylon", "numpy"))
            return
        for k in ("hand", "out"):
            self.act(k, None, None)
        for k, ok, t in r or [(k, False, str(e)[:200]) for k in ("hand", "out")]:
            self.put(k, ok, t)
        if r and any(ok for _, ok, _ in r):
            self.act("hand", tr("看畫面"), self.open_camera)

    def install(self, k, *names):
        self.act(k, None, None)
        self.msg.configure(text=tr("正在安裝 %s，可能要幾分鐘…") % tr("、").join(names), fg=TXT)

        def done(r, e):
            ok, t = r or (False, str(e))
            self.msg.configure(text=tr("安裝完成") if ok else tr("安裝失敗: ") + t, fg=TXT if ok else "#ff8f8f")
            self.scan()
        self.job(lambda: links.install(*names), done)

    def open_camera(self):
        subprocess.Popen([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "3_camera.py")])
        self.msg.configure(text=tr("相機視窗開啟中…"), fg=TXT)

    def ready(self):
        """換手臂之前，目前這個一定要停好。"""
        if self.p.busy or self.p.r.enabled:
            self.msg.configure(text=tr("請先停止移動，並按上方的「馬達」關閉"), fg="#ff8f8f")
            return False
        return True

    def go_real(self):
        if not self.ready():
            return
        self.save_ip()
        if not messagebox.askyesno(tr("連接真機"), tr("會把手臂的 FPGA 檔載入 cRIO，原本記住的位置會消失，之後要重新歸零。\n\n"
                                             "馬達電源關著、LabVIEW 已經關掉了嗎？"), parent=self.w):
            return
        self.act("crio", None, None)
        self.msg.configure(text=tr("連線中…"), fg=TXT)

        def go():
            ok, t = links.crio()
            if not ok:
                raise RuntimeError(t)
            return Robot()

        def done(robot, e):
            if e:
                self.act("crio", tr("連接真機"), self.go_real)
                self.msg.configure(text=tr("連線失敗: %s\n仍然是模擬模式") % e, fg="#ff8f8f")
            elif not self.ready():                      # 等待時又開始動模擬手臂
                robot.close()
                self.act("crio", tr("連接真機"), self.go_real)
            else:
                self.swap(robot, False, tr("已連上真機。請把手臂擺到原點姿勢，點「原點」歸零，速度先用 5%"))
        self.job(go, done)

    def go_sim(self):
        if self.ready():
            self.swap(Robot(simulate=True), True, tr("已切換成模擬，手臂不會動"))

    def swap(self, robot, sim, text):
        old, xy, arm = self.p.r, self.p.xy, not isinstance(self.p.r, NoArm)
        p = self.p.change(robot, sim)
        if not arm and xy:                              # 底板模式時，底板是另外開的連線
            for f in (xy.off, xy.s.close):
                try:
                    f()
                except Exception:
                    pass
        try:
            old.close()
        except Exception as e:
            text += tr("。原本的連線關閉時出錯: %s") % e
        p.say(text)


def main():
    """只從模擬開始。連真機會載入 FPGA 檔，原點會不見，所以一定要使用者自己按「連接真機」。"""
    root = tk.Tk()
    if "--split" in sys.argv:
        from rm501.sim import SimSession
        robot = Robot(session=SimSession())
    else:
        robot = Robot(simulate=True)
    Pendant(root, robot, True)
    root.mainloop()


if __name__ == "__main__":
    main()
