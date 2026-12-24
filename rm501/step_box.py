"""「任務」分頁裡的步驟清單：按按鈕加一步，改了就存檔。步驟的內容在 steps.py。"""
from .lang import tr
import tkinter as tk
from . import steps as S
from .kinematics import fk
from .look import AMBER, BAD, BG, CARD, DIM, F, KEY, MOVE, ON, RUN, TXT, wrap, low

HELP = tr("固定位置：用左邊的按鈕把手臂移到物體那裡，按「在這裡夾」，再移到要放的地方，按「放在這裡」。\n用鏡頭找：按「鏡頭找來夾」。")


class StepBox:
    def __init__(self, tab, box):
        self.tab, self.p, self.task, self.bad, self.lit = tab, tab.p, None, {}, None
        self.head = tk.Frame(box, bg=CARD)
        self.head.pack(fill="x", pady=(4, 0))
        tk.Label(self.head, text=tr("步驟"), bg=CARD, fg=TXT, font=(F, 11, "bold")).pack(side="left", padx=(2, 8))
        self.keys = [self.key(self.head, "▲", lambda: self.shift(-1)), self.key(self.head, "▼", lambda: self.shift(1)),
                     self.key(self.head, tr("修改"), self.change), self.key(self.head, tr("刪除"), self.drop),
                     self.key(self.head, tr("只跑這一步"), lambda: self.tab.run(self.now().line), MOVE)]
        self.loop = self.key(self.head, "", self.ask_times)
        self.loop.pack(side="right", padx=2, ipadx=4)
        short, foot = low(box), tk.Frame(box, bg=CARD)
        foot.pack(side="bottom", fill="x")                  # 視窗不夠高時，先縮的是清單，不是按鈕
        b = tk.Frame(box, bg=CARD)
        b.pack(fill="both", expand=True, pady=2)
        s = tk.Scrollbar(b)
        s.pack(side="right", fill="y")
        self.box = tk.Listbox(b, height=3 if short else 7, width=40, bg=BG, fg=TXT, selectbackground=ON, selectforeground="white", highlightthickness=0, relief="flat",
                              font=(F, 12), exportselection=False, activestyle="none", yscrollcommand=s.set)
        self.box.pack(side="left", fill="both", expand=True)
        s.configure(command=self.box.yview)
        self.box.bind("<Double-Button-1>", lambda e: self.p.try_(self.change))
        self.box.bind("<<ListboxSelect>>", lambda e: self.tell())
        self.note = wrap(tk.Label(foot, text="", bg=CARD, fg=DIM, font=(F, 10), anchor="nw", justify="left", wraplength=580, height=2 if short else 3))
        self.note.pack(fill="x")
        rec = lambda n: lambda: self.record(n)
        for name, row in ((tr("記下手臂現在的位置"), ((tr("在這裡夾"), rec("grab"), KEY), (tr("放在這裡"), rec("put"), KEY), (tr("移到這裡"), rec("move"), KEY), (tr("直線到這裡"), rec("line"), KEY))),
                          (tr("加動作"), ((tr("鏡頭找來夾"), lambda: self.fill("collect"), KEY), (tr("鏡頭看一下"), lambda: self.fill("see"), KEY), (tr("回原點"), lambda: self.add(S.Step("home")), KEY),
                                       (tr("夾緊"), lambda: self.add(S.Step("close")), KEY), (tr("打開"), lambda: self.add(S.Step("open")), KEY), (tr("等待"), lambda: self.fill("wait"), KEY)))):
            f = tk.Frame(foot, bg=CARD)
            f.pack(fill="x", pady=1)
            tk.Label(f, text=name, bg=CARD, fg=DIM, font=(F, 10), width=16, anchor="w").pack(side="left", padx=2)
            for t, c, col in row:
                self.keys.append(self.key(f, t, c, col))

    def key(self, box, text, cmd, color=KEY):
        b = self.p.btn(box, text, lambda: self.p.try_(cmd), color, 10, pady=2)
        b.pack(side="left", padx=2, ipadx=4)
        return b

    # ---------- 清單 ----------
    def show(self, task, pick=None):
        """顯示這個任務的步驟。pick = 選第幾步，沒說就選原本那一步。"""
        if pick is None and self.task and task and self.task.file == task.file and self.box.curselection():
            pick = self.box.curselection()[0]
        self.task, self.lit = task, None
        plan = task.plan if task and not task.bad else None
        self.bad = S.check(plan.steps) if plan else {}
        self.box.delete(0, "end")
        for i, s in enumerate(plan.steps if plan else []):
            self.box.insert("end", " %d　%s" % (i + 1, s.text()))
            if i in self.bad:
                self.box.itemconfigure(i, fg=BAD)
        for b in self.keys + [self.loop]:
            b.configure(state="normal" if plan else "disabled")
        self.loop.configure(text=(tr("重複 %d 次") % plan.times if plan.times else tr("一直重複")) if plan else "")
        if plan and plan.steps:
            i = min(len(plan.steps) - 1, len(plan.steps) if pick is None else max(0, pick))
            self.box.selection_set(i)
            self.box.see(i)
        self.tell()

    def tell(self):
        """清單下面的說明：選到的那一步有問題就說原因。"""
        t, i = self.task, self.box.curselection()
        if t and not t.bad and not t.plan:
            self.note.configure(text=tr("這是自己寫的程式，按上面的「程式碼」改"), fg=DIM)
        elif t and t.plan and i and i[0] in self.bad:
            self.note.configure(text=tr("第 %d 步到不了：%s") % (i[0] + 1, self.bad[i[0]]), fg=BAD)
        else:
            self.note.configure(text=HELP if t and t.plan else "", fg=DIM)

    def now(self):
        i = self.box.curselection()
        if not i:
            raise RuntimeError(tr("請先在清單裡選一步"))
        return self.task.plan.steps[i[0]]

    def edit(self, fn, pick=None):
        """改步驟並存檔。檔案可能剛用別的程式改過，所以先重新讀。"""
        self.p.idle()
        old = self.task
        with open(old.file, encoding="utf-8-sig") as f:
            same = old.plan.text() == f.read()
        if not same:
            self.tab.scan(old.file)
            if not self.task.plan or self.task.plan.text() != old.plan.text():
                raise RuntimeError(tr("這個檔案剛才在別的地方改過，已經重新讀進來，請再按一次"))
        fn(self.task.plan)
        self.task.plan.save(self.task.file)
        self.tab.scan(self.task.file, pick)

    # ---------- 改步驟 ----------
    def add(self, step):
        """加在選到的那一步後面。"""
        i = self.box.curselection()
        n = i[0] + 1 if i else 0
        self.edit(lambda p: p.steps.insert(n, step), n)
        if n in self.bad:
            raise RuntimeError(tr("已加入，但是第 %d 步到不了：%s") % (n + 1, self.bad[n]))
        self.p.say(tr("已加入第 %d 步") % (n + 1))

    def record(self, name):
        p = self.p
        p.idle()
        p.vision.arm_ok()
        if p.sure():
            self.add(S.here(name, p.r.fb))

    def drop(self):
        s = self.now()
        i = self.task.plan.steps.index(s)
        self.edit(lambda p: p.steps.pop(i), i)

    def shift(self, d):
        i = self.task.plan.steps.index(self.now())
        if 0 <= i + d < len(self.task.plan.steps):
            self.edit(lambda p: p.steps.insert(i + d, p.steps.pop(i)), i + d)

    def change(self):
        s = self.now()
        if not S.KINDS[s.name]:
            raise RuntimeError(tr("這一步沒有數字可以改"))
        i = self.task.plan.steps.index(s)
        self.p.idle()
        Form(self, s, lambda n: self.edit(lambda p: p.steps.__setitem__(i, n), i))

    def fill(self, name):
        self.p.idle()
        Form(self, S.Step(name, **({"sec": 1} if name == "wait" else {})), self.add)

    def ask_times(self):
        self.p.idle()
        m = tk.Menu(self.box, tearoff=0, bg=KEY, fg="white", activebackground=ON, font=(F, 12))
        for n in (1, 2, 3, 5, 10, 20, 0):
            m.add_command(label=tr("重複 %d 次") % n if n else tr("一直重複 (按「中止」才停)"), command=lambda n=n: self.p.try_(lambda: self.edit(lambda p: setattr(p, "times", n))))
        m.tk_popup(self.loop.winfo_rootx(), self.loop.winfo_rooty() + self.loop.winfo_height())

    # ---------- 執行中 ----------
    def light(self, line):
        """標出現在執行到哪一步。line=None 是沒有在執行。"""
        steps = self.task.plan.steps if self.task and self.task.plan else []
        i = next((k for k, s in enumerate(steps) if s.line == line), None) if line else None
        if i == self.lit:
            return
        if self.lit is not None and self.lit < self.box.size():
            self.box.itemconfigure(self.lit, bg=BG)
        if i is not None:
            self.box.itemconfigure(i, bg=RUN)
            self.box.selection_clear(0, "end")
            self.box.selection_set(i)
            self.box.see(i)
        self.lit = i


class Form:
    """填一步的內容。每一格是什麼由 steps.KINDS 決定。"""

    def __init__(self, box, step, done):
        self.b, self.p, self.step, self.done, self.get = box, box.p, step, done, {}
        w = self.w = tk.Toplevel(self.p.root, bg=BG, padx=16, pady=12)
        w.title(step.text().split("　")[0] if S.KINDS[step.name] and step.name not in ("wait", "collect", "see") else
                {"wait": tr("等待"), "collect": tr("鏡頭找來夾"), "see": tr("鏡頭看一下")}[step.name])
        w.transient(self.p.root)
        w.bind("<Escape>", lambda e: self.p.kill())             # Esc 在哪個視窗都是停止
        w.bind("<Return>", lambda e: self.ok())
        for i, (k, name, kind, _) in enumerate(S.KINDS[step.name]):
            tk.Label(w, text=name, bg=BG, fg=TXT, font=(F, 11), anchor="w").grid(row=i, column=0, sticky="w", padx=(0, 12), pady=3)
            f = tk.Frame(w, bg=BG)
            f.grid(row=i, column=1, sticky="w")
            self.get[k] = getattr(self, "_" + kind)(f, step.v[k], name)
        self.msg = tk.Label(w, text="", bg=BG, fg=AMBER, font=(F, 10), anchor="w", justify="left", wraplength=380)
        self.msg.grid(row=20, column=0, columnspan=3, sticky="ew", pady=(6, 0))
        self.p.btn(w, tr("確定"), self.ok, ON, 12).grid(row=21, column=0, columnspan=3, sticky="ew", ipady=3, pady=(8, 0))

    def _num(self, f, v, name, whole=False):
        s = tk.StringVar(value="" if v in (None, S.MUST) else "%g" % v)
        self.p.entry(f, s, 8).pack(side="left", ipady=2)

        def get():
            t = s.get().strip()
            if not t:
                return None
            try:
                n = int(t) if whole else float(t)
            except ValueError:
                n = None
            if n is None or whole and n < 1 or not S.good("num", n):
                raise ValueError(tr("%s：要填數字") % name)
            return n
        return get

    def _count(self, f, v, name):
        return self._num(f, v, name, True)

    def _yes(self, f, v, name):
        s = tk.BooleanVar(value=v)
        tk.Checkbutton(f, variable=s, bg=BG, activebackground=BG, selectcolor=CARD, fg=TXT, bd=0, highlightthickness=0).pack(side="left")
        return s.get

    def _menu(self, f, v, names):
        """選單。names = [(值, 顯示的字)]。"""
        s = tk.StringVar(value=dict(names)[v])
        m = tk.OptionMenu(f, s, *[n for _, n in names])
        m.configure(bg=KEY, fg="white", activebackground=ON, relief="flat", highlightthickness=0, font=(F, 11), bd=0)
        m["menu"].configure(bg=KEY, fg="white", activebackground=ON, font=(F, 12))
        m.pack(side="left")
        return lambda: next(k for k, n in names if n == s.get())

    def _color(self, f, v, name):
        from .handeye import NAMES
        names = [(None, tr("都可以"))] + [(n, tr(n)) for n in NAMES]
        return self._menu(f, v if v in dict(names) else None, names)

    def _to(self, f, v, name):
        kind = self._menu(f, None if v is None else bool(v), [(None, tr("那個顏色的放置點")), (True, tr("下面的位置")), (False, tr("夾著不放"))])
        g = tk.Frame(f.master, bg=BG)
        g.grid(row=f.grid_info()["row"], column=2, sticky="w", padx=6)
        at = []
        for i, n in enumerate("XY"):
            tk.Label(g, text=n, bg=BG, fg=DIM, font=(F, 11)).pack(side="left", padx=(6, 2))
            at.append(tk.StringVar(value="%g" % v[i] if v else ""))
            self.p.entry(g, at[i], 6).pack(side="left", ipady=2)

        def here():
            self.p.vision.arm_ok()
            for s, k in zip(at, fk(self.p.r.fb)):
                s.set("%.0f" % (k * 1000))
        self.p.btn(g, tr("用手臂位置"), lambda: self.go(here), KEY, 10).pack(side="left", padx=6, ipadx=4)

        def get():
            k = kind()
            if not k:
                return k
            from . import grasp
            try:
                x, y = [float(s.get()) for s in at]
            except ValueError:
                raise ValueError(tr("放到哪裡的 X 和 Y 都要填數字 (mm)"))
            if not grasp.can_place(x / 1000, y / 1000):
                raise ValueError(tr("X %.0f Y %.0f 手臂放不到，請換近一點或遠一點的位置") % (x, y))
            return x, y
        return get

    def go(self, fn):
        try:
            self.msg.configure(text="")
            fn()
            return True
        except Exception as e:
            self.msg.configure(text=str(e))

    def ok(self):
        def do():
            v = {}
            for k, name, _, d in S.KINDS[self.step.name]:
                v[k] = self.get[k]()
                if v[k] is None:
                    if d is S.MUST:
                        raise ValueError(tr("%s：要填數字") % name)
                    v[k] = d
            self.new = S.Step(self.step.name, **v)
        if self.go(do):
            self.w.destroy()
            self.p.try_(lambda: self.done(self.new))
