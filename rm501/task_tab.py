"""面板的「任務」分頁：選擇、匯入、執行任務，和「手動夾取」。
   步驟清單在 step_box.py，路徑程式在 path_box.py，任務的寫法在 task.py，算座標和找物體在 vision_tab.py。"""
from .lang import tr
import os
import subprocess
import sys
import time
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog
from . import steps as S
from . import task as K
from .path_box import PathBox
from .step_box import StepBox
from .look import BAD, BG, CARD, DIM, F, KEY, ON, TXT, wrap, low



class TaskTab:
    def __init__(self, panel, box):
        self.p, self.items, self.lines, self.arm, self.picking = panel, [], [], None, False
        t = tk.Frame(box, bg=CARD)
        t.pack(fill="x", pady=(4, 0))
        self.pages = []
        for k, n in enumerate((tr("任務清單"), tr("手動夾取"))):
            b = panel.btn(t, n, lambda k=k: panel.try_(lambda: self.turn(k)), KEY, 11, pady=2)
            b.pack(side="left", padx=2, ipadx=10)
            self.pages.append((b, tk.Frame(box, bg=CARD)))
        panel.vision.finder(self.pages[1][1])
        box = self.pages[0][1]
        t = tk.Frame(box, bg=CARD)
        t.pack(fill="x", pady=4)
        for n, f, c in ((tr("＋ 新任務"), self.ask_new, KEY), (tr("匯入"), self.bring, KEY), (tr("改名"), self.rename, KEY), (tr("刪除任務"), self.remove, KEY), (tr("程式碼"), self.edit, KEY),
                        (tr("開啟資料夾"), self.folder, KEY), (tr("重新整理"), self.scan, KEY)):
            panel.btn(t, n, lambda f=f: panel.try_(f), c, 10, pady=2).pack(side="left", padx=2, ipadx=6)
        b = tk.Frame(box, bg=CARD)
        b.pack(fill="x")
        s = tk.Scrollbar(b)
        s.pack(side="right", fill="y")
        self.box = tk.Listbox(b, height=3 if low(box) else 4, width=40, bg=BG, fg=TXT, selectbackground=ON, selectforeground="white", highlightthickness=0, relief="flat",
                              font=(F, 12), exportselection=False, activestyle="none", yscrollcommand=s.set)
        self.box.pack(side="left", fill="both", expand=True)
        s.configure(command=self.box.yview)
        self.box.bind("<<ListboxSelect>>", lambda e: self.show())
        self.box.bind("<Delete>", lambda e: panel.try_(self.remove))
        self.note = wrap(tk.Label(box, text="", bg=CARD, fg=DIM, font=(F, 10), anchor="nw", justify="left", wraplength=580, height=2))
        self.note.pack(fill="x", pady=(4, 0))
        self.list, self.write = tk.Frame(box, bg=CARD), tk.Frame(box, bg=CARD)      # 選到哪一種任務就顯示哪一塊
        self.steps, self.path = StepBox(self, self.list), PathBox(self, self.write)
        self.log = tk.Text(box, highlightthickness=0, height=2 if low(box) else 5, width=40, bg=BG, fg=TXT, relief="flat", font=(F, 10), state="disabled", wrap="word", padx=6, pady=4)
        self.turn(0)

    def turn(self, k):
        """換小分頁：0 任務清單，1 手動夾取。"""
        self.picking = k == 1
        for i, (b, f) in enumerate(self.pages):
            b.configure(bg=ON if i == k else KEY)
            f.pack(fill="both", expand=True) if i == k else f.pack_forget()
        if self.picking:
            self.p.vision.open()
            self.p.vision.hint()

    def open(self):
        """切到「任務」這一頁。"""
        self.scan()
        self.turn(int(self.picking))

    # ---------- 檔案 ----------
    def scan(self, pick=None, step=None):
        """重新列出任務。pick = 要選哪一個檔案，step = 要選第幾步。"""
        self.path.save()                        # 剛打的字先存，才不會用舊的
        pick = pick or (self.now().file if self.box.curselection() else None)
        self.items = K.listing()
        self.box.delete(0, "end")
        for i, t in enumerate(self.items):
            self.box.insert("end", " %s　　%s" % (t.name, tr("壞掉的檔案") if t.bad else tr("路徑程式") if not t.py else tr("步驟") if t.plan else "Python"))
            if t.bad:
                self.box.itemconfigure(i, fg=DIM)
        files = [t.file for t in self.items]
        if files:
            i = files.index(pick) if pick in files else 0
            self.box.selection_set(i)
            self.box.see(i)
        self.show(step)

    def now(self):
        i = self.box.curselection()
        if not i:
            raise RuntimeError(tr("請先在清單裡選一個任務"))
        return self.items[i[0]]

    def show(self, step=None):
        t = self.now() if self.box.curselection() else None
        self.note.configure(text=os.path.basename(t.file) + "　" + (t.bad or t.note) if t else tr("還沒有任務。按「新任務」自己加步驟，或按「匯入」選一個 .py、.txt 或 .m 檔"), fg=BAD if t and t.bad else DIM)
        path = t if t and not t.py and not t.bad else None
        self.path.show(path)
        self.steps.show(None if path else t, step)
        for f in (self.list, self.write, self.log):
            f.pack_forget()
        if path:
            self.write.pack(fill="both", expand=True)
        else:
            self.log.pack(side="bottom", fill="x", pady=(4, 0))
            self.list.pack(fill="both", expand=True)

    def bring(self):
        n = filedialog.askopenfilename(filetypes=[(tr("任務"), "*.py *.txt *.m *.json")])
        if not n:
            return
        try:
            to = K.bring(n)
        except FileExistsError:
            if not messagebox.askyesno(tr("匯入"), tr("已經有同名的任務，要換成這個嗎？舊的會改名成 .bak 留著")):
                return
            to = K.bring(n, True)
        self.scan(to)
        self.p.say(tr("已匯入。按下面的「執行」開始"))

    def ask_new(self):
        self.p.idle()
        m = tk.Menu(self.box, tearoff=0, bg=KEY, fg="white", activebackground=ON, font=(F, 12))
        for n, path in ((tr("用按鈕加步驟"), False), (tr("路徑程式 (打字：PTP、LIN…)"), True)):
            m.add_command(label=n, command=lambda path=path: self.p.try_(lambda: self.new(path)))
        m.tk_popup(self.p.root.winfo_pointerx(), self.p.root.winfo_pointery())

    def new(self, path=False):
        self.p.idle()
        n = simpledialog.askstring(tr("新任務"), tr("這個任務叫什麼名字？"), parent=self.p.root)
        if n is not None:
            self.scan(K.new(n.strip(), path))

    def paper(self):
        """可以寫進去的路徑程式。現在選的不是路徑程式，就開一個新的。"""
        if not self.path.task:
            self.scan(K.new(path=True))
        self.turn(0)
        return self.path

    def rename(self):
        self.p.idle()
        t = self.now()
        if t.py and not t.plan:
            raise RuntimeError(tr("這是自己寫的程式，請按「程式碼」改裡面的 NAME"))
        n = simpledialog.askstring(tr("改名"), tr("這個任務叫什麼名字？"), initialvalue=t.name, parent=self.p.root)
        if n and n.strip() and not t.py:
            self.path.save()
            f = K.rename(t, n.strip())
            self.path.show(None)
            self.scan(f)
        elif n and n.strip():
            self.steps.edit(lambda p: setattr(p, "name", n.strip()))

    def remove(self):
        self.p.idle()
        self.path.save()
        t = self.now()
        if messagebox.askyesno(tr("刪除任務"), tr("刪除「%s」？\n檔案會改名成 .bak 留在 tasks 資料夾") % t.name):
            os.replace(t.file, t.file + ".bak")
            self.scan()

    def edit(self):
        self.path.save()
        f = self.now().file
        if os.name == "nt":
            subprocess.Popen(["notepad", f])
        else:
            subprocess.Popen(["xdg-open", f])
        self.p.say(tr("改完存檔，再按「執行」就是新的內容"))

    def folder(self):
        os.makedirs(K.FOLDER, exist_ok=True)
        if os.name == "nt":
            os.startfile(K.FOLDER)
        else:
            subprocess.Popen(["open" if sys.platform == "darwin" else "xdg-open", K.FOLDER])

    # ---------- 執行 ----------
    def go(self):
        """下面的「執行」：看著哪一頁就做哪一頁的事。"""
        self.p.vision.pickup() if self.picking else self.run()

    def rehearse(self):
        """下面的「預演」：替身手臂在 3D 圖上先做一遍。真的手臂不動，馬達不用開。"""
        from . import rehearse as R
        p, v = self.p, self.p.vision
        p.idle()
        self.scan()                             # 檔案可能剛改過
        q, base = p.start()
        g = R.Ghost(q, base, p.r.grip if hasattr(type(p.r), "command") else None, p.pct / 100, p.halt)
        t = None if self.picking else self.now()
        if t is None:
            v.need_cal()
            v.path_now()
            text, g.boxes = v.program(), R.boxes(v.near + v.places.all(), base)
        elif t.bad:
            raise RuntimeError(t.bad)
        elif not t.py:
            self.path.steps()                   # 有問題的話，先說是哪一行
            text = self.path.text()
        if t is None or not t.py:
            lines, do = dict(enumerate(text.splitlines(), 1)), lambda: R.program(g, text)
        else:
            if t.plan and not t.plan.steps:
                raise RuntimeError(tr("這個任務還沒有步驟，先用下面的按鈕加"))
            h, eyes = 24.0, None
            try:                                # 用不到鏡頭的任務，沒有鏡頭也能預演
                v.unfollow()
                v.open()
                h, eyes = v.height() * 1000, R.Eyes(v, g, p.pct)
            except Exception:
                pass
            with open(t.file, encoding="utf-8-sig") as f:
                lines = {i: a.strip() for i, a in enumerate(f, 1)}
            lines.update({s.line: "%d　%s" % (i, s.text()) for i, s in enumerate(t.plan.steps if t.plan else (), 1)})
            self.clear()
            arm = R.Actor(g, g.halt, lambda s: self.lines.append(R.clock(g.t) + "  " + s), eyes, g.xy, h, lambda k: setattr(g, "override", p.pct / 100 * k))
            do = lambda: K.start(t, arm)
        film = []
        p.work(tr("預演計算中…"), lambda: film.append(R.act(g, do)), "", False)

        def play():
            p.show_tab(tr("3D 軌跡"))
            p.replay.load(film[0], lines)
            p.say(film[0].summary(), BAD if film[0].why else TXT)
        p.next = play

    def run(self, only=None):
        """執行選到的任務。only = 只執行第幾行那一步。"""
        p = self.p
        p.idle()
        self.scan()                             # 檔案可能剛改過
        t, power = self.now(), p.r.enabled
        if t.bad:
            raise RuntimeError(t.bad)
        if not t.py:
            self.path.run()
            return
        if not hasattr(type(p.r), "command"):
            raise RuntimeError(tr("現在是底板模式，請先切回手臂"))
        moves = t.moves
        if t.plan:
            if not t.plan.steps:
                raise RuntimeError(tr("這個任務還沒有步驟，先用下面的按鈕加"))
            do = [(i, s) for i, s in enumerate(t.plan.steps) if only in (None, s.line)]
            bad = [i for i, _ in do if i in self.steps.bad]
            if bad:
                raise RuntimeError(tr("第 %d 步到不了：%s") % (bad[0] + 1, self.steps.bad[bad[0]]))
            moves = any(s.name not in S.STILL for _, s in do)
        if moves and not power:
            raise RuntimeError(p.r.fault or tr("這個任務會動到手臂，請先按上方的「馬達」開啟"))
        v, h = p.vision, 24.0
        try:                                    # 任務不一定用得到鏡頭，所以現在沒有也沒關係，用到時才說
            v.unfollow()
            v.open()
            h = v.height() * 1000
        except Exception:
            pass
        if power and (moves or not t.plan):     # 馬達沒開就一定不會動，不用問
            ask = tr("執行任務「%s」，速度 %d%%。\n") % (t.name, p.pct)
            if only:
                ask += tr("只執行：%s\n") % do[0][1].text()
            elif t.plan and t.plan.times != 1:
                ask += tr("重複 %d 次\n") % t.plan.times if t.plan.times else tr("會一直重複，按「中止」才停\n")
            elif not t.plan:
                ask += tr("任務是一個程式，手臂會怎麼動由它決定，只執行你信任的檔案。\n")
            if not (p.sure() and messagebox.askyesno(tr("執行任務"), ask + tr("手臂周圍淨空，手在急停上？"))):
                return
            p.idle()
        p.view.trail.clear()
        self.clear()
        self.say(tr("開始：%s") % t.name + ("" if power else tr("　(馬達沒開，手臂不會動)")))
        arm = self.arm = K.Arm(p.r, p.halt, self.say, v, p.xy, h, p.set_scale)

        def go():
            try:
                K.start(t, arm, only)
            except Exception as e:
                self.say(tr("停下來了：%s") % e)
                raise
            finally:
                p.set_scale(1.0)
            self.say(tr("任務完成"))
        p.work(tr("執行任務：%s") % t.name, go, tr("任務完成"))

    def say(self, text):
        """任務印出來的文字。會從背景呼叫，所以先排隊，由 tick 寫到畫面上。"""
        self.lines.append(time.strftime("%H:%M:%S  ") + text)
        del self.lines[:-500]
        self.p.note = text.splitlines()[0] if text else ""

    def clear(self):
        self.lines.clear()
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")

    def tick(self):
        """由面板定時呼叫。"""
        if not self.p.busy:
            self.arm = None
        self.steps.light(self.arm and self.arm._line)
        self.path.tick()
        if not self.lines:
            return
        new, self.lines[:] = list(self.lines), []
        self.log.configure(state="normal")
        self.log.insert("end", "\n".join(new) + "\n")
        n = int(self.log.index("end").split(".")[0])
        if n > 1000:
            self.log.delete("1.0", "%d.0" % (n - 1000))
        self.log.see("end")
        self.log.configure(state="disabled")
