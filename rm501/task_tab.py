"""面板的「任務」分頁：匯入、選擇、執行任務。任務的寫法在 task.py。"""
from .lang import tr
import os
import subprocess
import sys
import time
import tkinter as tk
from tkinter import filedialog, messagebox
from . import path as P
from . import task as K

BG, CARD, KEY, ON, GREEN, TXT, DIM, AMBER, BAD = "#1c2127", "#272e36", "#3a4550", "#e8812a", "#2e9e5b", "#eef2f5", "#93a1ae", "#e0a526", "#ff8f8f"
F = "Microsoft JhengHei UI"


class TaskTab:
    def __init__(self, panel, box):
        self.p, self.items, self.lines, self.on = panel, [], [], False
        t = tk.Frame(box, bg=CARD)
        t.pack(fill="x", pady=4)
        for n, f, c in ((tr("匯入"), self.bring, GREEN), (tr("新任務"), self.new, KEY), (tr("編輯"), self.edit, KEY), (tr("開啟資料夾"), self.folder, KEY), (tr("重新整理"), self.scan, KEY)):
            panel.btn(t, n, lambda f=f: panel.try_(f), c, 10, pady=2).pack(side="left", padx=2, ipadx=6)
        b = tk.Frame(box, bg=CARD)
        b.pack(fill="x")
        s = tk.Scrollbar(b)
        s.pack(side="right", fill="y")
        self.box = tk.Listbox(b, height=7, width=40, bg=BG, fg=TXT, selectbackground=ON, selectforeground="white", highlightthickness=0, relief="flat",
                              font=(F, 12), exportselection=False, activestyle="none", yscrollcommand=s.set)
        self.box.pack(side="left", fill="both", expand=True)
        s.configure(command=self.box.yview)
        self.box.bind("<<ListboxSelect>>", lambda e: self.show())
        self.box.bind("<Double-Button-1>", lambda e: panel.try_(self.edit))
        self.note = tk.Label(box, text="", bg=CARD, fg=DIM, font=(F, 10), anchor="nw", justify="left", wraplength=580, height=4)
        self.note.pack(fill="x", pady=4)
        self.log = tk.Text(box, height=8, width=40, bg=BG, fg=TXT, relief="flat", font=(F, 10), state="disabled", wrap="word", padx=6, pady=4)
        self.log.pack(fill="both", expand=True)

    # ---------- 檔案 ----------
    def scan(self, pick=None):
        """重新列出任務。pick = 要選哪一個檔案。"""
        pick = pick or (self.now().file if self.box.curselection() else None)
        self.items = K.listing()
        self.box.delete(0, "end")
        for i, t in enumerate(self.items):
            self.box.insert("end", " %s　(%s)" % (t.name, os.path.basename(t.file)))
            if t.bad:
                self.box.itemconfigure(i, fg=DIM)
        files = [t.file for t in self.items]
        if files:
            i = files.index(pick) if pick in files else 0
            self.box.selection_set(i)
            self.box.see(i)
        self.show()

    def now(self):
        i = self.box.curselection()
        if not i:
            raise RuntimeError(tr("請先在清單裡選一個任務"))
        return self.items[i[0]]

    def show(self):
        t = self.now() if self.box.curselection() else None
        self.note.configure(text=(t.bad or t.note) if t else tr("還沒有任務。按「匯入」選一個 .py、.txt 或 .m 檔"), fg=BAD if t and t.bad else DIM)

    def bring(self):
        n = filedialog.askopenfilename(filetypes=[(tr("任務"), "*.py *.txt *.m")])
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

    def new(self):
        self.scan(K.new())
        self.edit()

    def edit(self):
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
    def run(self):
        p = self.p
        p.idle()
        self.scan()                             # 檔案可能剛改過
        t = self.now()
        if t.bad:
            raise RuntimeError(t.bad)
        if not hasattr(type(p.r), "command"):
            raise RuntimeError(tr("現在是底板模式，請先切回手臂"))
        if not p.r.enabled:
            raise RuntimeError(p.r.fault or tr("請先按上方的「馬達」開啟"))
        v, h = p.vision, 24.0
        if t.py:
            try:                                # 任務不一定用得到鏡頭，所以現在沒有也沒關係，用到時才說
                v.unfollow()
                v.open()
                h = v.height() * 1000
            except Exception:
                pass
        else:
            q, base = p.start()
            steps = P.check(P.load(t.file), q, base)
            p.view.set_plan(steps, q, base)
        ask = tr("執行任務「%s」，速度 %d%%。\n") % (t.name, p.pct)
        if t.py:
            ask += tr("任務是一個程式，手臂會怎麼動由它決定，只執行你信任的檔案。\n")
        if not (p.sure() and messagebox.askyesno(tr("執行任務"), ask + tr("手臂周圍淨空，手在急停上？"))):
            return
        p.idle()
        p.view.trail.clear()
        self.clear()
        self.say(tr("開始：%s") % t.name)
        arm = K.Arm(p.r, p.halt, self.say, v, p.xy, h, p.set_scale)

        def go():
            try:
                K.start(t, arm)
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
