"""「任務」分頁裡的路徑程式編輯器：打字時即時檢查，改了自動存檔。寫法在 path.py。"""
from .lang import tr
import os
import re
import time
import tkinter as tk
from tkinter import messagebox
from . import path as P
from .kinematics import fk
from .look import AMBER, BAD, BG, CARD, DIM, F, KEY, MOVE, OK, RUN, TXT, wrap, low

WORDS = (("cmd", r"\b(PTP|LIN|PTP_REL|LIN_REL|HOME|TABLE|GRIP|WAIT|CONT|C_DIS|C_PTP|TRUE|FALSE|OFF)\b"), ("key", r"(?<!\w)(A[1-5](?!\d)|R[XYZ](?!\w)|[XYZPV](?![A-Za-z_]))"),
         ("log", r"\b(FOR|TO|STEP|ENDFOR|LOOP|ENDLOOP|WHILE|ENDWHILE|IF|THEN|ELSE|ENDIF|DEF|END|AND|OR|NOT|BASE|TOOL)\b"))
BLOCK = r"(?i)\s*(FOR|LOOP|WHILE|IF|ELSE|DEF)\b"          # 下一行要縮排


class PathBox:
    def __init__(self, tab, box):
        self.tab, self.p = tab, tab.p
        self.task = None                    # 現在顯示的任務，不是路徑程式就是 None
        self.disk, self.when, self.typed, self.look = "", None, 0.0, 0.0        # 檔案裡的內容和時間、上次打字、上次看檔案有沒有變
        self.seen = self.calc = self.running = self.lit = None
        t = tk.Frame(box, bg=BG)
        mono = ("Consolas", 13)
        self.num = tk.Text(t, highlightthickness=0, width=4, height=12, bg=CARD, fg=DIM, relief="flat", font=mono, state="disabled", takefocus=0, padx=4, pady=4, cursor="arrow")
        self.num.pack(side="left", fill="y")
        bar = tk.Scrollbar(t)
        bar.pack(side="right", fill="y")
        self.ed = tk.Text(t, highlightthickness=0, width=46, height=12, bg=BG, fg=TXT, insertbackground="white", insertwidth=3, relief="flat", font=mono, undo=True,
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
                     ("rem", dict(foreground="#7d8b98")), ("bad", dict(background="#5c2529")), ("now", dict(background=RUN))):
            self.ed.tag_configure(g, **k)
        self.ed.tag_raise("sel")
        self.info = wrap(tk.Label(box, text="", bg=CARD, fg=DIM, font=(F, 10), anchor="nw", justify="left", height=2, wraplength=580))
        g = tk.Frame(box, bg=CARD)
        put = lambda text: lambda: self.insert(text)
        B = ((tr("記錄"), ((tr("記錄位置 PTP"), lambda: self.teach(False)), (tr("記錄位置 LIN"), lambda: self.teach(True)), (tr("移到此行"), self.goto))),
             (tr("移動"), ((tr("PTP 關節"), put("PTP A1 0, A2 -30, A3 -60, A4 -60, A5 0")), (tr("PTP 座標"), put("PTP X 320, Y 0, Z 100")),
                         (tr("LIN 直線"), put("LIN X 320, Y 0, Z 50, V 30")), (tr("CONT 圓滑"), self.toggle_cont), (tr("回原點 HOME"), put("HOME")), (tr("底板移動"), put("TABLE X 0, Y 0")))),
             (tr("夾爪、座標"), (("GRIP TRUE", put("GRIP TRUE")), ("GRIP FALSE", put("GRIP FALSE")), (tr("點位 P1"), put("P1 = {X 320, Y 0, Z 100}")),
                             (tr("BASE 座標系"), put("BASE = {X 300, Y 0, Z 0, A 0}")), (tr("TOOL 工具"), put("TOOL = {Z 0}")))),
             (tr("流程"), ((tr("等待"), put("WAIT 1")), (tr("FOR 幾次"), put("FOR I = 1 TO 3\n  \nENDFOR")), (tr("LOOP 一直重複"), put("LOOP\n  \nENDLOOP")),
                         (tr("IF 判斷"), put("IF I == 2 THEN\n  \nELSE\n  \nENDIF")), (tr("副程式"), put("DEF PICK()\n  \nEND")))))
        for i, (n, row) in enumerate(B):
            tk.Label(g, text=n, bg=CARD, fg=DIM, font=(F, 10), anchor="w").grid(row=i, column=0, sticky="w", padx=(2, 6))
            for j, (n, f) in enumerate(row, 1):
                self.p.btn(g, n, lambda f=f: self.p.try_(f), MOVE if f == self.goto else KEY, 10).grid(row=i, column=j, padx=2, pady=1, sticky="ew", ipady=1)
                g.columnconfigure(j, weight=1, uniform="b")
        if low(box):                                        # 螢幕太矮：插入用的按鈕先收起來，編輯區才夠大
            more = [w for w in g.grid_slaves() if int(w.grid_info()["row"]) > 0]

            def fold():
                on = not more[0].winfo_manager()
                for w in more:
                    w.grid() if on else w.grid_remove()
                b.configure(text=tr("收起 ▴") if on else tr("插入指令 ▾"))
            b = self.p.btn(g, "", fold, KEY, 10)
            b.grid(row=0, column=6, padx=2, pady=1, sticky="ew", ipady=1)
            fold()
        g.pack(side="bottom", fill="x", pady=4)             # 視窗不夠高時，先縮的是編輯區
        self.info.pack(side="bottom", fill="x")
        t.pack(fill="both", expand=True, pady=4)

    # ---------- 檔案 ----------
    def text(self):
        return self.ed.get("1.0", "end-1c")

    def fill(self, text, undo=False):
        """換掉整段內容。undo = 可以用 Ctrl+Z 回到換掉之前。"""
        self.ed.configure(state="normal")
        self.ed.edit_separator()
        self.ed.replace("1.0", "end-1c", text)
        self.ed.edit_separator()
        if not undo:
            self.ed.edit_reset()
        self.ed.mark_set("insert", "end-1c")
        self.ed.see("insert")
        self.seen = self.lit = None

    def show(self, task):
        """顯示這個任務。task = None 就是沒有在顯示。"""
        same = self.task and task and self.task.file == task.file
        if not same:
            self.save()
        self.task = task
        if task and not same:
            self.disk, self.when = P.load(task.file), self.stamp()
            self.fill(self.disk)
        elif task and self.stamp() != self.when:
            self.reload()

    def stamp(self):
        try:
            return os.stat(self.task.file).st_mtime_ns
        except OSError:
            return None

    def changed(self):
        return bool(self.task) and self.text().rstrip() != self.disk.rstrip()

    def save(self):
        """把改過的存起來。檔案在別的地方改過就先讀進來；被刪掉的不會再寫回去。"""
        if not self.changed():
            return
        now = self.stamp()
        if now is None:
            return
        if now != self.when:
            self.reload()
            return
        P.save(self.task.file, self.text())
        self.disk, self.when = self.text(), self.stamp()

    def reload(self):
        """檔案在別的地方改過，重新讀。"""
        lost, self.disk, self.when = self.changed(), P.load(self.task.file), self.stamp()
        if self.text().rstrip() != self.disk.rstrip():
            self.fill(self.disk, True)
            self.p.say(tr("這個檔案剛才在別的地方改過，已經重新讀進來") + (tr("。按 Ctrl+Z 可以回到剛才打的") if lost else ""), AMBER)

    # ---------- 打字 ----------
    def cur_line(self):
        return int(self.ed.index("insert").split(".")[0])

    def row(self, n):
        return self.ed.get("%d.0" % n, "%d.end" % n)

    def newline(self, e):
        """換行時保持縮排。"""
        row = self.ed.get("insert linestart", "insert")
        self.ed.insert("insert", "\n" + row[:len(row) - len(row.lstrip())] + ("  " if re.match(BLOCK, row) else ""))
        self.ed.see("insert")
        return "break"

    def insert(self, t):
        """插在游標下一行；游標在空行就直接填入。縮排跟著目前這一行。"""
        if self.p.busy:
            raise RuntimeError(tr("移動中不能修改程式"))
        n = self.cur_line()
        row = self.row(n)
        pad = row[:len(row) - len(row.lstrip())]
        self.ed.edit_separator()                    # 復原 (Ctrl+Z) 一次只退一步
        if row.strip():
            pad += "  " if re.match(BLOCK, row) else ""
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
        if self.p.busy:
            raise RuntimeError(tr("移動中不能修改程式"))
        n = self.cur_line()
        m = re.match(r"([^;#]*?)(\s*)([;#].*)?$", self.row(n))
        code, gap, rem = m.group(1), m.group(2), m.group(3) or ""
        if not re.match(r"(?i)\s*(PTP|LIN|HOME)", code):
            raise RuntimeError(tr("請把游標放在 PTP 或 LIN 那一行"))
        new = re.sub(r"(?i)[,\s]+(CONT|C_DIS|C_PTP)(\s+[\d.]+)?$", "", code)
        new = new if new != code else code + " CONT"
        self.ed.edit_separator()
        self.ed.replace("%d.0" % n, "%d.end" % n, new + (gap or " ") * bool(rem) + rem)
        self.ed.edit_separator()

    def teach(self, lin):
        """把手臂目前的位置寫成一行。LIN 會換算成那一行當時的 BASE 和 TOOL。"""
        if not hasattr(type(self.p.r), "command"):
            raise RuntimeError(tr("底板模式下不能記錄手臂位置"))
        q = list(self.p.r.fb)
        self.insert(P.tip_text(q, *P.frame_at(self.text(), self.cur_line(), q)) if lin else P.ptp_text(q))

    # ---------- 檢查 ----------
    def tick(self):
        """由面板定時呼叫：標出執行到哪一行、檢查、自動存檔。"""
        p = self.p
        if not p.busy:
            self.running = None
        if not self.task:
            return
        mine = self.running == self.task.file       # 正在執行的就是畫面上這一個，這時不能改，標示的行才會對
        self.ed.configure(state="disabled" if mine else "normal")
        self.light(p.step_now if mine else None)
        if mine:
            return
        self.color()
        now = time.monotonic()
        if self.changed() and now - self.typed > 1:
            self.typed = now + 5                    # 存不了的話，過幾秒再試
            self.save()
        elif now - self.look > 1:
            self.look = now
            if self.stamp() not in (None, self.when):
                self.reload()

    def light(self, line):
        """標出現在執行到哪一行。"""
        if line == self.lit:
            return
        self.lit = line
        self.ed.tag_remove("now", "1.0", "end")
        if line is not None:
            self.ed.tag_add("now", "%d.0" % line, "%d.0" % (line + 1))
            self.ed.see("%d.0" % line)

    def color(self):
        """行號、上色，並即時檢查程式、顯示游標那一行的結果。"""
        t, n = self.text(), self.cur_line()
        if (t, n) == self.seen:
            if self.calc is None:
                self.explain()
            return
        new = self.seen is None or self.seen[0] != t
        self.seen = (t, n)
        self.ed.tag_remove("cur", "1.0", "end")
        self.ed.tag_add("cur", "%d.0" % n, "%d.0" % (n + 1))
        if new:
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
                for g, rx in WORDS:
                    for m in re.finditer(rx, r[:k.start()] if k else r, re.I):
                        self.ed.tag_add(g, "%d.%d" % (i, m.start()), "%d.%d" % (i, m.end()))
                if k:
                    self.ed.tag_add("rem", "%d.%d" % (i, k.start()), "%d.end" % i)
            self.calc, self.typed = None, time.monotonic()      # 停止打字後才檢查，長程式才不會卡
        self.explain()

    def explain(self):
        """檢查程式 (同樣的內容只算一次)，並說明游標那一行走完的位置。"""
        t, n = self.seen
        if not t.strip():
            self.info.configure(text=tr("直接打字，第一行寫 HOME，接著例如 PTP X 320, Y 0, Z 100 或 LIN Z 50, V 30\n按「說明」看全部寫法"), fg=DIM)
            return
        if self.calc is None:
            if time.monotonic() - self.typed < .4:
                return
            self.ed.tag_remove("bad", "1.0", "end")
            try:
                self.calc = P.check(t, *self.p.start())
            except P.PathError as e:
                self.calc = e
                if e.line:
                    self.ed.tag_add("bad", "%d.0" % e.line, "%d.0" % (e.line + 1))
        if isinstance(self.calc, Exception):
            self.info.configure(text=str(self.calc), fg=BAD)
            return
        here = [s for s in self.calc if s["line"] == n]
        msg = tr("檢查通過，共 %d 個動作") % sum(s["type"] != "set" for s in self.calc)
        if here:
            s = here[0]
            x, y, z, p = fk(s["end"], s["tool"])
            x, y, z = P.to_base(x, y, z, s["base"])
            more = tr("　(這行會執行 %d 次，顯示第 1 次)") % len(here) if len(here) > 1 else ""
            fr = tr("　[BASE/TOOL 座標]") if any(s["base"]) or s["tool"] else ""
            msg = tr("第 %d 行結束時　A1~A5: %s%s\nX %.0f  Y %.0f  Z %.0f  RX %.0f  RY %.0f%s　底板 %.0f, %.0f") % (
                (n, "  ".join("%.1f" % v for v in s["end"]), more, x * 1000, y * 1000, z * 1000, s["end"][4], -p + 0.0, fr) + tuple(s["end_xy"]))
        self.info.configure(text=msg, fg=OK)

    # ---------- 執行 ----------
    def steps(self):
        """檢查整個程式，回傳 (起點角度, 底板位置, 動作)。"""
        self.p.idle()
        if not self.task:
            raise RuntimeError(tr("請先在清單裡選一個任務"))
        self.save()
        q, base = self.p.start()
        return q, base, P.check(self.text(), q, base)

    def goto(self):
        """直接移到游標那一行的終點，走關節路徑。"""
        here = [s for s in self.steps()[2] if s["line"] == self.cur_line()]
        if not here or here[0]["type"] not in ("move", "lin", "xy"):
            raise ValueError(tr("請把游標放在 PTP、LIN、HOME 或 TABLE 那一行"))
        if here[0]["type"] == "xy":
            self.p.move_xy(here[0]["xy"])
        elif self.p.sure():
            self.p.move(here[0]["q"])

    def run(self):
        p = self.p
        p.idle()
        if not p.r.enabled:
            raise ValueError(p.r.fault or tr("請先按上方的「馬達」開啟"))
        q, base, steps = self.steps()
        loop = re.search(r"(?mi)^\s*LOOP\b", self.text())
        if not (p.sure() and messagebox.askyesno(tr("執行任務"), tr("執行任務「%s」，速度 %d%%。\n") % (self.task.name, p.pct) + (tr("會一直重複，按「中止」才停\n") if loop else "") +
                                                 tr("共 %d 個動作\n") % sum(s["type"] != "set" for s in steps) + tr("手臂周圍淨空，手在急停上？"))):
            return
        p.idle()
        text, self.running = self.text(), self.task.file
        p.replay.close()
        p.view.set_plan(steps, q, base)
        p.view.trail.clear()
        p.work(tr("執行任務：%s") % self.task.name, lambda: P.run(p.r, text, p.halt, lambda i, k: setattr(p, "step_now", i)), tr("任務完成"))
