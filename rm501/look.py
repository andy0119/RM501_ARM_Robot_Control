"""介面的顏色、字型和共用的小零件，所有視窗都用這裡的。
規則 (參考 ISA-101 操作介面標準和 IEC 60204-1 按鈕顏色)：
  平常的東西都是灰階，有顏色就代表要注意。
  紅 = 急停、故障，不拿來做別的。黃 = 要注意。藍 = 現在選到的。實心綠 = 開始執行。
  綠字加 ▶ = 按了手臂 (或底板) 會動。
  狀態除了顏色，也要有字或符號，分不出顏色的人才看得懂。
  可以按的有外框，只能看的數值是凹下去的深色底。"""
import tkinter as tk

BG, CARD, EDGE, KEY, LINE = "#1c2127", "#272e36", "#38424d", "#3a4550", "#6b7a88"        # 底、卡片、分隔線、按鈕、按鈕外框
TXT, DIM = "#eef2f5", "#a3b0bc"                         # 字、次要的字
ON, GREEN, RED, AMBER = "#2a6fb0", "#23804a", "#d13438", "#e0a526"        # 選到的、開始、急停和故障、要注意
OK, BAD = "#6fdc9c", "#ff8f8f"                          # 深色底上的綠字、紅字
MOVE = "move"                                           # 按鈕種類：按了會動
RUN = "#7a4a10"                                         # 正在執行的那一行
SCREEN = "#0d1014"                                      # 畫面、3D 圖的底
F, MONO = "Microsoft JhengHei UI", "Consolas"
MARKS = "▶■⌂▲▼"


def btn(p, text, cmd, color=KEY, size=11, **k):
    fg = "black" if color == AMBER else "white"
    if color == MOVE:
        color, fg, text = KEY, OK, text if text[:1] in MARKS else "▶ " + text
    k = {**dict(fg=fg, activeforeground="white", disabledforeground="#7b8894"), **k}
    return tk.Button(p, text=text, command=cmd, bg=color, activebackground=ON, relief="flat", bd=0, highlightthickness=1, highlightbackground=LINE,
                     font=(F, size), takefocus=0, **k)


def entry(p, var, w=7):
    """可以填的格子。"""
    return tk.Entry(p, textvariable=var, width=w, bg=BG, fg=TXT, insertbackground=TXT, relief="flat", justify="right", font=(MONO, 12),
                    highlightthickness=1, highlightbackground=LINE, highlightcolor=ON)


def low(w):
    """螢幕太矮 (筆電，或 Windows 放大顯示)，放不下全部的按鈕，要用精簡版面。"""
    return w.winfo_screenheight() < 980


def wrap(label):
    """文字照標籤現在的寬度換行。"""
    label.bind("<Configure>", lambda e: label.configure(wraplength=max(200, e.width - 8)))
    return label


def tip(w, text):
    """滑鼠停在上面半秒才出現的說明。"""
    box = {}

    def show():
        t = box["w"] = tk.Toplevel(w, bg=LINE, padx=1, pady=1)
        t.wm_overrideredirect(True)
        tk.Label(t, text=text, bg=BG, fg=TXT, font=(F, 10), justify="left", padx=8, pady=5, wraplength=360).pack()
        t.update_idletasks()
        x = min(w.winfo_rootx(), w.winfo_screenwidth() - t.winfo_reqwidth() - 8)
        t.wm_geometry("+%d+%d" % (max(0, x), w.winfo_rooty() + w.winfo_height() + 4))

    def enter(e):
        leave()
        box["id"] = w.after(500, show)

    def leave(e=None):
        if "id" in box:
            w.after_cancel(box.pop("id"))
        if "w" in box:
            box.pop("w").destroy()
    for n, f in (("<Enter>", enter), ("<Leave>", leave), ("<ButtonPress>", leave), ("<Destroy>", leave)):
        w.bind(n, f, add="+")
    return w


class Gauge(tk.Canvas):
    """這一軸走到範圍的哪裡。兩端是能到的最小、最大值。"""
    W, H, NEAR = 120, 26, .04

    def __init__(self, p):
        super().__init__(p, width=self.W, height=self.H, bg=CARD, highlightthickness=0)
        self.old = None

    def set(self, lo=None, hi=None, v=None, note="", rest=None):
        """lo、hi 沒給就只寫 note。v = 現在的值。
        有給 rest 就是角度或位置的極限，靠近時指針變黃。rest = 平常停的地方，在那裡不算。"""
        px = None if v is None or lo is None or hi - lo < 1e-9 else round(4 + (self.W - 8) * min(1.0, max(0.0, (v - lo) / (hi - lo))))
        near = px is not None and rest is not None and abs(v - rest) > (hi - lo) * .01 and not self.NEAR <= (v - lo) / (hi - lo) <= 1 - self.NEAR
        new = (lo, hi, px, near, note)
        if new == self.old:
            return
        self.old = new
        self.delete("all")
        if lo is None:
            self.create_text(self.W, self.H / 2, text=note, anchor="e", fill=DIM, font=(F, 10))
            return
        self.create_text(1, -2, text="%d" % round(lo), anchor="nw", fill=DIM, font=(F, 9))
        self.create_text(self.W - 1, -2, text="%d" % round(hi), anchor="ne", fill=DIM, font=(F, 9))
        self.create_line(4, 21, self.W - 4, 21, fill=LINE, width=3)
        if px is not None:
            self.create_polygon(px - 5, 14, px + 5, 14, px, 23, fill=AMBER if near else TXT)
            if near:
                self.create_text(self.W / 2, -2, text="!", anchor="n", fill=AMBER, font=(F, 9, "bold"))
