"""「3D 軌跡」下面的播放列：看任務預演，可以暫停、加快、拖到任何時間。預演的內容由 rehearse.py 算好。"""
from .lang import tr
import time
import tkinter as tk
from .look import AMBER, BAD, BG, CARD, DIM, F, KEY, LINE, ON, TXT, btn
from .rehearse import clock

RATES = (1, 2, 5, 10, 20, 50, 100)
WATCH = 25                      # 一開始選的倍數，讓整段大約在這幾秒內播完


class Replay:
    def __init__(self, panel, box):
        self.p, self.film, self.t, self.on, self.rate, self.then, self.lines = panel, None, 0.0, False, 1, 0.0, {}
        f = self.f = tk.Frame(box, bg=CARD)
        self.go = btn(f, "", self.toggle, ON, 11, width=8)
        self.go.pack(side="left", padx=2, ipady=1)
        self.fast = btn(f, "", self.faster, KEY, 10, width=6)
        self.fast.pack(side="left", padx=2, ipady=2)
        btn(f, tr("關閉預演"), self.close, KEY, 10).pack(side="right", padx=2, ipadx=4, ipady=2)
        self.clock = tk.Label(f, text="", bg=CARD, fg=TXT, font=("Consolas", 12), width=13)
        self.clock.pack(side="right", padx=4)
        self.bar = tk.Scale(f, from_=0, to=1000, orient="horizontal", showvalue=False, command=self.seek, bg="#9fb0c0", troughcolor=BG, activebackground=ON,
                            highlightthickness=1, highlightbackground=LINE, bd=0, sliderlength=22, width=16, sliderrelief="flat")
        self.bar.pack(side="left", fill="x", expand=True, padx=6)
        self.what = tk.Label(box, text="", bg=CARD, fg=DIM, font=(F, 10), anchor="w")      # 現在做到哪一步

    def load(self, film, lines=None):
        """開始播 film (rehearse.Show)。lines = {第幾行: 那一步的說明}。"""
        self.film, self.lines, self.t, self.on, self.then = film, lines or {}, 0.0, True, time.monotonic()
        self.rate = next((n for n in RATES if film.secs / n <= WATCH), RATES[-1])
        self.p.view.plan = film.tips()
        self.f.pack(fill="x", pady=(3, 0), before=self.p.legend)
        self.what.pack(fill="x", padx=4, before=self.p.legend)
        self.keys()

    def keys(self):
        self.go.configure(text=tr("❚❚ 暫停") if self.on else tr("▶ 播放"))
        self.fast.configure(text="x%d" % self.rate)

    def toggle(self):
        if not self.on and self.t >= self.film.secs:
            self.t = 0.0                    # 播完再按一次就從頭
        self.on, self.then = not self.on, time.monotonic()
        self.keys()

    def faster(self):
        self.rate = RATES[(RATES.index(self.rate) + 1) % len(RATES)]
        self.keys()

    def seek(self, v):
        """拖時間軸。畫面自己更新時也會進來，那時候差不到一格。"""
        t = float(v) / 1000 * (self.film.secs if self.film else 0)
        if self.film and abs(t - self.t) > self.film.secs / 900:
            self.t, self.on = t, False
            self.keys()

    def close(self):
        self.film, self.on = None, False
        self.f.pack_forget()
        self.what.pack_forget()

    def tick(self):
        """由面板定時呼叫。回傳現在這一格，沒有在預演就是 None。"""
        if not self.film:
            return None
        now = time.monotonic()
        if self.on:
            self.t = min(self.film.secs, self.t + (now - self.then) * self.rate)
            if self.t >= self.film.secs:
                self.on = False
                self.keys()
        self.then = now
        self.bar.set(round(self.t / max(.001, self.film.secs) * 1000))
        self.clock.configure(text="%s / %s" % (clock(self.t), clock(self.film.secs)))
        f, end = self.film.at(self.t), self.t >= self.film.secs
        t = self.lines.get(f[6], "")
        self.what.configure(text=tr("▲ 停在這裡：%s") % self.film.why if end and self.film.why else t, fg=BAD if end and self.film.why else AMBER if not t else DIM)
        return f
