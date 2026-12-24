"""放置點：每種顏色的物體夾好後要放到哪裡，以及那裡已經放了幾個。存在 calib/places.json。"""
from .lang import tr
import json
import os
from math import cos, radians, sin
import numpy as np
from . import charuco as Q
from . import grasp
from .handeye import COLORS, NAMES, Thing

FILE = os.path.join(Q.FOLDER, "places.json")
APART = .06                     # 不同顏色的放置點至少隔多遠 (m)
SAME = .015                     # 離已經放好的東西這麼近，就當成同一個 (m)


def block(x, y, a, b, turn, h):
    """中心 (x, y) m、長寬 a x b mm、轉 turn 度、高 h (m) 的長方體。"""
    t, a, b = radians(turn), a / 2000, b / 2000
    p = np.array([(x + u * cos(t) - v * sin(t), y + u * sin(t) + v * cos(t)) for u, v in ((-a, -b), (a, -b), (a, b), (-a, b))])
    return Thing(p, np.column_stack([p, [h] * 4]), np.column_stack([p, [0] * 4]), h)


class Places:
    """spot = {顏色: (x, y)}，put = {顏色: [已經放在那裡的物體]}。file=None 不讀也不存 (練習)，keep=False 只讀不存。"""

    def __init__(self, file=None, keep=True):
        self.file, self.keep, self.spot, self.put = file, keep, {}, {}
        if not file or not os.path.exists(file):
            return
        try:
            with open(file, encoding="utf-8") as f:
                for k, v in json.load(f).items():
                    c = COLORS[NAMES.index(k)]
                    if v["at"]:
                        self.spot[c] = (float(v["at"][0]), float(v["at"][1]))
                    self.put[c] = [block(*map(float, r)) for r in v["put"]]
        except (OSError, ValueError, KeyError, TypeError, IndexError) as e:
            raise ValueError(tr("放置點的檔案讀不懂，請刪掉 %s 重新設定 (%s)") % (file, e))

    def save(self):
        if not self.file or not self.keep:
            return
        out = {}
        for n, c in zip(NAMES, COLORS):
            if c in self.spot or self.put.get(c):
                out[n] = dict(at=self.spot.get(c), put=[[t.x, t.y, *t.size, t.angle, t.h] for t in self.put.get(c, [])])
        os.makedirs(os.path.dirname(self.file), exist_ok=True)
        with open(self.file + ".tmp", "w", encoding="utf-8") as f:
            json.dump(out, f, ensure_ascii=False, indent=1)
        os.replace(self.file + ".tmp", self.file)

    def set(self, new):
        """new = {顏色: (x, y) m}，沒有的顏色就是不設定。有一個不行就全部不改。"""
        for c, (x, y) in new.items():
            if not grasp.can_place(x, y):
                raise ValueError(tr("%s：X %.0f Y %.0f 手臂放不到，請換近一點或遠一點的位置") % (c, x * 1000, y * 1000))
            for d, (u, v) in new.items():
                if d != c and np.hypot(x - u, y - v) < APART:
                    raise ValueError(tr("%s和%s的放置點太近，至少要隔 %.0f mm") % (c, d, APART * 1000))
        self.spot = {c: (float(x), float(y)) for c, (x, y) in new.items()}
        self.save()

    def add(self, color, t):
        self.put.setdefault(color, []).append(t)
        self.save()

    def undo(self, color, t):
        """其實沒有放 (沒夾到)。"""
        self.put[color] = [v for v in self.put.get(color, []) if v is not t]
        self.save()

    def clear(self, color):
        """這個顏色的都收走了。"""
        self.put.pop(color, None)
        self.save()

    def all(self):
        return [t for v in self.put.values() for t in v]

    def others(self, color):
        """別的顏色的放置點，要留給它們。"""
        return [p for c, p in self.spot.items() if c != color]

    def has(self, t):
        """這是已經放好的東西，不用再夾。"""
        return any(np.hypot(v.x - t.x, v.y - t.y) < SAME for v in self.put.get(t.color, []))
