"""感測器測試的記錄與判斷：只處理讀到的數字，不碰硬體，方便測試。"""
from .lang import tr
from .core import CPW, counts_to_deg

NEAR = 2.0          # 同方向的觸發位置差在這個範圍內，當成同一個地方 (度)
GOOD = 0.5          # 每次觸發的位置差小於這個值才算穩定 (度)
COARSE = 0.5        # 兩次讀取之間移動超過這個角度，位置就不準 (度)
TIMES = 3           # 同一個地方至少要觸發幾次
MOVED = 5.0         # 動過這麼多才拿來判斷 (度)
PUSH = 0.3          # 兩次觸發之間至少要動過這麼多，才算真的推過去 (度)
BOUNCE = (0.1, 0.5) # 剛放開 0.1 秒內、0.5 度內又觸發，算接點彈跳


def coords(enc):
    """五軸角度，再加上 4、5 號馬達自己的位置。"""
    c = dict(zip(("A1", "A2", "A3", "A4", "A5"), counts_to_deg(enc)))
    c["M4"], c["M5"] = enc[3] / CPW, enc[4] / CPW
    return c


def names(i):
    """第 i 個感測器 (0~4) 可能跟著哪個角度。4、5 號在差動機構上，要三種都看。"""
    return ("A%d" % (i + 1),) if i < 3 else ("M%d" % (i + 1), "A4", "A5")


class Recorder:
    def __init__(self):
        self.last = None            # 上一次的 (時間, 角度, 感測)
        self.events, self.bounces = [], [0] * 5
        self.lo, self.hi, self.dir, self.anchor = {}, {}, {}, {}
        self.first, self.fell = None, [None] * 5
        self.n, self.t0 = 0, 0.0
        self.seg = [{} for _ in range(5)]      # 每個感測器上次變化之後，各角度走過的範圍

    def add(self, t, enc, sensors):
        """放進一次讀數，回傳這次新的事件。"""
        c, new = coords(enc), []
        for k, v in c.items():
            self.lo[k], self.hi[k] = min(v, self.lo.get(k, v)), max(v, self.hi.get(k, v))
            for s in self.seg:
                a, b = s.get(k, (v, v))
                s[k] = (min(a, v), max(b, v))
            a = self.anchor.setdefault(k, v)
            if abs(v - a) >= 0.1:
                self.dir[k], self.anchor[k] = (1 if v > a else -1), v
        if self.last is None:
            self.first, self.t0 = list(sensors), t
        else:
            _, c0, s0 = self.last
            for i in range(5):
                if sensors[i] == s0[i]:
                    continue
                pos = {k: (c[k] + c0[k]) / 2 for k in c}
                ks = names(i)
                f, went = self.fell[i], {k: b - a for k, (a, b) in self.seg[i].items()}
                self.seg[i] = {k: (v, v) for k, v in c.items()}
                bounce = bool(sensors[i] and f and (max(went[k] for k in ks) < PUSH or t - f[0] < BOUNCE[0]
                              and all(abs(pos[k] - f[1][k]) < BOUNCE[1] for k in ks)))
                self.bounces[i] += bounce
                e = dict(t=t - self.t0, sensor=i + 1, on=bool(sensors[i]), pos=pos, enc=list(enc), bounce=bounce, went=went,
                         dir={k: self.dir.get(k, 0) for k in c}, gap=max(abs(c[k] - c0[k]) for k in ks))
                if not sensors[i]:
                    self.fell[i] = (t, pos)
                self.events.append(e)
                new.append(e)
        self.last, self.n = (t, c, list(sensors)), self.n + 1
        return new

    def rate(self):
        """每秒讀幾次。"""
        t = self.last[0] - self.t0 if self.last else 0
        return (self.n - 1) / t if t > 0 else 0.0

    def moved(self, k):
        return self.hi.get(k, 0) - self.lo.get(k, 0)

    def groups(self, i, k):
        """第 i 個感測器在角度 k 上的觸發位置：[(方向, [位置...])]，靠近的歸在一起。"""
        res = []
        for d in (-1, 0, 1):
            for v in sorted(e["pos"][k] for e in self.events
                            if e["sensor"] == i + 1 and e["on"] and not e["bounce"] and e["dir"][k] == d):
                if res and res[-1][0] == d and v - res[-1][1][-1] <= NEAR:
                    res[-1][1].append(v)
                else:
                    res.append((d, [v]))
        return res

    def judge(self, i):
        """回傳 (狀態, 說明, 角度名稱, 觸發位置)。
        狀態：still 沒推動、never 沒觸發、always 一直觸發、many 多個位置、few 次數不夠、
              fast 推太快、loose 不穩定、good 穩定。"""
        ks = [k for k in names(i) if self.moved(k) >= MOVED]
        ons = [e for e in self.events if e["sensor"] == i + 1 and e["on"] and not e["bounce"]]
        if not ons:
            if self.first and self.first[i] and self.last[2][i]:
                return "always", tr("一直是 True，沒有放開過。可能沒接線、訊號相反，或現在就壓在感測器上"), None, []
            if not ks:
                return "still", tr("這一軸幾乎沒有推動，無法判斷"), None, []
            return "never", tr("推動過但沒有觸發。可能還沒推到、沒接線，或感測器沒有電"), None, []
        if not ks:
            return "still", tr("有觸發，但這一軸幾乎沒有推動，無法判斷位置"), None, []
        # 觸發前沒有動的角度，數字當然每次都一樣，不能算穩定
        ks = [k for k in ks if all(e["went"][k] >= PUSH for e in ons)] or ks
        # 差動機構：真正帶動感測器的角度，觸發位置最集中
        spread = lambda g: max(max(v) - min(v) for _, v in g)
        g, k = min(((self.groups(i, k), k) for k in ks), key=lambda x: (len(x[0]), spread(x[0])))
        if any(sum(d == x for x, _ in g) > 1 for d, _ in g):
            return "many", tr("同方向在多個位置觸發。比較像編碼器每圈一次的訊號 (Z 相)，不能直接當極限開關"), k, g
        if max(len(v) for _, v in g) < TIMES:
            return "few", tr("有觸發，但次數不夠。同一個方向至少要來回 %d 次") % TIMES, k, g
        if max(e["gap"] for e in ons) > COARSE:
            return "fast", tr("推得太快，位置不準。請更慢地再測一次"), k, g
        if spread(g) > GOOD:
            return "loose", tr("每次觸發的位置差超過 %.1f 度，不夠穩定") % GOOD, k, g
        return "good", tr("觸發位置穩定，可以考慮用來自動找原點"), k, g

    def entry(self, i):
        """給自動校正用的觸發資料。不夠穩定回傳 None，分不出是哪個角度帶動的回傳 "?"。"""
        st, _, name, g = self.judge(i)
        g = [(d, v) for d, v in g if d and len(v) >= TIMES]
        if st != "good" or not g:
            return None
        for k in names(i):
            h = self.groups(i, k)
            if k != name and self.moved(k) >= MOVED and len(h) == len(self.groups(i, name)) \
                    and max(max(v) - min(v) for _, v in h) <= GOOD:
                return "?"
        d, v = max(g, key=lambda x: len(x[1]))
        p = [e["pos"] for e in self.events if e["sensor"] == i + 1 and e["on"] and not e["bounce"] and e["dir"][name] == d]
        mid = lambda k: sorted(x[k] for x in p)[len(p) // 2]
        return dict(coord=name, dir=d, angle=round(sum(v) / len(v), 3), pose=[round(mid("A%d" % j), 2) for j in range(1, 6)])

    def report(self):
        out = []
        for i in range(5):
            _, why, k, g = self.judge(i)
            out.append(tr("感測器 %d：%s") % (i + 1, why))
            for d, v in g:
                out.append(tr("    %s 往 %s 方向：平均 %.2f 度，最大差 %.2f 度，%d 次")
                           % (k, {1: "+", -1: "-", 0: "?"}[d], sum(v) / len(v), max(v) - min(v), len(v)))
            if self.bounces[i]:
                out.append(tr("    接點彈跳 %d 次 (已略過)") % self.bounces[i])
        return out

    def rows(self):
        """CSV 的內容。"""
        ks = ["A1", "A2", "A3", "A4", "A5", "M4", "M5"]
        yield ["time_s", "sensor", "state", "bounce", "gap_deg"] + ks + ["enc%d" % i for i in range(1, 6)]
        for e in self.events:
            yield (["%.3f" % e["t"], e["sensor"], int(e["on"]), int(e["bounce"]), "%.3f" % e["gap"]]
                   + ["%.3f" % e["pos"][k] for k in ks] + e["enc"])
