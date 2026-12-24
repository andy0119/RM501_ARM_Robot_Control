"""產生 aruco_tags_A4.pdf。config.py 的 TAGS 改過才需要重做。先執行: python -m pip install reportlab opencv-python
   用法: python tools/make_tags.py 中文字型.ttf"""
import os
import sys
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
os.environ["RM501_LANG"] = "zh"
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas
from rm501 import charuco as Q
from rm501 import config as C
from rm501.tags import SIZE

EN = {"紅": "red", "橘": "orange", "黃": "yellow", "綠": "green", "藍": "blue", "紫": "purple", "粉紅": "pink", "黑": "black", "灰": "grey", "白": "white"}
pdfmetrics.registerFont(TTFont("zh", sys.argv[1]))
c = Canvas(os.path.join(HERE, "aruco_tags_A4.pdf"), pagesize=A4)
c.setTitle("RM-501 ArUco tags")
c.setFont("zh", 12)
c.drawString(15 * mm, 282 * mm, "RM-501 放置點標籤：沿灰線剪下，平貼在要放那種顏色的地方")
c.setFont("zh", 9)
c.drawString(15 * mm, 276 * mm, "Drop tags: cut along the grey lines and stick each tag flat where that colour should go. 白邊要留著 Keep the white border")
W, H, NX = 45.0, 32.0, 4                            # 每張的大小 (mm)
for i, n in enumerate(sorted(list(C.TAGS) * 2)):    # 每種兩張，一張備用
    x, y = 15 + i % NX * W, 236 - i // NX * H
    c.setStrokeGray(.7)
    c.setLineWidth(.3)
    c.rect(x * mm, y * mm, W * mm, H * mm)
    g = Q.TAG.generateImageMarker(n, 7)             # 7 x 7 格，包含黑框
    s = SIZE / 7
    c.setFillGray(0)
    c.rect((x + 4) * mm, (y + 8) * mm, SIZE * mm, SIZE * mm, stroke=0, fill=1)
    c.setFillGray(1)
    for r in range(7):
        for k in range(7):
            if g[r, k]:
                c.rect((x + 4 + k * s) * mm, (y + 8 + SIZE - (r + 1) * s) * mm, s * mm, s * mm, stroke=0, fill=1)
    c.setFillGray(0)
    c.setFont("zh", 20)
    c.drawString((x + 25) * mm, (y + 16) * mm, str(n))
    c.setFont("zh", 11)
    c.drawString((x + 25) * mm, (y + 9) * mm, "%s %s" % (C.TAGS[n], EN[C.TAGS[n]]))
c.save()
