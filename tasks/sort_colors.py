"""把外面鏡頭看得到的方塊，一顆一顆夾到那個顏色的放置點。
要先在「鏡頭」算好座標、拍空桌面，並設定「放置點」。"""
from rm501.lang import tr

NAME = tr("依顏色分類")
CHECK = True                # 夾之前用手臂鏡頭再量一次。比較準，每顆多花幾秒
TRIES = 2                   # 同一顆最多夾幾次


def run(arm):
    skip, done = [], 0
    while True:
        todo = [t for t in arm.find() if arm.spot(t.color) and t.tries < TRIES and not any(t.near(s) for s in skip)]
        if not todo:
            break
        t = todo[0]
        print(tr("%s　X %.0f Y %.0f，還有 %d 個") % (t.color, t.x, t.y, len(todo)))
        try:
            if CHECK:
                arm.check(t)
            arm.pick(t)
            done += 1
        except arm.CannotPick as e:
            print(tr("跳過 %s：%s") % (t.color, e))
            skip.append(t)
    arm.home()
    print(tr("分類完成，放好 %d 個，跳過 %d 個，沒夾到 %d 次") % (done - arm.missed, len(skip), arm.missed))
