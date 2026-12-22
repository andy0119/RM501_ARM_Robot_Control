"""感測器測試：馬達不出力，用手推各軸，記錄每個感測器在幾度觸發、每次是否一致。"""
from rm501.lang import tr
import csv
import os
import sys
import time


def save(rec, zeroed):
    from rm501 import config as C
    folder = os.path.join(C._HERE, "sensor_logs")
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, time.strftime("%Y%m%d_%H%M%S") + ("" if zeroed else "_not_zeroed") + ".csv")
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        csv.writer(f).writerows(rec.rows())
    return path


def main():
    print(tr("這個測試不會讓馬達出力。會把手臂的 FPGA 檔載入 cRIO，原本的原點會失效，測完要重新歸零。"))
    print(tr("馬達沒電時手臂可能下墜，請先扶住手臂，並關掉 LabVIEW 和控制面板。"))
    if input(tr("馬達電源已經關掉了嗎？輸入 yes 繼續: ")).strip().lower() != "yes":
        return
    from rm501 import config as C
    from rm501.fpga import ArmFpga, open_session
    from rm501 import homing
    from rm501.sensors import Recorder, coords, names
    try:
        hw = ArmFpga(open_session(C.ARM_BITFILE))
    except Exception as e:
        print(tr("\n連線失敗:"), type(e).__name__, e)
        sys.exit(1)
    rec, zeroed = Recorder(), False
    try:
        print(tr("\n原點姿勢：%s") % C.HOME_TEXT)
        if input(tr("手臂已經擺好原點姿勢、對準標記了嗎？輸入 yes 歸零，直接按 Enter 略過: ")).strip().lower() == "yes":
            hw.zero()
            zeroed = max(abs(v) for v in hw.read()) < 200
            print(tr("已歸零") if zeroed else tr("歸零失敗，編碼器沒有歸零"))
        if not zeroed:
            print(tr("沒有歸零：角度只能互相比較，不能當成真正的角度。"))
        print(tr("\n一次推一軸，慢慢推到感測器觸發，再退開，來回至少 3 次。碰到阻力就停，不要硬推。"))
        print(tr("A4、A5 共用齒輪：測 A4 時，每次先把 A5 轉到不同角度；測 A5 時反過來。"))
        print(tr("按 Ctrl+C 結束並看結果。\n"))
        shown = 0.0
        while True:
            sen, enc = hw.sensors(), hw.read()
            now = time.perf_counter()
            for e in rec.add(now, enc, sen):
                i = e["sensor"] - 1
                print("\r%-78s" % (tr("感測器 %d %s  ") % (i + 1, tr("觸發") if e["on"] else tr("放開"))
                                   + "  ".join("%s=%.2f" % (k, e["pos"][k]) for k in names(i))))
            if now - shown > 0.3:
                shown, c = now, coords(enc)
                print("\r" + " ".join("A%d %7.2f%s" % (i, c["A%d" % i], "*" if sen[i - 1] else " ")
                                      for i in range(1, 6)), end="", flush=True)
            time.sleep(0.001)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(tr("\n通訊中斷: %s") % e)
    finally:
        try:
            hw.close()
        except Exception as e:
            print(tr("\n關閉連線時出錯: %s") % e)
    if rec.n < 2:
        return
    print(tr("\n\n===== 結果 (每秒讀 %.0f 次) =====") % rec.rate())
    print("\n".join(rec.report()))
    print(tr("太短的訊號可能讀不到，所以「沒有觸發」不代表一定沒有接線。"))
    print(tr("\n紀錄已存到"), save(rec, zeroed))
    got = {str(i + 1): rec.entry(i) for i in range(5)}
    for k in [k for k in got if got[k] == "?"]:
        print(tr("感測器 %s：分不出是 A4 還是 A5 帶動。請重測，每次觸發前先把另一軸轉到不同角度。") % k)
    got = {k: e for k, e in got.items() if e and e != "?"}
    if not zeroed:
        print(tr("沒有歸零，所以不會更新自動校正的資料。"))
    elif got:
        homing.save(got)
        print(tr("自動校正的資料已更新 (homing.json)：感測器 %s") % ", ".join(sorted(got)))


if __name__ == "__main__":
    main()
