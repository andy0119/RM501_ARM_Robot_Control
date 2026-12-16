"""第一步：檢查能不能連上 cRIO。馬達不會出力，但請先關掉馬達電源再執行。"""
import sys
import time


def main():
    if sys.argv[1:]:
        if sys.argv[1:] != ["--driver-only"]:
            sys.exit("用法：python 1_check_connection.py [--driver-only]")
        from rm501.fpga import check_driver
        print("Python", sys.executable, "64 位元" if sys.maxsize > 2**32 else "32 位元")
        try:
            path = check_driver()
        except (ImportError, RuntimeError, OSError) as exc:
            sys.exit(f"本機驅動檢查失敗：{exc}")
        print("已載入", path, "（未測試 cRIO 連線或硬體相容性）")
        return

    print("會把手臂的 FPGA 檔載入 cRIO，原本記住的編碼器位置會消失。")
    if input("馬達電源已經關掉了嗎？輸入 yes 繼續: ").strip().lower() != "yes":
        return
    from rm501 import config as C
    from rm501.core import counts_to_deg
    from rm501.fpga import ArmFpga, open_session
    try:
        s = open_session(C.ARM_BITFILE)
    except Exception as e:
        print("\n連線失敗:", type(e).__name__, e)
        sys.exit(1)
    hw = ArmFpga(s)
    t0 = time.perf_counter()
    for _ in range(50):
        hw.read()
        hw.write([0] * 5)
    ms = (time.perf_counter() - t0) / 50 * 1000
    print("\n連線成功。一次讀寫 %.1f ms" % ms, "(很好)" if ms < 20 else "(偏慢，請告訴 Claude)")
    print("接下來 20 秒請用手輕推各軸，看數字有沒有變。感測=True 代表該軸感測器被觸發。")
    try:
        for _ in range(40):
            print("角度", ["%7.2f" % v for v in counts_to_deg(hw.read())], "感測", hw.sensors())
            time.sleep(0.5)
    finally:
        hw.close()


if __name__ == "__main__":
    main()
