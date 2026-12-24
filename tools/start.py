"""RM501.bat 用的：在背景開啟面板，不留黑色視窗。開不起來就把原因印出來。"""
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG = os.path.join(tempfile.gettempdir(), "rm501_error.txt")
with open(LOG, "wb") as f:
    p = subprocess.Popen([sys.executable, os.path.join(HERE, "2_control_panel.py")] + sys.argv[1:], cwd=HERE,
                         stdin=subprocess.DEVNULL, stdout=f, stderr=f, creationflags=0x08000000 if sys.platform == "win32" else 0)
try:
    code = p.wait(4)                    # 4 秒內就結束 = 開不起來
except subprocess.TimeoutExpired:
    code = 0
if code:
    with open(LOG, encoding="utf-8", errors="replace") as f:
        print(f.read())
    print("Could not open the panel. Send a photo of this window.")
sys.exit(1 if code else 0)
