"""所有可調參數。長度 m，角度 deg。"""
from .lang import tr
import os

_HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
IP = "169.254.125.17"                 # cRIO 位址 (取自原 LabVIEW 專案)。在「連線」視窗改過的話以 crio_ip.txt 為準
IP_FILE = os.path.join(_HERE, "crio_ip.txt")
try:
    with open(IP_FILE, encoding="utf-8") as _f:
        IP = _f.read().strip() or IP
except OSError:
    pass
RESOURCE = "rio://%s/RIO0" % IP       # 連不上時到 NI MAX 確認名稱


def set_ip(ip):
    """改 cRIO 位址並記住。看門狗是另一個程序，所以要存成檔案它才讀得到。"""
    global IP, RESOURCE
    IP = ip.strip()
    RESOURCE = "rio://%s/RIO0" % IP
    with open(IP_FILE, "w", encoding="utf-8") as f:
        f.write(IP)


ARM_BITFILE = os.path.join(_HERE, "bitfiles", "arm.lvbitx")
XY_BITFILE = os.path.join(_HERE, "bitfiles", "xy.lvbitx")

# --- 幾何 ---
# 基座到肩 250 mm (學長論文表 3.1)。桌面比基座高 85 mm，所以桌面到肩是 165。這 85 找不到量過的紀錄，請用尺量一次：
# 量「桌面到肩膀轉軸中心」，不是 165 就改 H。差多少，夾的高度就會差多少
# 前臂 160：和學長的 MATLAB 程式、IIT 公布的 RM-501 一樣。同一本論文的表 3.1 寫 150，應該是筆誤
H, A2, A3, D5 = 0.165, 0.220, 0.160, 0.206   # 桌面到肩、上臂、前臂、腕到指尖

# 角度的算法 (和原廠相同)：全部 0 度 = 上臂、前臂、夾爪全部打直朝上。
# A4 是夾爪相對前臂的角度：0 = 打直，-90 = 往前彎 90 度
# 原點 = 歸零時手臂實際擺的姿勢，HOME 也會回到這裡。
# 實驗室用的原點 (學長論文圖 4.17)：上臂和前臂直立、夾爪水平朝前。原廠 Home (前臂水平、夾爪朝下) 則是 [0, 0, -90, -90, 0]
HOME_POSE = [0.0, 0.0, 0.0, -90.0, 0.0]
HOME_TEXT = tr("上臂和前臂都直立，夾爪水平朝前")

# --- 角度範圍：原廠規格 (共 300 / 130 / 90 / 180 / 360 度) ---
# 原廠只給總角度。往兩邊各幾度參考 diegopenilla/RM501_Pi 在真的 RM-501 上的設定，
# 編碼器刻度也和它一致 (A1~A3 160 counts/度)。你這台的 A1 正前方由歸零標記決定，請低速確認
# 2026-12-22 真機量到極限開關：A1 -57.4、A2 +6.3、A3 -86.0 度，碰到就會斷電，所以停在前 1 度。
# 另一頭 (A1 +、A2 -、A3 +) 沒有量過，還是參考值，請低速確認
QMIN = [-56.4, -120.0, -85.0, -90.5, -180.0]
QMAX = [150.0, 5.3, 0.5, 90.5, 180.0]

# 真機的 A1 和畫面轉的方向相反時改這裡 (+ 應該是從上面看逆時針)。改了之後 homing.json 的 A1 也要變號
A1_REVERSE = True

# --- 控制 ---
PERIOD = 0.02                         # 控制週期 (秒)
VMAX = [10.0] * 5                     # 最高速度 deg/s (再乘上速度比例)
AMAX = [20.0] * 5                     # 加速度 deg/s^2
LIN_VMAX, LIN_AMAX = 0.05, 0.10         # 走直線時指尖最高速度 m/s、加速度 m/s^2。關節來不及時會自動放慢
KP = [1.8] * 5                        # 原程式的值
KI = [0.0] * 5                        # 有重力誤差時再慢慢加，例如 1.0
PWM_MAX = [400.0] * 5                 # 1000 = 100% 輸出
FOLLOW_ERR = [5.0] * 5                # 追隨誤差超過就停 (deg)
ARRIVE_TOL = [2.0] * 5                # 到位容許誤差 (deg)
MAX_GAP = 0.2                         # 控制迴圈中斷超過這個時間就停 (秒)

# 感測訊號碰到時 FPGA 會斷電。True = 略過該軸感測訊號 (原程式的 remove)
IGNORE_SENSOR = [False] * 5

# --- 底板 XY (單位 counts) ---
XY_KP = 0.01                          # 前人註明：不能太大，否則零件會壞掉
XY_SPEED = 30000.0                    # counts/s，再乘上速度比例。大約每秒 1 mm
XY_FOLLOW_ERR = 3000.0                # counts，大約 0.1 mm
XY_COUNTS_PER_MM = [None, None]       # 用尺量過再填，例如走 10 mm 差 260000 counts 就填 26000。用在 3D 畫面和微動量
XY_GUESS = 26000.0                    # 還沒量之前先用這個。是用目測的距離估的，不準
XY_TOL = 100.0                        # 到位容許誤差 counts
# 2026-12-23 真機量到兩端限位之間的距離。碰到限位時驅動器會自己停，但 FPGA 檔裡沒有這個訊號，程式讀不到
XY_TRAVEL = [2811700, 3049000]
XY_LIMIT = [1350000, 1470000]         # 離正中間最遠 +- counts，比限位早大約 2 mm 停
XY_REVERSE = [False, False]           # 方向相反時改 True。真機量過，兩軸都不用反

# --- 夾爪 (電動馬達，不會自己停) ---
GRIP_REVERSE = True                   # GRIP TRUE 應該是夾緊。2026-12-22 真機實測方向相反，所以是 True
GRIP_SEC = 1.0                        # 每次通電幾秒後自動斷電，避免馬達過熱
GRIP_HOLD = False                     # 斷電後夾不住東西才改 True：GRIP TRUE 會一直通電，直到 FALSE 或 OFF

# 夾爪的大小 (mm)，用來算怎麼夾。是估計值，請用尺量過再改
# open = 全開時兩指內側的距離，wide = 手指的寬度，thick = 手指的厚度，deep = 指尖到手掌，最深可以夾多深
GRIPPER = dict(open=50.0, wide=24.0, thick=10.0, deep=45.0)

# --- 放置點的 ArUco 標籤 (aruco_tags_A4.pdf) ---
# 標籤編號: 這張標籤要放哪種顏色的物體
TAGS = {1: "紅", 2: "藍", 3: "綠", 4: "黃", 5: "橘", 6: "紫", 7: "粉紅", 8: "黑", 9: "灰", 10: "白"}
TAG_SWEEP = (-50.0, 50.0)             # 自動找標籤時 A1 左右掃的範圍 (度)

# --- 相機 (位置都是估計值，請量過再改，目前只影響 3D 圖和模擬畫面) ---
TRACK_FPS = 30                        # 追蹤物體時每秒拍幾張，面板可以改。平常 10 張就夠，不佔頻寬
# lens = 鏡頭焦距 mm，near = 最近能對焦的距離 mm，um = 一個像素的大小
CAMERAS = {
    # 手臂上：forward = 鏡頭前端在手腕轉軸前方多遠，up = 在夾爪上方多高 (m)。朝夾爪的方向看
    "hand": dict(name=tr("手臂上"), forward=0.12, up=0.055, lens=25.0, near=300.0, pixels=(1440, 1080), um=3.45),
    # 外面：鏡頭前端的 X, Y, 離桌面高度 (m)，朝正下方。數字來自學長的 MATLAB 程式
    "out": dict(name=tr("外面"), pos=(0.466, 0.005, 0.666), lens=25.0, near=300.0, pixels=(658, 492), um=5.6),
}
