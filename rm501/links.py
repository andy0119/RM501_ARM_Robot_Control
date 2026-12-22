"""找出電腦接了哪些設備：cRIO、相機、COM 埠。只讀取狀態，不會動到手臂。"""
from .lang import tr
import re
import socket
import subprocess
import sys
from . import config as C

NO_WINDOW = {"creationflags": 0x08000000} if sys.platform == "win32" else {}


def my_ips():
    """這台電腦的 IPv4 位址。"""
    try:
        return sorted({a[4][0] for a in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)} - {"127.0.0.1"})
    except OSError:
        return []


def ping(ip):
    win = sys.platform == "win32"
    try:
        r = subprocess.run(["ping", "-n" if win else "-c", "1", "-w" if win else "-W", "1000" if win else "1", ip],
                           capture_output=True, timeout=5, **NO_WINDOW)
    except (OSError, subprocess.TimeoutExpired):
        return False
    return r.returncode == 0 and (not win or b"TTL=" in r.stdout.upper())     # Windows 連不上時有時也回傳 0


def crio():
    """(正常嗎, 說明)"""
    if not re.fullmatch(r"(\d{1,3}\.){3}\d{1,3}", C.IP) or any(int(v) > 255 for v in C.IP.split(".")):
        return False, tr("IP 格式不對")
    if ping(C.IP):
        return True, tr("%s 有回應") % C.IP
    net = ".".join(C.IP.split(".")[:2 if C.IP.startswith("169.254.") else 3]) + "."
    ips = my_ips()
    if not any(i.startswith(net) for i in ips):
        return False, tr("%s 沒有回應。電腦的 IP 是 %s，和它不同網段 (%sx)。請檢查網路線和 cRIO 電源") % (C.IP, tr("、").join(ips) or tr("(沒有網路)"), net)
    return False, tr("%s 沒有回應。網段正確，請檢查 cRIO 電源，或 IP 是否改過") % C.IP


def driver():
    from .fpga import check_driver
    try:
        check_driver()
        return True, tr("NI 驅動和 nifpga 已安裝")
    except Exception as e:
        return False, str(e).split("\n")[0]


def cameras():
    """[(角色, 正常嗎, 說明)]，角色 None 是其他相機。缺套件時丟 ImportError。"""
    from pypylon import pylon
    import numpy                                        # noqa: F401  抓圖要用
    from .camera import ROLES, find
    found, out = find(), []
    far = {}
    try:                                                # 網段不對的網路相機，一般搜尋看不到
        for d in pylon.TlFactory.GetInstance().CreateTl("BaslerGigE").EnumerateAllDevices():
            far[d.GetModelName()] = d.GetIpAddress()
    except Exception:
        pass
    for role, title, model in ROLES:
        bad_ip = next((ip for m, ip in far.items() if m.startswith(model)), None)
        if role in found:
            out.append((role, True, found[role].GetModelName()))
        elif bad_ip:
            out.append((role, False, tr("找到 %s，但它的 IP %s 和電腦不同網段。請用 pylon IP Configurator 修改") % (model, bad_ip)))
        else:
            out.append((role, False, tr("找不到 %s。%s") % (model, tr("請檢查 USB 3.0 線") if role == "hand" else tr("請檢查網路線和供電"))))
    return out


def com_ports():
    """[(COM 名稱, 裝置)]"""
    if sys.platform != "win32":
        return []
    import winreg
    out = []
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM") as k:
            for i in range(winreg.QueryInfoKey(k)[1]):
                name, port, _ = winreg.EnumValue(k, i)
                out.append((port, name.rsplit("\\", 1)[-1]))
    except OSError:
        pass
    return sorted(out, key=lambda t: (len(t[0]), t[0]))


def install(*names):
    """用目前這個 Python 安裝套件，回傳 (成功嗎, 最後一行訊息)。"""
    r = subprocess.run([sys.executable, "-m", "pip", "install", *names], capture_output=True, timeout=900, **NO_WINDOW)
    t = (r.stderr if r.returncode else r.stdout).decode("utf-8", "replace").strip().splitlines()
    return r.returncode == 0, t[-1][:200] if t else ""
