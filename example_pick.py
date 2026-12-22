"""範例：用程式控制夾取。先用 simulate=True 練習。"""
from rm501.lang import tr
from rm501.robot import Robot

with Robot(simulate=True) as r:
    r.zero()                                # 真機：先對準原點標記
    r.enable()
    r.override = 1.0                        # 速度倍率 100%。真機先用 0.05
    r.move_joints([0, -30, -80, -60, 0])    # 準備姿勢
    r.move_xyz(0.32, -0.05, 0.10)           # 物體上方 10 cm
    r.move_xyz(0.32, -0.05, 0.02)           # 下去
    r.gripper(True)                         # 夾緊 (方向要實測)
    r.move_xyz(0.32, -0.05, 0.10)           # 抬起
    print(tr("指尖"), ["%.3f" % v for v in r.xyz])
    r.gripper(False)                        # 打開
    r.move_joints([0, -30, -80, -60, 0])
    r.move_joints([0, 0, 0, 0, 0])
