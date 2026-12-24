# RM-501 Python Control System

[中文](README.md)

A Python control system for the Mitsubishi RM-501 5-axis arm, its electric gripper and the XY table, with an operator panel, 3D simulation and two cameras. The controller is an NI cRIO-9014 / 9104.

## Features

- **Manual control**: A1~A5, X Y Z and RX RY can be jogged by holding a button, moved in small steps, or sent to a typed target
- **Forward/inverse kinematics**: finds the gripper angle automatically, shows the reachable range, and lifts first if a move would hit the table
- **Path programs**: `PTP`, `LIN`, `CONT`, `LOOP`, `FOR`, `IF`, subprograms, `BASE`, `TOOL`, checked as you type
- **Tasks**: build them step by step with buttons, no programming needed. You can also import your own Python or MATLAB programs
- **3D simulation**: preview any task first, to see how it moves, how long it takes and where it would stop, without moving the arm. Also shows trails and speeds, import STL / OBJ, drag the arm
- **Cameras**: live images from two Basler cameras, focusing, saving photos, ChArUco lens calibration, and coordinate conversion: the outside camera finds objects, the arm camera moves in to check
- **Protection**: joint limits, stop when an axis cannot follow, E-stop, watchdog power-off

**Tested on the real machine:** automatic calibration of the five axes, gripper direction, automatic calibration and moves of the table (December 2026). Everything else, such as path programs, has only been tested in simulation. Read "Real machine" and "Safety" before connecting it.

## One-click install

Press Win + R, type `cmd`, press Enter, and paste this line:

```
powershell -NoProfile -ExecutionPolicy Bypass -Command "irm https://raw.githubusercontent.com/andy0119/RM501_ARM_Robot_Control/main/install.ps1 | iex"
```

It downloads the program to `C:\RM501_Python`, installs Python and the packages, and puts an **RM501** shortcut on the desktop. Run it again to update: `homing.json`, photos and logs are kept, and a changed `config.py` is first saved as `config_old_<date>.py`.

It does not touch the arm and does not install the NI driver. Simulation does not need the NI driver; for the real arm see the section on connecting it.

**To open the program:** double-click **RM501** on the desktop, or `RM501.bat` in the program folder.

**If you download it yourself:** put the whole folder in a path without non-English characters, double-click `0_install.exe`, then `RM501.bat`.

**The program always starts in simulation. It does not touch the real arm or erase its origin.** This simulation lets the arm and table move together. Run `python 2_control_panel.py --split` to simulate **the current real setup** (arm and table must be switched).

## Panel

- **Motor**: click the "Motor" lamp at the top to switch ON / OFF
- **Colours and symbols**: everything is grey in normal use, so a colour means "look here". **Red** is the E-stop and faults, **yellow** is a warning (real arm, origin not set, close to a limit), **blue** is what is selected, and **solid green** is only "Run". **A button with green text and ▶ moves the arm or the table**; the others do not. "Stop" turns yellow while something is running. Based on ISA-101 (operator screens) and IEC 60204-1 (button colours)
- **Range rulers**: the small ruler next to each axis. The triangle is the current position, the ends are the lowest and highest values
- **Messages**: recent messages with their time, at the lower left. On a low screen (a laptop, or Windows display scaling) the panel uses a compact layout: no messages box, "Joints" and "XYZ" take turns, and the insert buttons start folded
- **Origin**: clicking "Origin" at the top **zeroes** the arm. The arm does not move; it only tells the program "the arm is at the origin now". The "⌂ Home" button at the bottom moves the arm back there. "Set" only means zeroing was done since the program started; no sensor confirms it
- **E-STOP (Esc)**: cuts power immediately. This is a software stop and **does not replace a physical E-stop**
- **Speed**: click "Speed" to show 1~100% buttons and a slider. It can be changed while moving
- **Manual**: "Hold" moves while the button is held and stops on release. 0.1 / 1 / 5 / 10 moves one small step per click (degrees for joints, mm for XYZ and the table; the table scale is only an estimate until it is measured with a ruler)
- **Typed targets**: type a number in a box on the right and press Enter to move only that axis. Fill several boxes and press "Move to target" to move them together; **empty boxes do not move**. Note that reaching an X, Y or Z position always needs several joints to turn. The small rulers next to X, Y, Z are the values you can currently enter
- **RX / RY / RZ**: RX is gripper roll (= A5), RY is pitch: 90 down, 0 horizontal. The arm has only 5 axes, so RZ follows the direction of X and Y and can only be read
- **Language**: the button to the right of "Connect" switches 中文 / English. The program restarts in simulation, so turn the motor off first. The choice is saved in `language.txt`; the camera and calibration programs follow it too
- **Connect**: scans the cRIO, NI driver, both cameras and COM ports. Missing packages can be installed with a button. "Connect real" and "Use simulation" can be switched at any time; turn the motor off first. A changed cRIO IP is saved in `crio_ip.txt`. Neither the arm nor the cameras use COM ports
- **Tasks**: everything the arm should do is here. Select one and press "Run". Build it from steps with buttons, type a path program, or import Python or MATLAB; see "Building tasks" below
- **Preview**: the "Preview" button at the bottom plays the selected task on the 3D view first. It works for path programs, steps, your own Python and "Manual pick". The real arm does not move and the motors can stay off. The blue arm is the preview; you can pause it, speed it up or drag the time bar. The time is for the current speed setting, and it stops and says which step cannot be done. A task that uses the cameras takes one picture of the table first; everything after that is calculated. **Your own Python really runs once, only the arm is a stand-in**
- **3D View**: Blue is planned, yellow is the actual path. Press "Paths: on" to hide both, or "Planned path" / "Actual path" under the view to hide one. The top-left shows the current position and speed. "Wireframe" draws lines only; "4 views" shows side, front, top and 3D together. "Cameras" draws what both cameras see and shows their images next to the view, simulated or real. Camera positions and focal lengths are in `CAMERAS` in `config.py` and **are estimates until measured**. The proportions follow Jakob Flierl's RM-501 simulator (LGPL-2.1). The shapes are approximate and **cannot be used to check for collisions**
- **Import 3D**: on the 3D View tab, load STL or OBJ (in mm; change "Scale" for other units). Click a model to select it, drag the colored arrows along X, Y, Z, or type numbers. Positions are remembered and files are kept in `models`. Export STEP or DWG to STL in Fusion first
- **Drag arm**: drag the arrows to choose where the gripper should go; a blue wireframe appears first. The arm moves only when you press "Move here" or "Go in a line"

## Writing path programs

On the "Tasks" tab press "New task" > "Path program" to start one, then just type; changes are saved automatically. You can also move the arm to a position and press "Record PTP / LIN" to add a line. `example_program.txt` is included as an example.

The syntax is close to KUKA KRL. Press "Help" in the panel for the full list.

```
HOME                              ; the first move must be HOME or a complete PTP
BASE = {X 300, Y 0, Z 0, A 0}     ; work frame; later X Y Z are measured from here
P1 = {X 20, Y -40, Z 100}         ; a point

PTP P1
FOR I = 0 TO 2
  LIN P1, Y -40 + I*40 CONT       ; straight line, pass smoothly
  PICK()
ENDFOR
BASE = 0
HOME V 50

DEF PICK()
  LIN_REL Z -50, V 20             ; down 50 mm at 20 mm/s
  GRIP TRUE                       ; close, power cut automatically afterwards
  LIN_REL Z 50
END
```

| Command | Use |
|---|---|
| `PTP` / `LIN` | Joint move / straight line. `LIN` only accepts X Y Z RX RY |
| `PTP_REL` / `LIN_REL` | Move relative to the current position |
| `V` | Speed. PTP 1~100 %, LIN 1~50 **mm/s**. The speed % at the top is applied on top |
| `RX`, `RY` | Gripper roll, pitch (90 down, 0 horizontal). RY is found automatically if not written. The old forms A5 and P also work, P = -RY |
| `CONT`, `CONT 20` | Do not stop; start turning 10 (or 20) early. mm for lines, degrees for joints. It still stops before a gripper action, wait or table move |
| `BASE = {X, Y, Z, A}` | Work frame. Only translation and rotation about Z; gripper rotation is still A5 |
| `TOOL = {Z 30}` | How many mm the tool tip is beyond the gripper tip. Length only |
| `GRIP TRUE` / `FALSE` / `OFF` | Close / open / cut power now. Power is cut `GRIP_SEC` seconds after each action. If the direction is reversed, change `GRIP_REVERSE` in `config.py`; set `GRIP_HOLD` to True only if it cannot hold without power |
| `TABLE X, Y` | Table XY (counts) |
| `LOOP` ... `ENDLOOP` | Repeat until "Stop" is pressed. Put it at the end of the main program |
| `FOR` `WHILE` `IF` `DEF` | Repeat n times, conditions, subprograms |

- The program is checked as you type; a line with a problem turns red and the reason is shown below
- Before running, the whole program is stepped through to check joint limits and whether the tip or tool goes below the table. **Other obstacles are not checked**
- Programs cannot read sensors or cameras yet, so IF / WHILE can only use program variables
- The arm cannot move in a straight line when fully stretched (A3 near 0). The home pose is stretched, so the first move after HOME must be a PTP
- Joint ranges follow the factory specification and are `QMIN`, `QMAX` in `config.py`, the same in simulation and on the real arm

| Axis | Factory spec | Program range |
|---|---|---|
| A1 | 300° total | -56 ~ 150 |
| A2 | 130° total | -120 ~ 5 |
| A3 | 90° total | -85 ~ 0 |
| A4 | ±90° | -90 ~ 90 (0 = gripper in line with forearm) |
| A5 | ±180° | -180 ~ 180 |

**The factory only gives total angles. The split to each side follows [RM501_Pi](https://github.com/diegopenilla/RM501_Pi), which runs on a real RM-501.** The [koppi/rm501](https://github.com/koppi/rm501) simulator uses -120 ~ 180 for A1. On the real arm, approach each limit slowly at 5% the first time; if positive and negative are reversed, swap the numbers. The ranges do not account for the table, frame or camera cables. A1 minus, A2 plus and A3 minus stop 1 degree before the limit switches measured on the real arm.

## Can the origin be lost?

The encoders only count "how far from the zero point", and the count lives in the cRIO.

| Situation | Origin |
|---|---|
| Normal moves, motor ON/OFF, E-stop | Kept |
| Simulation, "Connect" scan, viewing cameras | Kept, the arm is not touched |
| "Connect real", running `1_check_connection.py` or `5_sensor_test.py` | **Assume it is lost**; zero again after connecting |
| cRIO power off or restart, switching to the table, running LabVIEW | **Lost** |
| Slipping gears, gripper hitting something, loose encoder cable | May shift without the program noticing |

"Not set" next to "Origin" means the arm has not been zeroed since the program started. Every time, align the marks first, then click "Origin" to zero.

## Real machine

**A. Preparation**

Both FPGA files in this project target the **cRIO-9104** chassis. [NI dropped support for this chassis from May 2019](https://www.ni.com/pdf/manuals/375022k.html), while [Windows 11 is supported only from CompactRIO 2022 Q3](https://www.ni.com/en/shop/software-portfolio/ni-product-compatibility-for-microsoft-windows-11.html). There is no officially supported version that covers both. Even if the DLL loads on Windows 11, that does not prove the chassis can be reached.

1. Prefer the PC that already controls this equipment. To rebuild an environment, check the controller model and software versions, then consider Windows 10 with [NI CompactRIO 18.5 (January 2019)](https://www.ni.com/pdf/manuals/375022j.html). [NI driver download page](https://www.ni.com/en/support/downloads/drivers/download.ni-compactrio.html)
2. Run `python -m pip install nifpga`, then `python 1_check_connection.py --driver-only`. This only checks the local Python package and driver library; it does not connect or change encoder positions. If `NiFpga.dll` is missing, check the NI driver installation. The DLL does not come with the pip package.
3. The PC must be on the cRIO's network; `ping 169.254.125.17` must answer
4. **Stop any LabVIEW program running on the cRIO**; both cannot control it at once

**B. Connection check (motor power off)**

```
python 1_check_connection.py
```

This loads the FPGA file, so the stored encoder positions are lost. Push each axis and check the angle changes.

**B2. Sensor test (optional, motor power off)**

```
python 5_sensor_test.py
```

Push each axis slowly by hand. It records the angle where each sensor triggers and whether it repeats, to tell if the sensors can be used for automatic homing. Press Ctrl+C for the result; logs are saved in `sensor_logs`. If you zeroed first, sensors with a repeatable trigger are written to `homing.json` for "Auto cal". Zero the arm again afterwards.

**C. First motion (someone's hand on the physical E-stop, nothing under the arm)**

1. Align the arm to the origin marks. **Home pose: upper arm and forearm vertical, gripper horizontal pointing forward** (thesis figure 4.17). After zeroing it shows 0, 0, 0, -90, 0. Do not zero if the pose is different. To change the origin, edit `HOME_POSE` in `config.py`
2. `python 2_control_panel.py`, press "Connect" → "Connect real"
3. Click "Origin" to zero → switch on motor power → click "Motor" to turn it on. The arm should not move
4. Speed 5%, step 1; press − and + once on each axis and check the direction and numbers
5. Before finishing press "Home", support the arm, then turn the motor off

**C2. Automatic origin calibration (needs `homing.json` from B2)**

1. Finish C first and confirm every axis moves in the right direction
2. Sensors marked `rough` in `homing.json` only have approximate positions. The first time, align the arm **exactly** to its marks and zero it with "Origin", then press "Auto cal": the arm touches the sensors itself and records them without changing the origin
3. For later calibrations: turn the motor off and set the upper arm and forearm **roughly** upright (within 10°). The wrist height does not matter, it searches down for its switch by itself (up to 30°)
4. Turn motor power on, keep **someone at the physical E-stop**, and press "Auto cal"

One axis moves at a time: go to 15° before the trigger → touch the sensor at 2°/s → back off 3° → touch twice more at 0.5°/s → compute the origin → go home. It stops if the two touches differ by more than 0.5°, if the sensor is not found within 10° extra travel, or if the sensor stays on. With working switches it does not drive into the mechanical stops; if the wrist switch is dead, the wrist reaches its stop and the power is cut once it is 2° behind. Accuracy depends on how well the arm was aligned by hand in B2. It also works in simulation, with a made-up origin error for practice.

The link between the PC and the controller sometimes stalls (0.2 ~ 0.3 s seen on the real arm) and the motors are cut. During calibration it **counts down 5 seconds and then continues by itself from that axis**, up to 3 times; keep away while it counts, and press "E-STOP" or Esc to abort. After a stop halfway, pressing "Auto cal" again continues from where the arm is, without posing it again.

**D. Building tasks**

The panel only controls the arm; what to do comes from a "task". One file is one task, stored in the `tasks` folder.

*With buttons (no programming)*

1. On the "Tasks" tab press "New task" > "Add steps with buttons" and give it a name
2. Fixed positions: move the fingertip to the object with the buttons on the left and press "Pick here"; move to the target and press "Put here". When it runs, the arm first goes 8 cm above the position and then straight down. **Fixed positions do not avoid things in the way**; add a "Move here" step in between to go around them
3. With the camera: press "Find and pick" and choose the colour, where to place it and how many
4. You can also add "Move here", "Wait" and "Go home". ▲▼ changes the order, "Change" edits the numbers, "Run this step" tries one step, and the button on the right sets how often it repeats
5. Press "Run". It asks before moving, and "Stop" stops it at any time. Steps that cannot be reached turn red with the reason

Steps that do not move the arm, such as "Look only", run with the motor off.

*Typing a path program*

Press "New task" > "Path program" and type commands such as `PTP` and `LIN` below. See "Writing path programs" above.

*Importing a program*

Press "Import" and choose a `.py`, `.txt` (a path program from the panel) or `.m` (MATLAB) file. Text printed by the program and errors (with the line number) appear below. A task built with buttons is an ordinary `.py` too: "Code" opens it. Once it contains something the buttons cannot make, it can only be changed with "Code".

A `.py` file needs `run(arm)`. Units are mm and degrees, the same numbers as on the panel:

```python
"""Take the red ones to X380 Y200"""
NAME = "Pick red"

def run(arm):
    for t in arm.find("red"):           # outside camera finds objects
        arm.pick(t, to=(380, 200))      # pick and place, path planned automatically
    arm.home()
```

- **Moving**: `arm.grab` `arm.put` `arm.move` `arm.line` `arm.joints` `arm.home` `arm.close` `arm.open` `arm.table` `arm.speed` `arm.wait`
- **Cameras**: `arm.collect` (picks them all) `arm.see` `arm.find` `arm.check` `arm.pick` `arm.spot`; calculate the coordinates under "Manual pick" first
- **Using another vision program**: `arm.photo()` gives you the picture; turn your pixel result into arm coordinates with `arm.to_table`, then hand it to `arm.pick` with `arm.item`. The grip and the path are planned as usual:

```python
from my_vision import find_block            # your program, in the same folder as the task

def run(arm):
    arm.home()                              # move the arm out of the picture first
    px, py = find_block(arm.photo())        # the picture is RGB
    x, y = arm.to_table(px, py, height=24)
    arm.pick(arm.item(x, y), to=(380, 200))
```

- **MATLAB `.m` files**: must be a function, picture (RGB) in, positions out. Importing one also makes a task `name_m.py`; change the drop position and block height there:

```matlab
function p = find_block(img)        % the file is find_block.m
  m = img(:,:,1) > 150 & img(:,:,2) < 80;
  s = regionprops(m, 'Centroid');
  p = cat(1, s.Centroid);           % [x y], one per row. [x y angle] or the mask itself (p = m) also work
end
```

  Running it needs MATLAB, or the free [Octave](https://octave.org/) if there is none. Starting MATLAB takes ten seconds or more each time. With only `[x y]`, the panel measures the angle and size itself, which needs the empty table picture; without it the object is taken as a 24 mm block that is not turned. The `.m` only looks at the picture, so remove any code that opens a camera or moves the arm
- **Path programs**: `arm.run("HOME")`

Press "Help" on the "Tasks" tab for everything. Joint limits, stopping when an axis cannot follow and the watchdog also protect tasks, and they never go faster than the panel speed. **But a task is a real program: only import files you trust.** Included: `sort_colors.py` sorts by colour, `pick_and_place.py` picks at fixed positions. Tested in simulation only so far

**E. Controlling the arm without the panel**: see `example_pick.py`

```python
from rm501.robot import Robot
with Robot() as r:
    r.override = 0.05           # 5% speed
    r.enable()
    r.move_xyz(0.32, 0, 0.10)   # metres
```

The motors are powered off when the `with` block ends, so move to a safe pose first.

## Troubleshooting

| Message | What to do |
|---|---|
| NiFpga.dll not found | The CompactRIO driver is not installed correctly, or Python is not 64-bit |
| -63192 | Device not found. Check the name in NI MAX is RIO0; change `RESOURCE` in `config.py` |
| -63038 | The driver versions on the PC and cRIO do not match |
| cannot follow the command | Jammed, no motor power, a sensor was hit, or the direction is reversed |
| "Sensor" shown | That axis's limit-switch signal is TRUE and the FPGA cuts the axis. **First find out whether it really is at its limit**; only set `IGNORE_SENSOR` if you are sure |
| Not in position by 1~2° | Gravity. Set that axis's `KI` to 1.0 and increase slowly |

## Safety

- No jump when enabling, acceleration limits, joint limits, stop when an axis cannot follow
- If the program crashes or is closed, a separate watchdog process cuts power within about 0.3 s
- **Not covered: an unplugged network cable, or the PC freezing or losing power.** The FPGA then keeps the last motor output and the arm may keep moving. **Only a physical E-stop can stop it**

## XY table

**On the real machine the arm and table cannot move at the same time for now.** The cRIO holds one FPGA file at a time, and the arm and table are two files.

- To move the table: send the arm home → turn the motor off → press "To table"
- After switching back, the arm has forgotten its position and **must be aligned and zeroed again**
- Turn on Servo On for the table servos first: **S2 is X, S4 is Y**. S3 and S5 reset alarms, **S6 is the table emergency stop** (the drives show `AL E6` while it is pressed)
- **Auto calibration**: press "Auto cal" in the table row. The table touches the limits in all four directions and sets the middle as 0, about 5 minutes. The large "Auto cal" button can calibrate the table first, then switch back and calibrate the arm
- The drives stop the table at the limits by themselves. The FPGA file has no limit signal, so the program detects a limit when the table stops advancing
- After switching back to the arm the table has no drive command and drifts slowly while S2 and S4 are on (X drifted about 1 mm on the real machine), so the position kept by the panel becomes wrong. Turn S2 and S4 off when the table is not in use, and calibrate again if it drifted
- Before a manual "Zero", put the table in the middle, otherwise the allowed range will be wrong
- Units are counts. The measured travel is about 2.81 million (X) and 3.05 million (Y) counts (`XY_TRAVEL` in `config.py`). The allowed range `XY_LIMIT` ends about 2 mm before the limits
- Once the scale is measured with a ruler, enter it as `XY_COUNTS_PER_MM` in `config.py`. Until then an estimate of 26000 is used
- Kp is 0.01. **Do not increase it; parts may break**

To move both together in one path, the XY `test.vi` must be pasted into the arm's `Untitled 2.vi` in LabVIEW 2016 or 2018 and compiled once. Replace `bitfiles/arm.lvbitx` with the new lvbitx; the program detects it and the switch button disappears.

## Cameras

The hand camera is a Basler acA1440-220uc (USB 3.0); the outside camera is an acA640-120gc (network cable). The cameras do not depend on the cRIO and can be used alone.

1. Install Basler **pylon** (includes drivers) and plug the hand camera into a USB 3.0 port
2. Connect the outside camera with a network cable and use pylon IP Configurator to put it on the same subnet as the PC's network card
3. `python -m pip install pypylon numpy`
4. **Close pylon Viewer, MATLAB and LabVIEW**, then run `python 3_camera.py`

On a computer that has LabVIEW, the USB camera may belong to the NI driver, and pylon cannot see it. The program then reads it through NI-IMAQdx by itself: **no driver change needed**, and LabVIEW keeps working. Cameras start with automatic exposure, and get their old settings back when closed

You can view images, adjust exposure, focus and save photos (in `photos`). To grab one image in Python:

```python
import time
from rm501 import camera
cam = camera.start(camera.find()["hand"])    # "hand" on the arm, "out" outside
while cam.frame is None and not cam.error:
    time.sleep(0.05)
image = cam.frame                            # numpy array, height x width x RGB
cam.close()
```

## Lens calibration (ChArUco)

1. Print page 1 of `charuco_A4.pdf`. **Choose "Actual size" or 100%, not "Fit to page"**. The board should be 144 mm wide × 96 mm high; if the width is not 144, enter "measured width ÷ 144 × 100" in the program's "Printed 100 mm ruler measures" box
2. Glue it flat onto glass or acrylic
3. `python -m pip install opencv-python numpy pypylon`, then run `python 4_calibrate.py`. Without a camera, press "No camera, practice"
4. Focus first, lock the lens and close the aperture to F5.6 ~ F8. **Do not touch the focus or aperture rings after calibrating**; if you do, calibrate again
5. Hold the board at different angles; a photo is taken automatically when it is still. Follow the on-screen hints and press "Calculate" after about 15 photos
6. A mean error below 0.5 px is very good, below 1 is usable. Results are saved in `calib`

This step finds the lens's own focal length and distortion. Do it once for each camera. For the camera's position relative to the arm, see the next section.

## Coordinate conversion and picking ("Cameras" and "Tasks" tabs in the panel)

Turns points in the picture into arm X, Y, Z. The outside camera (eye-to-hand) finds objects; the arm camera (eye-in-hand) moves in and measures again. **Tested in simulation only, not on the real machine yet.** Simulation starts with practice pictures drawn by the computer, so no cameras are needed.

**Seeing the real cameras**: press "Connect cameras" on the "Cameras" tab. This works in simulation too, with the motors off. The arm is simulated then, so the program does not know where the real arm is: you can only watch and find objects with the outside camera. To calculate coordinates or measure with the arm camera, press "Connect" to connect the real arm first

**The "Cameras" tab** is only for the lens calibration: press "Connect cameras" to see the pictures and "Lens cal" if a lens is not calibrated yet; both cameras need it. "Install packages" appears only when the PC is missing the image packages

**"Manual pick" on the "Tasks" tab** ("Run" at the bottom does the same as "Pick it up"):

1. **Prepare**: zero or auto-calibrate the arm first
2. **Coords**: a camera only knows where something is in the picture; the coordinates turn that into the arm's X and Y in mm. Lay the board flat on the table, 35 ~ 48 cm in front of the arm and in view of the outside camera, then do not move it. Press "Auto shoot"; the arm takes photos from 14 poses. Then press "Calculate". You can also move the arm yourself and press "Shoot here" at each pose, at least 8 photos. No need to repeat it unless a camera was moved

3. **Find**: enter the object height, press "Empty table", put the objects down, press "Find objects". Click the left picture to choose another object. Partly visible objects do not count. If the object moves, press "Track", wait until it stops, then press "Stop tracking"
4. **Confirm**: press "Check with arm cam". The arm camera moves over, measures again and shows the difference between the two cameras in mm. The blue boxes in the picture show where the two fingers go; "Next grip" switches to another way. 
5. **Pick**: once an object is found, the program works out the whole path: from where the arm is now to just in front of the object, straight in, grip, straight back. If going directly would hit the table or something nearby, it lifts first. The path is the blue line in "3D View". Press "Pick it up" to run it (it asks before moving); "Move near" only goes to the front of the object, "Add to program" writes the whole path into the selected path program, or a new one if none is selected. **The program cannot see or avoid things outside the camera picture; look before it moves**

Set where objects go under "Drop spots". For a colour without a drop spot the arm stays there holding the object: move it to where it should go and press "FALSE open" before picking the next one

**Drop spots**: one place for each colour. Press "Drop spots" to open the window. There are three ways to set them:

- **ArUco tags**: press "Print tags" to print `aruco_tags_A4.pdf`, cut the tags out and stick them flat where the objects should go. 1 red, 2 blue, 3 green, 4 yellow, 5 orange, 6 purple, 7 pink, 8 black, 9 grey, 10 white; change this in `TAGS` in `config.py`. Press "Find tags" and the arm camera sweeps the table 30 to 50 cm from the base (A1 from -50 to 50 degrees, see `TAG_SWEEP`) and stops above each tag to measure it. Or move the camera above a tag yourself and press "Read tags in view"
- **Numbers**: enter X and Y (mm) and press "Save". X is in front of the arm, Y is sideways, positive to the left when you stand behind the arm
- **Arm position**: move the fingertips to the place and press "Use arm position" for that colour

Then "Pick it up" picks the object, carries it over, places it and backs off. A second object of the same colour goes next to the first, about 6 cm apart, so leave room beside the tag. After taking the objects away press "Cleared" so the next one starts on the tag again. The place must be as high as the table the object was picked from. **Drop spots 42 to 44 cm from the base work best**: blocks 36 to 48 cm away can all be placed there. The arm has only 5 axes and must pick and place with the same gripper angle, so it cannot place if the two distances differ too much; the program says so. Stick the tags on before pressing "Empty table". The result is stored in `calib/places.json`

**Choosing what to pick**: every object in the picture has a number, and the list shows its colour, position and size. Press "Colour" to choose which colour to pick. With red chosen it takes the largest red object; if there is none it says so and does not take another colour. You can also click an object in the left picture. The program does not know what an object is, only its colour, size and position. Red, orange, yellow, green and blue work best; white and purple are easily changed by the lighting

**Grip pose**: the program tries many directions and positions, scores each one and takes the best. The score looks at five things: how flat the fingers touch, how close the grip is to the centre of mass, whether both fingers are at the same height, how much it comes from above, and how far A5 has to turn. Grips that would hit the table or something nearby are left out, and if nothing works it says why. The idea comes from [AnyGrasp](https://doi.org/10.1109/TRO.2023.3281153), which needs a depth camera and a graphics card; this version uses the object's outline and height instead. The gripper size is `GRIPPER` in `config.py`. **It is an estimate; measure it and change it**

**Frame rate**: normally 10 photos per second, 30 while tracking. Press "30 fps" to switch between 10 / 15 / 30 / 60; the actual rate and delay are shown next to it. In dim light the exposure is long, so the rate drops. The arm is slow, so tracking only follows the position; it does not grip moving objects

- The result is saved in `calib/handeye.json`. If a camera, the outside stand or the table has moved, take new board photos
- Focus the arm camera at 30 ~ 40 cm and use the same focus for the lens calibration. Auto shoot rolls the gripper 90° both ways, so the camera cable must be long enough
- If the board has a thickness (for example glued on acrylic), subtract it from the object height
- If the arm angles vary by 0.1°, coordinates are off by about 1 ~ 3 mm (from simulation)
- **With a 25 mm lens 67 cm above the table, the outside camera sees only about 10 x 7 cm.** To see the whole table, use a shorter lens; 6 mm sees about 40 x 30 cm. Change `CAMERAS` in `config.py` too

## Tests

```
python tests/test_all.py
```
