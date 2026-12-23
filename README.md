# A Simple Robot Simulator

[English](#english) | [中文](#中文)

---

## English

A desktop robot simulator that uses [MuJoCo](https://github.com/google-deepmind/mujoco) for physics, [Dear PyGui](https://github.com/hoffstadt/DearPyGui) for the interface, and [mink](https://github.com/kevinzakka/mink) for end-effector inverse kinematics (IK).

### Features

- Load MuJoCo robot models (MJCF `.xml` or `.urdf`) from a file dialog or the command line. macOS and Ubuntu also support dropping files onto the window when the drop hint is visible.
- Run, pause and reset the simulation, which advances at real-time speed.
- **Joint mode:** one slider and one text box per joint, created automatically from the model. Angles can be shown in radians or degrees.
- **IK mode:** move the end-effector to a target position and orientation, and the joint angles are solved automatically.
- **Drag in the 3D view:** click a robot link and drag it; IK moves the rest of the robot.
- **Record and play:** save poses as waypoints (end-effector pose + joint positions) and play the whole motion back.
- **End-effector trail:** show the path the end-effector has moved along, from any kind of control.
- Includes a sample arm (`model/simple_arm.xml`) and the [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) robot collection as a git submodule.

### Requirements

Install Git and [uv](https://docs.astral.sh/uv/getting-started/installation/). Open a new terminal after installing uv. The simulator needs a graphical desktop and an OpenGL driver.

| Desktop target | Install uv | Graphics |
| --- | --- | --- |
| Windows x64 | `winget install --id=astral-sh.uv -e` | Use native PowerShell with an up-to-date graphics driver. |
| Ubuntu x86-64 | `curl -LsSf https://astral.sh/uv/install.sh \| sh` | Use X11 or XWayland on a Wayland desktop. |
| macOS 13+ on Apple Silicon | `brew install uv` | Use a native arm64 terminal. The locked packages do not include Intel Mac builds. |

If Windows reports a missing `MSVCP140` or `VCRUNTIME140` DLL, install the [Microsoft Visual C++ v14 Redistributable for x64](https://learn.microsoft.com/en-us/cpp/windows/latest-supported-vc-redist).

On a minimal Ubuntu installation, install the X11 and OpenGL libraries if missing.

```bash
sudo apt-get update
sudo apt-get install libgl1 libgl1-mesa-dri libglx-mesa0 libx11-6 libxrandr2 libxinerama1 libxcursor1 libxi6
```

### Installation

Use the same commands in PowerShell, Bash or Zsh. Each machine creates its own `.venv` with Python 3.13 from `.python-version` and the dependencies in `uv.lock`. Keep `.venv` local to each machine.

```sh
git clone https://github.com/TsungYuanChen/A_simple_robot_simulator.git
cd A_simple_robot_simulator
uv sync --locked
```

The sample arm is included. For more robots, download the optional Menagerie collection (about 2.7 GB) with `git submodule update --init`.

### Running

```bash
uv run --locked src/core.py model/simple_arm.xml
```

Run `uv run --locked src/core.py` to choose a file with **Load Model** on any platform. On Windows, use this button or a command-line path to load files. For Menagerie robots, open `scene.xml` to include the floor and lights.

```bash
uv run --locked src/core.py model/mujoco_menagerie/franka_emika_panda/scene.xml
uv run --locked src/core.py model/mujoco_menagerie/universal_robots_ur5e/scene.xml
```

### Check the environment

Run `uv run --locked tools/check_env.py --gui` to check physics and IK, open a window, render the sample arm twice and exit. Omit `--gui` to check the installation without a display. [GitHub Actions](.github/workflows/simulator.yml) runs the simulation checks on all three systems and tests the GUI on Ubuntu with Xvfb.

### Controls

**Buttons**

| Button | Action |
| --- | --- |
| Load Model | Open a model file |
| Run / Pause | Start or stop the physics |
| Reset | Return the robot to its starting pose |
| Exit | Close the app |
| Mode: Joint / Mode: IK | Switch between joint control and end-effector IK |
| Unit: rad / Unit: deg | Show angles in radians or degrees |
| Trail: Off / Trail: On | Show or hide the end-effector trail |
| Clear trail | Erase the trail |

**Joint mode:** drag a joint's slider, or type a value in its text box and press Enter. Hinge joints use radians or degrees, and slide joints use metres.

**IK mode**

- Choose the end-effector frame from the drop-down list. A sensible default is picked automatically.
- Move the target with the X / Y / Z (metres) and Roll / Pitch / Yaw sliders or text boxes.
- **Track orientation** makes the end-effector follow the target orientation too. It is on by default for arms with 6 or more joints.
- **Target = current EE** moves the target back to where the end-effector is now.
- The panel shows the IK error. "out of reach?" means the target cannot be reached.
- The joint sliders are read-only in IK mode and show the solved joint angles.
- The pink sphere in the 3D view is the target; the red, green and blue lines show its orientation.

**End-effector trail:** with **Trail: On**, an orange line shows where the end-effector has moved, whether you drag it, use the sliders or IK, or play a recording. Older parts fade. The trail follows the end-effector's actual position in the simulation, keeps the last 1000 points, and is cleared when you change the end-effector or load another model.

**Record tab (record and play back motions)**

The left panel has two tabs: **Control** (joint and IK control) and **Record**.

- Pose the robot (with sliders, IK, or by dragging it in the 3D view), then press **Rec** to save a waypoint. Each waypoint stores the joint positions and the end-effector pose they give.
- Waypoints are listed in a table: number, end-effector X / Y / Z and Roll / Pitch / Yaw, then each joint. The table scrolls sideways when there are many joints.
- **Play** moves the robot from its current pose through every waypoint in order. While playing, the button becomes **Stop** and the table highlights the waypoint being moved to.
- **Time per move (s)** sets how long each move takes. **Loop** repeats the motion until you press Stop.
- Click a row to select it, then press **Delete** to remove it. **Clear** removes all waypoints.
- Recordings are kept in memory only. They are cleared when you load another model or close the app.

**Mouse in the 3D view**

| Action | Result |
| --- | --- |
| Left drag on the robot | Move that part of the robot with IK (switches to IK mode) |
| Shift + left drag on the robot | Move in the horizontal plane only |
| Right drag on the robot | Rotate the end-effector (arms with 6+ joints) |
| Left drag on the background | Rotate the camera |
| Right drag on the background | Pan the camera |
| Mouse wheel | Zoom |

Clicking the hand or the wrist grabs the end-effector. Clicking a link further up (for example the forearm) grabs that link.

### Project structure

```
src/
  core.py           Entry point: physics loop, rendering, connects the modules
  gui.py            Dear PyGui interface (no MuJoCo code)
  model_loader.py   Loads models and lists the controllable joints
  ik_controller.py  End-effector IK with mink
  recorder.py       Waypoint recording and playback
  native_viewport.py  Linux OpenGL context switching and desktop file drops
model/
  simple_arm.xml    Sample 3-joint arm
  mujoco_menagerie/ MuJoCo Menagerie robots (git submodule)
tools/check_env.py  Simulation and optional desktop checks
```

### Known limitations

- Joints driven by position actuators stop slightly short of their target under gravity, so the end-effector can be a few millimetres off while the simulation runs.
- Floating-base robots such as humanoids and quadrupeds have no balance controller and fall over when the simulation runs.
- Free and ball joints rotate in more than one direction, so they get no slider and are not moved by the IK.

### Acknowledgements

- [MuJoCo](https://github.com/google-deepmind/mujoco) by Google DeepMind
- [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie). Each robot model has its own license in its folder.
- [mink](https://github.com/kevinzakka/mink) by Kevin Zakka
- [Dear PyGui](https://github.com/hoffstadt/DearPyGui)

---

## 中文

這是一個桌面版的機器人模擬器：物理引擎用 [MuJoCo](https://github.com/google-deepmind/mujoco)，介面用 [Dear PyGui](https://github.com/hoffstadt/DearPyGui)，末端逆運動學（IK）用 [mink](https://github.com/kevinzakka/mink)。

### 功能

- 從檔案對話框或命令列載入 MuJoCo 機器人模型（MJCF `.xml` 或 `.urdf`）。macOS 和 Ubuntu 若有顯示拖放提示，也可以把檔案拖進視窗。
- 可以執行、暫停和重置模擬，模擬速度與真實時間同步。
- **Joint mode（關節模式）**：依照模型自動為每個關節產生一個滑桿和一個文字框，角度可以用弧度或角度顯示。
- **IK mode（IK 模式）**：指定末端的目標位置和姿態，關節角度會自動求解。
- **在 3D 畫面拖曳**：點住機器人的某個部位拖動，其他部分由 IK 自動跟著動。
- **記錄與回放**：把姿態存成 waypoint（末端位姿＋關節角度），再回放整組動作。
- **末端軌跡**：顯示末端走過的路徑，任何操作方式都會記錄。
- 內附範例手臂（`model/simple_arm.xml`），並以 git submodule 形式收錄 [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) 機器人模型庫。

### 系統需求

先安裝 Git 和 [uv](https://docs.astral.sh/uv/getting-started/installation/)，再重新開啟終端機。模擬器需要圖形桌面和支援 OpenGL 的顯示驅動程式。

| 目標平台 | 安裝 uv | 執行環境 |
| --- | --- | --- |
| Windows x64 | `winget install --id=astral-sh.uv -e` | 使用 Windows 原生 PowerShell，並更新顯示卡驅動程式。 |
| Ubuntu x86-64 | `curl -LsSf https://astral.sh/uv/install.sh \| sh` | 使用 X11 桌面，或在 Wayland 桌面啟用 XWayland。 |
| macOS 13 以上，Apple Silicon | `brew install uv` | 使用原生 arm64 終端機。目前鎖定的套件缺少 Intel Mac 版本。 |

如果 Windows 顯示缺少 `MSVCP140` 或 `VCRUNTIME140` 相關 DLL，請安裝 [Microsoft Visual C++ v14 可轉散發套件（x64）](https://learn.microsoft.com/zh-tw/cpp/windows/latest-supported-vc-redist)。

如果使用精簡版 Ubuntu，缺少 X11 或 OpenGL 函式庫時可以執行以下指令。

```bash
sudo apt-get update
sudo apt-get install libgl1 libgl1-mesa-dri libglx-mesa0 libx11-6 libxrandr2 libxinerama1 libxcursor1 libxi6
```

### 安裝

PowerShell、Bash 和 Zsh 都可以用同一組指令。uv 會依照 `.python-version` 使用 Python 3.13，並依照 `uv.lock` 安裝套件。每台電腦各自建立 `.venv`，請勿跨系統複製這個資料夾。

```sh
git clone https://github.com/TsungYuanChen/A_simple_robot_simulator.git
cd A_simple_robot_simulator
uv sync --locked
```

專案已包含範例手臂。需要其他機器人時，再執行 `git submodule update --init` 下載 Menagerie 模型庫（約 2.7 GB）。

### 執行

```bash
uv run --locked src/core.py model/simple_arm.xml
```

三個平台都可以執行 `uv run --locked src/core.py`，再按 **Load Model** 選擇模型。Windows 請使用這個按鈕或從命令列指定檔案路徑。載入 Menagerie 的機器人時，開啟 `scene.xml` 就能一併載入地板和燈光。

```bash
uv run --locked src/core.py model/mujoco_menagerie/franka_emika_panda/scene.xml
uv run --locked src/core.py model/mujoco_menagerie/universal_robots_ur5e/scene.xml
```

### 檢查環境

執行 `uv run --locked tools/check_env.py --gui` 會檢查物理模擬和逆運動學，接著開啟視窗、載入並繪製範例手臂兩次，然後自動關閉。沒有圖形桌面時可省略 `--gui`。[GitHub Actions](.github/workflows/simulator.yml) 會在三個平台執行模擬檢查，並在 Ubuntu 透過 Xvfb 測試視窗顯示。

### 操作說明

**按鈕**

| 按鈕 | 功能 |
| --- | --- |
| Load Model | 開啟模型檔案 |
| Run / Pause | 開始或停止物理模擬 |
| Reset | 讓機器人回到初始姿態 |
| Exit | 關閉程式 |
| Mode: Joint / Mode: IK | 切換關節控制和末端 IK 控制 |
| Unit: rad / Unit: deg | 角度用弧度或角度顯示 |
| Trail: Off / Trail: On | 顯示或隱藏末端軌跡 |
| Clear trail | 清除軌跡 |

**關節模式**：拖動關節的滑桿，或在文字框輸入數值後按 Enter。旋轉關節用弧度或角度，滑動關節用公尺。

**IK 模式**

- 從下拉選單選擇末端 frame，程式會先自動選一個合適的。
- 用 X / Y / Z（公尺）和 Roll / Pitch / Yaw 的滑桿或文字框移動目標。
- 勾選 **Track orientation** 時，末端也會追蹤目標姿態。6 軸以上的手臂預設勾選。
- **Target = current EE**：把目標移回末端目前的位置。
- 面板會顯示 IK 誤差；出現「out of reach?」表示目標搆不到。
- IK 模式下關節滑桿是唯讀的，只顯示解出來的關節角度。
- 3D 畫面中的粉紅球是目標點，紅、綠、藍線是目標姿態。

**末端軌跡**：開啟 **Trail: On** 後，畫面會用橙色線畫出末端走過的路徑。不論是拖曳、滑桿、IK 輸入或回放記錄，都會畫出來，越舊的部分越淡。軌跡記錄的是末端在模擬中的實際位置，最多保留最近 1000 點，換末端 frame 或載入其他模型時會清除。

**Record 分頁（記錄與回放動作）**

左側面板有兩個分頁：**Control**（關節和 IK 控制）和 **Record**。

- 先擺好機器人的姿態（用滑桿、IK，或直接在 3D 畫面拖動），再按 **Rec** 存成一個 waypoint。每個 waypoint 會記錄關節角度，以及這組角度對應的末端位姿。
- 記錄的位置會以表格列出：編號、末端 X / Y / Z 和 Roll / Pitch / Yaw，後面是每個關節的角度。關節多時表格可以左右捲動。
- **Play** 會讓機器人從目前的姿態出發，依序移動到每個 waypoint。播放時按鈕會變成 **Stop**，表格會標示正在移向的 waypoint。
- **Time per move (s)** 設定每段移動的時間；勾選 **Loop** 會一直循環播放，直到按 Stop。
- 點表格的某一列選取它，再按 **Delete** 刪除；**Clear** 會刪除全部 waypoint。
- 記錄只存在記憶體中，載入其他模型或關閉程式後就會清除。

**3D 畫面滑鼠操作**

| 操作 | 效果 |
| --- | --- |
| 在機器人上左鍵拖曳 | 用 IK 移動機器人的該部位（會自動切到 IK 模式） |
| 按住 Shift 在機器人上左鍵拖曳 | 只在水平面上移動 |
| 在機器人上右鍵拖曳 | 旋轉末端姿態（6 軸以上的手臂） |
| 在空白處左鍵拖曳 | 旋轉相機 |
| 在空白處右鍵拖曳 | 平移相機 |
| 滑鼠滾輪 | 縮放 |

點到手或手腕會抓住末端；點到更上游的部位（例如前臂），抓的就是那一節。

### 專案結構

```
src/
  core.py           程式進入點：物理迴圈、畫面渲染、串接各模組
  gui.py            Dear PyGui 介面（不含 MuJoCo 程式碼）
  model_loader.py   載入模型並列出可控制的關節
  ik_controller.py  使用 mink 的末端 IK
  recorder.py       waypoint 的記錄與回放
  native_viewport.py  Linux OpenGL 繪圖環境切換與檔案拖放
model/
  simple_arm.xml    3 關節範例手臂
  mujoco_menagerie/ MuJoCo Menagerie 機器人模型（git submodule）
tools/check_env.py  模擬與視窗環境檢查
```

### 已知限制

- 由位置伺服馬達驅動的關節，在重力下會停在離目標差一點的位置，所以模擬執行時末端可能偏差幾公釐。
- 人形、四足這類浮動底座的機器人沒有平衡控制，模擬開始後會倒下。
- Free joint 和 ball joint 會往多個方向轉動，所以沒有滑桿，IK 也不會移動它們。

### 致謝

- [MuJoCo](https://github.com/google-deepmind/mujoco)，Google DeepMind
- [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)，每個機器人模型的授權條款在各自的資料夾中
- [mink](https://github.com/kevinzakka/mink)，Kevin Zakka
- [Dear PyGui](https://github.com/hoffstadt/DearPyGui)
