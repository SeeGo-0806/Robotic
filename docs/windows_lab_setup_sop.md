# Windows 机械臂实验室软件与环境部署 SOP（脱离上位机 Python 开发手册）

> **适用对象**：实验室所有使用 **Synria 双臂（Alicia-D 示教臂 + Alicia-M 操作臂）** 及 **Intel RealSense D405** 进行数据采集、模型训练与真机部署的 Windows（64 位）电脑。  
> **目标**：从一台全新 Windows 电脑出发，**15 分钟内完成全套 Python 开发环境部署**，此后直接通过 Python SDK 与命令行完成状态读取、自检、相机取流、真机控制与主从遥操作，无需依赖 Synria Desk 图形上位机。

---

## 一、实验室标准硬件规格参考

| 设备角色 | 型号 / 规格 | 固件 / 硬件版本 | 关键参数与 SDK 对应关系 |
| :--- | :--- | :--- | :--- |
| **示教臂（Leader）** | Alicia-D 示教臂 [强力版] | 固件 `6.1.2` / 硬件 `1.1.0` | 序列号 `ADLX` 开头，`alicia_d_sdk` 自动识别为 `leader`；常见串口 `COM7` |
| **操作臂（Follower）** | Alicia-M 操作臂（标准版夹爪） | 固件 `1.0.8` / 硬件 `1.0.2` | 硬件 `1.0.2`（`>=102`）对应 URDF **`v1_2`**；默认控制模式 **`MIT`**；常见串口 `COM8` / `COM9` |
| **深度相机** | Intel RealSense D405 | 固件 `5.17.0.10` | Python 库 `pyrealsense2` + `opencv-python` |
| **串口驱动** | WCH CH341 / CH343 | — | 识别为 `USB-Enhanced-SERIAL CH343 (COMx)` |

---

## 二、Windows 部署前必须遵守的 4 条铁律

1. **纯英文、无空格路径原则**：即使 Windows 用户名含中文（如 `C:\Users\张梦茹`），**Miniconda、代码仓库与数据集也绝不能放在中文路径下**，统一使用 `C:\AGY\Miniconda3` 和 `C:\Robotic\`，避免 Python / PyTorch / C++ 运动学库报错。
2. **设备独占原则**：
   - 运行任何 Python 机械臂脚本前，必须**彻底关闭 `Synria Desk`**（否则串口被占）。
   - 运行任何 Python 相机脚本前，必须**关闭 `RealSense Viewer`**（否则报 `Device or resource busy`）。
3. **24V 电源自查原则**：CH343 串口芯片由电脑 USB 5V 供电。**即使操作臂没开 24V 电源，Windows 也会显示 COM 口**，但连接时会报 `No Alicia-M firmware version response received`。
4. **安全与模式原则**：操作臂默认处于 **`MIT` 模式**；若运行需要 `PV` 模式的脚本，切换模式瞬间机械臂会短暂失能，**务必先清场并用手托住机械臂**再确认切换。

---

## 三、第一步：安装 4 个基础软件（每台新电脑仅需一次）

### 1. 串口驱动（CH341 / CH343）
- 安装沁恒 WCH CH341 / CH343 驱动后，插上机械臂 USB，在「设备管理器 → 端口 (COM 和 LPT)」应能看到 `USB-Enhanced-SERIAL CH343 (COMx)`。

### 2. Git 与 GitHub Desktop
- **Git for Windows**：用于拉取官方 SDK 与版本管理（或通过 `winget install --id Git.Git -e` 安装）。
- **GitHub Desktop**：用于实验室成员可视化一键 `Commit` / `Push` / `Pull`，无需手敲凭证配置。

### 3. Miniconda3（必须安装到纯英文路径）
> 不要用默认路径（默认会装到 `C:\Users\<中文名>\miniconda3`）。在 PowerShell 中直接执行以下静默安装命令，无需管理员权限即可装到纯英文路径 `C:\AGY\Miniconda3`：

```powershell
# 1. 下载官方 Miniconda3 (Windows x64)
New-Item -ItemType Directory -Force -Path 'C:\AGY\installers' | Out-Null
Invoke-WebRequest -Uri 'https://repo.anaconda.com/miniconda/Miniconda3-latest-Windows-x86_64.exe' `
  -OutFile 'C:\AGY\installers\Miniconda3-latest-Windows-x86_64.exe'

# 2. 静默安装到纯英文路径 C:\AGY\Miniconda3
cmd /c "C:\AGY\installers\Miniconda3-latest-Windows-x86_64.exe /InstallationType=JustMe /RegisterPython=0 /AddToPath=1 /S /D=C:\AGY\Miniconda3"

# 3. 初始化 PowerShell / CMD 并放行本地脚本执行策略（否则 conda activate 会报错）
Set-ExecutionPolicy -Scope CurrentUser -ExecutionPolicy RemoteSigned -Force
C:\AGY\Miniconda3\Scripts\conda.exe init powershell
C:\AGY\Miniconda3\Scripts\conda.exe init cmd.exe
```

安装完成后**重新打开一个 PowerShell 窗口**，确认 `conda --version` 正常输出即可。

### 4. VS Code
```powershell
winget install --id Microsoft.VisualStudioCode -e --scope user --accept-package-agreements --accept-source-agreements --silent
```

*(安装完毕后可清理 `C:\AGY\installers\` 与「下载」目录中的 `.exe` 安装包节省空间。)*

---

## 四、第二步：搭建 Python 3.11 环境与双臂 SDK

统一在 `C:\Robotic\sdk\` 下管理官方 SDK 源码（已在 `C:\Robotic\.gitignore` 中忽略 `sdk/`，不会污染实验室主仓库）。

```powershell
# 1. 接受新版 Conda 频道协议并创建 Python 3.11 环境 msdk
conda tos accept --override-channels --channel https://repo.anaconda.com/pkgs/main
conda tos accept --override-channels --channel https://repo.anaconda.com/pkgs/r
conda tos accept --override-channels --channel https://repo.anaconda.com/pkgs/msys2
conda create -n msdk python=3.11 -y

# 2. 激活环境
conda activate msdk

# 3. 克隆双臂官方 SDK（如果 GitHub 较慢，可把 github.com 换成 gitee.com）
New-Item -ItemType Directory -Force -Path 'C:\Robotic\sdk' | Out-Null
git clone https://github.com/Synria-Robotics/Alicia-D-SDK.git C:\Robotic\sdk\Alicia-D-SDK
git clone https://github.com/Synria-Robotics/Alicia-M-SDK.git C:\Robotic\sdk\Alicia-M-SDK

# 4. 一次性以可编辑模式安装双臂 SDK（含规划/可视化/遥操作依赖）+ D405 相机视觉库
pip install --upgrade pip setuptools wheel
pip install -e C:\Robotic\sdk\Alicia-D-SDK -e "C:\Robotic\sdk\Alicia-M-SDK[all]" pyrealsense2 opencv-python
```

> **国内网络加速提示**：若 `pip` 下载慢，可在上述 `pip install` 末尾加上 `-i https://pypi.tuna.tsinghua.edu.cn/simple`。

### 安装验收（一行命令）
```powershell
python -c "import alicia_d_sdk, alicia_m_sdk, robocore, synriard, pyrealsense2, cv2; print('ALL OK')"
```
看到输出 `ALL OK` 即表示全套环境部署成功。

---

## 五、第三步：日常开机操作 SOP（替代官方上位机）

以后实验室成员开机做实验，只需按以下顺序操作，**全程无需打开 Synria Desk**。

### 5.1 开机准备：释放串口 + 确认当前 COM 口

```powershell
# 1. 激活环境
conda activate msdk

# 2. 确保 Synria Desk 与 RealSense Viewer 未占用设备
Get-Process | Where-Object { $_.Name -match 'Synria|synria|RealSense' } | Stop-Process -Force -ErrorAction SilentlyContinue

# 3. 查看当前在线的串口号与 RealSense 相机（插拔 USB 后 COM 号可能会变）
Get-CimInstance Win32_PnPEntity | Where-Object { $_.Name -match 'COM\d+|RealSense' } | Select-Object Name, Status
```

---

### 5.2 安全只读检查（机械臂不会动，每次实验前建议先跑一遍）

#### ① 示教臂（Alicia-D，假设为 `COM7`）
```powershell
cd C:\Robotic\sdk\Alicia-D-SDK

# 读序列号、硬件/固件版本、夹爪类型
python examples/00_demo_read_version.py --port COM7

# 单次读取 6 关节角度、夹爪值、按钮状态与舵机温度
python examples/03_demo_read_state.py --port COM7 --single

# 正向运动学（Leader 示教臂模型）
python examples/06_demo_forward_kinematics.py --port COM7 --variant leader
```

#### ② 操作臂（Alicia-M，假设为 `COM8` 或 `COM9`，运行前确认 24V 电源已开）
```powershell
cd C:\Robotic\sdk\Alicia-M-SDK

# 读序列号、硬件/固件版本
python examples/00_demo_read_version.py --port COM8

# 设备自检（固件 >= 1.0.6 支持）
python examples/01_demo_diagnostic.py --port COM8

# 查看当前控制模式（PV/MIT）与锁定/报错状态
python examples/02_demo_read_status.py --port COM8

# 实时读取关节角、夹爪、速度、力矩与线圈温度（按 Ctrl+C 退出）
python examples/03_demo_read_states.py --port COM8 --extend

# 正向运动学
python examples/11_demo_forward_kinematics.py --port COM8
```

#### ③ Intel RealSense D405 相机快速取流测试
```powershell
python -c "import pyrealsense2 as rs; p=rs.pipeline(); c=rs.config(); c.enable_stream(rs.stream.depth,640,480,rs.format.z16,30); c.enable_stream(rs.stream.color,640,480,rs.format.bgr8,30); p.start(c); f=p.wait_for_frames(); d=f.get_depth_frame(); print('D405 OK, center depth =', round(d.get_distance(320,240),3), 'm'); p.stop()"
```

---

### 5.3 清场后的真机运动与双臂主从遥操作

> **执行前必做**：清理机械臂工作半径内所有杂物；确认急停/电源开关触手可及。

```powershell
cd C:\Robotic\sdk\Alicia-M-SDK

# 1. 夹爪开合测试（MIT / PV 模式均可运行，6 个关节保持不动）
python examples/06_demo_move_gripper.py --port COM8

# 2. MIT 模式低速关节测试（推荐：直接适配当前 MIT 固件，无需切换模式）
python examples/09_demo_move_joint_mit.py --port COM8 --speed 15

# 3. PV 模式低速关节测试（注意：从 MIT 切到 PV 瞬间机械臂会短暂失能，请先用手扶住！）
python examples/07_demo_move_joint.py --port COM8 --speed 15

# 4. 双臂主从遥操作：示教臂 (Alicia-D, COM7) → 操作臂 (Alicia-M, COM8)
#    关键：实验室操作臂硬件为 1.0.2，必须指定 --follower-version v1_2
python examples/14_demo_teleop_mapped.py --leader-port COM7 --follower-port COM8 --follower-version v1_2 --mode mit
```

---

## 六、实验室目录与 Git 协作规范

实验室项目统一存放在 `C:\Robotic\`，结构如下：

```text
C:\Robotic\
├── 01_data_collection/    # configs/ scripts/ 进 Git；raw/ processed/ 大数据自动忽略
├── 02_model_training/     # configs/ scripts/ 进 Git；checkpoints/ logs/ 权重自动忽略
├── 03_inference_deploy/   # configs/ scripts/ 进 Git；models/ 权重自动忽略
├── hardware/              # calibration/ urdf/ manuals/ 进 Git
├── docs/                  # 本 SOP、实验记录表 experiment_log.md、命令速查（进 Git）
└── sdk/                   # 官方 SDK 源码（已在 .gitignore 中忽略，不提交到主仓库）
```

**日常同步三步（GitHub Desktop）**：
1. 每次修改脚本、配置或更新 `docs/experiment_log.md` 后，打开 **GitHub Desktop**。
2. 左侧核对改动（确认没有误夹 `.hdf5` / `.mp4` / `.pt` 等大文件），填写简短说明后点 **`Commit to main`**。
3. 点击顶部 **`Push origin`** 同步到云端（换电脑或队友更新时点 **`Pull origin`**）。

---

## 七、常见报错速查表（Troubleshooting）

| 报错现象 | 根本原因 | 解决方法 |
| :--- | :--- | :--- |
| `profile.ps1 cannot be loaded because running scripts is disabled` | Windows PowerShell 默认禁止执行本地脚本 | 执行 `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned -Force` 后重开终端 |
| `CondaToSNonInteractiveError` | 新版 Conda 需首次确认 Anaconda 频道协议 | 运行第四节开头的 3 条 `conda tos accept` 命令 |
| `Path C:\Miniconda3 is not writable` | 普通用户无权直接在 `C:\` 根目录新建安装目录 | 改装到用户可写的纯英文目录 `C:\AGY\Miniconda3` |
| `No Alicia-M firmware version response received` | ① 操作臂 24V 电源未开；② COM 口号选错；③ Synria Desk 未关闭 | 检查操作臂电源指示灯；关闭 Synria Desk；用 5.1 节命令核对实际 COM 口 |
| `RuntimeError: Device or resource busy`（RealSense） | 桌面 `RealSense.Viewer.exe` 正在占用相机 | 关闭 `RealSense.Viewer` 后重试 |
| 遥操作关节限位或末端姿态偏差 | `14_demo_teleop_mapped.py` 默认 `--follower-version v1_1` | 本机操作臂硬件版本为 `1.0.2`，务必显式传 `--follower-version v1_2` |
