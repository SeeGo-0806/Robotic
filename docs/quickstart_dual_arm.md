# 双臂（Alicia-D 示教臂 + Alicia-M 操作臂）与 RealSense D405 快速上手指南

本指南结合本机实际硬件规格整理，所有路径均采用纯英文无空格路径。

## 1. 本机环境与硬件规格

| 项目 | 规格 / 路径 |
| :--- | :--- |
| **Miniconda3** | `C:\AGY\Miniconda3` |
| **Conda 虚拟环境** | `msdk`（Python 3.11） |
| **Alicia-D SDK（示教臂）** | `C:\Robotic\sdk\Alicia-D-SDK`（`alicia_d_sdk`） |
| **Alicia-M SDK（操作臂）** | `C:\Robotic\sdk\Alicia-M-SDK`（`alicia_m_sdk`） |
| **示教臂（Leader）** | 示教臂 [强力版]，序列号 `ADLX-261027-9J388F`，固件 `6.1.2`，硬件 `1.1.0`，常见串口 `COM7` |
| **操作臂（Follower）** | 操作臂，序列号 `AMFS-261019-48W6ML`，固件 `1.0.8`，硬件 `1.0.2`（对应 URDF `v1_2`），标准版夹爪，`MIT` 模式，常见串口 `COM8` / `COM9` |
| **深度相机** | Intel RealSense D405（Python 库：`pyrealsense2` + `opencv-python`） |

> [!IMPORTANT]
> **运行任何 Python SDK 脚本前，务必先关闭 Synria Desk**，否则串口会被上位机占用导致连接失败。  
> Windows 每次重新插拔 USB 串口后，COM 口号可能会在 `COM7`/`COM8`/`COM9` 间变动，可用以下命令确认：
> ```powershell
> Get-CimInstance Win32_PnPEntity | Where-Object { $_.Name -match 'COM\d+' } | Select-Object Name
> ```

---

## 2. 激活环境

在 PowerShell 或 VS Code 终端中执行：

```powershell
conda activate msdk
```

---

## 3. 安全只读测试（随时可跑，机械臂不会移动）

### 3.1 示教臂（Alicia-D，`COM7`）

```powershell
cd C:\Robotic\sdk\Alicia-D-SDK

# 1. 读取固件版本与序列号
python examples/00_demo_read_version.py --port COM7

# 2. 单次读取当前关节角与位姿
python examples/03_demo_read_state.py --port COM7 --single

# 3. 正向运动学（Leader 变体）
python examples/06_demo_forward_kinematics.py --port COM7 --variant leader
```

### 3.2 操作臂（Alicia-M，`COM8` 或 `COM9`，以实际端口为准）

```powershell
cd C:\Robotic\sdk\Alicia-M-SDK

# 1. 读取固件版本与设备信息
python examples/00_demo_read_version.py --port COM8

# 2. 设备自检（固件 1.0.8 >= 1.0.6 支持）
python examples/01_demo_diagnostic.py --port COM8

# 3. 查看控制模式（PV/MIT）与运行状态
python examples/02_demo_read_status.py --port COM8

# 4. 实时读取关节、夹爪、速度、力矩与线圈温度（按 Ctrl+C 退出）
python examples/03_demo_read_states.py --port COM8 --extend

# 5. 正向运动学
python examples/11_demo_forward_kinematics.py --port COM8
```

---

## 4. 清场后的真机运动与双臂遥操作

> [!WARNING]
> 运行以下运动脚本前，请先**清理机械臂周围桌面**并确保急停/电源触手可及。  
> 特别注意：本机操作臂默认处于 **`MIT` 模式**；若运行 `07_demo_move_joint.py`（需要 `PV` 模式），切换模式瞬间机械臂会短暂失能，请**先用手扶住机械臂**再按 Enter 确认切换。

```powershell
cd C:\Robotic\sdk\Alicia-M-SDK

# 1. 夹爪开合测试（MIT/PV 模式下均可运行，关节不动）
python examples/06_demo_move_gripper.py --port COM8

# 2. MIT 模式低速关节运动（无需切换模式，最适配当前 MIT 固件状态）
python examples/09_demo_move_joint_mit.py --port COM8 --speed 15

# 3. PV 模式低速关节运动（若当前为 MIT，需先扶住机械臂再按 Enter 切换）
python examples/07_demo_move_joint.py --port COM8 --speed 15

# 4. 双臂主从遥操作：示教臂 (Alicia-D, COM7) → 操作臂 (Alicia-M, COM8)
#    注意本机操作臂硬件版本为 1.0.2，对应 --follower-version v1_2
python examples/14_demo_teleop_mapped.py --leader-port COM7 --follower-port COM8 --follower-version v1_2 --mode mit
```
