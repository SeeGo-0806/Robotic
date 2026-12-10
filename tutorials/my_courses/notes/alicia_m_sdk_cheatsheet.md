# 原厂 `alicia_m_sdk` 核心 API 速查表（记住这 8 个函数就够用）

以后你写任何控制、采数、推理脚本，不需要背整个仓库，只需要认识下面这 **8 个最常用的 `robot.xxx()` 方法**。

> **离线练习 → 上真机的唯一区别**：
> ```python
> # 离线仿真（用本地 Alicia-M v1.2 URDF）：
> from virtual_alicia_m import create_virtual_robot
> robot = create_virtual_robot()
>
> # 实验室真机（只改这一行，下面所有代码一字不改！）：
> import alicia_m_sdk
> robot = alicia_m_sdk.create_robot(port="COM9")
> ```

---

## 1. 最常用的 8 个内置方法

| 序号 | 函数调用 | 作用（大白话） | 关键参数提醒 |
| :--- | :--- | :--- | :--- |
| 1 | `alicia_m_sdk.create_robot(port="COM9")` | 连接机械臂并加载 URDF | 用 `with ... as robot:` 可在程序结束/报错时自动断开串口 |
| 2 | `robot.get_robot_state("all")` | 读取当前状态快照 | 返回 `state.angles` (6关节 rad)、`state.gripper` (0~1000)、`state.torques`、`state.temperatures` |
| 3 | `robot.initialize_mit_gains(kp=[150]*7, kd=[2]*7)` | MIT 模式启动前的安全预热 | 平滑把刚度过渡到目标值，防止一发指令机械臂猛甩 |
| 4 | `robot.set_robot_state(target_joints=..., gripper_value=...)` | **核心运动函数**：控 6 关节和/或夹爪 | `joint_format="deg"` 用角度；调试 `speed=15~30`；`wait_for_completion=True` 等走到位 |
| 5 | `robot.set_gripper_target("open" / "close" / 500)` | 单独开关夹爪 | `0` 全闭，`1000` 全开；关节保持不动 |
| 6 | `robot.go_home(speed=15)` | 6 个关节回零位 | 收工或任务初始化时最常用 |
| 7 | `robot.get_pose()` | **正运动学 (FK)**：查末端在哪 | 返回 `pose["position"]` (`[x,y,z]` 米)、`pose["euler_xyz"]`、`pose["transform"]` (4×4 矩阵) |
| 8 | `robot.set_pose(T_target, execute=True)` | **逆运动学 (IK)**：给空间目标位姿自动走过去 | 先 `execute=False` 检查 `res["success"]` 确认有解再执行更安全 |

---

## 2. 怎么快速看懂官方 `examples/` 里的代码？

不管 `C:\Robotic\sdk\Alicia-M-SDK\examples\` 里的脚本有多长，结构永远只有 **4 块**：
1. **解析命令行参数**（`argparse`：收 `--port`、`--speed`）
2. **连接机械臂**（`robot = alicia_m_sdk.create_robot(port=args.port)`）
3. **`try:` 里调上面 8 个方法之一**（真正干活的其实就 5~15 行！）
4. **`finally: robot.disconnect()`**（保证出错也释放串口）

---

## 3. 本机 Alicia-M v1.2 真实关节限位速查（URDF 读取）

调试写角度时别超出下面范围（尤其注意 **J2、J3 是负数区间**）：
- **J1**：`-157.4° ~ +157.4°`
- **J2**：`-179.9° ~ 0.0°`
- **J3**：`-179.9° ~ 0.0°`
- **J4**：`-159.9° ~ +159.9°`
- **J5**：`-90.0° ~ +90.0°`
- **J6**：`-159.9° ~ +159.9°`
- **夹爪**：`0`（闭合）`~ 1000`（全开）
