"""
01_native_sdk_guide.py — 零门槛看懂原厂 `alicia_m_sdk` 怎么调用（离线跑通 → 一行代码上真机！）

怎么阅读这份代码？
    把注意力放在下面 6 个原厂内置方法上——以后写自己的机械臂代码，90% 都在重复用它们：
        1. robot.get_robot_state("all")          -> 读当前 6 关节、夹爪、速度、力矩
        2. robot.initialize_mit_gains(...)       -> MIT 模式下启动运动前的“平滑预热”（防猛甩）
        3. robot.go_home(speed=15)               -> 慢速回零
        4. robot.set_robot_state(...)            -> 动关节 + 动夹爪（最核心、最常用！）
        5. robot.get_pose()                      -> 正运动学 FK：看现在夹爪末端在空间哪儿 (X, Y, Z)
        6. robot.set_pose(T_target, execute=True)-> 逆运动学 IK：给一个目标 (X, Y, Z)，让它自己算 6 个关节角走过去！

如何无缝迁移到真机？
    - 今天没真机（默认）：python tutorials/my_courses/01_native_sdk_guide.py
    - 回实验室插上真机  ：python tutorials/my_courses/01_native_sdk_guide.py --real --port COM9
    你看下面的 `run_robot_workflow(robot)` 函数，离线和真机跑的是【完全一字不改的同一段代码】！
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from virtual_alicia_m import create_virtual_robot


def run_robot_workflow(robot) -> None:
    """
    这里面写的全部都是 100% 原厂 `alicia_m_sdk` 标准调用！
    你不需要自己造任何新类，只管记住 `robot.xxx(...)` 就行。
    """

    # === 1. 读版本信息：确认连对了机械臂 ===
    ver = robot.get_robot_state("version")
    print(f"\n[1] 连接成功！序列号={ver.serial_number}, 硬件={ver.hardware_version}, 固件={ver.firmware_version}")
    print(f"    当前控制模式: {robot.control_mode.value.upper()}")

    # === 2. MIT 模式启动运动前：平滑初始化 Kp/Kd（安全好习惯）===
    MIT_KP = [150.0] * 7   # 7个电机 = 6关节 + 1夹爪；Kp 越大越硬
    MIT_KD = [2.0] * 7     # Kd = 阻尼刹车
    ZERO = [0.0] * 7
    if robot.control_mode.value == "mit":
        print("\n[2] 正在平滑初始化 MIT 刚度/阻尼 (initialize_mit_gains)...")
        robot.initialize_mit_gains(kp=MIT_KP, kd=MIT_KD, torque=ZERO, vel_ref=ZERO)

    # === 3. 读当前状态：get_robot_state("all") ===
    state = robot.get_robot_state("all")
    print(f"\n[3] 当前 6 关节角 (deg): {np.round(np.rad2deg(state.angles), 1).tolist()}")
    print(f"    当前夹爪开合度     : {state.gripper:.0f} / 1000")

    # === 4. 关节空间移动：set_robot_state(...) ===
    # 注意 Alicia-M v1.2 的 J2、J3 真实限位是 [-180°, 0°]（负数抬臂/屈肘）
    ready_joints = [0.0, -45.0, -55.0, 0.0, 45.0, 0.0]
    print(f"\n[4] 关节空间移动 -> 预抓取姿态 {ready_joints} (deg)，夹爪张开到 800...")
    robot.set_robot_state(
        target_joints=ready_joints,
        gripper_value=800,
        joint_format="deg",        # 传角度写 "deg"，传弧度写 "rad"
        speed=20,                  # 调试一律用 15~30 低速
        wait_for_completion=True,  # 等这一步走完再执行下一行代码
        kp=MIT_KP, kd=MIT_KD, torque=ZERO, vel_ref=ZERO,
    )

    # === 5. 正运动学 (FK)：get_pose() 查看末端现在在三维空间的什么位置 ===
    pose = robot.get_pose()
    pos = pose["position"]  # [x, y, z]，单位：米 (m)
    rpy_deg = np.rad2deg(pose["euler_xyz"])
    print(f"\n[5] 正运动学 (FK) 算出的当前末端位置:")
    print(f"    X={pos[0]:+.4f} m, Y={pos[1]:+.4f} m, Z={pos[2]:+.4f} m")
    print(f"    末端姿态 RPY (deg): {np.round(rpy_deg, 1).tolist()}")

    # === 6. 逆运动学 (IK)：set_pose(...) 让末端沿 Z 轴垂直向下移动 4 厘米！===
    # 不用自己猜 6 个关节要转多少度，直接改目标矩阵里的 Z 坐标即可！
    T_down = pose["transform"].copy()
    T_down[2, 3] -= 0.04  # Z 方向下探 4 cm (0.04 m)
    print(f"\n[6] 逆运动学 (IK)：保持姿态不变，末端沿 Z 轴下探 4 cm -> Z={T_down[2, 3]:+.4f} m ...")
    ik_result = robot.set_pose(T_down, method="dls", execute=True, speed=15)
    if ik_result.get("success"):
        new_pos = robot.get_pose()["position"]
        print(f"    ✓ IK 求解并执行成功！实际到达 Z={new_pos[2]:+.4f} m")
    else:
        print("    ! IK 未收敛（目标超出工作空间）")

    # === 7. 单独控制夹爪：set_gripper_target(...) ===
    print("\n[7] 闭合夹爪抓取 (value=350) -> 停顿 0.3s -> 张开夹爪 ('open')...")
    robot.set_gripper_target(value=350, wait_for_completion=True)
    time.sleep(0.3)
    robot.set_gripper_target("open", wait_for_completion=True)

    # === 8. 动作结束，平滑回零：go_home(...) ===
    print("\n[8] 执行完毕，平滑回零 (go_home)...")
    robot.go_home(speed=20)
    print("✓ 全部 8 步原厂 API 演示完成！")


def main() -> None:
    parser = argparse.ArgumentParser(description="原厂 alicia_m_sdk 标准调用精讲示例")
    parser.add_argument("--real", action="store_true", help="加上此参数即连接真实机械臂；不加则使用本地 URDF 离线仿真")
    parser.add_argument("--port", type=str, default="COM9", help="真机串口号（例如 COM8 / COM9）")
    args = parser.parse_args()

    # ========= 唯一区别就这一行：决定连“虚拟模型”还是“真机串口” =========
    if args.real:
        import alicia_m_sdk
        robot = alicia_m_sdk.create_robot(port=args.port)
    else:
        robot = create_virtual_robot(version="v1_2", control_mode="mit")
    # ====================================================================

    with robot:
        run_robot_workflow(robot)


if __name__ == "__main__":
    main()
