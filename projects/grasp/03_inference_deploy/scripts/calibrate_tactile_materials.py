"""
calibrate_tactile_materials.py — Alicia-M V5.3 真机多材质压触自适应力控实测与标定工具

用途：
    使用标准 `AliciaControlPack` 对现实中的不同材质物体（如硬质木块/塑料瓶、软弹海绵/纸巾团、
    易形变空纸杯/薄壁瓶等）执行全自动「轻触 → 0.35s 刚度/屈服/松弛辨识 → 50 Hz 恒力导纳保持
    → 可选 5 cm 垂直抬升防滑验证 → 柔顺松开」，并将实测物理特征与稳态波动数据写入
    `C:\\Robotic\\hardware\\calibration\\tactile_grasp_profile.yaml`。

用法示例（必须在 msdk 环境下运行）：
    1) 仅探测压触传感器串口与读数：
       C:\\AGY\\Miniconda3\\envs\\msdk\\python.exe C:\\Robotic\\projects\\grasp\\03_inference_deploy\\scripts\\calibrate_tactile_materials.py --probe-only
    2) 测试单个材质并可选执行 5 cm 抬升防滑测试：
       C:\\AGY\\Miniconda3\\envs\\msdk\\python.exe C:\\Robotic\\projects\\grasp\\03_inference_deploy\\scripts\\calibrate_tactile_materials.py --arm-port COM9 --auto-probe-tactile --material-name rigid_block --test-lift-cm 5.0 --save-profile
"""

from __future__ import annotations

import argparse
import datetime
import signal
import sys
import time
from pathlib import Path
from typing import Any, Dict, List

import numpy as np

# 强制环境护栏与统一路径底座
_ROBOTIC_ROOT = Path(__file__).resolve().parents[4]
if str(_ROBOTIC_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROBOTIC_ROOT))

from shared.env_guard import ensure_import_paths, prepare_runtime_logs_dir, require_env

require_env("msdk", task_name="Alicia-M V5.3 压触多材质实测标定")
ensure_import_paths()
prepare_runtime_logs_dir()

from studio.drivers.tactile_driver import TactileDriverWorker
from studio.robot_pack import AliciaControlPack
from studio.tactile.gripper_force_ctrl import TactileGraspProfileManager


_ABORT_REQUESTED = False


def _on_signal(signum, _frame) -> None:
    global _ABORT_REQUESTED
    _ABORT_REQUESTED = True
    print(f"\n[安全中断] 收到信号 {signum}，准备柔顺松开并安全停泊...")


def _recalibrate_stiffness_refs(samples: List[Dict[str, Any]], prof) -> None:
    """当已采集 >= 2 种刚度差异明显的实测材料时，自动校准对数刚度映射上下参考值 [k_soft_ref, k_rigid_ref]。"""
    ks = sorted(float(s["k_eff_mn_per_u"]) for s in samples if float(s.get("k_eff_mn_per_u", 0.0)) > 1.0)
    if len(ks) < 2:
        return
    if ks[-1] >= ks[0] * 2.2:
        prof.k_soft_ref = round(max(4.0, ks[0] * 0.85), 2)
        prof.k_rigid_ref = round(min(260.0, ks[-1] * 1.05), 2)
        prof.calibrated = True


def main() -> int:
    ap = argparse.ArgumentParser(description="Alicia-M V5.3 压触多材质连续自适应力控实测与标定")
    ap.add_argument("--arm-port", default="COM9", help="Alicia-M 机械臂串口 (默认 COM9)")
    ap.add_argument("--tactile-left-port", default="", help="左指压触串口 (如 COM6)")
    ap.add_argument("--tactile-left-slave", type=int, default=1, help="左指 Modbus 从站地址 (默认 1)")
    ap.add_argument("--tactile-right-port", default="", help="右指压触串口 (留空则仅用左指或与左指同总线)")
    ap.add_argument("--tactile-right-slave", type=int, default=2, help="右指 Modbus 从站地址 (默认 2)")
    ap.add_argument("--auto-probe-tactile", action="store_true", help="自动扫描可用串口探测压触皮肤")
    ap.add_argument("--probe-only", action="store_true", help="仅扫描压触皮肤串口与型号，不移动机械臂")
    ap.add_argument("--material-name", default="sample_obj", help="当前测试物品名称标签 (如 rigid_wood / soft_sponge / thin_cup)")
    ap.add_argument("--hold-s", type=float, default=3.0, help="恒力稳态保持监测时长 (秒，默认 3.0)")
    ap.add_argument("--test-lift-cm", type=float, default=0.0, help="可选垂直抬升防滑测试高度 (cm，默认 0 不抬升，推荐 4~6)")
    ap.add_argument("--save-profile", action="store_true", help="将实测结果持久化写入 hardware/calibration/tactile_grasp_profile.yaml")
    ap.add_argument("--no-park", action="store_true", help="测试完成后保持在当前悬停位而不停泊（仅连续测多物时使用）")
    args = ap.parse_args()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    if args.probe_only:
        print(f"[探测] 正在扫描压触传感器串口（自动跳过 COM7 与 {args.arm_port}）...")
        found = TactileDriverWorker.probe_ports(exclude_ports=("COM7", args.arm_port.upper()))
        if not found:
            print("未探测到 Synria 电子皮肤。请确认 USB-RS485 已接牢且已关闭 Synria Desk。")
            return 1
        for item in found:
            print(f"  ✓ 发现电子皮肤: port={item['port']} slave={item['slave']} baud={item['baudrate']} model={item['model']} ver={item['app_version']}")
        return 0

    prof_mgr = TactileGraspProfileManager()
    pack = AliciaControlPack(tactile_profile=prof_mgr.profile)

    try:
        print(f"[1/5] 正在连接 Alicia-M ({args.arm_port}) 与压触皮肤...")
        ok, msg = pack.connect(
            arm_port=args.arm_port,
            tactile_left_port=args.tactile_left_port,
            tactile_left_slave=args.tactile_left_slave,
            tactile_right_port=args.tactile_right_port,
            tactile_right_slave=args.tactile_right_slave,
            auto_probe_tactile=(args.auto_probe_tactile or (not args.tactile_left_port and not args.tactile_right_port)),
            zero_tactile_on_connect=True,
        )
        if not ok:
            print(f"✗ 连接失败: {msg}")
            return 1
        print(f"  ✓ {msg}")
        if not pack.tactile.is_connected:
            print("✗ 未检测到在线压触传感器，禁止无力反馈盲压！请检查串口后重试。")
            return 1

        # 先确保夹爪张开并做一次空载归零
        print("[2/5] 张开夹爪至 950 并执行压触空载归零...")
        pack.release(g_open=950.0, wait=True)
        time.sleep(0.35)
        pack.zero_tactile(wait_s=0.4)

        st0 = pack.get_state()
        z_before_m = float(st0["grasp_pos_m"][2])
        print(f"  当前夹爪开合={st0['gripper']:.0f}, 末端 Z={z_before_m*1000:.2f} mm, 温度={max(st0['temperatures_c']):.1f}°C")
        print(f"[3/5] 正在对物品 [{args.material_name}] 启动全自动连续自适应夹取...")

        fc_st = pack.adaptive_grasp(timeout_s=9.0)
        print(f"  结果状态: {fc_st.state} | {fc_st.message}")
        if fc_st.state != "HOLDING" or fc_st.strategy is None:
            print("⚠ 未进入恒力保持态（可能空抓或触发安全保护），终止本次采集。")
            return 2

        strat = fc_st.strategy
        print(
            f"  ✓ 在线辨识特征: K_eff={strat.k_eff_mn_per_u:.2f} mN/u, "
            f"屈服比={strat.yield_ratio:.2f}, 松弛率={strat.relax_ratio*100:.1f}%, "
            f"应力集中={strat.stress_conc:.2f} | 目标恒力={strat.target_force_mn:.0f} mN, "
            f"形变底线 g≥{strat.g_min_guard:.0f}, Kp7={strat.adaptive_kp7:.0f}"
        )

        # 恒力稳态保持监测
        print(f"[4/5] 恒力保持监测 {args.hold_s:.1f}s（同时监测 Z 轴防下坠与力纹波）...")
        forces: List[float] = []
        z_vals_mm: List[float] = []
        t_start = time.perf_counter()
        while (time.perf_counter() - t_start) < max(0.8, float(args.hold_s)):
            if _ABORT_REQUESTED:
                break
            cur = pack.get_state()
            forces.append(float(cur["gripper_force_mn"]))
            z_vals_mm.append(float(cur["grasp_pos_m"][2]) * 1000.0)
            time.sleep(0.05)

        f_arr = np.asarray(forces, dtype=np.float64) if forces else np.array([fc_st.force_mn])
        f_mean = float(np.mean(f_arr))
        f_std = float(np.std(f_arr))
        ripple_pct = 100.0 * f_std / max(50.0, f_mean)
        z_droop_mm = (z_before_m * 1000.0 - float(np.min(z_vals_mm))) if z_vals_mm else 0.0
        print(f"  稳态夹持力={f_mean:.1f} ± {f_std:.1f} mN (纹波 {ripple_pct:.1f}%), 夹爪段 Z 下坠={z_droop_mm:.2f} mm")

        # 可选 5 cm 垂直抬升防滑测试
        lift_ok = True
        if args.test_lift_cm > 0.5 and not _ABORT_REQUESTED:
            lift_m = min(0.08, float(args.test_lift_cm) / 100.0)
            cur_xyz = list(pack.get_state()["grasp_pos_m"])
            up_xyz = [cur_xyz[0], cur_xyz[1], cur_xyz[2] + lift_m]
            print(f"  [防滑测试] MoveL 垂直抬升 +{lift_m*100:.1f} cm（搬运中 50 Hz 同步保力与 CoP 防滑）...")
            ok_up, msg_up = pack.move_cartesian(up_xyz, mode="MoveL", speed=18.0, wait=True)
            print(f"    抬升结果: ok={ok_up} ({msg_up})")
            time.sleep(1.2)
            st_up = pack.get_state()
            print(
                f"    悬空保持: F={st_up['gripper_force_mn']:.0f}/{st_up['gripper_target_force_mn']:.0f} mN, "
                f"防滑补力触发={st_up['gripper_slip_events']} 次"
            )
            ok_dn, msg_dn = pack.move_cartesian(cur_xyz, mode="MoveL", speed=18.0, wait=True)
            print(f"    放回原位: ok={ok_dn} ({msg_dn})")
            lift_ok = bool(ok_up and ok_dn)

        fc_final = pack.robot.get_gripper_force_status()
        print("[5/5] 柔顺松开物体...")
        pack.release(g_open=950.0, wait=True)

        if args.save_profile:
            sample_rec = {
                "material": str(args.material_name),
                "timestamp": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                "k_eff_mn_per_u": strat.k_eff_mn_per_u,
                "yield_ratio": strat.yield_ratio,
                "relax_ratio": strat.relax_ratio,
                "stress_conc": strat.stress_conc,
                "target_force_mn": strat.target_force_mn,
                "hold_force_mean_mn": round(f_mean, 1),
                "hold_ripple_pct": round(ripple_pct, 2),
                "z_droop_mm": round(z_droop_mm, 2),
                "adaptive_kp7": strat.adaptive_kp7,
                "slip_events": int(fc_final.slip_events),
                "lift_verified": bool(lift_ok and args.test_lift_cm > 0.5),
            }
            prof = prof_mgr.load()
            # 同名材质覆盖更新，不同材质追加
            prof.material_samples = [s for s in prof.material_samples if s.get("material") != args.material_name]
            prof.material_samples.append(sample_rec)
            _recalibrate_stiffness_refs(prof.material_samples, prof)
            out_path = prof_mgr.save(prof)
            print(
                f"✓ 已保存实测标定档案 → {out_path}\n"
                f"  当前参考刚度区间: k_soft_ref={prof.k_soft_ref}, k_rigid_ref={prof.k_rigid_ref}, "
                f"已录材质 {len(prof.material_samples)} 种, calibrated={prof.calibrated}"
            )
        return 0
    finally:
        try:
            pack.release(g_open=950.0, wait=False)
        except Exception:
            pass
        pack.disconnect(park_first=(not args.no_park))


if __name__ == "__main__":
    raise SystemExit(main())
