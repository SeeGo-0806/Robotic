"""
run_mit_sysid_and_tune.py — Alicia-M V5.0 工业级真机一键 SysID + 8 档贝叶斯 MIT 寻优脚本

安全规范（严格遵循 physical_robot_safety.md）：
    1. 单进程独占串口 (`RealRobotController`)，执行期间保持 100 Hz 精确心跳；
    2. 完整 `try / except / finally` + `SIGINT/SIGTERM` 保护：任何异常或 Ctrl+C 中断均先平滑停泊至安全低姿再断连；
    3. 严守力矩上限、线圈温度 < 65°C、FK 桌面净空预检与无源安全前馈限幅；
    4. 结果自动落盘：
       - `C:\\Robotic\\hardware\\calibration\\dynamics_sysid.yaml`（命名动力学档案）
       - `C:\\Robotic\\hardware\\configs\\safety_limits.yaml`（8 档速度 MIT 增益调度表）

示例用法：
    # 全流程（15s 真机动力学/摩擦 SysID + 全 8 档 11-15..46-50 贝叶斯寻优至 ≥90 分落盘）
    C:\\AGY\\Miniconda3\\envs\\msdk\\python.exe C:\\Robotic\\projects\\grasp\\03_inference_deploy\\scripts\\run_mit_sysid_and_tune.py --port COM9 --mode full

    # 仅 3 秒静态末端负载快检（换装相机或末端件后使用）
    C:\\AGY\\Miniconda3\\envs\\msdk\\python.exe C:\\Robotic\\projects\\grasp\\03_inference_deploy\\scripts\\run_mit_sysid_and_tune.py --port COM9 --mode payload-only

    # 仅重跑指定速度段贝叶斯寻优
    C:\\AGY\\Miniconda3\\envs\\msdk\\python.exe C:\\Robotic\\projects\\grasp\\03_inference_deploy\\scripts\\run_mit_sysid_and_tune.py --port COM9 --mode bo-only --bands 16-20,21-25
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
import threading
import time
from pathlib import Path
from typing import List

ROOT = Path(__file__).resolve().parents[4]
for _p in (str(ROOT), str(ROOT / "apps")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from shared.env_guard import require_env
if __name__ == "__main__":
    require_env("msdk", task_name="真机 MIT SysID 与 8 档贝叶斯寻优")

from studio.calibration.dynamics_sysid import DynamicsProfileManager, DynamicsSysIDRunner
from studio.calibration.mit_autotuner import MitAutoTuner
from studio.core.safety_guard import SafetyGuard
from robot_core.alicia_controller import RealRobotController
from robot_core.alicia_workspace import create_controller


def _run_on_worker_blocking(ctrl: RealRobotController, fn) -> object:
    """在 RealRobotController 的单线程串口事件循环内同步执行任务，防止并发争用串口。"""
    done = threading.Event()
    box = {"res": None, "err": None}

    def _wrapped(_robot, c: RealRobotController):
        try:
            box["res"] = fn(c)
        except Exception as exc:
            box["err"] = exc
        finally:
            done.set()

    ctrl.run_custom_task(_wrapped)
    while not done.is_set():
        done.wait(timeout=0.2)
    if box["err"] is not None:
        raise box["err"]
    return box["res"]


def main() -> int:
    ap = argparse.ArgumentParser(description="Alicia-M V5.0 工业级真机动力学 SysID + 8 档贝叶斯 MIT 自动寻优")
    ap.add_argument("--port", default="COM9", help="Alicia-M 串口号 (默认 COM9)")
    ap.add_argument(
        "--mode",
        choices=["full", "sysid-only", "payload-only", "bo-only", "benchmark-only"],
        default="full",
        help="执行模式：full=先SysID再8档贝叶斯建表 | sysid-only | payload-only=3秒负载快检 | bo-only | benchmark-only",
    )
    ap.add_argument("--profile", default="with_d405_tactile", help="命名动力学档案 ID")
    ap.add_argument("--label", default="腕部 D405 + 支架 + 60点触觉皮肤", help="动力学档案中文备注")
    ap.add_argument("--bands", default="", help="逗号分隔的速度段列表（留空则执行全部 8 档 11-15..46-50）")
    ap.add_argument("--target-score", type=float, default=90.0, help="闭环自动达标目标分 (默认 90.0)")
    ap.add_argument("--max-iters", type=int, default=6, help="单速度段最大贝叶斯寻优轮次 (默认 6)")
    ap.add_argument("--speed", type=float, default=20.0, help="benchmark-only 模式下的测试速度")
    ap.add_argument("--no-park", action="store_true", help="结束时不回停泊位（默认强制平滑安全停泊）")
    args = ap.parse_args()

    safety = SafetyGuard.load()
    dyn_mgr = DynamicsProfileManager()
    sysid_runner = DynamicsSysIDRunner(safety, dyn_mgr)
    tuner = MitAutoTuner(safety)
    ctrl = create_controller(safety)

    all_bands = safety.get_speed_band_keys()
    target_bands: List[str] = [b.strip() for b in args.bands.split(",") if b.strip()] if args.bands.strip() else all_bands

    interrupted = {"flag": False}

    def _on_signal(signum, _frame):
        if not interrupted["flag"]:
            interrupted["flag"] = True
            print(f"\n[安全中断] 收到信号 {signum}，正在中止轨迹并准备平滑安全停泊...", flush=True)
            sysid_runner.abort()
            tuner.abort()
            ctrl.cancel_motion()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    print("=" * 72, flush=True)
    print(f"Alicia-M V5.0 底层 MIT 工业级辨识与贝叶斯寻优 | port={args.port} | mode={args.mode}", flush=True)
    print("=" * 72, flush=True)

    ok, msg = ctrl.connect(port=args.port, version="auto", timeout_sec=12.0)
    if not ok:
        print(f"[错误] 连接真机失败: {msg}", flush=True)
        return 1
    print(f"[连接成功] {msg}", flush=True)

    tel = ctrl.get_telemetry()
    print(
        f"[状态] 模式={tel.control_mode} | 当前关节={[round(x, 1) for x in tel.angles_deg]} | "
        f"温度={[round(x, 1) for x in tel.temperatures_c]}°C",
        flush=True,
    )
    if tel.control_mode != "MIT":
        print("[错误] 当前不在 MIT 模式，请先确认电机模式为 MIT 后重试。", flush=True)
        ctrl.disconnect(park_first=not args.no_park)
        return 2

    exit_code = 0
    try:
        # 1. 真机 15s 动力学/摩擦 SysID 或 3s 末端负载快检
        if args.mode in ("full", "sysid-only"):
            print("\n>>> 阶段 1/2：执行 15 秒全 6 关节傅里叶动力学与摩擦系统辨识 (SysID)...", flush=True)
            rep_sys = _run_on_worker_blocking(
                ctrl,
                lambda c: sysid_runner.run_full_sysid(
                    c,
                    profile_id=args.profile,
                    label=args.label,
                    on_progress=lambda m: print(f"  {m}", flush=True),
                ),
            )
            print(f"\n[SysID 报告] {rep_sys.summary}", flush=True)
            if not rep_sys.ok or rep_sys.aborted:
                print("[中止] SysID 未正常完成，停止后续调参。", flush=True)
                exit_code = 3
                return exit_code
            p = rep_sys.profile
            print(f"  • 逐轴拟合 R²     : {[round(x, 3) for x in p.r2_per_joint]}", flush=True)
            print(f"  • 逐轴重力比例    : {[round(x, 3) for x in p.gravity_scale_per_joint]}", flush=True)
            print(f"  • 末端负载 (link6): m={p.payload_mass_kg*1000:.1f}g, com={[round(x*1000,1) for x in p.payload_com_link6_m]} mm", flush=True)
            print(f"  • 库仑静摩擦 fc   : {[round(x, 3) for x in p.coulomb_nm]} N·m", flush=True)
            print(f"  • 粘性摩擦 fv     : {[round(x, 3) for x in p.viscous_nms_rad]} N·m·s/rad", flush=True)
            print(f"  • 等效反射惯量 I  : {[round(x, 4) for x in p.inertia_kgm2]} kg·m²", flush=True)
            print(f"  • 遥测传感零偏 b  : {[round(x, 3) for x in p.bias_nm]} N·m (仅解耦用，不注入前馈)", flush=True)
            print(f"  • 残差 RMS vs URDF: {[round(x, 3) for x in p.residual_rms_nm]} vs {[round(x, 3) for x in p.urdf_only_rms_nm]} N·m", flush=True)
            time.sleep(0.6)

        elif args.mode == "payload-only":
            print("\n>>> 执行 3 秒静态末端负载快检...", flush=True)
            rep_pay = _run_on_worker_blocking(
                ctrl,
                lambda c: sysid_runner.run_quick_payload_recheck(
                    c,
                    profile_id=args.profile,
                    on_progress=lambda m: print(f"  {m}", flush=True),
                ),
            )
            print(f"\n[负载快检报告] {rep_pay.summary}", flush=True)
            exit_code = 0 if rep_pay.ok else 3
            return exit_code

        # 2. 8 档速度分段 GP-BO 贝叶斯闭环寻优
        if args.mode in ("full", "bo-only"):
            print(
                f"\n>>> 阶段 2/2：执行 Matérn-5/2 贝叶斯闭环寻优 ({len(target_bands)} 速段: {target_bands}, 目标 ≥{args.target_score:.0f} 分)...",
                flush=True,
            )

            def _on_prog(m: str, rep):
                print(f"  {m}", flush=True)
                if rep is not None and rep.ok and rep.per_joint:
                    j_str = " | ".join(
                        f"J{jm.joint_idx+1}:{jm.smoothness_score:.0f}(rms={jm.track_rms_deg:.2f},rip={jm.vel_ripple_deg_s:.1f},kp={jm.kp_tested:.0f},kd={jm.kd_tested:.2f})"
                        for jm in rep.per_joint
                    )
                    print(f"    ↳ {j_str}", flush=True)

            def _on_saved(bk: str, sc: float, kp, kd, gs: float):
                print(
                    f"  ★ [已落盘 {bk}] 最优分={sc:.1f}/100 | g_ratio={gs:.2f} | "
                    f"Kp={[round(x,1) for x in kp]} | Kd={[round(x,2) for x in kd]}",
                    flush=True,
                )

            res_bo = _run_on_worker_blocking(
                ctrl,
                lambda c: tuner.run_closed_loop_speed_calibration(
                    c,
                    band_keys=target_bands,
                    target_score=args.target_score,
                    max_iters_per_band=args.max_iters,
                    use_bayesian=True,
                    on_progress=_on_prog,
                    on_band_saved=_on_saved,
                ),
            )
            print(f"\n[贝叶斯寻优总报告] {res_bo.summary}", flush=True)
            print("[各速段最终得分]", json.dumps(res_bo.band_scores, ensure_ascii=False), flush=True)
            if not res_bo.ok or res_bo.aborted:
                exit_code = 4

        elif args.mode == "benchmark-only":
            print(f"\n>>> 执行单次全 6 关节 + 夹爪平稳度验证 (speed={args.speed})...", flush=True)
            ctrl.set_speed(args.speed, auto_schedule=True)
            rep_b = _run_on_worker_blocking(
                ctrl,
                lambda c: tuner.run_smoothness_benchmark(
                    c,
                    speed_setting=args.speed,
                    on_progress=lambda m: print(f"  {m}", flush=True),
                ),
            )
            print(f"\n[平稳度验证报告] {rep_b.summary}", flush=True)
            for m in rep_b.per_joint:
                print(
                    f"  J{m.joint_idx+1}: {m.smoothness_score:5.1f}分 | Kp={m.kp_tested:5.1f} Kd={m.kd_tested:4.2f} | "
                    f"RMS={m.track_rms_deg:.2f}° | 顿挫={m.vel_ripple_deg_s:.1f}°/s | 超调={m.overshoot_deg:.2f}° | {m.diagnosis}",
                    flush=True,
                )
    finally:
        print("\n[安全收尾] 正在平滑停泊机械臂并安全断开串口...", flush=True)
        ctrl.disconnect(park_first=not args.no_park)
        print("[完成] 机械臂已安全停泊并断连。", flush=True)

    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
