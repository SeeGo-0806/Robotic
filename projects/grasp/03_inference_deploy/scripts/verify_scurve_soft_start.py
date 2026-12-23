"""
verify_scurve_soft_start.py — Alicia-M V5.2 真机高速 (speed=45) 7 段 S 曲线柔顺缓启定量验收脚本

安全规范：
    - 单进程独占 COM9，全程 FK 预检与力矩/温度护栏；
    - 完整 try/finally + SIGINT/SIGTERM 保护，结束必平滑 S 曲线停泊至安全低姿再断连。
"""

from __future__ import annotations

import signal
import sys
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
for _p in (str(ROOT), str(ROOT / "apps")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from shared.env_guard import require_env
if __name__ == "__main__":
    require_env("msdk", task_name="真机 S 曲线柔顺缓启验收")

from robot_core.sweep_metrics import evaluate_sweep_response
from robot_core.alicia_workspace import load_safety
from robot_core.motion import (
    DEFAULT_FRICTION_RAMP_S,
    DEFAULT_MAX_ACCEL_RAD_S2,
    DEFAULT_MAX_JERK_RAD_S3,
    MultiAxisSCurveTrajectory,
    user_speed_to_rad_s,
)
from robot_core.alicia_controller import RealRobotController, precise_wait_until, windows_high_res_timer
from robot_core.alicia_workspace import create_controller


def main() -> int:
    safety = load_safety()
    ctrl = create_controller(safety)
    stop_flag = {"abort": False}

    def _on_sig(s, _f):
        stop_flag["abort"] = True
        ctrl.cancel_motion()

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    ok, msg = ctrl.connect(port="COM9", version="auto", timeout_sec=12.0)
    if not ok:
        print(f"[错误] 连接失败: {msg}", flush=True)
        return 1
    print(f"[连接成功] {msg}", flush=True)

    done_evt = threading.Event()
    box = {"err": None}

    def _run_test(_robot, c: RealRobotController):
        try:
            from alicia_m_sdk import MitParams

            speed_test = 45.0
            _, bkey, kp7, kd7, gs = c.set_speed(speed_test, auto_schedule=True)
            print(f"[配置] speed={speed_test} → 查表 [{bkey}] | g_ratio={gs} | Kp={[round(x,1) for x in kp7[:6]]}", flush=True)

            q_a = np.array([0.0, -55.0, -55.0, 0.0, -45.0, 0.0], dtype=np.float64)
            q_b = np.array([+30.0, -68.0, -42.0, +25.0, -30.0, +30.0], dtype=np.float64)

            c._ensure_fk()
            for q_chk in (q_a, q_b):
                rep = safety.check_fk_pose_safety(c._fk_model, c._fk_data, np.deg2rad(q_chk))
                if rep.blocked:
                    raise RuntimeError(f"FK 拦截: {rep.summary_text}")

            print(">>> 1. 缓启移至高空测试起点 A...", flush=True)
            c._execute_firmware_move(q_a.tolist(), gripper=900.0, speed=22.0, wait_done=True)
            time.sleep(0.4)

            # 执行一次带 100 Hz 全程遥测记录的 speed=45 A -> B -> A 7 段 S 曲线往返测试
            for seg_name, q_tgt in [("高速去程 A→B (speed=45)", q_b), ("高速返程 B→A (speed=45)", q_a)]:
                if stop_flag["abort"]:
                    break
                fast0 = c.read_fast_cached_state()
                q0_deg = np.asarray(fast0[0], dtype=np.float64) if fast0 is not None else q_a
                tau0 = np.asarray(fast0[2], dtype=np.float64) if fast0 is not None else np.zeros(6)

                traj = MultiAxisSCurveTrajectory(
                    np.deg2rad(np.vstack([q0_deg, q_tgt])),
                    v_max_rad_s=user_speed_to_rad_s(speed_test),
                    a_max_rad_s2=DEFAULT_MAX_ACCEL_RAD_S2,
                    j_max_rad_s3=DEFAULT_MAX_JERK_RAD_S3,
                )
                dt = 0.010
                n_ticks = max(4, int(np.ceil(traj.duration / dt)))
                ts_arr = np.zeros(n_ticks, dtype=np.float64)
                qt_arr = np.zeros((n_ticks, 6), dtype=np.float64)
                qa_arr = np.zeros((n_ticks, 6), dtype=np.float64)
                vt_arr = np.zeros((n_ticks, 6), dtype=np.float64)
                va_arr = np.zeros((n_ticks, 6), dtype=np.float64)
                tau_arr = np.zeros((n_ticks, 6), dtype=np.float64)

                with windows_high_res_timer():
                    t_orig = time.perf_counter()
                    for tick in range(1, n_ticks + 1):
                        if stop_flag["abort"]:
                            break
                        t_rel = min(traj.duration, tick * dt)
                        q_r, dq_r, ddq_r = traj.sample(t_rel)
                        ramp = min(1.0, t_rel / DEFAULT_FRICTION_RAMP_S)
                        tau_ff = c.compute_full_feedforward_torque_7(q_r, dq_ref_rad=dq_r * ramp, ddq_ref_rad=ddq_r * ramp)
                        params = [
                            MitParams(pos_ref=float(q_r[k]), vel_ref=float(dq_r[k]), t_ref=float(tau_ff[k]), kp=float(kp7[k]), kd=float(kd7[k]))
                            for k in range(6)
                        ]
                        params.append(MitParams(pos_ref=900.0, vel_ref=0.0, t_ref=0.0, kp=float(kp7[6]), kd=float(kd7[6])))
                        _robot.send_mit_command(params)

                        fast = c.read_fast_cached_state()
                        idx = tick - 1
                        ts_arr[idx] = t_rel
                        qt_arr[idx] = np.rad2deg(q_r)
                        vt_arr[idx] = np.rad2deg(dq_r)
                        if fast is not None:
                            qa_arr[idx] = fast[0]
                            va_arr[idx] = fast[1]
                            tau_arr[idx] = fast[2]
                        precise_wait_until(t_orig + tick * dt)

                # 统计前 0.40s 起步窗口与全程平稳度
                n_start = min(40, n_ticks)
                startup_dtau = np.max(np.abs(tau_arr[:n_start] - tau0[None, :]), axis=0)
                startup_rip = [
                    evaluate_sweep_response(ts_arr[:n_start], qt_arr[:n_start, j], qa_arr[:n_start, j], vt_arr[:n_start, j], va_arr[:n_start, j], tau_arr[:n_start, j], j, kp7[j], kd7[j]).vel_ripple_deg_s
                    for j in range(6)
                ]
                full_metrics = [
                    evaluate_sweep_response(ts_arr, qt_arr[:, j], qa_arr[:, j], vt_arr[:, j], va_arr[:, j], tau_arr[:, j], j, kp7[j], kd7[j])
                    for j in range(6)
                ]
                mean_score = float(np.mean([m.smoothness_score for m in full_metrics]))
                max_rms = float(np.max([m.track_rms_deg for m in full_metrics]))
                peak_v = float(np.max(np.abs(va_arr)))
                print(
                    f"\n[{seg_name}] 耗时={traj.duration:.2f}s | 实测峰值速度={peak_v:.1f}°/s | "
                    f"全程平稳总分={mean_score:.1f}/100 | 最大跟踪RMS={max_rms:.2f}°",
                    flush=True,
                )
                print(f"  • 起步前 0.4s 速度顿挫 (deg/s): {[round(x, 2) for x in startup_rip]}", flush=True)
                print(f"  • 起步前 0.4s 力矩增量 (N·m)  : {[round(float(x), 2) for x in startup_dtau]}", flush=True)
                print(
                    "  • 逐轴全程评分: "
                    + " | ".join(f"J{m.joint_idx+1}:{m.smoothness_score:.0f}(rms={m.track_rms_deg:.2f}°,rip={m.vel_ripple_deg_s:.1f})" for m in full_metrics),
                    flush=True,
                )
                time.sleep(0.35)
        except Exception as exc:
            box["err"] = exc
        finally:
            done_evt.set()

    try:
        ctrl.run_custom_task(_run_test)
        while not done_evt.is_set():
            done_evt.wait(timeout=0.2)
        if box["err"] is not None:
            print(f"[异常] {box['err']}", flush=True)
            return 2
    finally:
        print("\n[安全收尾] 7 段 S 曲线平滑停泊并断开串口...", flush=True)
        ctrl.disconnect(park_first=True)
        print("[完成] 已安全停泊。", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
