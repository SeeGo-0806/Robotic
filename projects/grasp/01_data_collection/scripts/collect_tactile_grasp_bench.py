"""
collect_tactile_grasp_bench.py — Alicia-M 真机手动控爪 + 压触「刚好夹稳」指纹采集与分析工具

设计目标：
    解决夹爪多在尖端接触、以及“明明已经稳稳夹住却仍在加 mN”的底层反馈标定难题。
    操作者站在机械臂旁边，单键步进控制夹爪闭合（自动带 FW108 M7 >=12u 防死区 + 6 轴锁存防下坠），
    轻拉物品确认手感后按单个数字键打标：
      - `0` = NOT_SECURE（接触了但没抓稳 / 轻拉会滑）
      - `1` / `Enter` = GRASPED（刚好稳稳夹住 — 核心停压样本！）
      - `2` = TOO_TIGHT（偏紧 / 开始变形压痕）
    脚本自动保存该时刻完整的左右指 60+60 原始阵列、前/中/后三段分区力、单点峰值、有效点数、
    CoP、电机滞后 `g_actual - g_cmd`、M7 实测力矩以及从张开到当前时刻的完整闭合曲线。
    退出时（或随时按 `r` / 运行 `--analyze-only`）自动汇总全部历史样本生成可读 Markdown + CSV 统计表，
    暂不改动任何底层力控 YAML 参数。

用法示例（必须在 msdk 环境下运行）：
    1) 真机实采（默认 COM9 + COM8 双指 #1/#2，退出时机械臂保持原位不惊动物体）：
       C:\\AGY\\Miniconda3\\envs\\msdk\\python.exe C:\\Robotic\\projects\\grasp\\01_data_collection\\scripts\\collect_tactile_grasp_bench.py
    2) 随时重新分析已采集的全部样本并生成 summary_latest.md / .csv：
       C:\\AGY\\Miniconda3\\envs\\msdk\\python.exe C:\\Robotic\\projects\\grasp\\01_data_collection\\scripts\\collect_tactile_grasp_bench.py --analyze-only
    3) 无硬件自检验证（Mock 模式）：
       C:\\AGY\\Miniconda3\\envs\\msdk\\python.exe C:\\Robotic\\projects\\grasp\\01_data_collection\\scripts\\collect_tactile_grasp_bench.py --mock --self-test
"""

from __future__ import annotations

import argparse
import csv
import datetime
import json
import signal
import sys
import time
from collections import defaultdict
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

# 统一路径与 msdk 环境防错护栏
_ROBOTIC_ROOT = Path(__file__).resolve().parents[4]
if str(_ROBOTIC_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROBOTIC_ROOT))

from shared.env_guard import GRASP_DATA_DIR, ensure_import_paths, prepare_runtime_logs_dir, require_env

require_env("msdk", task_name="Alicia-M 真机压触抓取指纹采集与标定")
ensure_import_paths()
prepare_runtime_logs_dir()

from robot_core import RobotPlatform
from robot_core.requirements import TaskDeviceRequirements, TactileRequirement, validate_tactile_frame
from robot_core.force_control import extract_features_from_real_60pt


RAW_BENCH_DIR = GRASP_DATA_DIR / "raw" / "tactile_grasp_bench"
BENCH_TOUCH = TactileRequirement(require_both_fingers=True, max_frame_age_s=0.5)
BENCH_TASK = TaskDeviceRequirements(require_arm=True, require_gripper=True, tactile=BENCH_TOUCH)


class BenchUnavailable(RuntimeError):
    """A bad sample invalidates the current collection run."""


def require_bench_ready(bot: RobotPlatform) -> None:
    report = bot.check_readiness(BENCH_TASK)
    if not report.ok:
        raise BenchUnavailable(str(report.reasons))


CATEGORIES: Dict[str, Tuple[str, str]] = {
    "1": ("rigid_light", "轻硬物(笔/积木/塑料盒)"),
    "2": ("rigid_heavy", "重硬物(水瓶/金属/手机)"),
    "3": ("soft_elastic", "软弹性(海绵/纸巾/硅胶)"),
    "4": ("deformable_thin", "易形变薄壁(空纸杯/薄空瓶)"),
    "5": ("slippery_small", "滑面或细小异形(光滑圆柱/小件)"),
}

LABEL_NAMES: Dict[int, str] = {
    0: "NOT_SECURE",
    1: "GRASPED",
    2: "TOO_TIGHT",
}

_STOP_REQUESTED = False


def _handle_sig(_signum, _frame) -> None:
    global _STOP_REQUESTED
    _STOP_REQUESTED = True


# ----------------------------------------------------------------------
# 压触三段分区特征计算（直接区分指尖前段 / 中段 / 后段，保留原始 60+60 阵列）
# ----------------------------------------------------------------------
def compute_zone_metrics(
    left_60: np.ndarray,
    right_60: np.ndarray,
    connected_left: bool,
    connected_right: bool,
    taxels_left_mm: Optional[np.ndarray] = None,
    taxels_right_mm: Optional[np.ndarray] = None,
) -> Dict[str, Any]:
    l_arr = np.maximum(0.0, np.asarray(left_60, dtype=np.float64).ravel()[:60]) if connected_left else np.zeros(60)
    r_arr = np.maximum(0.0, np.asarray(right_60, dtype=np.float64).ravel()[:60]) if connected_right else np.zeros(60)
    feat = extract_features_from_real_60pt(
        l_arr, r_arr, connected_left, connected_right, taxels_left_mm, taxels_right_mm
    )

    # Synria 60 点按长度 10 列 × 6 行排列：0..19 前1/3, 20..39 中1/3, 40..59 后1/3
    def _thirds(arr: np.ndarray) -> Tuple[float, float, float]:
        return float(np.sum(arr[:20])), float(np.sum(arr[20:40])), float(np.sum(arr[40:60]))

    lf1, lf2, lf3 = _thirds(l_arr)
    rf1, rf2, rf3 = _thirds(r_arr)
    n_conn = max(1, int(connected_left) + int(connected_right))
    z_front = (lf1 + rf1) / n_conn
    z_mid = (lf2 + rf2) / n_conn
    z_rear = (lf3 + rf3) / n_conn
    z_tot = max(1.0, z_front + z_mid + z_rear)

    return {
        "left_force_mn": round(feat.left_force_mn, 1),
        "right_force_mn": round(feat.right_force_mn, 1),
        "effective_force_mn": round(feat.effective_force_mn, 1),
        "peak_taxel_mn": round(feat.peak_taxel_mn, 1),
        "active_taxels": int(feat.active_taxels),
        "active_left": int(np.sum(l_arr > 12.0)) if connected_left else 0,
        "active_right": int(np.sum(r_arr > 12.0)) if connected_right else 0,
        "stress_conc": round(feat.stress_conc, 3),
        "zone_front_mn": round(z_front, 1),
        "zone_mid_mn": round(z_mid, 1),
        "zone_rear_mn": round(z_rear, 1),
        "zone_front_ratio": round(z_front / z_tot, 3) if (z_front + z_mid + z_rear) > 20.0 else 0.0,
        "zone_rear_ratio": round(z_rear / z_tot, 3) if (z_front + z_mid + z_rear) > 20.0 else 0.0,
        "cop_left_mm": [round(x, 2) for x in feat.cop_left_mm] if feat.cop_left_mm else None,
        "cop_right_mm": [round(x, 2) for x in feat.cop_right_mm] if feat.cop_right_mm else None,
    }


def read_full_sample(bot: RobotPlatform, g_cmd: float) -> Tuple[Dict[str, Any], np.ndarray, np.ndarray]:
    snap = bot.get_snapshot()
    valid, reason, _, message = validate_tactile_frame(snap.tactile, BENCH_TOUCH)
    if not valid or not snap.arm.connected or not snap.gripper.connected:
        raise BenchUnavailable(f"采样无效，检查臂、夹爪和双指状态 ({reason.value}) {message}")
    m = compute_zone_metrics(
        snap.tactile.left_mn,
        snap.tactile.right_mn,
        snap.tactile.connected_left,
        snap.tactile.connected_right,
        snap.tactile.taxels_left_mm,
        snap.tactile.taxels_right_mm,
    )
    # 尝试直接读原厂 M7 实时电机力矩（作为“夹爪已被物体顶住产生阻力”的辅助强信号！）
    tau7 = float(snap.gripper.torque_nm)
    try:
        if bot.arm is not None and hasattr(bot.arm, "_ctrl") and bot.arm._ctrl is not None:
            r_api = bot.arm._ctrl.robot_api
            dev = getattr(r_api, "_device", None)
            js = getattr(dev, "joint_state", None) if dev is not None else None
            if js is not None and getattr(js, "torques", None) and len(js.torques) > 6:
                tau7 = float(js.torques[6])
    except Exception:
        pass

    g_act = float(snap.gripper.position)
    m.update(
        {
            "t": round(time.perf_counter(), 4),
            "g_cmd": round(float(g_cmd), 1),
            "g_actual": round(g_act, 1),
            "motor_lag_u": round(g_act - float(g_cmd), 1),
            "tau7_nm": round(tau7, 3),
            "temp7_c": round(float(snap.gripper.temperature_c), 1),
            "grasp_z_mm": round(float(snap.arm.grasp_pos_m[2]) * 1000.0, 2) if len(snap.arm.grasp_pos_m) >= 3 else 0.0,
        }
    )
    return m, snap.tactile.left_mn.copy(), snap.tactile.right_mn.copy()


def send_manual_gripper_cmd(bot: RobotPlatform, g_target: float, speed: float = 85.0) -> float:
    """带 6 轴锁存防下坠 + FW108 平滑插值的单步夹爪下发（不移动 J1-J6）。"""
    require_bench_ready(bot)
    g_clamped = float(np.clip(g_target, 0.0, 1000.0))
    if bot.arm is not None and hasattr(bot.arm, "_ctrl") and bot.arm._ctrl is not None:
        ctrl = bot.arm._ctrl
        ctrl.set_gripper_speed(speed)
        ctrl.send_joint_target(joints_deg=None, gripper=g_clamped, speed=20.0, wait_done=False)
    elif bot.gripper is not None:
        bot.gripper.set_position(g_clamped, speed=speed, wait=False)
    return g_clamped


# ----------------------------------------------------------------------
# 跨 Session 自动汇总分析（生成 summary_latest.md + summary_latest.csv）
# ----------------------------------------------------------------------
def generate_summary_reports(bench_dir: Path = RAW_BENCH_DIR, print_console: bool = True) -> Tuple[Path, Path]:
    bench_dir.mkdir(parents=True, exist_ok=True)
    records: List[Dict[str, Any]] = []
    for jf in sorted(bench_dir.glob("session_*.jsonl")):
        for line in jf.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line:
                continue
            try:
                records.append(json.loads(line))
            except Exception:
                continue

    md_path = bench_dir / "summary_latest.md"
    csv_path = bench_dir / "summary_latest.csv"

    # 1. 导出明细 CSV（便于 Excel / Python 快速作图）
    csv_cols = [
        "timestamp", "category_id", "category_label", "object_name", "label", "label_name",
        "g_cmd", "g_actual", "motor_lag_u", "tau7_nm",
        "left_force_mn", "right_force_mn", "effective_force_mn", "peak_taxel_mn",
        "active_taxels", "stress_conc", "zone_front_mn", "zone_mid_mn", "zone_rear_mn",
        "zone_front_ratio", "zone_rear_ratio", "note",
    ]
    with csv_path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=csv_cols)
        w.writeheader()
        for r in records:
            m = r.get("metrics", {}) or {}
            row = {
                "timestamp": r.get("timestamp", ""),
                "category_id": r.get("category_id", ""),
                "category_label": r.get("category_label", ""),
                "object_name": r.get("object_name", ""),
                "label": r.get("label", ""),
                "label_name": r.get("label_name", ""),
                "note": r.get("note", ""),
            }
            for k in csv_cols[6:-1]:
                row[k] = m.get(k, "")
            w.writerow(row)

    # 2. 按 (category_id, label) 聚合生成可读 Markdown 汇总表
    lines: List[str] = [
        "# Alicia-M 真机压触抓取指纹汇总表",
        "",
        f"- 统计时间：`{datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')}`",
        f"- 累计样本数：**{len(records)}** 条（来自 `{bench_dir}` 下全部 `session_*.jsonl`）",
        "",
        "## 一、「刚好夹稳 (`1=GRASPED`)」按 5 大类统计",
        "",
        "| 物体大类 | 样本数 | 有效总力 mN (最小 / 中位 / 最大) | 前/中/后分区均力 mN | 单点峰值 mN (中位) | 有效点数 (中位) | 电机阻力滞后 u (中位) |",
        "| :--- | ---: | :--- | :--- | ---: | ---: | ---: |",
    ]

    grouped_ok: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
    grouped_all: Dict[Tuple[str, int], List[Dict[str, Any]]] = defaultdict(list)
    for r in records:
        cid = str(r.get("category_id", "unknown"))
        lbl = int(r.get("label", 1))
        grouped_all[(cid, lbl)].append(r)
        if lbl == 1:
            grouped_ok[cid].append(r)

    def _stats(vals: List[float]) -> Tuple[float, float, float]:
        if not vals:
            return 0.0, 0.0, 0.0
        a = np.asarray(vals, dtype=np.float64)
        return float(np.min(a)), float(np.median(a)), float(np.max(a))

    cat_order = [v[0] for v in CATEGORIES.values()] + sorted(k for k in grouped_ok if k not in {v[0] for v in CATEGORIES.values()})
    for cid in cat_order:
        items = grouped_ok.get(cid, [])
        if not items:
            continue
        lbl_cn = next((v[1] for v in CATEGORIES.values() if v[0] == cid), cid)
        effs = [float(x["metrics"]["effective_force_mn"]) for x in items]
        pks = [float(x["metrics"]["peak_taxel_mn"]) for x in items]
        acts = [float(x["metrics"]["active_taxels"]) for x in items]
        lags = [float(x["metrics"]["motor_lag_u"]) for x in items]
        zf = float(np.mean([float(x["metrics"].get("zone_front_mn", 0.0)) for x in items]))
        zm = float(np.mean([float(x["metrics"].get("zone_mid_mn", 0.0)) for x in items]))
        zr = float(np.mean([float(x["metrics"].get("zone_rear_mn", 0.0)) for x in items]))
        e_lo, e_md, e_hi = _stats(effs)
        lines.append(
            f"| {lbl_cn} | {len(items)} | `{e_lo:.0f}` / **`{e_md:.0f}`** / `{e_hi:.0f}` | `{zf:.0f} / {zm:.0f} / {zr:.0f}` | `{np.median(pks):.0f}` | `{np.median(acts):.0f}` | `{np.median(lags):+.1f}` |"
        )

    lines.extend([
        "",
        "## 二、三态边界对比（`0=未稳` vs `1=刚好夹稳` vs `2=偏紧变形`）",
        "",
        "| 物体大类 | 状态标签 | 条数 | 有效总力中位 (mN) | 单点峰值中位 (mN) | 有效点数中位 | 电机滞后中位 (u) |",
        "| :--- | :--- | ---: | ---: | ---: | ---: | ---: |",
    ])
    for (cid, lbl), items in sorted(grouped_all.items()):
        lbl_cn = next((v[1] for v in CATEGORIES.values() if v[0] == cid), cid)
        eff_m = float(np.median([float(x["metrics"]["effective_force_mn"]) for x in items]))
        pk_m = float(np.median([float(x["metrics"]["peak_taxel_mn"]) for x in items]))
        ac_m = float(np.median([float(x["metrics"]["active_taxels"]) for x in items]))
        lg_m = float(np.median([float(x["metrics"]["motor_lag_u"]) for x in items]))
        lines.append(
            f"| {lbl_cn} | `{lbl}={LABEL_NAMES.get(lbl, str(lbl))}` | {len(items)} | `{eff_m:.0f}` | `{pk_m:.0f}` | `{ac_m:.0f}` | `{lg_m:+.1f}` |"
        )

    md_text = "\n".join(lines) + "\n"
    md_path.write_text(md_text, encoding="utf-8")
    if print_console:
        print("\n" + md_text)
        print(f"✓ 汇总表已写入: {md_path}")
        print(f"✓ 明细表已写入: {csv_path}\n")
    return md_path, csv_path


# ----------------------------------------------------------------------
# 交互选类与主采集循环
# ----------------------------------------------------------------------
def prompt_object_selection(prev_cat_key: str, prev_obj_name: str) -> Tuple[str, str, str]:
    print("\n================ 切换测试物品 ================")
    for k, (_cid, cn) in CATEGORIES.items():
        mark = " *" if k == prev_cat_key else ""
        print(f"  [{k}] {cn}{mark}")
    raw_k = input(f"选择大类编号 [1-5，直接回车沿用 {prev_cat_key}]: ").strip()
    cat_key = raw_k if raw_k in CATEGORIES else prev_cat_key
    cid, cn = CATEGORIES[cat_key]
    raw_obj = input(f"输入物体简名 [直接回车沿用 '{prev_obj_name}']: ").strip()
    obj_name = raw_obj if raw_obj else prev_obj_name
    print(f"✓ 当前物品: [{cat_key}] {cn} / {obj_name}\n")
    return cat_key, cid, obj_name


def _read_key_nonblocking() -> Optional[str]:
    if sys.platform == "win32":
        import msvcrt

        if not msvcrt.kbhit():
            return None
        ch = msvcrt.getwch()
        if ch in ("\x00", "\xe0"):
            code = msvcrt.getwch()
            return {"H": "UP", "P": "DOWN", "K": "LEFT", "M": "RIGHT"}.get(code, "")
        return ch
    return None


def run_self_test_mock() -> int:
    """无硬件 CI/离线自检：使用 Mock 平台跑通 3 种虚拟物体打标 + 汇总报告生成。"""
    import tempfile

    with tempfile.TemporaryDirectory() as td:
        out_dir = Path(td)
        jsonl_p = out_dir / "session_selftest.jsonl"
        with RobotPlatform.from_profile("mock_robot_dev.yaml") as bot:
            if not bot.connect_with_requirements(BENCH_TASK).ok:
                raise BenchUnavailable("Mock 设备未就绪")
            samples_spec = [
                ("1", "rigid_light", "wood_block", 0, 120.0, 4, 620.0),
                ("1", "rigid_light", "wood_block", 1, 380.0, 6, 596.0),
                ("3", "soft_elastic", "sponge", 1, 640.0, 26, 520.0),
                ("4", "deformable_thin", "paper_cup", 1, 310.0, 14, 580.0),
                ("4", "deformable_thin", "paper_cup", 2, 720.0, 20, 540.0),
            ]
            for ck, cid, obj, lbl, f_mn, n_tax, g_val in samples_spec:
                bot.tactile.set_synthetic_contact(f_mn, active_taxels=n_tax)  # type: ignore[attr-defined]
                send_manual_gripper_cmd(bot, g_val)
                m, l60, r60 = read_full_sample(bot, g_cmd=g_val)
                rec = {
                    "timestamp": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                    "category_key": ck,
                    "category_id": cid,
                    "category_label": CATEGORIES[ck][1],
                    "object_name": obj,
                    "label": lbl,
                    "label_name": LABEL_NAMES[lbl],
                    "note": "self_test",
                    "metrics": m,
                    "left_60_mn": np.round(l60, 1).tolist(),
                    "right_60_mn": np.round(r60, 1).tolist(),
                    "closing_curve": [m],
                }
                with jsonl_p.open("a", encoding="utf-8") as fh:
                    fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
            md_p, csv_p = generate_summary_reports(out_dir, print_console=True)
            assert md_p.exists() and csv_p.exists()
            assert "轻硬物" in md_p.read_text(encoding="utf-8")
            assert "软弹性" in md_p.read_text(encoding="utf-8")
            assert "易形变薄壁" in md_p.read_text(encoding="utf-8")
    print("✓ PASS collect_tactile_grasp_bench.py Mock 自检全部通过！")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Alicia-M 真机手动控爪 + 压触「刚好夹稳」指纹采集工具")
    ap.add_argument("--profile", default="alicia_m_d405_synria.yaml", help="robot_core 整机 YAML 档案")
    ap.add_argument("--arm-port", default="", help="可选覆盖机械臂串口 (如 COM9)")
    ap.add_argument("--tactile-port", default="", help="可选覆盖压触串口 (如 COM8)")
    ap.add_argument("--mock", action="store_true", help="使用无硬件 Mock 平台运行")
    ap.add_argument("--self-test", action="store_true", help="非交互自检（验证采集记录与统计汇总）")
    ap.add_argument("--analyze-only", action="store_true", help="仅汇总分析已有全部样本，不连接真机")
    ap.add_argument("--park-on-exit", action="store_true", help="退出时停泊机械臂（默认保持当前悬停位，方便连续换物）")
    args = ap.parse_args()

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    if args.analyze_only:
        generate_summary_reports(RAW_BENCH_DIR, print_console=True)
        return 0
    if args.self_test:
        return run_self_test_mock()

    profile_name = "mock_robot_dev.yaml" if args.mock else args.profile
    RAW_BENCH_DIR.mkdir(parents=True, exist_ok=True)
    session_file = RAW_BENCH_DIR / f"session_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.jsonl"

    bot = RobotPlatform.from_profile(profile_name)
    arm_ov = {"port": args.arm_port} if args.arm_port else {}
    tac_ov = (
        {"left_port": args.tactile_port, "right_port": args.tactile_port, "left_slave": 1, "right_slave": 2}
        if args.tactile_port
        else {}
    )

    completed = False
    connected = False
    try:
        print(f"[1/2] 正在连接整机档案 [{profile_name}]（机械臂保持当前姿态不动）...")
        connection = bot.connect_with_requirements(
            BENCH_TASK,
            arm_overrides=arm_ov,
            tactile_overrides=tac_ov,
        )
        print("  连接结果:", connection.to_message_report())
        if not connection.ok:
            print("✗ 采集设备未就绪，退出。", connection.reasons, connection.cleanup_errors)
            return 1
        connected = True
        if bot.tactile is None or not bot.tactile.is_connected:
            print("⚠ 警告：未检测到在线压触传感器！请检查 COM8 后重试。")
            return 1

        # 张开夹爪到 950 并做一次空载归零
        g_cmd = send_manual_gripper_cmd(bot, 950.0, speed=140.0)
        time.sleep(0.55)
        require_bench_ready(bot)
        bot.zero_tactile(wait_s=0.4)

        cat_key, cat_id, obj_name = prompt_object_selection("3", "sponge")
        print(
            "================= 单键操作说明（请切英文输入法，或直接用方向键）=================\n"
            "  [A / ←] 细闭 -12u    [S / ↓] 轻闭 -16u    [D / →] 快闭 -35u\n"
            "  [W / ↑] 微松 +16u    [Space] 张开至 950（换下一次）   [Z] 压触归零\n"
            "  [1 / Enter] 标为「刚好夹稳」  [0] 标为「未稳会滑」  [2] 标为「偏紧变形」\n"
            "  [N] 换物体类别/名称   [R] 立刻看汇总表   [Q / Esc] 保存并退出\n"
            "================================================================================="
        )
        print(f"本次原始数据将持续追加至: {session_file}\n")

        closing_curve: List[Dict[str, Any]] = []
        saved_count = 0
        last_curve_t = 0.0
        last_print_t = 0.0

        while not _STOP_REQUESTED:
            now = time.perf_counter()
            m, l60, r60 = read_full_sample(bot, g_cmd)

            # 硬安全保护：过温或绝对过载自动微松保护
            if m["temp7_c"] > 65.0 or m["effective_force_mn"] > 6500.0:
                g_cmd = send_manual_gripper_cmd(bot, min(1000.0, m["g_actual"] + 45.0), speed=140.0)
                print(f"\n⚠ [硬件安全保护] T={m['temp7_c']:.1f}°C F={m['effective_force_mn']:.0f}mN，已自动泄压至 {g_cmd:.0f}！")

            if now - last_curve_t >= 0.08:
                closing_curve.append(m)
                if len(closing_curve) > 400:
                    closing_curve.pop(0)
                last_curve_t = now

            if now - last_print_t >= 0.10:
                status_line = (
                    f"\r[{cat_key}:{obj_name}] g={m['g_actual']:5.1f}(cmd {m['g_cmd']:5.1f} lag{m['motor_lag_u']:+5.1f}) "
                    f"| L={m['left_force_mn']:5.0f} R={m['right_force_mn']:5.0f} eff={m['effective_force_mn']:5.0f}mN "
                    f"| 前/中/后={m['zone_front_mn']:.0f}/{m['zone_mid_mn']:.0f}/{m['zone_rear_mn']:.0f} "
                    f"| 峰={m['peak_taxel_mn']:4.0f} 点={m['active_taxels']:2d} | τ7={m['tau7_nm']:+.2f}Nm {m['temp7_c']:.0f}°C "
                    f"[已录 {saved_count}]  "
                )
                sys.stdout.write(status_line)
                sys.stdout.flush()
                last_print_t = now

            k = _read_key_nonblocking()
            if k is None:
                time.sleep(0.02)
                continue

            ku = k.upper() if len(k) == 1 else k
            if ku in ("Q", "\x1b"):
                print("\n正在退出并生成汇总统计表...")
                break
            elif ku in ("A", "LEFT"):
                g_cmd = send_manual_gripper_cmd(bot, g_cmd - 12.0, speed=75.0)
            elif ku in ("S", "DOWN"):
                g_cmd = send_manual_gripper_cmd(bot, g_cmd - 16.0, speed=85.0)
            elif ku in ("D", "RIGHT"):
                g_cmd = send_manual_gripper_cmd(bot, g_cmd - 35.0, speed=110.0)
            elif ku in ("W", "UP"):
                g_cmd = send_manual_gripper_cmd(bot, g_cmd + 16.0, speed=95.0)
            elif k == " ":
                g_cmd = send_manual_gripper_cmd(bot, 950.0, speed=150.0)
                closing_curve.clear()
                print("\n→ 夹爪已张开至 950（已清空本次闭合曲线，可放下一个物体）")
            elif ku == "Z":
                require_bench_ready(bot)
                bot.zero_tactile(wait_s=0.35)
                print("\n→ 压触已执行动态归零")
            elif ku == "N":
                cat_key, cat_id, obj_name = prompt_object_selection(cat_key, obj_name)
                closing_curve.clear()
            elif ku == "R":
                print("")
                generate_summary_reports(RAW_BENCH_DIR, print_console=True)
            elif k in ("0", "1", "2", "\r", "\n"):
                require_bench_ready(bot)
                lbl = 1 if k in ("\r", "\n") else int(k)
                rec = {
                    "timestamp": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                    "category_key": cat_key,
                    "category_id": cat_id,
                    "category_label": CATEGORIES[cat_key][1],
                    "object_name": obj_name,
                    "label": lbl,
                    "label_name": LABEL_NAMES[lbl],
                    "note": "",
                    "metrics": m,
                    "left_60_mn": np.round(l60, 1).tolist(),
                    "right_60_mn": np.round(r60, 1).tolist(),
                    "closing_curve": list(closing_curve),
                }
                with session_file.open("a", encoding="utf-8") as fh:
                    fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
                saved_count += 1
                print(
                    f"\n✓ 已记录 #{saved_count} [{cat_id}/{obj_name}] → {lbl}={LABEL_NAMES[lbl]} | "
                    f"g={m['g_actual']:.1f} (lag {m['motor_lag_u']:+.1f}) | eff={m['effective_force_mn']:.0f}mN "
                    f"(前/中/后={m['zone_front_mn']:.0f}/{m['zone_mid_mn']:.0f}/{m['zone_rear_mn']:.0f}) | "
                    f"峰={m['peak_taxel_mn']:.0f}mN 点数={m['active_taxels']} | 曲线帧={len(closing_curve)}"
                )

        if saved_count > 0:
            generate_summary_reports(RAW_BENCH_DIR, print_console=True)
        completed = True
        return 0
    except BenchUnavailable as exc:
        print(f"采集中断：{exc}")
        return 1
    finally:
        park = False
        try:
            if completed and not _STOP_REQUESTED:
                send_manual_gripper_cmd(bot, 950.0, speed=140.0)
                time.sleep(0.35)
                park = bool(args.park_on_exit) and bot.check_readiness(BENCH_TASK).ok
        except BenchUnavailable as exc:
            print(f"跳过退出动作：{exc}")
        finally:
            if connected:
                bot.disconnect(park_first=park)


if __name__ == "__main__":
    raise SystemExit(main())
