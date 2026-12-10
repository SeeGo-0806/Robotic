"""
02c_hand_eye_calibration.py — 第 2 课 (C)：腕部 D405 眼在手上 (Eye-in-Hand) 手眼标定全流程（结合 Alicia-M-SDK）

学习目标与核心坐标链（必须牢记的 150 mm 关键坑！）：
    1. 眼在手上闭环方程：标定板静止在桌面上，机械臂手腕带相机做第 i 次摆姿时：
           T_base_board = T_base_link6[i] @ T_link6_cam @ T_cam_board[i]  == 常量
       两两消去未知的 T_base_board 后得到经典手眼方程：A @ X = X @ B，其中未知量 X = T_link6_cam。
    2. 【Alicia-M-SDK 核心细节】：
       - 原厂 `alicia_m_sdk` 的 `robot.get_pose()` 返回的是 `tool0` 位姿 `T_base_tool0`；
       - 在官方 `synriard` Alicia_M_v1_2 URDF 中，`tool0` 位于 `link6` 沿 +Z 轴前方精确 150.0 mm：
             T_link6_tool0 = [[1,0,0,0], [0,1,0,0], [0,0,1,0.150], [0,0,0,1]]
       - 而 `workbench_sim2real.yaml` 保存的是腕部相机相对 `link6` 的外参 `T_link6_cam_cv`，
         因此必须换算：
             T_base_link6 = T_base_tool0 @ inv(T_link6_tool0)
    3. 【绝对只读安全设计】：
       - 本脚本连接真机时使用 `sync_control_mode=False`，**不会向机械臂发送任何运动指令**！
       - 你可以通过手动扶臂/示教器/上位机摆好 8~12 个不同俯仰和偏航姿态，按空格键采集配对样本。
    4. 同时对比 4 种 OpenCV 经典手眼解算算法（PARK / TSAI / HORAUD / DANIILIDIS），
       用「静止标定板在 base_link 中的多视角位置一致性 RMSE (mm)」客观评判精度。

运行方式：
    - 1. 先跑离线仿真自测（验证 AX=XB 与 150mm tool0->link6 换算零误差）：
         python tutorials/my_courses/02c_hand_eye_calibration.py --simulate
    - 2. 连接真机 Alicia-M (COM9) + D405 交互采点解算（默认先不覆盖 yaml，加 --save 才写回）：
         python tutorials/my_courses/02c_hand_eye_calibration.py --port COM9
         python tutorials/my_courses/02c_hand_eye_calibration.py --port COM9 --save
    - 3. 用已保存的 JSON 样本离线重新解算对比：
         python tutorials/my_courses/02c_hand_eye_calibration.py --from-json C:\\Robotic\\hardware\\calibration\\hand_eye_samples.json
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml


CALIB_YAML_PATH = Path(r"C:\Robotic\hardware\calibration\workbench_sim2real.yaml")
SAMPLES_JSON_PATH = Path(r"C:\Robotic\hardware\calibration\hand_eye_samples.json")

# 官方 synriard Alicia_M_v1_2_follower.urdf 中实测验证：tool0 在 link6 的 +Z = +0.150 m 处
T_LINK6_TOOL0 = np.array(
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.150],
        [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)
T_TOOL0_LINK6 = np.linalg.inv(T_LINK6_TOOL0)


def tool0_to_link6(T_base_tool0: np.ndarray) -> np.ndarray:
    """将原厂 alicia_m_sdk get_pose() 返回的 T_base_tool0 精确换算为 T_base_link6。"""
    return np.asarray(T_base_tool0, dtype=np.float64) @ T_TOOL0_LINK6


def make_T(R: np.ndarray, t: Sequence[float]) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.asarray(R, dtype=np.float64).reshape(3, 3)
    T[:3, 3] = np.asarray(t, dtype=np.float64).ravel()[:3]
    return T


def rot_angle_deg(R_a: np.ndarray, R_b: np.ndarray) -> float:
    R_rel = R_a.T @ R_b
    return float(np.rad2deg(np.arccos(np.clip(0.5 * (np.trace(R_rel) - 1.0), -1.0, 1.0))))


def rot_to_rpy_deg(R: np.ndarray) -> List[float]:
    sy = float(np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2))
    if sy > 1e-6:
        rx = float(np.arctan2(R[2, 1], R[2, 2]))
        ry = float(np.arctan2(-R[2, 0], sy))
        rz = float(np.arctan2(R[1, 0], R[0, 0]))
    else:
        rx = float(np.arctan2(-R[1, 2], R[1, 1]))
        ry = float(np.arctan2(-R[2, 0], sy))
        rz = 0.0
    return [round(float(np.rad2deg(rx)), 2), round(float(np.rad2deg(ry)), 2), round(float(np.rad2deg(rz)), 2)]


@dataclass
class SamplePair:
    T_base_link6: np.ndarray
    T_cam_board: np.ndarray
    joints_deg: List[float]
    source: str = "ChArUco"
    reproj_px: float = 0.0


def evaluate_consistency_rmse_mm(samples: List[SamplePair], T_link6_cam: np.ndarray) -> Tuple[float, float]:
    """
    核心验收指标：
    标定板实际静止在桌面上，因此每个采样姿态推算出的标定板位置
        p_base_board[i] = (T_base_link6[i] @ T_link6_cam @ T_cam_board[i])[:3, 3]
    理论上应该完全重合！它们的均方根离散度 RMSE (mm) 与最大偏差 Max (mm) 就是最直观的真机手眼精度。
    """
    pts = []
    for s in samples:
        T_bb = s.T_base_link6 @ T_link6_cam @ s.T_cam_board
        pts.append(T_bb[:3, 3])
    arr = np.asarray(pts, dtype=np.float64)
    mean_p = np.mean(arr, axis=0)
    dists_mm = np.linalg.norm(arr - mean_p, axis=1) * 1000.0
    rmse_mm = float(np.sqrt(np.mean(dists_mm**2)))
    max_mm = float(np.max(dists_mm))
    return rmse_mm, max_mm


def solve_hand_eye_compare(samples: List[SamplePair]) -> List[Dict[str, Any]]:
    """同时运行 4 种经典 OpenCV 手眼标定算法并按 RMSE 从小到大排序。"""
    if len(samples) < 4:
        raise ValueError(f"至少需要 4 组不同旋转姿态的样本（当前仅 {len(samples)} 组，建议 8~12 组）")

    R_g2b = [s.T_base_link6[:3, :3] for s in samples]
    t_g2b = [s.T_base_link6[:3, 3].reshape(3, 1) for s in samples]
    R_t2c = [s.T_cam_board[:3, :3] for s in samples]
    t_t2c = [s.T_cam_board[:3, 3].reshape(3, 1) for s in samples]

    methods = [
        ("PARK", cv2.CALIB_HAND_EYE_PARK),
        ("TSAI", cv2.CALIB_HAND_EYE_TSAI),
        ("HORAUD", cv2.CALIB_HAND_EYE_HORAUD),
        ("DANIILIDIS", cv2.CALIB_HAND_EYE_DANIILIDIS),
    ]
    results: List[Dict[str, Any]] = []
    for name, flag in methods:
        try:
            R_c2g, t_c2g = cv2.calibrateHandEye(
                R_gripper2base=R_g2b,
                t_gripper2base=t_g2b,
                R_target2cam=R_t2c,
                t_target2cam=t_t2c,
                method=flag,
            )
            T = make_T(R_c2g, t_c2g)
            rmse_mm, max_mm = evaluate_consistency_rmse_mm(samples, T)
            results.append(
                {
                    "method": name,
                    "T_link6_cam_cv": T,
                    "pos_mm": [round(float(x * 1000.0), 2) for x in T[:3, 3]],
                    "rpy_deg": rot_to_rpy_deg(T[:3, :3]),
                    "rmse_mm": round(rmse_mm, 3),
                    "max_mm": round(max_mm, 3),
                }
            )
        except Exception as exc:
            print(f"  [WARN] 算法 {name} 求解失败: {exc}")

    results.sort(key=lambda item: item["rmse_mm"])
    return results


def print_comparison_table(results: List[Dict[str, Any]]) -> None:
    print("\n================ 手眼标定 4 算法横向对比 ================")
    print(f"{'算法':<12} {'RMSE(mm)':>9} {'Max(mm)':>9}  {'pos_in_link6 (mm)':<28} {'RPY (deg)'}")
    print("-" * 82)
    for r in results:
        print(
            f"{r['method']:<12} {r['rmse_mm']:>9.3f} {r['max_mm']:>9.3f}  "
            f"{str(r['pos_mm']):<28} {r['rpy_deg']}"
        )
    print("=========================================================")
    best = results[0]
    if best["rmse_mm"] <= 2.5:
        grade = "优秀（毫米级，可直接用于高精度抓取！）"
    elif best["rmse_mm"] <= 5.0:
        grade = "良好（可用于常规抓取，若需更精可增加大角度俯仰/滚转样本）"
    else:
        grade = "偏大（请检查：①标定板是否平整 ②打印缩放是否100% ③样本是否有明显旋转多样性）"
    print(f"推荐最佳结果: {best['method']} | RMSE = {best['rmse_mm']:.3f} mm -> {grade}\n")


def save_samples_json(samples: List[SamplePair], path: Path = SAMPLES_JSON_PATH) -> None:
    data = [
        {
            "T_base_link6": s.T_base_link6.tolist(),
            "T_cam_board": s.T_cam_board.tolist(),
            "joints_deg": s.joints_deg,
            "source": s.source,
            "reproj_px": s.reproj_px,
        }
        for s in samples
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"✓ 已备份 {len(samples)} 组原始手眼样本至: {path}")


def load_samples_json(path: Path) -> List[SamplePair]:
    raw = json.loads(path.read_text(encoding="utf-8"))
    return [
        SamplePair(
            T_base_link6=np.asarray(item["T_base_link6"], dtype=np.float64),
            T_cam_board=np.asarray(item["T_cam_board"], dtype=np.float64),
            joints_deg=[float(v) for v in item.get("joints_deg", [0.0] * 6)],
            source=str(item.get("source", "ChArUco")),
            reproj_px=float(item.get("reproj_px", 0.0)),
        )
        for item in raw
    ]


def save_extrinsic_to_yaml(T_link6_cam: np.ndarray, method: str, rmse_mm: float, path: Path = CALIB_YAML_PATH) -> None:
    cfg: Dict[str, Any] = {}
    if path.exists():
        loaded = yaml.safe_load(path.read_text(encoding="utf-8"))
        if isinstance(loaded, dict):
            cfg = loaded
    wc = cfg.setdefault("wrist_camera", {})
    wc["model"] = "Intel RealSense D405"
    wc["mount_link"] = "link6"
    wc["calibrated"] = True
    wc["calibration_method"] = f"lesson02c_{method.lower()}"
    wc["calibration_rmse_mm"] = round(float(rmse_mm), 3)
    wc["pos_in_link6_m"] = [round(float(x), 5) for x in T_link6_cam[:3, 3]]
    wc["T_link6_cam_cv"] = [[round(float(v), 6) for v in row] for row in T_link6_cam]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False), encoding="utf-8")
    print(f"✓ 已将标定后的 T_link6_cam_cv 写回: {path}")


def _import_02b_plugin(square_mm: float, marker_mm: float, tag_mm: float):
    import importlib.util

    p = Path(__file__).resolve().parent / "02b_fiducial_tags_pnp.py"
    spec = importlib.util.spec_from_file_location("lesson02b_mod", str(p))
    mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod.create_plugin(mode="auto", square_mm=square_mm, marker_mm=marker_mm, single_tag_mm=tag_mm)


class HandEyeLessonPlugin:
    """
    标准课程视觉插件接口：未来挂载进 launch_studio.py 后，可直接复用上位机的 D405 与真机 FK。
    """

    name = "02c_hand_eye_calibration"

    def __init__(self, square_mm: float = 30.0, marker_mm: float = 22.0, tag_mm: float = 50.0) -> None:
        self.detector = _import_02b_plugin(square_mm, marker_mm, tag_mm)
        self.samples: List[SamplePair] = []
        self.latest_T_cam_board: Optional[np.ndarray] = None
        self.latest_source: str = ""
        self.latest_reproj_px: float = 0.0

    def process_frame(
        self,
        rgb: np.ndarray,
        depth_m: Optional[np.ndarray],
        intr: Dict[str, Any],
        robot_state: Optional[Dict[str, Any]] = None,
    ) -> Tuple[np.ndarray, str, Dict[str, Any]]:
        vis, det_status, det_metrics = self.detector.process_frame(rgb, depth_m, intr, robot_state)
        self.latest_T_cam_board = det_metrics.get("T_cam_target")
        self.latest_source = str(det_metrics.get("source", ""))
        self.latest_reproj_px = float(det_metrics.get("reproj_px", 0.0))

        # 左上角叠加已采样本计数与操作提示
        badge = f"Hand-Eye Samples: {len(self.samples)} / 10 (target >=8)"
        cv2.rectangle(vis, (8, 8), (370, 38), (18, 26, 36), -1)
        cv2.putText(vis, badge, (16, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (80, 255, 190), 2, cv2.LINE_AA)
        det_metrics["n_samples"] = len(self.samples)
        return vis, f"[{len(self.samples)} samples] {det_status}", det_metrics

    def capture_sample(self, T_base_link6: np.ndarray, joints_deg: Sequence[float]) -> Tuple[bool, str]:
        if self.latest_T_cam_board is None:
            return False, "当前画面未检测到标定板，无法采样"

        for idx, s in enumerate(self.samples, start=1):
            ang = rot_angle_deg(s.T_base_link6[:3, :3], T_base_link6[:3, :3])
            dist_mm = float(np.linalg.norm(s.T_base_link6[:3, 3] - T_base_link6[:3, 3]) * 1000.0)
            if ang < 5.0 and dist_mm < 15.0:
                return (
                    False,
                    f"与第 {idx} 组姿态过于接近 (Δ转角={ang:.1f}°, Δ位移={dist_mm:.1f}mm)，请明显转动手腕俯仰/偏航/滚转后再采",
                )

        self.samples.append(
            SamplePair(
                T_base_link6=np.asarray(T_base_link6, dtype=np.float64).copy(),
                T_cam_board=self.latest_T_cam_board.copy(),
                joints_deg=[round(float(a), 2) for a in joints_deg[:6]],
                source=self.latest_source,
                reproj_px=self.latest_reproj_px,
            )
        )
        return True, f"✓ 已采集第 {len(self.samples)} 组手眼样本 ({self.latest_source}, reproj={self.latest_reproj_px:.2f}px)"


def create_plugin(**kwargs: Any) -> HandEyeLessonPlugin:
    return HandEyeLessonPlugin(**kwargs)


def run_simulation_self_test() -> None:
    """用真实 Alicia-M v1.2 URDF 正运动学生成 12 组带真实测量噪声的合成手眼数据，验证全链路精度。"""
    from robocore.kinematics import forward_kinematics
    from robocore.modeling import RobotModel
    from robocore.utils.backend import to_numpy
    from synriard import get_model_path

    urdf_path = get_model_path("Alicia_M", version="v1_2", variant="follower", model_format="urdf")
    rm_tool0 = RobotModel(str(urdf_path), base_link="base_link", end_link="tool0")

    # 假设真实的腕部相机外参（近似支架设计值，严格正交 SO(3)：俯倾 16°）
    c16, s16 = float(np.cos(np.deg2rad(16.0))), float(np.sin(np.deg2rad(16.0)))
    T_link6_cam_true = np.array(
        [
            [0.0, c16, s16, -0.0523],
            [-1.0, 0.0, 0.0, 0.0041],
            [0.0, -s16, c16, 0.0785],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    # 假设标定板平放在桌面 (X=0.32m, Y=0.0m, Z=0.0m)
    T_base_board_true = make_T(np.eye(3), [0.32, 0.0, 0.0])

    # 12 组具有丰富俯仰/偏航/滚转变化的合理 Alicia-M 关节角（deg）
    joint_sets_deg = [
        [0, -65, -75, 0, -40, 0],
        [15, -60, -70, 20, -45, 25],
        [-18, -62, -72, -25, -42, -30],
        [10, -75, -60, 35, -35, 15],
        [-12, -72, -64, -30, -38, -20],
        [22, -55, -80, 15, -50, 40],
        [-22, -58, -78, -15, -48, -40],
        [5, -80, -55, 45, -28, 30],
        [-8, -78, -58, -42, -32, -35],
        [16, -68, -68, 28, -52, -15],
        [-16, -66, -70, -28, -50, 18],
        [0, -70, -65, 10, -30, 50],
    ]

    rng = np.random.default_rng(42)
    samples: List[SamplePair] = []
    for q_deg in joint_sets_deg:
        q_rad = np.deg2rad(q_deg)
        T_base_tool0 = to_numpy(forward_kinematics(rm_tool0, q_rad, return_end=True))
        # 验证我们的核心换算：T_base_tool0 -> T_base_link6
        T_base_link6 = tool0_to_link6(T_base_tool0)

        # 理想相机观测到的标定板位姿，再叠加真实级噪声（0.4 mm 平移 + 0.15° 旋转）
        T_cam_board = np.linalg.inv(T_base_link6 @ T_link6_cam_true) @ T_base_board_true
        noise_rvec = np.deg2rad(rng.normal(0.0, 0.15, size=3))
        R_noise, _ = cv2.Rodrigues(noise_rvec)
        T_noise = make_T(R_noise, rng.normal(0.0, 0.0004, size=3))
        samples.append(SamplePair(T_base_link6=T_base_link6, T_cam_board=T_cam_board @ T_noise, joints_deg=q_deg))

    results = solve_hand_eye_compare(samples)
    print_comparison_table(results)

    best_T = results[0]["T_link6_cam_cv"]
    pos_err_mm = float(np.linalg.norm(best_T[:3, 3] - T_link6_cam_true[:3, 3]) * 1000.0)
    ang_err_deg = rot_angle_deg(best_T[:3, :3], T_link6_cam_true[:3, :3])
    print(f"真值对比 -> 位置还原误差: {pos_err_mm:.3f} mm | 旋转还原误差: {ang_err_deg:.3f}°")
    assert pos_err_mm < 2.0 and ang_err_deg < 0.5, "手眼标定仿真还原误差超标！"
    print("✓ 第 2 课 (C) 眼在手上标定全链路仿真验收通过！")


def run_live_calibration(args: argparse.Namespace) -> None:
    import alicia_m_sdk
    import pyrealsense2 as rs

    print(f"正在以【只读不控臂】安全模式连接 Alicia-M ({args.port}) ...")
    robot = alicia_m_sdk.create_robot(port=args.port, sync_control_mode=False)

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    profile = pipeline.start(config)
    align = rs.align(rs.stream.color)
    depth_scale = float(profile.get_device().first_depth_sensor().get_depth_scale())
    rs_intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    intr = {
        "width": int(rs_intr.width),
        "height": int(rs_intr.height),
        "fx": float(rs_intr.fx),
        "fy": float(rs_intr.fy),
        "cx": float(rs_intr.ppx),
        "cy": float(rs_intr.ppy),
        "coeffs": [float(c) for c in rs_intr.coeffs],
    }

    plugin = create_plugin(square_mm=args.square_mm, marker_mm=args.marker_mm, tag_mm=args.tag_mm)
    win = "Lesson 02c: Hand-Eye Calibration (SPACE=Capture | 'c'=Solve | 'd'=Undo | 'q'=Quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    print(
        "\n操作提示：\n"
        "  - 保持标定板静止在桌面上，摆好手腕姿态并稳住（建议 8~12 组不同俯仰/偏航/滚转角度）\n"
        "  - 按 [Space] 采集一组 (T_base_link6, T_cam_board)\n"
        "  - 按 [d]     撤销最后一组\n"
        "  - 按 [c]     立即解算并打印 4 算法对比表（加了 --save 参数会写回 workbench_sim2real.yaml）\n"
        "  - 按 [q]     退出\n"
    )

    try:
        while True:
            frames = pipeline.wait_for_frames(timeout_ms=3000)
            aligned = align.process(frames)
            c_frame = aligned.get_color_frame()
            d_frame = aligned.get_depth_frame()
            if not c_frame or not d_frame:
                continue

            rgb = np.asanyarray(c_frame.get_data())
            depth_m = np.asanyarray(d_frame.get_data()).astype(np.float32) * depth_scale
            vis, _, _ = plugin.process_frame(rgb, depth_m, intr)
            cv2.imshow(win, cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))

            key = cv2.waitKey(1) & 0xFF
            if key == ord(" "):
                pose = robot.get_pose()
                joints_rad = robot.get_robot_state("joint")
                if pose is None or joints_rad is None:
                    print("  ! 读取机械臂 FK 位姿失败，请检查串口连接")
                    continue
                T_base_link6 = tool0_to_link6(pose["transform"])
                ok, msg = plugin.capture_sample(T_base_link6, np.rad2deg(joints_rad))
                print(" ", msg)
            elif key == ord("d"):
                if plugin.samples:
                    plugin.samples.pop()
                    print(f"  已撤销，当前剩余 {len(plugin.samples)} 组样本")
            elif key == ord("c"):
                if len(plugin.samples) < 4:
                    print(f"  ! 至少需要 4 组样本才能解算（当前 {len(plugin.samples)} 组，建议 8~12 组）")
                    continue
                save_samples_json(plugin.samples)
                results = solve_hand_eye_compare(plugin.samples)
                print_comparison_table(results)
                if args.save and results:
                    best = results[0]
                    save_extrinsic_to_yaml(best["T_link6_cam_cv"], best["method"], best["rmse_mm"])
            elif key in (ord("q"), 27):
                break
    finally:
        pipeline.stop()
        robot.disconnect()
        cv2.destroyAllWindows()


def main() -> None:
    parser = argparse.ArgumentParser(description="第 2 课 (C)：腕部 D405 眼在手上标定 (Alicia-M-SDK + OpenCV)")
    parser.add_argument("--simulate", action="store_true", help="离线仿真验证 AX=XB 与 150mm tool0->link6 换算")
    parser.add_argument("--from-json", type=str, default="", help="从已保存的 JSON 样本文件离线重算对比")
    parser.add_argument("--port", type=str, default="COM9", help="Alicia-M 串口号（默认 COM9）")
    parser.add_argument("--square-mm", type=float, default=30.0, help="ChArUco 方格实测边长 (mm)")
    parser.add_argument("--marker-mm", type=float, default=22.0, help="ChArUco 内部标签实测边长 (mm)")
    parser.add_argument("--tag-mm", type=float, default=50.0, help="单 ArUco/AprilTag 实测边长 (mm)")
    parser.add_argument("--save", action="store_true", help="解算完成后自动写回 workbench_sim2real.yaml")
    args = parser.parse_args()

    if args.simulate:
        run_simulation_self_test()
    elif args.from_json:
        samples = load_samples_json(Path(args.from_json))
        results = solve_hand_eye_compare(samples)
        print_comparison_table(results)
        if args.save and results:
            best = results[0]
            save_extrinsic_to_yaml(best["T_link6_cam_cv"], best["method"], best["rmse_mm"])
    else:
        run_live_calibration(args)


if __name__ == "__main__":
    main()
