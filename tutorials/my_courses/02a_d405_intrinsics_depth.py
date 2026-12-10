"""
02a_d405_intrinsics_depth.py — 第 2 课 (A)：RealSense D405 内参 K、畸变系数、RGB-Depth 对齐与 3D 反投影

学习目标：
    1. 亲眼看到 D405 出厂内参矩阵 K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]] 与畸变系数 coeffs。
    2. 理解为什么必须用 `rs.align(rs.stream.color)` 把深度图对齐到彩色图像素坐标系。
    3. 掌握像素 (u, v) + 深度 Z -> OpenCV 相机 3D 坐标 (X, Y, Z) 的针孔反投影公式，
       并与 `rs.rs2_deproject_pixel_to_point` 官方函数交叉比对。
    4. 统一提供 `create_plugin()` + `process_frame(...)` 标准接口，未来可直接挂载进 `launch_studio.py`。

运行方式（先关闭桌面 RealSense.Viewer.exe）：
    - 连接真实 D405（默认）：python tutorials/my_courses/02a_d405_intrinsics_depth.py
    - 无相机离线自测模式  ：python tutorials/my_courses/02a_d405_intrinsics_depth.py --offline

交互操作：
    - 鼠标左键点击左图（RGB）任意位置：实时测量该点在相机坐标系下的 3D 坐标 (X, Y, Z)（单位：mm）
    - 按 's' 键保存当前画面与内参快照到 C:\\Robotic\\hardware\\calibration\\d405_intrinsics_snapshot.yaml
    - 按 'q' 或 'Esc' 退出
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np
import yaml


def unproject_pinhole(
    u: float,
    v: float,
    depth_m: np.ndarray,
    intr: Dict[str, Any],
    patch_radius: int = 2,
    min_depth_m: float = 0.05,
    max_depth_m: float = 2.0,
) -> Optional[np.ndarray]:
    """
    核心针孔反投影公式（OpenCV 光学坐标系：+X右, +Y下, +Z前，单位：米）：
        X = (u - cx) * Z / fx
        Y = (v - cy) * Z / fy
        Z = 局部 (2r+1)x(2r+1) 窗口内有效深度的中位数（抑制单像素深度噪点/空洞）
    """
    h, w = depth_m.shape
    ui = int(np.clip(round(u), 0, w - 1))
    vi = int(np.clip(round(v), 0, h - 1))
    r = max(0, int(patch_radius))
    patch = depth_m[max(0, vi - r) : min(h, vi + r + 1), max(0, ui - r) : min(w, ui + r + 1)]
    valid = patch[np.isfinite(patch) & (patch >= min_depth_m) & (patch <= max_depth_m)]
    if valid.size == 0:
        return None
    z = float(np.median(valid))
    x = (float(u) - float(intr["cx"])) * z / float(intr["fx"])
    y = (float(v) - float(intr["cy"])) * z / float(intr["fy"])
    return np.array([x, y, z], dtype=np.float64)


def colorize_depth(depth_m: np.ndarray, min_mm: float = 70.0, max_mm: float = 550.0) -> np.ndarray:
    """将 D405 深度图（米）转为 Turbo 伪彩色 RGB 图（D405 最佳范围 70~500 mm）。"""
    d_mm = depth_m * 1000.0
    valid = np.isfinite(d_mm) & (d_mm > 20.0) & (d_mm < 2500.0)
    norm = np.clip((d_mm - min_mm) / max(1.0, max_mm - min_mm), 0.0, 1.0)
    u8 = (norm * 255.0).astype(np.uint8)
    bgr = cv2.applyColorMap(u8, cv2.COLORMAP_TURBO)
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    rgb[~valid] = (20, 24, 30)
    return rgb


class D405IntrinsicsDepthPlugin:
    """
    标准课程视觉插件接口（独立运行 & 未来挂载 launch_studio.py 共用同一份代码）：
        process_frame(rgb, depth_m, intr, robot_state=None) -> (annotated_rgb, status_text, metrics)
    """

    name = "02a_d405_intrinsics_depth"

    def __init__(self) -> None:
        self.probe_uv: Optional[Tuple[int, int]] = None

    def set_probe_pixel(self, u: int, v: int) -> None:
        self.probe_uv = (int(u), int(v))

    def process_frame(
        self,
        rgb: np.ndarray,
        depth_m: np.ndarray,
        intr: Dict[str, Any],
        robot_state: Optional[Dict[str, Any]] = None,
    ) -> Tuple[np.ndarray, str, Dict[str, Any]]:
        vis = rgb.copy()
        h, w = vis.shape[:2]
        u, v = self.probe_uv if self.probe_uv is not None else (w // 2, h // 2)
        u = int(np.clip(u, 0, w - 1))
        v = int(np.clip(v, 0, h - 1))

        # 绘制主点 (cx, cy) 淡青色十字
        cx, cy = int(round(float(intr["cx"]))), int(round(float(intr["cy"])))
        cv2.drawMarker(vis, (cx, cy), (0, 220, 220), cv2.MARKER_CROSS, 14, 1)
        cv2.putText(vis, "principal(cx,cy)", (cx + 6, cy - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 220), 1)

        # 绘制当前测距点
        pt3d = unproject_pinhole(u, v, depth_m, intr, patch_radius=2)
        cv2.circle(vis, (u, v), 6, (255, 220, 0), 2)
        cv2.drawMarker(vis, (u, v), (255, 80, 80), cv2.MARKER_TILTED_CROSS, 12, 2)

        metrics: Dict[str, Any] = {"u": u, "v": v, "valid": pt3d is not None}
        if pt3d is not None:
            x_mm, y_mm, z_mm = pt3d * 1000.0
            in_sweet_spot = 70.0 <= z_mm <= 500.0
            zone_tag = "OK (D405 sweet spot 70-500mm)" if in_sweet_spot else "WARN (outside 70-500mm)"
            color = (60, 255, 120) if in_sweet_spot else (255, 160, 60)
            status = f"Pixel({u},{v}) -> Cam3D: X={x_mm:+.1f}, Y={y_mm:+.1f}, Z={z_mm:.1f} mm | {zone_tag}"
            metrics.update({"x_mm": float(x_mm), "y_mm": float(y_mm), "z_mm": float(z_mm), "in_sweet_spot": in_sweet_spot})
            cv2.putText(
                vis,
                f"({x_mm:+.1f}, {y_mm:+.1f}, {z_mm:.1f}) mm",
                (min(u + 10, w - 260), max(v - 10, 24)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                color,
                2,
                cv2.LINE_AA,
            )
        else:
            status = f"Pixel({u},{v}) -> 深度无效（距离 <50mm、过暗或反光空洞）"

        # 底部状态条
        cv2.rectangle(vis, (0, h - 30), (w, h), (18, 22, 28), -1)
        cv2.putText(vis, status, (10, h - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (240, 245, 250), 1, cv2.LINE_AA)
        return vis, status, metrics


def create_plugin() -> D405IntrinsicsDepthPlugin:
    """供 launch_studio.py 外部课程插件加载器调用的统一工厂函数。"""
    return D405IntrinsicsDepthPlugin()


def make_offline_synthetic_frame(w: int = 640, h: int = 480) -> Tuple[np.ndarray, np.ndarray, Dict[str, Any]]:
    """生成离线仿真帧，便于无相机时验证反投影数学公式。"""
    intr = {
        "width": w,
        "height": h,
        "fx": 390.0,
        "fy": 390.0,
        "cx": w / 2.0,
        "cy": h / 2.0,
        "coeffs": [0.0, 0.0, 0.0, 0.0, 0.0],
        "model": "SyntheticPinhole",
        "depth_scale": 0.0001,
    }
    rgb = np.full((h, w, 3), (38, 44, 54), dtype=np.uint8)
    for x in range(0, w, 40):
        cv2.line(rgb, (x, 0), (x, h), (58, 66, 78), 1)
    for y in range(0, h, 40):
        cv2.line(rgb, (0, y), (w, y), (58, 66, 78), 1)
    cv2.rectangle(rgb, (220, 160), (420, 320), (80, 180, 240), -1)
    cv2.putText(rgb, "Synthetic Box (Z=250mm)", (230, 245), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (15, 20, 28), 2)

    # 桌面在 Z = 0.35m，中心方块顶面在 Z = 0.25m
    depth_m = np.full((h, w), 0.350, dtype=np.float32)
    depth_m[160:320, 220:420] = 0.250
    return rgb, depth_m, intr


def print_intrinsics_report(intr: Dict[str, Any]) -> None:
    K = np.array(
        [[intr["fx"], 0.0, intr["cx"]], [0.0, intr["fy"], intr["cy"]], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    print("\n================ D405 相机内参报告 ================")
    print(f"分辨率      : {intr['width']} x {intr['height']}")
    print(f"深度单位    : {intr.get('depth_scale', 0.0001):.6f} m / unit")
    print(f"畸变模型    : {intr.get('model', 'unknown')}")
    print(f"畸变系数    : {[round(float(c), 6) for c in intr.get('coeffs', [0]*5)]}")
    print("内参矩阵 K  :")
    for row in K:
        print(f"   [{row[0]:9.3f}, {row[1]:9.3f}, {row[2]:9.3f}]")
    print("===================================================\n")


def run_offline_self_test() -> None:
    rgb, depth_m, intr = make_offline_synthetic_frame()
    print_intrinsics_report(intr)
    plugin = create_plugin()
    plugin.set_probe_pixel(320, 240)
    vis, status, metrics = plugin.process_frame(rgb, depth_m, intr)
    print("[Offline Check 1 - Center Box]", status)
    assert abs(metrics["z_mm"] - 250.0) < 1e-3 and abs(metrics["x_mm"]) < 1e-3

    # 测试偏离主点 100 像素处的反投影精度：X = (420-320)*0.35/390 = 89.744 mm
    plugin.set_probe_pixel(420, 240)
    _, status2, m2 = plugin.process_frame(rgb, depth_m, intr)
    print("[Offline Check 2 - Off-Center]", status2)
    expected_x = (420 - 320) * 350.0 / 390.0
    assert abs(m2["x_mm"] - expected_x) < 0.05
    print(f"✓ 离线自测通过！可视化帧形状={vis.shape}")


def run_live_d405(width: int = 640, height: int = 480, fps: int = 30) -> None:
    import pyrealsense2 as rs

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, width, height, rs.format.rgb8, fps)
    config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)

    print("正在连接 Intel RealSense D405（请确保 RealSense.Viewer.exe 和 launch_studio.py 已关闭）...")
    profile = pipeline.start(config)
    align = rs.align(rs.stream.color)

    depth_sensor = profile.get_device().first_depth_sensor()
    depth_scale = float(depth_sensor.get_depth_scale())
    color_stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
    rs_intr = color_stream.get_intrinsics()
    intr = {
        "width": int(rs_intr.width),
        "height": int(rs_intr.height),
        "fx": float(rs_intr.fx),
        "fy": float(rs_intr.fy),
        "cx": float(rs_intr.ppx),
        "cy": float(rs_intr.ppy),
        "coeffs": [float(c) for c in rs_intr.coeffs],
        "model": str(rs_intr.model),
        "depth_scale": depth_scale,
    }
    print_intrinsics_report(intr)

    plugin = create_plugin()
    win_name = "Lesson 02a: D405 RGB + Aligned Depth (Left-Click RGB to Probe 3D | 's'=Save | 'q'=Quit)"
    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)

    def on_mouse(event: int, x: int, y: int, flags: int, param: Any) -> None:
        if event == cv2.EVENT_LBUTTONDOWN and 0 <= x < width and 0 <= y < height:
            plugin.set_probe_pixel(x, y)

    cv2.setMouseCallback(win_name, on_mouse)

    try:
        while True:
            frames = pipeline.wait_for_frames(timeout_ms=3000)
            aligned = align.process(frames)
            c_frame = aligned.get_color_frame()
            d_frame = aligned.get_depth_frame()
            if not c_frame or not d_frame:
                continue

            rgb = np.asanyarray(c_frame.get_data())
            depth_raw = np.asanyarray(d_frame.get_data())
            depth_m = depth_raw.astype(np.float32) * depth_scale

            vis_rgb, status, metrics = plugin.process_frame(rgb, depth_m, intr)
            depth_vis = colorize_depth(depth_m)

            # 同步验证官方 rs2_deproject_pixel_to_point 与手写公式一致
            if metrics.get("valid"):
                u, v = metrics["u"], metrics["v"]
                z_m = metrics["z_mm"] / 1000.0
                rs_pt = rs.rs2_deproject_pixel_to_point(rs_intr, [float(u), float(v)], z_m)
                diff_mm = float(
                    np.linalg.norm(
                        np.array(rs_pt) * 1000.0
                        - np.array([metrics["x_mm"], metrics["y_mm"], metrics["z_mm"]])
                    )
                )
                cv2.putText(
                    depth_vis,
                    f"PinHole vs rs2_deproject diff: {diff_mm:.3f} mm",
                    (10, 26),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (255, 255, 255),
                    2,
                    cv2.LINE_AA,
                )

            combined_rgb = np.hstack([vis_rgb, depth_vis])
            cv2.imshow(win_name, cv2.cvtColor(combined_rgb, cv2.COLOR_RGB2BGR))

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("s"):
                snap_path = Path(r"C:\Robotic\hardware\calibration\d405_intrinsics_snapshot.yaml")
                snap_path.parent.mkdir(parents=True, exist_ok=True)
                snap_path.write_text(yaml.safe_dump(intr, allow_unicode=True, sort_keys=False), encoding="utf-8")
                print(f"✓ 已保存 D405 出厂内参快照至: {snap_path}")
    finally:
        pipeline.stop()
        cv2.destroyAllWindows()


def main() -> None:
    parser = argparse.ArgumentParser(description="第 2 课 (A)：D405 内参、RGB-Depth 对齐与 3D 反投影")
    parser.add_argument("--offline", action="store_true", help="离线仿真自测模式（无需连接 D405）")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    args = parser.parse_args()

    if args.offline:
        run_offline_self_test()
    else:
        run_live_d405(width=args.width, height=args.height, fps=args.fps)


if __name__ == "__main__":
    main()
