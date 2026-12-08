"""
generate_calib_boards.py — 生成精确 1:1 A4 可打印标定板（300 DPI PNG + 矢量精确尺寸 PDF）

输出文件（全部保存在 C:\\Robotic\\hardware\\calibration\\）：
    1. charuco_a4_5x7_30mm.pdf / .png
       - ChArUco 5x7, DICT_4X4_50, 棋盘格边长 = 30.0 mm, ArUco 边长 = 22.0 mm
       - 与 C:\\Robotic\\studio\\calibration\\hand_eye.py 默认参数 100% 一致
       - 总图案尺寸 150 mm x 210 mm，最适合 D405 最佳工作距离 (15~45 cm)
    2. tags_a4_aruco_apriltag_50mm.pdf / .png
       - 左：ArUco DICT_4X4_50 #0 (50.0 mm x 50.0 mm)
       - 右：AprilTag 36h11 #0    (50.0 mm x 50.0 mm)
       - 适合单标签 6-DoF PnP 位姿识别与 ArUco/AprilTag 对比实验
    每张图底部均带一条 100.0 mm 实体校验标尺，打印后用直尺测量即可确认是否为 100% 实际大小。
"""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np
from PIL import Image

OUT_DIR = Path(r"C:\Robotic\hardware\calibration")
DPI = 300
MM_PER_INCH = 25.4
A4_W_MM, A4_H_MM = 210.0, 297.0


def mm_to_px(mm: float, dpi: int = DPI) -> int:
    return int(round(mm * dpi / MM_PER_INCH))


def make_a4_canvas() -> np.ndarray:
    w_px = mm_to_px(A4_W_MM)
    h_px = mm_to_px(A4_H_MM)
    return np.full((h_px, w_px), 255, dtype=np.uint8)


def draw_ruler_100mm(canvas: np.ndarray, y_center_mm: float) -> None:
    """在页面下方绘制一条精确 100.0 mm 校验标尺（含每 10 mm 刻度）。"""
    h_px, w_px = canvas.shape
    ruler_px = mm_to_px(100.0)
    x0 = (w_px - ruler_px) // 2
    x1 = x0 + ruler_px
    y = mm_to_px(y_center_mm)

    cv2.line(canvas, (x0, y), (x1, y), 0, thickness=4)
    for step_mm in range(0, 101, 10):
        tx = x0 + mm_to_px(step_mm)
        tick_h = mm_to_px(4.0) if step_mm % 50 == 0 else mm_to_px(2.5)
        cv2.line(canvas, (tx, y - tick_h), (tx, y + tick_h), 0, thickness=3)
        if step_mm in (0, 50, 100):
            cv2.putText(
                canvas,
                f"{step_mm}mm",
                (tx - 38, y + tick_h + 42),
                cv2.FONT_HERSHEY_SIMPLEX,
                1.0,
                0,
                2,
                cv2.LINE_AA,
            )

    label = "SCALE CHECK BAR: MUST MEASURE EXACTLY 100.0 mm AFTER PRINTING (PRINT AT 100% / ACTUAL SIZE)"
    (tw, _), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.9, 2)
    cv2.putText(
        canvas,
        label,
        ((w_px - tw) // 2, y - mm_to_px(7.0)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.9,
        0,
        2,
        cv2.LINE_AA,
    )


def save_a4_png_and_pdf(canvas_gray: np.ndarray, stem: str) -> tuple[Path, Path]:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    png_path = OUT_DIR / f"{stem}.png"
    pdf_path = OUT_DIR / f"{stem}.pdf"

    pil_img = Image.fromarray(canvas_gray, mode="L").convert("RGB")
    pil_img.save(png_path, dpi=(DPI, DPI))
    pil_img.save(pdf_path, "PDF", resolution=float(DPI))
    return png_path, pdf_path


def generate_charuco_a4(
    squares_x: int = 5,
    squares_y: int = 7,
    square_mm: float = 30.0,
    marker_mm: float = 22.0,
) -> tuple[Path, Path]:
    canvas = make_a4_canvas()
    h_px, w_px = canvas.shape

    board_w_mm = squares_x * square_mm  # 150 mm
    board_h_mm = squares_y * square_mm  # 210 mm
    board_w_px = mm_to_px(board_w_mm)
    board_h_px = mm_to_px(board_h_mm)

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    board = cv2.aruco.CharucoBoard(
        (squares_x, squares_y),
        square_mm / 1000.0,
        marker_mm / 1000.0,
        aruco_dict,
    )
    board_img = board.generateImage((board_w_px, board_h_px), marginSize=0, borderBits=1)

    x0 = (w_px - board_w_px) // 2
    y0 = mm_to_px(28.0)
    canvas[y0 : y0 + board_h_px, x0 : x0 + board_w_px] = board_img

    # 顶部标题与精确参数
    title = "Alicia-M + RealSense D405 Hand-Eye Calibration Board (ChArUco)"
    spec = (
        f"Grid: {squares_x}x{squares_y} | Dict: DICT_4X4_50 | "
        f"Square: {square_mm:.1f} mm | Marker: {marker_mm:.1f} mm | "
        f"Board: {board_w_mm:.0f}x{board_h_mm:.0f} mm"
    )
    for idx, text in enumerate((title, spec)):
        scale = 1.2 if idx == 0 else 0.95
        thick = 3 if idx == 0 else 2
        (tw, _), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, thick)
        cv2.putText(
            canvas,
            text,
            ((w_px - tw) // 2, mm_to_px(13.0 + idx * 8.5)),
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            0,
            thick,
            cv2.LINE_AA,
        )

    # 在标定板外侧画细裁切参考框（不干扰角点）
    pad = mm_to_px(4.0)
    cv2.rectangle(canvas, (x0 - pad, y0 - pad), (x0 + board_w_px + pad, y0 + board_h_px + pad), 180, 2)

    draw_ruler_100mm(canvas, y_center_mm=266.0)
    return save_a4_png_and_pdf(canvas, f"charuco_a4_{squares_x}x{squares_y}_{int(square_mm)}mm")


def generate_single_tags_a4(tag_mm: float = 50.0) -> tuple[Path, Path]:
    canvas = make_a4_canvas()
    h_px, w_px = canvas.shape
    tag_px = mm_to_px(tag_mm)

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    april_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)

    aruco_0 = cv2.aruco.generateImageMarker(aruco_dict, 0, tag_px, borderBits=1)
    aruco_1 = cv2.aruco.generateImageMarker(aruco_dict, 1, tag_px, borderBits=1)
    april_0 = cv2.aruco.generateImageMarker(april_dict, 0, tag_px, borderBits=1)
    april_1 = cv2.aruco.generateImageMarker(april_dict, 1, tag_px, borderBits=1)

    title = "Fiducial Marker Lab Sheet (ArUco DICT_4X4_50 vs AprilTag 36h11)"
    spec = f"Black Outer Border Size = {tag_mm:.1f} mm x {tag_mm:.1f} mm (Keep white quiet zone >= 10 mm around each tag)"
    for idx, text in enumerate((title, spec)):
        scale = 1.15 if idx == 0 else 0.85
        thick = 3 if idx == 0 else 2
        (tw, _), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, thick)
        cv2.putText(
            canvas,
            text,
            ((w_px - tw) // 2, mm_to_px(16.0 + idx * 9.0)),
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            0,
            thick,
            cv2.LINE_AA,
        )

    placements = [
        (aruco_0, 32.0, 50.0, "ArUco DICT_4X4_50  ID=0  (50.0mm)"),
        (april_0, 128.0, 50.0, "AprilTag 36h11     ID=0  (50.0mm)"),
        (aruco_1, 32.0, 145.0, "ArUco DICT_4X4_50  ID=1  (50.0mm)"),
        (april_1, 128.0, 145.0, "AprilTag 36h11     ID=1  (50.0mm)"),
    ]
    for img, x_mm, y_mm, caption in placements:
        x0, y0 = mm_to_px(x_mm), mm_to_px(y_mm)
        canvas[y0 : y0 + tag_px, x0 : x0 + tag_px] = img
        cv2.putText(
            canvas,
            caption,
            (x0 - mm_to_px(4.0), y0 + tag_px + mm_to_px(9.0)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.85,
            0,
            2,
            cv2.LINE_AA,
        )

    draw_ruler_100mm(canvas, y_center_mm=260.0)
    return save_a4_png_and_pdf(canvas, f"tags_a4_aruco_apriltag_{int(tag_mm)}mm")


if __name__ == "__main__":
    c_png, c_pdf = generate_charuco_a4()
    t_png, t_pdf = generate_single_tags_a4()
    print("Generated calibration boards:")
    for p in (c_pdf, c_png, t_pdf, t_png):
        print(f"  - {p} ({p.stat().st_size / 1024:.1f} KB)")
