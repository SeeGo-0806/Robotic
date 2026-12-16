"""
lesson_plugin_runner.py — 零卡顿异步课程视觉插件运行引擎 (Vision Lesson Plugin Runner)

核心特性：
    1. 自动扫描 `C:\\Robotic\\tutorials\\my_courses\\*.py` 中提供 `create_plugin()` 工厂函数的课程脚本
       （如 02a_d405_intrinsics_depth.py / 02b_fiducial_tags_pnp.py / 02c_hand_eye_calibration.py 等），
       复用上位机已打开的 D405 视频流与 Alicia-M 实时位姿，彻底杜绝串口/相机冲突！
    2. 独立后台线程（Latest-Frame-Wins 丢弃过期帧）：OpenCV ChArUco/AprilTag/PnP 运算完全不在
       Qt 主线程执行，无论算法多耗时，拖动窗口与机械臂控制均保持丝滑零卡顿。
    3. 严格异常隔离与只读保护：插件抛出任何异常时自动捕获并在状态栏提示、画面回退原图，绝不拖垮上位机与电机心跳。
    4. 支持一键热重载 (`reload_active()`) 与可选采样接口 (`capture_sample(T_base_link6, joints_deg)`)。
"""

from __future__ import annotations

import ast
import importlib.util
import sys
import threading
import time
import traceback
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np


DEFAULT_LESSONS_DIR = Path(r"C:\Robotic\tutorials\my_courses")


@dataclass
class LessonPluginMeta:
    """单个课程插件元数据（轻量静态扫描，不提前 import 阻塞启动）。"""

    file_path: Path
    module_stem: str
    title: str
    doc_summary: str


@dataclass
class PluginFrameResult:
    """后台线程产出的最新一帧插件标注结果。"""

    annotated_rgb: Optional[np.ndarray] = None
    status_text: str = ""
    metrics: Dict[str, Any] = field(default_factory=dict)
    error_text: str = ""
    frame_seq: int = 0
    proc_ms: float = 0.0
    timestamp: float = 0.0


def _extract_docstring_info(py_file: Path) -> Tuple[str, str]:
    try:
        src = py_file.read_text(encoding="utf-8", errors="ignore")
        tree = ast.parse(src)
        doc = ast.get_docstring(tree) or ""
        lines = [ln.strip() for ln in doc.splitlines() if ln.strip()]
        title = lines[0] if lines else py_file.stem
        summary = "\n".join(lines[:6]) if lines else f"视觉课程插件：{py_file.name}"
        return title, summary
    except Exception:
        return py_file.stem, f"视觉课程插件：{py_file.name}"


def discover_lesson_plugins(search_dir: Path = DEFAULT_LESSONS_DIR) -> List[LessonPluginMeta]:
    """快速扫描目录下包含 `def create_plugin` 工厂函数的课程 `.py` 脚本。"""
    d = Path(search_dir)
    if not d.exists():
        return []
    found: List[LessonPluginMeta] = []
    for pyf in sorted(d.glob("*.py")):
        try:
            txt = pyf.read_text(encoding="utf-8", errors="ignore")
        except Exception:
            continue
        if "def create_plugin" not in txt:
            continue
        title, summary = _extract_docstring_info(pyf)
        found.append(
            LessonPluginMeta(
                file_path=pyf,
                module_stem=pyf.stem,
                title=title,
                doc_summary=summary,
            )
        )
    return found


def load_plugin_instance(py_file: Path) -> Tuple[Any, Any]:
    """用 importlib 动态加载/热重载单个课程插件，返回 (module, plugin_instance)。"""
    p = Path(py_file).resolve()
    parent_dir = str(p.parent)
    if parent_dir not in sys.path:
        sys.path.insert(0, parent_dir)
    mod_name = f"_agy_lesson_plugin_{p.stem}_{int(time.time() * 1000)}"
    spec = importlib.util.spec_from_file_location(mod_name, str(p))
    if spec is None or spec.loader is None:
        raise RuntimeError(f"无法构建模块加载器: {p}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    if not hasattr(mod, "create_plugin"):
        raise AttributeError(f"{p.name} 未定义 create_plugin() 工厂函数")
    inst = mod.create_plugin()
    return mod, inst


class AsyncVisionPluginRunner:
    """
    独立后台线程异步视觉插件运行器（Latest-Frame-Wins，零 UI 阻塞，严格异常隔离）。
    """

    def __init__(self, search_dir: Path = DEFAULT_LESSONS_DIR) -> None:
        self.search_dir = Path(search_dir)
        self._plugin_lock = threading.Lock()
        self._frame_cond = threading.Condition()

        self._active_path: Optional[Path] = None
        self._active_module: Any = None
        self._active_plugin: Any = None
        self._active_name: str = ""
        self._load_error: str = ""

        # 待处理的最新输入帧槽位（单槽覆盖，天然丢弃积压旧帧）
        self._pending_input: Optional[Tuple[int, np.ndarray, Optional[np.ndarray], Dict[str, Any], Dict[str, Any]]] = None
        self._seq_counter = 0

        self._result_lock = threading.Lock()
        self._latest_result = PluginFrameResult()

        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._worker_loop, name="VisionPluginWorker", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_evt.set()
        with self._frame_cond:
            self._frame_cond.notify_all()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._thread = None

    def scan(self) -> List[LessonPluginMeta]:
        return discover_lesson_plugins(self.search_dir)

    @property
    def is_active(self) -> bool:
        with self._plugin_lock:
            return self._active_plugin is not None

    @property
    def active_name(self) -> str:
        with self._plugin_lock:
            return self._active_name

    @property
    def active_path(self) -> Optional[Path]:
        with self._plugin_lock:
            return self._active_path

    def has_capture_support(self) -> bool:
        with self._plugin_lock:
            return self._active_plugin is not None and callable(getattr(self._active_plugin, "capture_sample", None))

    def has_samples_list(self) -> bool:
        with self._plugin_lock:
            return self._active_plugin is not None and isinstance(getattr(self._active_plugin, "samples", None), list)

    def unload(self) -> None:
        with self._plugin_lock:
            self._active_path = None
            self._active_module = None
            self._active_plugin = None
            self._active_name = ""
            self._load_error = ""
        with self._result_lock:
            self._latest_result = PluginFrameResult(status_text="插件已关闭（显示原始画面）")

    def load(self, py_file: Path) -> Tuple[bool, str]:
        """加载或切换课程插件。"""
        self.start()
        try:
            mod, inst = load_plugin_instance(py_file)
            name = str(getattr(inst, "name", Path(py_file).stem))
            with self._plugin_lock:
                self._active_path = Path(py_file)
                self._active_module = mod
                self._active_plugin = inst
                self._active_name = name
                self._load_error = ""
            with self._result_lock:
                self._latest_result = PluginFrameResult(status_text=f"✓ 已挂载插件：{name}")
            return True, f"✓ 已挂载课程插件：{name} ({Path(py_file).name})"
        except Exception as exc:
            err = f"插件加载失败 ({Path(py_file).name}): {exc}"
            with self._plugin_lock:
                self._active_path = Path(py_file)
                self._active_module = None
                self._active_plugin = None
                self._active_name = ""
                self._load_error = err
            with self._result_lock:
                self._latest_result = PluginFrameResult(status_text=err, error_text=err)
            return False, err

    def reload_active(self) -> Tuple[bool, str]:
        """热重载当前挂载的课程脚本（修改代码保存后无需重启上位机）。"""
        with self._plugin_lock:
            p = self._active_path
        if p is None:
            return False, "当前未挂载任何视觉插件"
        return self.load(p)

    def submit_frame(
        self,
        rgb: np.ndarray,
        depth_m: Optional[np.ndarray],
        intr_dict: Dict[str, Any],
        robot_state: Dict[str, Any],
    ) -> None:
        """非阻塞提交最新一帧给后台插件线程（仅保留最新帧，不拷贝阻塞 UI）。"""
        if not self.is_active:
            return
        with self._frame_cond:
            self._seq_counter += 1
            # 浅引用传递，避免在 Qt 主线程里做大图像深拷贝；真正 copy 放在后台线程内执行！
            self._pending_input = (self._seq_counter, rgb, depth_m, intr_dict, robot_state)
            self._frame_cond.notify()

    def get_latest_result(self) -> PluginFrameResult:
        with self._result_lock:
            return self._latest_result

    def process_sync(
        self,
        rgb: np.ndarray,
        depth_m: Optional[np.ndarray],
        intr_dict: Dict[str, Any],
        robot_state: Dict[str, Any],
    ) -> PluginFrameResult:
        """同步执行单帧插件处理（用于离线单元测试与确定性校验）。"""
        t0 = time.perf_counter()
        with self._plugin_lock:
            plugin = self._active_plugin
            if plugin is None:
                return PluginFrameResult(annotated_rgb=rgb, status_text="未挂载插件")
            try:
                vis, status, metrics = plugin.process_frame(rgb.copy(), depth_m, intr_dict, robot_state)
                dt_ms = (time.perf_counter() - t0) * 1000.0
                return PluginFrameResult(
                    annotated_rgb=np.ascontiguousarray(vis) if vis is not None else rgb,
                    status_text=str(status or ""),
                    metrics=dict(metrics) if isinstance(metrics, dict) else {},
                    error_text="",
                    proc_ms=dt_ms,
                    timestamp=time.perf_counter(),
                )
            except Exception as exc:
                err = f"插件帧异常（已自动回退原图）: {exc}"
                return PluginFrameResult(
                    annotated_rgb=None,
                    status_text=err,
                    metrics={},
                    error_text=f"{err}\n{traceback.format_exc(limit=3)}",
                    proc_ms=(time.perf_counter() - t0) * 1000.0,
                    timestamp=time.perf_counter(),
                )

    def capture_sample(self, T_base_link6: np.ndarray, joints_deg: Sequence[float]) -> Tuple[bool, str]:
        """调用支持采样的课程插件（如 02c_hand_eye_calibration.py）采集当前帧+机械臂位姿样本。"""
        with self._plugin_lock:
            plugin = self._active_plugin
            if plugin is None:
                return False, "当前未挂载视觉插件"
            fn = getattr(plugin, "capture_sample", None)
            if not callable(fn):
                return False, f"当前插件 [{self._active_name}] 不包含采样接口"
            try:
                return fn(np.asarray(T_base_link6, dtype=np.float64), list(joints_deg))
            except Exception as exc:
                return False, f"插件采样异常: {exc}"

    def undo_sample(self) -> Tuple[bool, str]:
        with self._plugin_lock:
            plugin = self._active_plugin
            if plugin is None:
                return False, "当前未挂载视觉插件"
            custom_undo = getattr(plugin, "undo_sample", None)
            if callable(custom_undo):
                try:
                    return custom_undo()
                except Exception as exc:
                    return False, f"插件撤销异常: {exc}"
            samples = getattr(plugin, "samples", None)
            if not isinstance(samples, list) or not samples:
                return False, "当前插件暂无可撤销样本"
            samples.pop()
            return True, f"已撤销最近 1 组样本（当前剩余 {len(samples)} 组）"

    def solve_plugin_hand_eye(self, save_yaml: bool = True) -> Tuple[bool, str]:
        """若当前插件为手眼标定插件（含 samples 与 solve_hand_eye_compare），直接解算 4 算法对比。"""
        with self._plugin_lock:
            plugin = self._active_plugin
            mod = self._active_module
            if plugin is None or mod is None:
                return False, "当前未挂载手眼标定插件"
            samples = getattr(plugin, "samples", None)
            solve_fn = getattr(mod, "solve_hand_eye_compare", None)
            if not isinstance(samples, list) or not callable(solve_fn):
                return False, "当前插件不支持直接解算手眼标定"
            if len(samples) < 4:
                return False, f"至少需要 4 组样本才能解算（当前仅 {len(samples)} 组，建议 8~12 组）"
            try:
                save_json = getattr(mod, "save_samples_json", None)
                if callable(save_json):
                    save_json(samples)
                results = solve_fn(samples)
                if not results:
                    return False, "4 算法均解算失败，请增加手腕旋转多样性"
                best = results[0]
                if save_yaml:
                    save_fn = getattr(mod, "save_extrinsic_to_yaml", None)
                    if callable(save_fn):
                        save_fn(best["T_link6_cam_cv"], best["method"], best["rmse_mm"])
                cmp_txt = " | ".join(f"{r['method']}:{r['rmse_mm']:.2f}mm" for r in results)
                return (
                    True,
                    f"✓ 插件解算成功 ({len(samples)} 组, 最优 {best['method']} RMSE={best['rmse_mm']:.2f}mm) | {cmp_txt}",
                )
            except Exception as exc:
                return False, f"插件解算异常: {exc}"

    def _worker_loop(self) -> None:
        while not self._stop_evt.is_set():
            item = None
            with self._frame_cond:
                while self._pending_input is None and not self._stop_evt.is_set():
                    self._frame_cond.wait(timeout=0.25)
                if self._stop_evt.is_set():
                    break
                item = self._pending_input
                self._pending_input = None

            if item is None:
                continue
            seq, rgb, depth_m, intr_dict, robot_state = item
            res = self.process_sync(rgb, depth_m, intr_dict, robot_state)
            res.frame_seq = seq
            with self._result_lock:
                self._latest_result = res
