"""
perception.yolo_seg_onnx — 默认内置 YOLO11-Seg / YOLOv8-Seg ONNX 实例分割适配器

特点：
    - 仅依赖 `onnxruntime` + `opencv-python` + `numpy`，可在 `msdk` 环境下零 PyTorch 冲突极速运行；
    - 自动读取同目录 `*_meta.json` 获取类别词表与可选中英文别名；
    - 任何用 Ultralytics 训练导出为 ONNX 的实例分割模型（不同物体/不同类别数）均可即插即用！
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

from perception.base import BasePerceptionModel, DetectionResult, PerceptionRegistry


def _letterbox_rgb(img: np.ndarray, new_shape: int = 640) -> Tuple[np.ndarray, float, Tuple[int, int]]:
    h, w = img.shape[:2]
    r = min(new_shape / float(h), new_shape / float(w))
    nw, nh = int(round(w * r)), int(round(h * r))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    dw, dh = (new_shape - nw) // 2, (new_shape - nh) // 2
    out = np.full((new_shape, new_shape, 3), 114, dtype=np.uint8)
    out[dh : dh + nh, dw : dw + nw] = resized
    return out, r, (dw, dh)


@PerceptionRegistry.register("yolo_seg_onnx")
class YoloSegOnnxPerception(BasePerceptionModel):
    """内置默认视觉识别器：YOLO11-Seg / YOLOv8-Seg ONNX 实例分割。"""

    def __init__(
        self,
        onnx_path: str | Path,
        meta_path: Optional[str | Path] = None,
        conf_threshold: float = 0.30,
        iou_threshold: float = 0.45,
        target_classes: Optional[List[str]] = None,
        class_aliases: Optional[Dict[str, str]] = None,
        name: str = "yolo_seg_onnx",
        **_kw: Any,
    ) -> None:
        super().__init__(name=name, conf_threshold=conf_threshold, class_aliases=class_aliases)
        self.onnx_path = Path(onnx_path)
        if not self.onnx_path.exists():
            raise FileNotFoundError(
                f"未找到 ONNX 模型文件: {self.onnx_path}\n"
                "请确认模型路径正确，或将新训练导出的 .onnx + _meta.json 放入 03_inference_deploy/models/。"
            )

        self.meta_path = Path(meta_path) if meta_path else self._infer_meta_path(self.onnx_path)
        self.iou_threshold = float(iou_threshold)
        self.target_classes = [str(c).strip().lower() for c in (target_classes or []) if str(c).strip()]

        import os
        import onnxruntime as ort

        avail = set(ort.get_available_providers())
        preferred = ("CUDAExecutionProvider", "DmlExecutionProvider", "CPUExecutionProvider")
        providers = [p for p in preferred if p in avail] or ["CPUExecutionProvider"]

        sess_opts = ort.SessionOptions()
        cpu_budget = min(4, max(2, (os.cpu_count() or 4) // 2))
        sess_opts.intra_op_num_threads = cpu_budget
        sess_opts.inter_op_num_threads = 1
        sess_opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        if "DmlExecutionProvider" in providers:
            sess_opts.enable_mem_pattern = False

        self.session = ort.InferenceSession(str(self.onnx_path), sess_options=sess_opts, providers=providers)
        self.active_providers = list(self.session.get_providers())
        inp = self.session.get_inputs()[0]
        self.input_name = inp.name
        shape_h = inp.shape[2] if len(inp.shape) >= 4 else 640
        self.imgsz = int(shape_h) if isinstance(shape_h, int) and shape_h > 0 else 640

        self.id_to_name: Dict[int, str] = {}
        self._load_meta()

    @staticmethod
    def _infer_meta_path(onnx_path: Path) -> Optional[Path]:
        for cand in (
            onnx_path.with_name(f"{onnx_path.stem}_meta.json"),
            onnx_path.with_suffix(".json"),
        ):
            if cand.exists():
                return cand
        return None

    def _load_meta(self) -> None:
        if self.meta_path is None or not self.meta_path.exists():
            self.class_names = []
            return
        meta = json.loads(self.meta_path.read_text(encoding="utf-8"))
        raw_names = meta.get("names")
        if isinstance(raw_names, dict):
            self.id_to_name = {int(k): str(v) for k, v in raw_names.items()}
        elif isinstance(raw_names, list):
            self.id_to_name = {i: str(v) for i, v in enumerate(raw_names)}
        self.class_names = [self.id_to_name[k] for k in sorted(self.id_to_name.keys())]

        # 允许 meta.json 内附带 class_aliases（YAML 显式配置的别名优先级更高）
        meta_aliases = meta.get("class_aliases")
        if isinstance(meta_aliases, dict):
            for k, v in meta_aliases.items():
                self.class_aliases.setdefault(str(k).strip().lower(), str(v).strip().lower())

    def predict(
        self,
        rgb: np.ndarray,
        depth_m: Optional[np.ndarray] = None,
        intrinsics: Optional[Dict[str, Any]] = None,
    ) -> List[DetectionResult]:
        orig_h, orig_w = rgb.shape[:2]
        lb, ratio, (dw, dh) = _letterbox_rgb(rgb, self.imgsz)
        blob = lb.astype(np.float32).transpose(2, 0, 1)[None] / 255.0

        outputs = self.session.run(None, {self.input_name: blob})
        out0 = outputs[0]
        proto = outputs[1][0] if len(outputs) >= 2 else None

        preds = out0[0].T  # (N, 4 + nc [+ nm])
        nm = int(proto.shape[0]) if proto is not None else 0
        nc = preds.shape[1] - 4 - nm

        boxes_xywh = preds[:, :4]
        cls_scores = preds[:, 4 : 4 + nc]
        mask_coeffs = preds[:, 4 + nc :] if nm > 0 else None

        cls_ids = np.argmax(cls_scores, axis=1)
        confs = cls_scores[np.arange(len(preds)), cls_ids]
        keep = confs >= self.conf_threshold
        if not np.any(keep):
            return []

        boxes_xywh = boxes_xywh[keep]
        confs = confs[keep]
        cls_ids = cls_ids[keep]
        if mask_coeffs is not None:
            mask_coeffs = mask_coeffs[keep]

        x1 = boxes_xywh[:, 0] - boxes_xywh[:, 2] * 0.5
        y1 = boxes_xywh[:, 1] - boxes_xywh[:, 3] * 0.5
        x2 = boxes_xywh[:, 0] + boxes_xywh[:, 2] * 0.5
        y2 = boxes_xywh[:, 1] + boxes_xywh[:, 3] * 0.5

        nms_boxes = np.column_stack([x1, y1, x2 - x1, y2 - y1]).tolist()
        idxs = cv2.dnn.NMSBoxes(nms_boxes, confs.tolist(), self.conf_threshold, self.iou_threshold)
        if len(idxs) == 0:
            return []

        proto_flat = proto.reshape(nm, -1) if proto is not None else None
        mh, mw = (int(proto.shape[1]), int(proto.shape[2])) if proto is not None else (0, 0)

        results: List[DetectionResult] = []
        for i in np.asarray(idxs).ravel():
            cid = int(cls_ids[i])
            cname = self.id_to_name.get(cid, f"cls_{cid}")
            if self.target_classes and cname.lower() not in self.target_classes:
                continue

            full_mask: Optional[np.ndarray] = None
            if proto_flat is not None and mask_coeffs is not None:
                m_logits = (mask_coeffs[i] @ proto_flat).reshape(mh, mw)
                m_prob = 1.0 / (1.0 + np.exp(-np.clip(m_logits, -30.0, 30.0)))
                m_lb = cv2.resize(m_prob, (self.imgsz, self.imgsz), interpolation=cv2.INTER_LINEAR)

                bx1, by1 = int(max(0, np.floor(x1[i]))), int(max(0, np.floor(y1[i])))
                bx2, by2 = int(min(self.imgsz, np.ceil(x2[i]))), int(min(self.imgsz, np.ceil(y2[i])))
                crop_mask = np.zeros_like(m_lb, dtype=np.uint8)
                crop_mask[by1:by2, bx1:bx2] = (m_lb[by1:by2, bx1:bx2] >= 0.5).astype(np.uint8)

                unpad = crop_mask[dh : self.imgsz - dh, dw : self.imgsz - dw]
                full_mask = cv2.resize(unpad, (orig_w, orig_h), interpolation=cv2.INTER_NEAREST)

            bbox = [
                int(np.clip(round((x1[i] - dw) / ratio), 0, orig_w - 1)),
                int(np.clip(round((y1[i] - dh) / ratio), 0, orig_h - 1)),
                int(np.clip(round((x2[i] - dw) / ratio), 0, orig_w - 1)),
                int(np.clip(round((y2[i] - dh) / ratio), 0, orig_h - 1)),
            ]
            results.append(
                DetectionResult(
                    class_id=cid,
                    class_name=cname,
                    confidence=float(confs[i]),
                    bbox_xyxy=bbox,
                    mask=full_mask,
                )
            )
        results.sort(key=lambda d: d.confidence, reverse=True)
        return results

    def metadata(self) -> Dict[str, Any]:
        base = super().metadata()
        base.update(
            {
                "onnx_path": str(self.onnx_path),
                "meta_path": str(self.meta_path) if self.meta_path else "",
                "imgsz": self.imgsz,
                "providers": self.active_providers,
            }
        )
        return base
