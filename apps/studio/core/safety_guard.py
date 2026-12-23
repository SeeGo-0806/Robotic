"""Studio settings and persistence for the shared Alicia-M safety checks."""
from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

from robot_core.safety_guard import (
    ARM_JOINTS, NON_FINGER_ARM_BODIES, ROBOT_BODY_NAMES, WRIST_CHECK_BODIES,
    SafetyAlert, SafetyGuard as _CoreGuard, SafetyReport, _bump_level,
)

_HARDWARE = Path(__file__).resolve().parents[3] / "hardware"
SAFETY_YAML_PATH = _HARDWARE / "configs" / "safety_limits.yaml"
CALIB_YAML_PATH = _HARDWARE / "calibration" / "workbench_sim2real.yaml"


class SafetyGuard(_CoreGuard):
    """Keep the legacy load and tuning interfaces in Studio."""

    @classmethod
    def load(
        cls,
        safety_yaml: Path = SAFETY_YAML_PATH,
        calib_yaml: Path = CALIB_YAML_PATH,
    ) -> "SafetyGuard":
        from robot_core.alicia_workspace import read_safety

        cfg, table_z = read_safety(safety_yaml, calib_yaml)
        return cls(cfg, table_z_m=table_z)

    def save_mit_gains_to_yaml(
        self,
        kp7: Sequence[float],
        kd7: Sequence[float],
        gravity_scale: Optional[float] = None,
        safety_yaml: Path = SAFETY_YAML_PATH,
    ) -> None:
        """将整定后的逐关节 MIT 增益安全持久化到 safety_limits.yaml。"""
        safe_kp, safe_kd = self.sanitize_mit_gains(kp7, kd7)
        self.mit_kp_per_joint_default = list(safe_kp)
        self.mit_kd_per_joint_default = list(safe_kd)
        if gravity_scale is not None:
            self.mit_gravity_comp_scale = float(np.clip(gravity_scale, 0.0, 1.0))

        data: Dict[str, Any] = {}
        if safety_yaml.exists():
            loaded = yaml.safe_load(safety_yaml.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                data = loaded
        rs = data.setdefault("real_robot_safety", {})
        rs["mit_kp_per_joint_default"] = [float(x) for x in safe_kp]
        rs["mit_kd_per_joint_default"] = [float(x) for x in safe_kd]
        if gravity_scale is not None:
            rs["mit_gravity_comp_scale"] = round(self.mit_gravity_comp_scale, 3)
        safety_yaml.write_text(
            yaml.safe_dump(data, allow_unicode=True, sort_keys=False),
            encoding="utf-8",
        )

    def save_speed_band_gains(
        self,
        band_key: str,
        kp7: Sequence[float],
        kd7: Sequence[float],
        gravity_scale: float,
        score: float,
        calibrated: bool = True,
        safety_yaml: Path = SAFETY_YAML_PATH,
    ) -> None:
        """将单个速度区间自动达标后的最优 MIT 参数直接落盘写入 safety_limits.yaml。"""
        safe_kp, safe_kd = self.sanitize_mit_gains(kp7, kd7)
        g_scale = round(float(np.clip(gravity_scale, 0.0, 1.0)), 3)
        entry = self.mit_speed_table.get(band_key)
        if entry is None:
            parts = band_key.split("-")
            lo = int(parts[0]) if len(parts) == 2 and parts[0].isdigit() else 16
            hi = int(parts[1]) if len(parts) == 2 and parts[1].isdigit() else 20
            entry = {"speed_min": lo, "speed_max": hi}
            self.mit_speed_table[band_key] = entry
        entry["kp"] = [float(x) for x in safe_kp]
        entry["kd"] = [float(x) for x in safe_kd]
        entry["gravity_scale"] = g_scale
        entry["score"] = round(float(score), 1)
        entry["calibrated"] = bool(calibrated)

        data: Dict[str, Any] = {}
        if safety_yaml.exists():
            loaded = yaml.safe_load(safety_yaml.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                data = loaded
        rs = data.setdefault("real_robot_safety", {})
        rs["mit_speed_table"] = {
            k: {
                "speed_min": int(v["speed_min"]),
                "speed_max": int(v["speed_max"]),
                "kp": [float(x) for x in v["kp"]],
                "kd": [float(x) for x in v["kd"]],
                "gravity_scale": round(float(v["gravity_scale"]), 3),
                "score": round(float(v["score"]), 1),
                "calibrated": bool(v["calibrated"]),
            }
            for k, v in self.mit_speed_table.items()
        }
        safety_yaml.write_text(
            yaml.safe_dump(data, allow_unicode=True, sort_keys=False),
            encoding="utf-8",
        )
