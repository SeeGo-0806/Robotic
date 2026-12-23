"""File-backed Alicia-M safety inputs. Never replace invalid values with defaults."""
from math import isfinite
from numbers import Real
from pathlib import Path

import yaml


class _UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        self.flatten_mapping(node)
        seen = set()
        for key_node, _ in node.value:
            key = self.construct_object(key_node, deep=deep)
            if key in seen:
                raise ValueError(f"duplicate key {key!r}")
            seen.add(key)
        return super().construct_mapping(node, deep=deep)


def _mapping(path: Path, field: str) -> dict:
    try:
        data = yaml.load(path.read_text(encoding="utf-8"), Loader=_UniqueLoader)
    except (OSError, yaml.YAMLError, ValueError, TypeError, RecursionError, OverflowError) as exc:
        raise ValueError(f"{path}: {field}: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError(f"{path}: {field}: expected YAML mapping")
    return data


def finite_number(value, field: str) -> float:
    if isinstance(value, Real) and not isinstance(value, bool):
        try:
            if isfinite(value):
                return float(value)
        except OverflowError:
            pass
    raise ValueError(f"{field}: expected finite number")


def read_workbench(path: Path) -> dict:
    field = "workbench.table_z_offset_m"
    data = _mapping(path, field)
    bench = data.get("workbench")
    if not isinstance(bench, dict):
        raise ValueError(f"{path}: {field}: expected workbench mapping")
    finite_number(bench.get("table_z_offset_m"), f"{path}: {field}")
    return data


_REQUIRED = {
    "workspace_fence": ("x_min_m", "x_max_m", "y_min_m", "y_max_m", "z_max_m", "max_reach_m",
                        "grasp_center_z_min_m", "fingertip_z_min_m", "wrist_link_z_min_m"),
    "collision_monitor": ("table_penetration_warn_m", "object_penetration_warn_m",
                          "table_force_warn_n", "contact_force_warn_n"),
    "joints": ("hard_min_deg", "hard_max_deg", "soft_min_deg", "soft_max_deg"),
    "real_robot_safety": ("default_speed", "max_speed", "max_single_step_deg", "interp_step_deg",
                          "mit_kp_default", "mit_kp_max", "mit_kd_default", "mit_kd_min",
                          "safe_park_joints_deg"),
}


def read_limits(path: Path) -> dict:
    cfg = _mapping(path, "workspace_fence")
    for section, keys in _REQUIRED.items():
        group = cfg.get(section)
        if not isinstance(group, dict):
            raise ValueError(f"{path}: {section}: expected mapping")
        for key in keys:
            label = f"{path}: {section}.{key}"
            value = group.get(key)
            if section == "joints" or key == "safe_park_joints_deg":
                if not isinstance(value, list) or len(value) != 6:
                    raise ValueError(f"{label}: expected 6 angles")
                for i, angle in enumerate(value):
                    finite_number(angle, f"{label}[{i}]")
            else:
                finite_number(value, label)
    validate_fence(cfg["workspace_fence"], str(path))
    if cfg["collision_monitor"].get("block_unsafe_commands") is not True:
        raise ValueError(f"{path}: collision_monitor.block_unsafe_commands: expected true")
    return cfg


def validate_fence(fence: dict, source: str) -> None:
    for key in _REQUIRED["workspace_fence"]:
        value = finite_number(fence.get(key), f"{source}: workspace_fence.{key}")
        if key not in ("x_min_m", "x_max_m", "y_min_m", "y_max_m") and value <= 0:
            raise ValueError(f"{source}: workspace_fence.{key}: expected positive distance")
    for axis in ("x", "y"):
        if fence[f"{axis}_min_m"] >= fence[f"{axis}_max_m"]:
            raise ValueError(f"{source}: workspace_fence.{axis}_min_m must be below maximum")
    if fence["grasp_center_z_min_m"] >= fence["z_max_m"]:
        raise ValueError(f"{source}: workspace_fence.grasp_center_z_min_m must be below z_max_m")
