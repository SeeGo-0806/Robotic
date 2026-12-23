"""Read-only assembly for source checkouts. Installed consumers supply dependencies."""
from pathlib import Path

from robot_core.safety_config import read_limits, read_workbench
from robot_core.safety_guard import SafetyGuard


def read_safety(safety_yaml: Path, calib_yaml: Path):
    cfg = read_limits(safety_yaml)
    bench = read_workbench(calib_yaml)["workbench"]
    return cfg, float(bench["table_z_offset_m"])


def hardware_dir() -> Path:
    package = Path(__file__).resolve().parent
    root = package.parents[2]
    hardware = root / "hardware"
    if package != root / "packages/robot_core/robot_core":
        raise ImportError("Alicia-M requires explicit safety and scene_factory outside the workspace; hardware also requires alicia_m_sdk")
    return hardware


def load_safety() -> SafetyGuard:
    hw = hardware_dir()
    cfg, table_z = read_safety(hw / "configs/safety_limits.yaml", hw / "calibration/workbench_sim2real.yaml")
    return SafetyGuard(cfg, table_z_m=table_z)


def build_workbench_model():
    from importlib.util import find_spec
    from robot_core.alicia_scene import build_workbench_model as build, load_sim2real_calibration

    cfg = load_sim2real_calibration(hardware_dir() / "calibration/workbench_sim2real.yaml")
    spec = find_spec("synriard")
    if spec is None or not spec.origin:
        raise ImportError("Alicia-M needs synriard model assets or a supplied scene_factory")
    xml = Path(spec.origin).parent / "mjcf/Alicia_M_v1_2/Alicia_M_v1_2_follower.xml"
    return build(xml, cfg)


def create_controller(safety=None):
    from robot_core.alicia_controller import RealRobotController
    from robot_core.alicia_dynamics import DynamicsProfileManager

    hw = hardware_dir()
    if safety is None:
        safety = load_safety()
    manager = DynamicsProfileManager(hw / "calibration/dynamics_sysid.yaml")
    return RealRobotController(safety,
                               scene_factory=build_workbench_model, dynamics_manager=manager)
