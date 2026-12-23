"""Studio's historical default location, independent of the identification runner."""
from pathlib import Path

from robot_core.alicia_dynamics import DynamicsProfileManager as _Manager

SYSID_YAML_PATH = Path(r"C:\Robotic\hardware\calibration\dynamics_sysid.yaml")


class DynamicsProfileManager(_Manager):
    def __init__(self, yaml_path: Path = SYSID_YAML_PATH) -> None:
        super().__init__(yaml_path)
