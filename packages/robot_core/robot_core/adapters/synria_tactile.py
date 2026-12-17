"""
robot_core.adapters.synria_tactile — Synria 60 点电子皮肤适配器（实现标准 TactileAdapter 协议）

直接复用经真机验证的 `TactileDriverWorker` (4 Mbps Modbus RTU, 支持双指共总线/双串口/单指/动态归零)，
向下屏蔽串口与 Modbus 细节，向上输出统一 `TactileFrame`。
"""

from __future__ import annotations

import time
from typing import Any, Optional, Tuple

import numpy as np

from robot_core.interfaces import AdapterRegistry, TactileAdapter
from robot_core.types import TactileFrame


@AdapterRegistry.register_tactile("synria_60pt")
class SynriaTactileAdapter(TactileAdapter):
    """Synria 60 点压触皮肤标准适配器。"""

    def __init__(
        self,
        left_port: str = "",
        left_slave: int = 1,
        right_port: str = "",
        right_slave: int = 2,
        baudrate: int = 4_000_000,
        auto_probe: bool = False,
        exclude_ports: Tuple[str, ...] = ("COM7", "COM9"),
        **_kw: Any,
    ) -> None:
        self._left_port = str(left_port).strip()
        self._left_slave = int(left_slave)
        self._right_port = str(right_port).strip()
        self._right_slave = int(right_slave)
        self._baudrate = int(baudrate)
        self._auto_probe = bool(auto_probe)
        self._exclude_ports = tuple(exclude_ports)
        self._worker: Any = None
        self._taxels_l: Optional[np.ndarray] = None
        self._taxels_r: Optional[np.ndarray] = None

    def _ensure_taxel_coords(self) -> None:
        if self._taxels_l is not None:
            return
        try:
            from studio.tactile.finger_tactile import AliciaMFingerTactileMapper

            mapper = AliciaMFingerTactileMapper(resolution_mm=1.0)
            self._taxels_l = mapper.taxels.get("left")
            self._taxels_r = mapper.taxels.get("right")
        except Exception:
            self._taxels_l = None
            self._taxels_r = None

    def connect(self, **kwargs: Any) -> Tuple[bool, str]:
        from studio.drivers.tactile_driver import TactileDriverWorker

        lp = str(kwargs.get("left_port", self._left_port)).strip()
        rp = str(kwargs.get("right_port", self._right_port)).strip()
        ls = int(kwargs.get("left_slave", self._left_slave))
        rs = int(kwargs.get("right_slave", self._right_slave))
        baud = int(kwargs.get("baudrate", self._baudrate))
        auto_probe = bool(kwargs.get("auto_probe", self._auto_probe))
        excl = tuple(kwargs.get("exclude_ports", self._exclude_ports))

        if auto_probe and not lp and not rp:
            found = TactileDriverWorker.probe_ports(exclude_ports=excl)
            if found:
                lp = str(found[0]["port"])
                ls = int(found[0]["slave"])
                baud = int(found[0]["baudrate"])
                if len(found) >= 2:
                    rp = str(found[1]["port"])
                    rs = int(found[1]["slave"])

        if self._worker is None:
            self._worker = TactileDriverWorker(baudrate=baud)
        if not lp and not rp:
            return False, "未指定或未探测到 Synria 压触串口"

        self._worker.start(left_port=lp, left_slave=ls, right_port=rp, right_slave=rs, baudrate=baud)
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < 1.8:
            if self._worker.is_connected:
                break
            time.sleep(0.05)

        self._ensure_taxel_coords()
        if bool(kwargs.get("zero_on_connect", True)) and self._worker.is_connected:
            self.zero(wait_s=0.35)
        return bool(self._worker.is_connected), str(self._worker.status_message)

    def disconnect(self) -> None:
        if self._worker is not None:
            try:
                self._worker.stop()
            except Exception:
                pass

    @property
    def is_connected(self) -> bool:
        return bool(self._worker is not None and self._worker.is_connected)

    def get_frame(self) -> TactileFrame:
        if self._worker is None:
            return TactileFrame()
        snap = self._worker.get_snapshot()
        return TactileFrame(
            connected_left=bool(snap.connected_left),
            connected_right=bool(snap.connected_right),
            left_mn=snap.left_60_mn.copy(),
            right_mn=snap.right_60_mn.copy(),
            taxels_left_mm=self._taxels_l,
            taxels_right_mm=self._taxels_r,
            fps=float(snap.fps),
            timestamp=float(snap.timestamp),
            source=str(snap.source),
            status_msg=str(snap.status_msg),
        )

    def zero(self, wait_s: float = 0.35) -> None:
        if self._worker is not None and self._worker.is_connected:
            self._worker.trigger_zero()
            if wait_s > 0:
                time.sleep(float(wait_s))
