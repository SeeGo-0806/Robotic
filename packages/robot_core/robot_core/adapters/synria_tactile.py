"""
robot_core.adapters.synria_tactile — Synria 60 点电子皮肤适配器（实现标准 TactileAdapter 协议）

使用独立的 `TactileDriverWorker` (4 Mbps Modbus RTU, 支持双指共总线/双串口/单指/动态归零)，
向下屏蔽串口与 Modbus 细节，向上输出统一 `TactileFrame`。
"""

from __future__ import annotations

import time
from typing import Any, Optional, Tuple

import numpy as np

from robot_core.interfaces import AdapterRegistry, TactileAdapter
from robot_core.synria_mapping import taxel_coordinates
from robot_core.synria_tactile import TactileDriverWorker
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
        exclude_ports: Optional[Tuple[str, ...]] = None,
        **_kw: Any,
    ) -> None:
        self._left_port = str(left_port).strip()
        self._left_slave = int(left_slave)
        self._right_port = str(right_port).strip()
        self._right_slave = int(right_slave)
        self._baudrate = int(baudrate)
        self._auto_probe = bool(auto_probe)
        self._exclude_ports = tuple(exclude_ports) if exclude_ports is not None else None
        self._worker = TactileDriverWorker(baudrate=self._baudrate)
        self._taxels_l = taxel_coordinates("left")
        self._taxels_r = taxel_coordinates("right")

    def connect(self, **kwargs: Any) -> Tuple[bool, str]:
        lp = str(kwargs.get("left_port", self._left_port)).strip()
        rp = str(kwargs.get("right_port", self._right_port)).strip()
        ls = int(kwargs.get("left_slave", self._left_slave))
        rs = int(kwargs.get("right_slave", self._right_slave))
        baud = int(kwargs.get("baudrate", self._baudrate))
        auto_probe = bool(kwargs.get("auto_probe", self._auto_probe))
        excl = kwargs.get("exclude_ports", self._exclude_ports)

        if auto_probe and not lp and not rp:
            if excl is None:
                return False, "自动探测前请在触觉档案中明确指定 exclude_ports 或直接配置触觉端口"
            if self._worker.running:
                return self.is_connected, self._worker.status_message
            if not TactileDriverWorker.sdk_available():
                return False, "Synria 自动探测需要 tactile_sdk"
            found = TactileDriverWorker.probe_ports(exclude_ports=tuple(excl))
            if found:
                lp = str(found[0]["port"])
                ls = int(found[0]["slave"])
                baud = int(found[0]["baudrate"])
                if len(found) >= 2:
                    rp = str(found[1]["port"])
                    rs = int(found[1]["slave"])

        if not lp and not rp:
            return False, "未指定或未探测到 Synria 压触串口"

        first_wait = float(kwargs.get("wait_first_frame_s", 1.8))
        if not np.isfinite(first_wait) or first_wait <= 0:
            return False, "Synria wait_first_frame_s 必须为有限正数"
        previous = self._worker.generation
        self._worker.start(left_port=lp, left_slave=ls, right_port=rp, right_slave=rs, baudrate=baud)
        if not self._worker.wait_first_frame(first_wait):
            msg = self._worker.status_message
            self._worker.stop()
            return False, f"Synria 首帧不可用: {msg}"
        if bool(kwargs.get("zero_on_connect", True)) and self._worker.generation != previous:
            self.zero(wait_s=0.35)
        if not self._worker.is_connected:
            msg = self._worker.status_message
            self._worker.stop()
            return False, msg
        return True, self._worker.status_message

    def disconnect(self) -> None:
        self._worker.stop()

    @property
    def is_connected(self) -> bool:
        return self._worker.is_connected

    def get_frame(self) -> TactileFrame:
        snap = self._worker.get_snapshot()
        return TactileFrame(
            connected_left=bool(snap.connected_left),
            connected_right=bool(snap.connected_right),
            left_mn=snap.left_60_mn,
            right_mn=snap.right_60_mn,
            taxels_left_mm=self._taxels_l.copy(),
            taxels_right_mm=self._taxels_r.copy(),
            received_at_s=snap.timestamp if snap.timestamp else None,
            received_clock_domain="host.perf_counter" if snap.timestamp else "unknown",
            fps=float(snap.fps),
            timestamp=float(snap.timestamp),
            source=str(snap.source),
            status_msg=str(snap.status_msg),
        )

    def zero(self, wait_s: float = 0.35) -> None:
        if self._worker.is_connected:
            self._worker.trigger_zero()
            if wait_s > 0:
                time.sleep(float(wait_s))
