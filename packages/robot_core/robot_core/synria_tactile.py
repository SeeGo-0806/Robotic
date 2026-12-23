"""
synria_tactile.py — Synria 60 点压触电子皮肤后台采集

支持场景：
    1. 官方 Synria `tactile-pressure-sdk` (`tactile_sdk.TactilePressureSDK`，默认 4 Mbps Modbus RTU)。
    2. 左右双指两种接线拓扑自动适配：
       - 双指共用同一串口不同 Modbus 从站地址（如 COM6, slave=1 & slave=2）；
       - 左右指使用两个独立串口（如 COM6 & COM10）；
       - 仅接单指（左指或右指）。
    3. 一键自动扫描可用串口探测电子皮肤、一键软件+硬件动态归零 (`trigger_dynamic_zero`)。
    4. 每轮按指发布有效状态。某指连续失读 25 次后停止轮询该指，需停止再启动以恢复。
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field, replace
from typing import Dict, List, Optional, Tuple

import numpy as np

from robot_core.synria_mapping import pressure_values as _normalize_60


def list_serial_ports() -> List[Dict[str, str]]:
    """列出当前系统所有可用 COM 口及描述。"""
    try:
        from serial.tools import list_ports

        return [
            {
                "device": str(p.device),
                "description": str(p.description or ""),
                "hwid": str(p.hwid or ""),
            }
            for p in sorted(list_ports.comports(), key=lambda x: str(x.device))
        ]
    except Exception:
        return []


@dataclass
class TactileSnapshot:
    left_60_mn: np.ndarray = field(default_factory=lambda: np.zeros(60, dtype=np.float32))
    right_60_mn: np.ndarray = field(default_factory=lambda: np.zeros(60, dtype=np.float32))
    connected_left: bool = False
    connected_right: bool = False
    fps: float = 0.0
    timestamp: float = 0.0  # Oldest valid host receipt in the pair (seconds).
    status_msg: str = "压触传感器未连接"
    source: str = "disconnected"   # "real" | "sim" | "disconnected"
    left_received_at_s: Optional[float] = None
    right_received_at_s: Optional[float] = None


class TactileDriverWorker:
    """Synria 60 点压触传感器采集器，单个后台线程按指轮询。"""

    def __init__(self, baudrate: int = 4_000_000) -> None:
        self.baudrate = int(baudrate)
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._lifecycle = threading.RLock()
        self._ready = threading.Event()
        self._generation = 0
        self._zero_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._left_port: str = ""
        self._left_slave: int = 1
        self._right_port: str = ""
        self._right_slave: int = 2

        self._snapshot = TactileSnapshot()

    @staticmethod
    def sdk_available() -> bool:
        try:
            import tactile_sdk  # noqa: F401
            return True
        except Exception:
            return False

    @staticmethod
    def probe_ports(
        exclude_ports: Tuple[str, ...] = ("COM7", "COM9"),
        baudrates: Tuple[int, ...] = (4_000_000, 115_200),
        slave_candidates: Tuple[int, ...] = (1, 2),
    ) -> List[Dict[str, object]]:
        """
        主动探测在线的 Synria 电子皮肤串口与从站地址（自动跳过机械臂串口 COM7/COM9）。
        """
        try:
            from tactile_sdk import TactilePressureSDK
        except Exception:
            return []

        exclude_u = {p.upper() for p in exclude_ports}
        found: List[Dict[str, object]] = []
        for item in list_serial_ports():
            port = item["device"]
            if port.upper() in exclude_u:
                continue
            for baud in baudrates:
                matched_here = False
                for slave in slave_candidates:
                    sdk = None
                    try:
                        sdk = TactilePressureSDK(port=port, slave_address=slave, baudrate=baud, timeout=0.25)
                        sdk.connect()
                        info = sdk.device.get_info()
                        found.append(
                            {
                                "port": port,
                                "slave": slave,
                                "baudrate": baud,
                                "model": info.device_model,
                                "app_version": info.app_version,
                            }
                        )
                        matched_here = True
                    except Exception:
                        pass
                    finally:
                        if sdk is not None:
                            try:
                                sdk.disconnect()
                            except Exception:
                                pass
                if matched_here:
                    break
        return found

    def get_snapshot(self) -> TactileSnapshot:
        with self._lock:
            snap = self._snapshot
            return replace(snap, left_60_mn=snap.left_60_mn.copy(),
                           right_60_mn=snap.right_60_mn.copy())

    @property
    def is_connected(self) -> bool:
        with self._lock:
            return self._snapshot.connected_left or self._snapshot.connected_right

    @property
    def status_message(self) -> str:
        with self._lock:
            return self._snapshot.status_msg

    def trigger_zero(self) -> None:
        """请求对已连接的压触传感器执行一次动态归零（空载时调用）。"""
        self._zero_evt.set()

    def wait_first_frame(self, timeout_s: float) -> bool:
        return self._ready.wait(timeout_s) and self.is_connected

    @property
    def generation(self) -> int:
        return self._generation

    @property
    def running(self) -> bool:
        thread = self._thread
        return thread is not None and thread.is_alive() and not self._stop_evt.is_set()

    def start(
        self,
        left_port: str = "",
        left_slave: int = 1,
        right_port: str = "",
        right_slave: int = 2,
        baudrate: Optional[int] = None,
    ) -> None:
        with self._lifecycle:
            ports = (str(left_port).strip(), int(left_slave), str(right_port).strip(), int(right_slave))
            baud = int(baudrate) if baudrate is not None else self.baudrate
            if (self.running and baud == self.baudrate and
                    ports == (self._left_port, self._left_slave, self._right_port, self._right_slave)
                    and (not self._ready.is_set() or self.is_connected)):
                return
            self.stop()
            if self._thread is not None:
                return
            self._left_port, self._left_slave, self._right_port, self._right_slave = ports
            self.baudrate = baud
            if not self._left_port and not self._right_port:
                self._offline("未指定压触串口")
                return
            if (self._left_port.upper() == self._right_port.upper()
                    and self._left_slave == self._right_slave):
                self._offline("同一串口的左右指从站地址必须不同")
                return
            self._offline("等待压触首帧")
            self._stop_evt.clear()
            self._zero_evt.clear()
            self._ready.clear()
            self._generation += 1
            self._thread = threading.Thread(target=self._run_loop, name="TactileDriverWorker", daemon=True)
            self._thread.start()

    def _offline(self, message: str) -> None:
        with self._lock:
            self._snapshot = TactileSnapshot(status_msg=message)

    def stop(self) -> None:
        with self._lifecycle:
            self._stop_evt.set()
            self._ready.set()
            self._offline("压触驱动已停止")
            thread = self._thread
            if thread is not None and thread.is_alive():
                thread.join(timeout=2.0)
                if thread.is_alive():
                    self._offline("压触线程尚未退出，暂停重连")
                    return
            self._thread = None
            self._offline("压触驱动已停止")

    def _run_loop(self) -> None:
        ports = (self._left_port, self._right_port)
        slaves = (self._left_slave, self._right_slave)
        shared = ports[0].upper() == ports[1].upper()
        buses = {}
        opened = set()
        try:
            try:
                from tactile_sdk import TactilePressureSDK
            except Exception as exc:
                self._offline(f"缺少 tactile_sdk ({exc})")
                return

            # One SDK object per physical port. A handshake never counts as a pressure sample.
            active = [False, False]
            notes = []
            for i, port in enumerate(ports):
                if not port or self._stop_evt.is_set():
                    continue
                key = port.upper()
                try:
                    if key not in buses:
                        sdk = TactilePressureSDK(port=port, slave_address=slaves[i],
                                                 baudrate=self.baudrate, timeout=0.35)
                        buses[key] = sdk
                        if sdk.connect() is False:
                            raise RuntimeError("连接失败")
                        opened.add(key)
                    if key not in opened:
                        continue
                    sdk = buses[key]
                    if shared:
                        sdk._addr_ref[0] = slaves[i]
                    if sdk.config.set_pressure_value_type(1) is False:
                        raise RuntimeError("未能选择 mN")
                    sdk.pressure.read_all()
                    active[i] = True
                except Exception as exc:
                    notes.append(f"{port}/#{slaves[i]}: {exc}")
            if not any(active):
                self._offline("压触连接失败 " + " / ".join(notes))
                return
            self._poll(buses, ports, slaves, shared, active)
        except Exception as exc:
            self._offline(f"压触采集异常: {exc}")
        finally:
            with self._lock:
                if self._stop_evt.is_set():
                    self._snapshot = TactileSnapshot(status_msg="压触驱动已停止")
            self._ready.set()
            for sdk in buses.values():
                try:
                    sdk.disconnect()
                except Exception:
                    pass

    def _poll(self, buses, ports, slaves, shared, active):
        failures = [0, 0]
        offsets = [[], []]
        fps = 0.0
        previous = time.perf_counter()
        while not self._stop_evt.is_set():
            start = time.perf_counter()
            do_zero = self._zero_evt.is_set()
            if do_zero:
                self._zero_evt.clear()
            readings = [np.zeros(60, np.float32), np.zeros(60, np.float32)]
            received = [None, None]
            tags = []
            for i, side in enumerate(("左", "右")):
                if not active[i] or self._stop_evt.is_set():
                    continue
                sdk = buses[ports[i].upper()]
                try:
                    if shared:
                        sdk._addr_ref[0] = slaves[i]
                        sdk._zero_offsets.clear()
                        sdk._zero_offsets.extend(offsets[i])
                    if do_zero:
                        sdk.config.trigger_dynamic_zero()
                        if shared:
                            offsets[i] = list(sdk._zero_offsets)
                    raw = sdk.pressure.read_fast()
                    host_time = time.perf_counter()
                    readings[i] = _normalize_60(raw)
                    received[i] = host_time
                    failures[i] = 0
                    tags.append(f"{side}({ports[i]}/#{slaves[i]})")
                except Exception:
                    failures[i] += 1
                    # Keep polling transient failures without calling padding a measurement.
                    if failures[i] >= 25:
                        active[i] = False

            times = [value for value in received if value is not None]
            now = time.perf_counter()
            rate = 1.0 / max(1e-4, now-previous)
            previous = now
            fps = rate if fps <= 0.1 else 0.85*fps + 0.15*rate
            if not any(active):
                self._offline("压触传感器通信中断")
                return
            missing = [side for i, side in enumerate(("左", "右")) if ports[i] and received[i] is None]
            status = f"压触在线: {' + '.join(tags)} @ {fps:.0f} Hz" if times else "压触失读，重试中"
            if missing:
                status += " / 无有效读数: " + "、".join(missing)
            with self._lock:
                if self._stop_evt.is_set():
                    return
                self._snapshot = TactileSnapshot(
                    left_60_mn=readings[0], right_60_mn=readings[1],
                    connected_left=received[0] is not None, connected_right=received[1] is not None,
                    left_received_at_s=received[0], right_received_at_s=received[1],
                    timestamp=min(times) if times else 0.0, fps=fps if times else 0.0,
                    status_msg=status, source="real" if times else "disconnected")
                if times:
                    self._ready.set()
            self._stop_evt.wait(max(0., .02-(time.perf_counter()-start)))
