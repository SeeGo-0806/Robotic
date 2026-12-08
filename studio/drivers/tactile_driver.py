"""
tactile_driver.py — Synria 60 点压触电子皮肤独立后台驱动（官方 tactile_sdk + 热插拔 + 自动降级）

支持场景：
    1. 官方 Synria `tactile-pressure-sdk` (`tactile_sdk.TactilePressureSDK`，默认 4 Mbps Modbus RTU)。
    2. 左右双指两种接线拓扑自动适配：
       - 双指共用同一串口不同 Modbus 从站地址（如 COM6, slave=1 & slave=2）；
       - 左右指使用两个独立串口（如 COM6 & COM10）；
       - 仅接单指（左指或右指）。
    3. 一键自动扫描可用串口探测电子皮肤、一键软件+硬件动态归零 (`trigger_dynamic_zero`)。
    4. 独立后台线程 + 掉线自动降级，绝不阻塞机械臂串口或 D405 相机取流。
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np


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
    timestamp: float = 0.0
    status_msg: str = "压触传感器未连接"
    source: str = "disconnected"   # "real" | "sim" | "disconnected"


def _normalize_60(vals: Optional[List[int]]) -> np.ndarray:
    arr = np.zeros(60, dtype=np.float32)
    if not vals:
        return arr
    raw = np.asarray(vals, dtype=np.float32).ravel()
    n = min(60, raw.size)
    arr[:n] = np.maximum(0.0, raw[:n])
    return arr


class TactileDriverWorker:
    """Synria 60 点压触传感器多线程热插拔采集器。"""

    def __init__(self, baudrate: int = 4_000_000) -> None:
        self.baudrate = int(baudrate)
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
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
            return TactileSnapshot(
                left_60_mn=snap.left_60_mn.copy(),
                right_60_mn=snap.right_60_mn.copy(),
                connected_left=snap.connected_left,
                connected_right=snap.connected_right,
                fps=snap.fps,
                timestamp=snap.timestamp,
                status_msg=snap.status_msg,
                source=snap.source,
            )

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

    def start(
        self,
        left_port: str = "",
        left_slave: int = 1,
        right_port: str = "",
        right_slave: int = 2,
        baudrate: Optional[int] = None,
    ) -> None:
        self.stop()
        self._left_port = str(left_port).strip()
        self._left_slave = int(left_slave)
        self._right_port = str(right_port).strip()
        self._right_slave = int(right_slave)
        if baudrate is not None:
            self.baudrate = int(baudrate)

        if not self._left_port and not self._right_port:
            with self._lock:
                self._snapshot = TactileSnapshot(status_msg="未指定压触串口（待机降级模式）", source="disconnected")
            return

        self._stop_evt.clear()
        self._zero_evt.clear()
        self._thread = threading.Thread(target=self._run_loop, name="TactileDriverWorker", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._thread = None
        with self._lock:
            self._snapshot.connected_left = False
            self._snapshot.connected_right = False
            self._snapshot.source = "disconnected"
            self._snapshot.status_msg = "压触驱动已停止"

    def _run_loop(self) -> None:
        try:
            from tactile_sdk import TactilePressureSDK
        except Exception as exc:
            with self._lock:
                self._snapshot = TactileSnapshot(
                    status_msg=f"缺少 tactile_sdk ({exc})，已降级待机",
                    source="disconnected",
                )
            return

        sdk_left = None
        sdk_right = None
        shared_bus = (
            bool(self._left_port)
            and bool(self._right_port)
            and self._left_port.upper() == self._right_port.upper()
            and self._left_slave != self._right_slave
        )
        ok_left = False
        ok_right = False
        err_notes: List[str] = []

        try:
            # 1. 打开串口并切到标定压力值 (mN)
            if self._left_port:
                try:
                    sdk_left = TactilePressureSDK(
                        port=self._left_port,
                        slave_address=self._left_slave,
                        baudrate=self.baudrate,
                        timeout=0.35,
                    )
                    sdk_left.connect()
                    try:
                        sdk_left.config.set_pressure_value_type(1)
                    except Exception:
                        pass
                    # 握手验证一帧
                    sdk_left.pressure.read_all()
                    ok_left = True
                except Exception as exc:
                    err_notes.append(f"左指({self._left_port}/#{self._left_slave}): {exc}")
                    if sdk_left is not None and not shared_bus:
                        try:
                            sdk_left.disconnect()
                        except Exception:
                            pass
                        sdk_left = None

            if self._right_port:
                if shared_bus and sdk_left is not None and sdk_left.is_connected:
                    # 共用同一 RS485 总线：通过切换从站地址轮询，无需重复打开串口
                    try:
                        sdk_left._addr_ref[0] = self._right_slave
                        try:
                            sdk_left.config.set_pressure_value_type(1)
                        except Exception:
                            pass
                        sdk_left.pressure.read_all()
                        ok_right = True
                    except Exception as exc:
                        err_notes.append(f"右指({self._right_port}/#{self._right_slave}): {exc}")
                    finally:
                        sdk_left._addr_ref[0] = self._left_slave
                else:
                    try:
                        sdk_right = TactilePressureSDK(
                            port=self._right_port,
                            slave_address=self._right_slave,
                            baudrate=self.baudrate,
                            timeout=0.35,
                        )
                        sdk_right.connect()
                        try:
                            sdk_right.config.set_pressure_value_type(1)
                        except Exception:
                            pass
                        sdk_right.pressure.read_all()
                        ok_right = True
                    except Exception as exc:
                        err_notes.append(f"右指({self._right_port}/#{self._right_slave}): {exc}")
                        if sdk_right is not None:
                            try:
                                sdk_right.disconnect()
                            except Exception:
                                pass
                            sdk_right = None

            if not ok_left and not ok_right:
                detail = "；".join(err_notes) if err_notes else "未收到压触设备响应"
                with self._lock:
                    self._snapshot = TactileSnapshot(
                        status_msg=f"压触连接失败（已安全降级）：{detail}",
                        source="disconnected",
                    )
                return

            # 2. 高频采集循环 (~50 Hz)
            fps_acc = 0.0
            t_prev = time.perf_counter()
            fail_left = 0
            fail_right = 0
            left_zero: List[int] = []
            right_zero: List[int] = []

            while not self._stop_evt.is_set():
                t0 = time.perf_counter()
                do_zero = self._zero_evt.is_set()
                if do_zero:
                    self._zero_evt.clear()

                l_arr = np.zeros(60, dtype=np.float32)
                r_arr = np.zeros(60, dtype=np.float32)

                if ok_left and sdk_left is not None:
                    try:
                        if shared_bus:
                            sdk_left._addr_ref[0] = self._left_slave
                            sdk_left._zero_offsets.clear()
                            sdk_left._zero_offsets.extend(left_zero)
                        if do_zero:
                            sdk_left.config.trigger_dynamic_zero()
                            left_zero = list(sdk_left._zero_offsets)
                        vals = sdk_left.pressure.read_fast()
                        if vals is not None:
                            l_arr = _normalize_60(vals)
                            fail_left = 0
                        else:
                            fail_left += 1
                    except Exception:
                        fail_left += 1
                    if fail_left >= 25:
                        ok_left = False

                if ok_right:
                    try:
                        target_sdk = sdk_left if shared_bus else sdk_right
                        if target_sdk is not None:
                            if shared_bus:
                                target_sdk._addr_ref[0] = self._right_slave
                                target_sdk._zero_offsets.clear()
                                target_sdk._zero_offsets.extend(right_zero)
                            if do_zero:
                                target_sdk.config.trigger_dynamic_zero()
                                right_zero = list(target_sdk._zero_offsets)
                            vals = target_sdk.pressure.read_fast()
                            if vals is not None:
                                r_arr = _normalize_60(vals)
                                fail_right = 0
                            else:
                                fail_right += 1
                    except Exception:
                        fail_right += 1
                    if fail_right >= 25:
                        ok_right = False

                if not ok_left and not ok_right:
                    with self._lock:
                        self._snapshot = TactileSnapshot(
                            status_msg="压触传感器通信中断（已自动降级，不影响控臂）",
                            source="disconnected",
                        )
                    break

                now = time.perf_counter()
                inst_fps = 1.0 / max(1e-4, now - t_prev)
                t_prev = now
                fps_acc = inst_fps if fps_acc <= 0.1 else (0.85 * fps_acc + 0.15 * inst_fps)

                active_tags = []
                if ok_left:
                    active_tags.append(f"左({self._left_port}/#{self._left_slave})")
                if ok_right:
                    active_tags.append(f"右({self._right_port}/#{self._right_slave})")

                with self._lock:
                    self._snapshot = TactileSnapshot(
                        left_60_mn=l_arr,
                        right_60_mn=r_arr,
                        connected_left=ok_left,
                        connected_right=ok_right,
                        fps=fps_acc,
                        timestamp=now,
                        status_msg=f"压触在线: {' + '.join(active_tags)} @ {fps_acc:.0f} Hz",
                        source="real",
                    )

                sleep_t = 0.02 - (time.perf_counter() - t0)
                if sleep_t > 0:
                    time.sleep(sleep_t)
        finally:
            for s in (sdk_left, sdk_right):
                if s is not None:
                    try:
                        s.disconnect()
                    except Exception:
                        pass
            with self._lock:
                self._snapshot.connected_left = False
                self._snapshot.connected_right = False
                self._snapshot.source = "disconnected"
