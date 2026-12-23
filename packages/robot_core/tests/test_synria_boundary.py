"""Offline-only Synria protocol and mapping tests. No physical ports or controller."""
import hashlib
import importlib.util
import os
import queue
import sys
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    from shared.env_guard import require_env
    require_env("msdk", task_name="Synria fake SDK")
    os.environ["QT_QPA_PLATFORM"] = "offscreen"

import numpy as np
from robot_core import RobotPlatform, TactileRequirement, validate_tactile_frame
from robot_core.adapters.synria_tactile import SynriaTactileAdapter
from robot_core.synria_tactile import TactileDriverWorker
from robot_core.synria_mapping import pressure_values, taxel_coordinates

PINS = {"left": "fc8cf161be54161e152778496674a271740bc4d0e11869fe892e26e7b0fbe5c1",
        "right": "889683206cd224552bf4987376a914fe6494cbd0525429989de8e5b93bd2814a"}
ZERO = [0]*60


class FakeBus:
    def __init__(self):
        self.opened = []
        self.closed = []
        self.reads = queue.Queue()
        self.replies = queue.Queue()
        self.zeroed = []
        self.reject = False

    def create(self, port, slave_address, **kw):
        if not port.startswith("FAKE"):
            raise AssertionError(port)
        device = NS(_addr_ref=[slave_address], _zero_offsets=[])
        def read():
            addr = device._addr_ref[0]
            self.reads.put((port, addr, tuple(device._zero_offsets)))
            item = self.replies.get(timeout=.4)
            if isinstance(item, Exception):
                raise item
            return item
        def zero():
            self.zeroed.append(device._addr_ref[0])
            device._zero_offsets[:] = [device._addr_ref[0]]
        device.connect = lambda:self.opened.append(port)
        device.disconnect = lambda:self.closed.append(port)
        device.pressure = NS(read_all=lambda:ZERO, read_fast=read)
        device.config = NS(set_pressure_value_type=lambda value:value == 1 and not self.reject,
                           trigger_dynamic_zero=zero)
        return device

    def feed(self, *items):
        for item in items:
            self.replies.put(item)

    def entered(self):
        return self.reads.get(timeout=3)


class FakeCapture(unittest.TestCase):
    def setUp(self):
        self.bus = FakeBus()
        guard = patch.dict(sys.modules, serial=None, tactile_sdk=NS(TactilePressureSDK=self.bus.create))
        guard.start()
        self.addCleanup(guard.stop)
        self.adapter = SynriaTactileAdapter(left_port="FAKE_A")
        self.worker = self.adapter._worker
        self.addCleanup(self.adapter.disconnect)
        self.addCleanup(self.bus.feed, None, None)

    def features(self):
        return RobotPlatform.get_tactile_features(NS(tactile=self.adapter))

    def test_zero_failure_and_recovery(self):
        self.bus.feed(ZERO)
        self.assertTrue(self.adapter.connect(zero_on_connect=False)[0])
        self.bus.entered()
        self.bus.entered()  # second read blocked, first snapshot published
        zero = self.adapter.get_frame()
        self.assertTrue(zero.connected_left)
        self.assertEqual(zero.source,"real")
        self.assertTrue(self.features().valid)
        self.assertEqual(self.features().effective_force_mn,0)
        self.assertIsNone(zero.sample_time_s)
        self.assertEqual(zero.received_clock_domain,"host.perf_counter")
        self.assertTrue(0 < zero.timestamp == zero.received_at_s <= time.perf_counter())
        for bad in (None, [], [2]*59, [2]*61, [float("nan")]*60, [float("inf")]*60,
                    ["0"]*60, [[1]*10]*6, OSError("simulated loss")):
            with self.subTest(kind=type(bad).__name__):
                self.bus.feed(bad)
                self.bus.entered()
                f = self.adapter.get_frame()
                self.assertTrue(self.worker.running)
                self.assertFalse(f.connected)
                self.assertFalse(self.adapter.is_connected)
                self.assertFalse(self.features().valid)
                self.assertFalse(validate_tactile_frame(f,TactileRequirement())[0])
                self.assertEqual((f.timestamp, f.received_at_s, f.source),(0.,None,"disconnected"))
                np.testing.assert_array_equal(f.left_mn,ZERO)
        self.bus.feed(np.arange(60)-1)
        self.bus.entered()
        f = self.adapter.get_frame()
        self.assertTrue(f.connected_left)
        self.assertEqual(f.left_mn.dtype, np.float32)
        self.assertEqual(f.left_mn[0],0)
        self.assertEqual(f.left_mn[-1],58)
        self.assertTrue(self.features().valid)
        self.assertGreater(f.timestamp,zero.timestamp)
        f.left_mn.fill(-1)
        f.taxels_left_mm.fill(0)
        self.assertEqual(self.adapter.get_frame().left_mn[59],58)
        self.assertNotEqual(self.adapter.get_frame().taxels_left_mm[0,0],0)

    def test_shared_bus_partial_and_recovery(self):
        self.bus.feed(None, np.arange(60))
        self.assertTrue(self.adapter.connect(right_port="FAKE_A",zero_on_connect=False)[0])
        self.assertEqual([self.bus.entered()[1] for _ in range(3)], [1,2,1])
        f = self.adapter.get_frame()
        self.assertEqual(self.bus.opened,["FAKE_A"])
        self.assertEqual((f.connected_left,f.connected_right),(False,True))
        self.assertTrue(validate_tactile_frame(f,TactileRequirement())[0])
        both = TactileRequirement(require_both_fingers=True)
        self.assertFalse(validate_tactile_frame(f,both)[0])
        feat = self.features()
        self.assertEqual(feat.effective_force_mn,1770)
        self.assertIsNone(feat.cop_left_mm)
        np.testing.assert_allclose(feat.cop_right_mm,[39.88135711091354,.5152585272398376])
        self.bus.feed(ZERO,ZERO)
        self.bus.entered()
        self.bus.entered()
        f = self.adapter.get_frame()
        self.assertTrue(validate_tactile_frame(f,both)[0])
        snap = self.worker.get_snapshot()
        self.assertTrue(snap.timestamp == snap.left_received_at_s <= snap.right_received_at_s)
        self.bus.feed(np.arange(60),OSError("right"))
        self.bus.entered()
        self.bus.entered()
        feat = self.features()
        self.assertTrue(feat.connected_left and not feat.connected_right)
        np.testing.assert_allclose(feat.cop_left_mm,[39.88135711091354,.5072042254657398])
        self.assertIsNone(feat.cop_right_mm)

    def test_software_zero_offsets_are_separate(self):
        self.worker.start("FAKE_A",1,"FAKE_A",2)
        self.bus.entered()
        self.worker.trigger_zero()
        self.bus.feed(*([ZERO]*6))
        sequence = [self.bus.entered() for _ in range(6)]
        self.assertEqual(self.bus.zeroed,[1,2])
        self.assertEqual(sequence[-3][2],(1,))
        self.assertEqual(sequence[-2][2],(2,))

    def test_dual_bus_retry_limit_then_restart(self):
        self.bus.feed(*([None,ZERO]*25))
        self.worker.start("FAKE_A",1,"FAKE_B",2)
        for _ in range(50):
            self.bus.entered()
        self.assertEqual(self.bus.entered()[0],"FAKE_B")
        self.assertTrue(self.adapter.get_frame().connected_right)
        self.assertFalse(self.adapter.get_frame().connected_left)
        self.bus.feed(*([None]*25))
        self.worker._thread.join(3)
        self.assertFalse(self.worker.running)
        self.assertFalse(self.adapter.is_connected)
        self.assertEqual(self.bus.closed,["FAKE_A","FAKE_B"])
        self.bus.feed(ZERO)
        self.assertTrue(self.adapter.connect(zero_on_connect=False)[0])
        self.assertTrue(self.adapter.get_frame().connected_left)

    def test_repeated_connect_does_not_zero_or_open_again(self):
        self.bus.feed(ZERO)
        self.assertTrue(self.adapter.connect(zero_on_connect=False)[0])
        self.assertTrue(self.adapter.connect()[0])
        self.assertEqual(self.bus.opened,["FAKE_A"])
        self.assertEqual(self.bus.zeroed,[])
        self.adapter.disconnect()
        self.adapter.disconnect()
        self.assertEqual(self.bus.closed,["FAKE_A"])
        self.assertFalse(self.adapter.get_frame().connected)

    def test_late_read_cannot_republish_or_start_second_worker(self):
        self.worker.start("FAKE_A")
        self.bus.entered()
        previous = self.worker._thread
        with patch.object(previous,"join",return_value=None):
            self.worker.stop()
            self.worker.start("FAKE_B")
        self.assertIs(previous,self.worker._thread)
        self.bus.feed([42]*60)
        previous.join(2)
        self.assertFalse(previous.is_alive())
        self.assertFalse(self.adapter.is_connected)
        self.assertEqual(self.adapter.get_frame().left_mn.sum(),0)
        self.assertEqual(self.bus.closed,["FAKE_A"])

    def test_timeout_and_handshake(self):
        self.assertFalse(self.adapter.connect(wait_first_frame_s=.03)[0])
        self.assertEqual(self.bus.closed,["FAKE_A"])
        self.bus.reject = True
        ok,msg = self.adapter.connect()
        self.assertFalse(ok)
        self.assertIn("mN",msg)
        self.assertEqual(self.bus.closed,["FAKE_A","FAKE_A"])

    def test_no_sdk_no_implicit_probe_or_duplicate_address(self):
        with patch.object(TactileDriverWorker,"probe_ports",side_effect=AssertionError) as probe:
            ok,msg = SynriaTactileAdapter(auto_probe=True).connect()
            self.assertFalse(ok)
            self.assertIn("exclude_ports",msg)
            probe.assert_not_called()
        self.assertFalse(self.adapter.connect(right_port="FAKE_A",right_slave=1)[0])
        self.assertEqual(self.bus.opened,[])
        sys.modules["tactile_sdk"] = None
        ok,msg = self.adapter.connect()
        self.assertFalse(ok)
        self.assertIn("tactile_sdk",msg)

    def test_layout(self):
        for side, expected in PINS.items():
            coords = taxel_coordinates(side)
            self.assertEqual(coords.shape,(60,2))
            self.assertEqual(hashlib.sha256(coords.tobytes()).hexdigest(),expected)
        for value in (None, [False]*60, [float("nan")]*60):
            with self.assertRaises(ValueError):
                pressure_values(value)


class StudioCompatibility(unittest.TestCase):
    def test_offscreen_and_mesh_mapping(self):
        os.environ["QT_QPA_PLATFORM"] = "offscreen"
        asset = importlib.util.find_spec("synriard").origin
        with patch.dict(sys.modules, synriard=NS(__file__=asset), tactile_sdk=None,
                        serial=None, alicia_m_sdk=None):
            from PySide6.QtWidgets import QApplication
            from studio.drivers.tactile_driver import TactileDriverWorker as Legacy
            from studio.ui_qt.tactile_widget import TactileHeatmapWidget
            from studio.tactile.finger_tactile import AliciaMFingerTactileMapper
            self.assertIs(Legacy,TactileDriverWorker)
            app = QApplication.instance() or QApplication([])
            self.assertEqual(app.platformName(),"offscreen")
            mapper = AliciaMFingerTactileMapper(resolution_mm=1.)
            for side in PINS:
                np.testing.assert_array_equal(taxel_coordinates(side),mapper.taxels[side])
            widget = TactileHeatmapWidget(mapper)
            widget.update_from_real_60pt(np.arange(60),np.zeros(60))
            self.assertEqual(widget.left_canvas._frame.total_force_mn,1770)
            self.assertEqual(widget.right_canvas._frame.total_force_mn,0)
            widget.update_from_real_60pt(None,ZERO)
            self.assertIsNone(widget.left_canvas._frame)
            self.assertIsNone(widget.left_canvas._qimg)
            self.assertIsNotNone(widget.right_canvas._frame)
            widget.update_from_real_60pt(None,None)
            self.assertIsNone(widget.right_canvas._frame)
            widget.update_from_real_60pt(ZERO,None)
            self.assertEqual(widget.left_canvas._frame.total_force_mn,0)
            self.assertIsNone(widget.right_canvas._frame)
            widget.update_from_contacts([],[])
            self.assertIsNotNone(widget.right_canvas._frame)
            widget.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
