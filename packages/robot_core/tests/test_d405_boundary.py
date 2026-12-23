"""D405 only. No native SDK, camera, Qt application or motion controller required."""
import hashlib
import queue
import sys
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    from shared.env_guard import require_env
    require_env("msdk", task_name="D405 fake capture tests")

import numpy as np
from robot_core import CameraRequirement, RobotPlatform, validate_camera_frame
from robot_core.adapters.realsense_d405 import RealSenseD405Adapter
from robot_core.realsense_d405 import CameraIntrinsics, RealSenseD405Worker


class Frame:
    def __init__(self, array, tick):
        self.data = array
        self.tick = tick

    def get_data(self):
        return self.data

    def get_timestamp(self):
        if self.tick is None:
            raise RuntimeError("no stamp")
        return self.tick

    def get_frame_timestamp_domain(self):
        return "synthetic_clock"


def frames(depth=750, tick=1500):
    color = Frame(np.full((8,10,3), [7,11,13], np.uint8), tick)
    z = Frame(np.full((8,10), depth, np.uint16), None if tick is None else tick+1)
    z.data[0,0] = 0
    return NS(get_color_frame=lambda:color, get_depth_frame=lambda:z)


class FakeRS:
    stream = NS(color="color", depth="depth")
    format = NS(rgb8="RGB8", z16="Z16")
    option = NS(filter_magnitude=0, filter_smooth_alpha=1, filter_smooth_delta=2)
    camera_info = NS(serial_number="serial", name="name", firmware_version="firmware")
    serial = "SYN"
    failures = 0
    scale = .0005

    def __init__(self):
        self.requests = []
        self.closed = 0
        self.events = []
        self.pending = queue.Queue()
        self.entered = threading.Event()
        self.release = threading.Event()
        self.info = NS(width=10,height=8,fx=100.,fy=100.,ppx=5.,ppy=4.,coeffs=[.01,0,0,0,0])
        self.device = NS(supports=lambda k:True, get_info=lambda k: self.serial if k=="serial" else k,
                         first_depth_sensor=lambda:NS(get_depth_scale=lambda:self.scale))

    def context(self):
        return NS(query_devices=lambda:[self.device])

    def config(self):
        opts = []
        return NS(opts=opts, enable_device=opts.append, enable_stream=lambda *a:opts.append(a))

    def pipeline(self):
        def start(config):
            self.requests.append(config.opts)
            if len(self.requests) <= self.failures:
                raise RuntimeError("busy")
            stream = NS(as_video_stream_profile=lambda:NS(get_intrinsics=lambda:self.info))
            return NS(get_device=lambda:self.device, get_stream=lambda k:stream)

        def get(timeout_ms):
            self.entered.set()
            try:
                item = self.pending.get(timeout=.2)
            except queue.Empty:
                raise TimeoutError("no frame")
            if item == "block":
                self.release.wait(8)
                return frames(1000)
            if isinstance(item, Exception):
                raise item
            return item

        def stop():
            self.closed += 1
        return NS(start=start, wait_for_frames=get, stop=stop)

    def _stage(self, label):
        def apply(obj):
            self.events.append(label)
            return obj
        return NS(process=apply, set_option=lambda *a:None)

    def align(self, target):
        return self._stage("align:"+target)

    def spatial_filter(self):
        return self._stage("spatial")

    def hole_filling_filter(self, method):
        return self._stage("fill:"+str(method))


class FakeCapture(unittest.TestCase):
    def setUp(self):
        self.sdk = FakeRS()
        fake = patch.dict(sys.modules, pyrealsense2=self.sdk)
        fake.start()
        self.addCleanup(fake.stop)
        self.adapter = RealSenseD405Adapter("wrist",10,8,30,serial_number="SYN")
        self.addCleanup(self.adapter.disconnect)
        self.addCleanup(self.sdk.release.set)

    def test_rgbd_intrinsics_and_independent_clocks(self):
        raw = frames()
        self.sdk.pending.put(raw)
        start = time.perf_counter()
        self.assertTrue(self.adapter.connect()[0])
        pkt = self.adapter._worker.get_latest()
        raw.get_color_frame().data.fill(0)
        raw.get_depth_frame().data.fill(0)
        frame = self.adapter.get_frame()
        self.assertEqual(self.sdk.requests,[["SYN",("depth",10,8,"Z16",30),("color",10,8,"RGB8",30)]])
        self.assertEqual(self.sdk.events,["align:color","spatial","fill:1"])
        self.assertIsNone(pkt.depth_vis)
        self.assertEqual((frame.rgb.shape,frame.rgb.dtype),((8,10,3),np.uint8))
        self.assertEqual(frame.rgb[0,0].tolist(),[7,11,13])
        self.assertEqual((frame.depth_m.shape,frame.depth_m.dtype),((8,10),np.float32))
        self.assertAlmostEqual(frame.depth_m[4,5],.375)
        self.assertEqual(frame.depth_m[0,0],0.)
        legacy = np.full((8,10),750,np.uint16).astype(np.float32)*.0005
        legacy[0,0] = 0
        np.testing.assert_array_equal(frame.depth_m,legacy)
        self.assertAlmostEqual(pkt.center_depth_mm,375.,delta=.0001)
        self.assertEqual(frame.intrinsics.to_dict(),pkt.intrinsics.to_plugin_dict())
        self.assertEqual(frame.intrinsics.coeffs[0],.01)
        self.assertEqual(frame.serial_number,"SYN")
        self.assertEqual((pkt.color_stamp.timestamp_raw,pkt.depth_stamp.timestamp_raw),(1500,1501))
        self.assertEqual(pkt.color_stamp.domain,"synthetic_clock")
        self.assertEqual(frame.received_clock_domain,"host.perf_counter")
        self.assertTrue(start <= frame.received_at_s <= frame.timestamp <= time.perf_counter())
        self.assertIsNone(frame.sample_time_s)
        self.assertEqual(frame.clock_domain,"unknown")
        self.assertEqual(frame.at_snapshot_read().received_at_s,pkt.received_at_s)
        self.assertTrue(validate_camera_frame(frame,CameraRequirement("wrist"))[0])

    def test_empty_depth_cannot_meet_depth_requirement(self):
        self.sdk.pending.put(frames(0))
        self.assertTrue(self.adapter.connect()[0])
        frame = self.adapter.get_frame()
        self.assertTrue(frame.connected)
        req = CameraRequirement("wrist",require_depth=True,min_valid_depth_ratio=.1)
        self.assertFalse(validate_camera_frame(frame,req)[0])

    def test_missing_stamp_does_not_invent_sample(self):
        self.sdk.pending.put(frames(tick=None))
        self.assertTrue(self.adapter.connect()[0])
        self.assertIsNone(self.adapter._worker.get_latest().color_stamp)
        self.assertIsNone(self.adapter.get_frame().sample_time_s)

    def test_disconnect_restart_and_cache(self):
        self.sdk.pending.put(frames())
        self.assertTrue(self.adapter.connect()[0])
        self.assertTrue(self.adapter.connect()[0])
        self.assertEqual(len(self.sdk.requests),1)
        self.adapter.disconnect()
        self.adapter.disconnect()
        self.assertFalse(self.adapter.is_connected)
        self.assertIsNone(self.adapter.get_frame().rgb)
        self.assertEqual(self.sdk.closed,1)
        self.sdk.pending.put(frames(500))
        self.assertTrue(self.adapter.connect()[0])
        self.assertAlmostEqual(self.adapter.get_frame().depth_m[1,1],.25)
        self.assertEqual(len(self.sdk.requests),2)

    def test_timeout_and_partial_stream(self):
        for kind in ("timeout","partial"):
            with self.subTest(kind=kind):
                self.sdk.pending.put(frames())
                self.assertTrue(self.adapter.connect()[0])
                for _ in range(3):
                    incomplete = frames()
                    incomplete.get_depth_frame = lambda:None
                    self.sdk.pending.put(TimeoutError("lost") if kind=="timeout" else incomplete)
                self.adapter._worker._thread.join(2.)
                self.assertFalse(self.adapter.is_connected)
                self.assertFalse(self.adapter.get_frame().connected)
                self.assertIsNone(self.adapter.get_frame().depth_m)
                self.assertIn("lost" if kind=="timeout" else "RGB", self.adapter.get_frame().status_msg)

    def test_first_frame_timeout_and_late_read(self):
        self.sdk.pending.put("block")
        worker = self.adapter._worker
        worker.start()
        self.assertTrue(self.sdk.entered.wait(2.))
        self.assertFalse(worker.wait_first_frame(.01))
        old = worker._thread
        with patch.object(old, "join", return_value=None):
            worker.stop()
            worker.start()
        self.assertIs(worker._thread,old)
        self.assertFalse(worker.is_connected)
        self.assertEqual(len(self.sdk.requests),1)
        self.sdk.release.set()
        old.join(2.)
        self.assertFalse(old.is_alive())
        self.assertIsNone(worker.get_latest())
        self.assertEqual(self.sdk.closed,1)

    def test_first_frame_failure_and_invalid_format(self):
        self.assertFalse(self.adapter.connect(wait_first_frame_s=.03)[0])
        self.assertFalse(self.adapter.is_connected)
        self.assertIsNone(self.adapter._worker._thread)
        for bad in (np.ones((7,10),np.uint16),np.ones((8,10),np.float32)):
            stream = frames()
            stream.get_depth_frame().data = bad
            self.sdk.pending.put(stream)
            ok,msg = self.adapter.connect()
            self.assertFalse(ok)
            self.assertIn("Z16",msg)
            self.assertFalse(self.adapter.get_frame().connected)

    def test_serial_scale_and_busy(self):
        self.sdk.serial = "OTHER"
        ok,msg = self.adapter.connect()
        self.assertFalse(ok)
        self.assertIn("序列号",msg)
        self.sdk.serial = "SYN"
        self.sdk.scale = float("nan")
        ok,msg = self.adapter.connect()
        self.assertFalse(ok)
        self.assertIn("深度比例",msg)
        self.sdk.failures = 10
        ok,msg = self.adapter.connect()
        self.assertFalse(ok)
        self.assertIn("占用",msg)
        self.assertEqual(len(self.sdk.requests),5)
        self.assertEqual(self.sdk.closed,5)

    def test_fallback(self):
        self.sdk.failures = 1
        self.sdk.pending.put(frames())
        self.assertTrue(self.adapter.connect()[0])
        self.assertEqual(self.sdk.requests[1][1],("depth",640,480,"Z16",15))
        self.assertEqual(self.adapter.get_frame().intrinsics.width,10)

    def test_missing_sdk(self):
        sys.modules["pyrealsense2"] = None
        self.assertEqual(RealSenseD405Worker.list_devices(),[])
        platform = RobotPlatform.from_profile({"cameras":{"w":{"adapter":"realsense_d405"}}})
        cam = platform.cameras["w"]
        ok,msg = cam.connect()
        self.assertFalse(ok)
        self.assertIn("pyrealsense2",msg)
        self.assertNotIn("Studio",msg)
        self.assertFalse(cam.get_frame().connected)


class StudioCompatibility(unittest.TestCase):
    def test_original_packet_and_preview(self):
        with patch.dict(sys.modules, pyrealsense2=FakeRS()):
            from studio.drivers import realsense_d405 as ui
            self.assertIs(ui.CameraIntrinsics,CameraIntrinsics)
            self.assertTrue(issubclass(ui.RealSenseD405Worker,RealSenseD405Worker))
            sdk = sys.modules["pyrealsense2"]
            sdk.pending.put(frames())
            w = ui.RealSenseD405Worker(10,8,30)
            try:
                w.start()
                self.assertTrue(w.wait_first_frame(2.))
                p = w.get_latest()
                self.assertIsInstance(p,ui.D405FramePacket)
                # Repeat the exact pre-migration input, before SDK quantization.
                depth = np.full((8,10),.375,np.float32)
                depth[0,0] = 0
                values = [ui.colorize_depth_m(depth),ui.unproject_pixel_to_cam_cv(6,4,depth,p.intrinsics),
                          ui.unproject_roi_to_points_cam_cv(0,0,9,7,depth,p.intrinsics)]
                print("preview and geometry", [hashlib.sha256(v.tobytes()).hexdigest() for v in values])
                np.testing.assert_array_equal(p.depth_vis,ui.colorize_depth_m(p.depth_m))
                self.assertEqual(p.depth_vis[0,0].tolist(),[18,22,28])
                np.testing.assert_allclose(values[1],[.00375,0,.375])
                self.assertEqual(values[2].shape,(19,3))
            finally:
                w.stop()
            self.assertIsNone(w.get_latest())


if __name__ == "__main__":
    unittest.main(verbosity=2)
