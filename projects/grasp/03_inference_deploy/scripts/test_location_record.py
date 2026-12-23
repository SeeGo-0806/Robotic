"""Synthetic-only fault injection and bounded writer benchmark."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from shared.env_guard import require_env
if __name__ == "__main__":
    require_env("msdk", task_name="P1 record fault checks")

import numpy as np
from location_record import RunWriter, read_trial, write_trial
from verify_location_records import RUNS, sample, evaluate, reread


def trial(directory, case="normal"):
    inputs, arrays = sample(case)
    event = dict(evaluate(inputs, arrays), duration_s=.002, trial_id="trial")
    return (directory, dict(trial_id="trial", schema_version=1, source="synthetic"), inputs, arrays, event)


class RecordingTests(unittest.TestCase):
    def setUp(self):
        RUNS.mkdir(exist_ok=True,parents=True)
        self.root = Path(tempfile.mkdtemp(dir=RUNS, prefix="p1_test_"))

    def test_fresh_process_corruption(self):
        path = self.root/"corrupt"
        write_trial(*trial(path))
        with (path/"observation.npz").open("ab") as f:
            f.write(b"modified temporary fixture")
        child = subprocess.run([sys.executable,"-B","-X","utf8",
            str(Path(__file__).with_name("verify_location_records.py")), "--read",str(path)],
            capture_output=True, cwd=self.root)
        self.assertNotEqual(child.returncode,0)
        self.assertIn(b"digest mismatch: observation.npz", child.stderr)

    def test_reject_metadata_changes_and_overwrite(self):
        for name in ("manifest.json", "inputs.json", "events.jsonl", "metrics.json"):
            with self.subTest(name=name):
                path = self.root/name
                write_trial(*trial(path))
                with self.assertRaises(FileExistsError):
                    write_trial(*trial(path))
                with (path/name).open("ab") as f:
                    f.write(b" ")
                with self.assertRaisesRegex(ValueError, "digest"):
                    read_trial(path)

    def test_interrupted_is_not_success(self):
        path = self.root/"interrupted"
        write_trial(*trial(path,"operator"))
        manifest, _, _, event, metrics = read_trial(path)
        self.assertEqual(manifest["status"],"interrupted")
        self.assertEqual(event["reason"],"operator_interrupt")
        self.assertEqual(metrics["successes"],0)
        self.assertTrue(metrics["incomplete"])

    def test_disk_failure(self):
        path = self.root/"failed_io"
        with patch.object(Path,"write_bytes",side_effect=OSError("synthetic disk full")):
            writer = RunWriter()
            writer.submit(*trial(path))
            with self.assertRaisesRegex(RuntimeError,"synthetic disk full"):
                writer.finish()
        with self.assertRaisesRegex(ValueError,"incomplete"):
            read_trial(path)

    def test_backpressure(self):
        entered, release = threading.Event(), threading.Event()
        def blocked(*args):
            entered.set()
            release.wait(3)
        with patch("location_record.write_trial",side_effect=blocked):
            w = RunWriter(capacity=1)
            item = trial(self.root/"blocked")
            try:
                self.assertTrue(w.submit(*item))
                self.assertTrue(entered.wait(2))
                self.assertTrue(w.submit(*item))
                self.assertFalse(w.submit(*item))
            finally:
                release.set()
                with self.assertRaisesRegex(RuntimeError,"dropped=1"):
                    w.finish()

    def test_read_without_defaults_or_devices(self):
        path = self.root/"read"
        write_trial(*trial(path))
        original = {p:p.read_bytes() for p in path.iterdir()}
        with patch("robot_core.RobotPlatform.from_profile",side_effect=AssertionError) as create, \
             patch("robot_core.RobotPlatform.connect",side_effect=AssertionError) as connect, \
             patch("grasp_pose_estimator.load_calibration_context",side_effect=AssertionError) as load:
            reread(path)
            for f in (create,connect,load):
                f.assert_not_called()
        self.assertEqual(original,{p:p.read_bytes() for p in path.iterdir()})

    def test_latency_sample(self):
        # Includes inference and queue submission, excludes scene generation.
        args = [trial(self.root/str(i)) for i in range(20)]
        times = {}
        for mode in ("baseline","writer"):
            w = RunWriter(20) if mode == "writer" else None
            elapsed = []
            try:
                for item in args:
                    start = time.perf_counter()
                    result = evaluate(item[2],item[3])
                    if w:
                        self.assertTrue(w.submit(*item))
                    elapsed.append(1000*(time.perf_counter()-start))
                    self.assertEqual(result["status"],"success")
            finally:
                if w:
                    w.finish()
                    times.update(peak=w.peak,dropped=w.dropped)
            times[mode+"_ms_median_p95"] = np.percentile(elapsed,[50,95]).tolist()
        print("latency",json.dumps(times))


if __name__ == "__main__":
    unittest.main(verbosity=2)
