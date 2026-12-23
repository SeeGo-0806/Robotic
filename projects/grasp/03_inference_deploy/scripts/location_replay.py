"""P1-03. Frozen synthetic inputs, separate workers and reference scoring."""
import argparse
import copy
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from uuid import uuid4

from shared.env_guard import require_env

if __name__ == "__main__":
    require_env("msdk", task_name="P1 synthetic replay")

import numpy as np
from location_record import digest, encode, read_trial

HERE = Path(__file__).resolve()
LOG = HERE.parents[4]/"runtime_logs"
SOURCE = LOG/"runs"/"offline_c7e853aa9e2d"
ROOT = LOG/"replay"
NAMES = ("normal", "no_depth", "no_pose", "no_target", "operator", "stale")
MODES = ("v6", "median_xy")
ATOL = 1e-7
NUMERIC = ("T_base_grasp", "surface_m", "width_mm")
# Base-frame top centres in mm. No calibration solver or predictor produces these labels.
TOPS = {f"ref_{i:02}": [x, y, 60.2]
        for i, (x, y) in enumerate((x, y) for x in (298.4, 312.7, 329.9, 342.2)
                                   for y in (-25.4, 5.3, 38.6))}
PINS = {
    "normal": "2362c9626f5737b59aedeb5059d06ab95ce341e0f4fa7918188bd735280a96d9",
    "no_depth": "35d7123cd08dfb2caddbc67931f9b856b6acb4c1021bd89b5c05ac29fa9e0811",
    "no_pose": "26f0631cdf5fe29913e3d85763322f832348919576a82070ed8809459ce94327",
    "no_target": "32e2c5bbd3271d00bcb511e3a733b6492aa9cd2c3c100dc4f99b49a6bc35e7cf",
    "operator": "2b90d7e85f1096a1d9b9d7287bbcec33c5963080f92775bd5b16a24c0c38513f",
    "stale": "fc63b91525b10e990470cbed8876e8d8115f43475f1701892e9b49daa14ce423",
}


def original(name):
    path = SOURCE/name
    if digest((path/"manifest.json").read_bytes()) != PINS[name]:
        raise ValueError("source changed")
    return read_trial(path)


def project(top, template):
    """Analytic projection of an independent grid, 1 px and 1 mm quantization."""
    x, y, z = top
    depth = 360-z
    u, v = round(48+(10-y)*200/depth), round(36+(320-x)*200/depth)
    cfg = copy.deepcopy(template)
    cfg["pixel"] = [u, v]
    cfg["detection"]["bbox_xyxy"] = [u-12, v-8, u+13, v+9]
    mask = np.zeros((72, 96), dtype=np.uint8)
    mask[v-8:v+9, u-12:u+13] = 1
    rgb = np.zeros((72, 96, 3), dtype=np.uint8)
    rgb[mask > 0] = (200, 110, 30)
    # Identical asymmetric corner omission for both algorithms on every grid point.
    mask[v-8:v-1, u-12:u-4] = 0
    stream = io.BytesIO()
    np.savez(stream, rgb=rgb, depth_m=np.full(mask.shape, round(depth)/1000, np.float32), mask=mask)
    return encode(cfg), stream.getvalue()


def freeze(folder, create):
    template = original("normal")[1]
    index = dict(PINS)
    if create:
        folder.mkdir()
    for name, top in TOPS.items():
        data = project(top, template)
        index[name] = [digest(x) for x in data]
        for ext, obj in zip((".json", ".npz"), data):
            path = folder/(name+ext)
            if create:
                with path.open("xb") as f:
                    f.write(obj)
            if digest(path.read_bytes()) != digest(obj):
                raise ValueError("frozen input changed")
    if create:
        (folder/"index.json").write_bytes(encode(index))
    if (folder/"index.json").read_bytes() != encode(index):
        raise ValueError("index changed")
    return digest(encode(index))


def inputs(folder, fingerprint):
    data = (folder/"index.json").read_bytes()
    if digest(data) != fingerprint:
        raise ValueError("index digest")
    index = json.loads(data)
    for name in NAMES:
        _, cfg, arrays, _, _ = original(name)
        yield name, cfg, arrays
    for name in TOPS:
        data = [(folder/(name+ext)).read_bytes() for ext in (".json", ".npz")]
        if [digest(x) for x in data] != index[name]:
            raise ValueError("observation digest")
        with np.load(io.BytesIO(data[1]), allow_pickle=False) as obs:
            yield name, json.loads(data[0]), dict(obs)


class NoHardware:
    """Regression tripwires for the supported Python entry points, not an OS sandbox."""
    calls = 0
    blocked = {"studio", "alicia_m_sdk", "pyrealsense2", "serial", "synria_tactile"}

    def deny(self, *args, **kwargs):
        self.calls += 1
        raise PermissionError("hardware forbidden in replay")

    def find_spec(self, fullname, path=None, target=None):
        if fullname.split(".")[0] in self.blocked:
            self.deny()

    def audit(self, event, args):
        if event == "open":
            name, _, flags = args
            if flags & (os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_TRUNC | os.O_APPEND):
                raise PermissionError("read-only worker")
            if isinstance(name, str) and name.lower().endswith((".yaml", ".yml", ".onnx")):
                raise PermissionError("live input")
        if event in {"os.rename","os.remove","os.mkdir","os.rmdir","subprocess.Popen","os.system",
                     "socket.connect","os.truncate","os.link","os.symlink"}:
            raise PermissionError(event)

    def install(self):
        if self.blocked.intersection(sys.modules):
            raise RuntimeError("unexpected hardware module")
        sys.meta_path.insert(0, self)
        sys.addaudithook(self.audit)
        import cv2
        from robot_core import RobotPlatform, adapters
        cv2.VideoCapture = self.deny
        for cls in (RobotPlatform, adapters.AliciaMArmAdapter, adapters.AliciaMGripperAdapter,
                    adapters.RealSenseD405Adapter, adapters.SynriaTactileAdapter):
            cls.__init__ = self.deny
            cls.connect = self.deny
        RobotPlatform.from_profile = self.deny


def worker(folder, fingerprint, mode):
    guard = NoHardware()
    guard.install()
    from verify_location_records import evaluate
    from replay_backend import ReplayBackend, MedianXYPredictor, MaskDepthTopDownPredictor
    cls = {"v6": MaskDepthTopDownPredictor, "median_xy": MedianXYPredictor}[mode]
    rows = {}
    for name, cfg, arrays in inputs(folder, fingerprint):
        backend = ReplayBackend(cfg, arrays)
        rows[name] = evaluate(cfg, arrays, backend=backend, predictor=cls(**cfg["predictor"]))
    if guard.calls:
        raise RuntimeError("hardware attempt")
    return dict(mode=mode, batch=fingerprint, rows=rows, hardware_calls=guard.calls)


def compare(a, b):
    if set(a) != set(b):
        raise ValueError("case mismatch")
    delta = dict.fromkeys(NUMERIC, 0.)
    for name, row in a.items():
        other = b[name]
        if set(row) != set(other):
            raise ValueError("fields: "+name)
        for key, value in row.items():
            if key not in NUMERIC:
                if value != other[key]:
                    raise ValueError("decision mismatch: "+key)
                continue
            x, y = np.asarray(value), np.asarray(other[key])
            if x.shape != y.shape or not np.isfinite(x).all() or not np.isfinite(y).all():
                raise ValueError("invalid output")
            np.testing.assert_allclose(x, y, rtol=0, atol=ATOL)
            delta[key] = max(delta[key], float(np.max(np.abs(x-y))))
    return delta


def stats(rows):
    errors, rejected = {}, {}
    for name, top in TOPS.items():
        row = rows[name]
        if row["status"] != "success":
            rejected[name] = row["status"]
            continue
        if (row["target"], row["detection_index"]) != ("block", 0):
            raise ValueError("wrong identity")
        center = np.array(top)-[0, 0, 14]
        errors[name] = (1000*np.asarray(row["T_base_grasp"])[:3, 3]-center).tolist()
    result = dict(total=len(TOPS), n=len(errors), failed=len(rejected)-list(rejected.values()).count("abstained"),
                  abstained=list(rejected.values()).count("abstained"), excluded=rejected,
                  errors_mm=errors, bias_mm=None, median_mm=None, p95_mm=None, max_mm=None)
    if errors:
        e = np.array(list(errors.values()))
        distance = np.linalg.norm(e, axis=1)
        result.update(bias_mm=e.mean(axis=0).tolist(), median_mm=float(np.median(distance)),
                      p95_mm=float(np.percentile(distance, 95)), max_mm=float(distance.max()))
    return result


def validate(rows, mode):
    if set(rows) != set(NAMES) | set(TOPS):
        raise ValueError("incomplete batch")
    expected = {}
    for name in NAMES:
        event = original(name)[3]
        keys = ["status", "step", "reason"]
        if event["status"] == "success":
            keys.extend(["target", "detection_index", *NUMERIC])
        expected[name] = {k:event[k] for k in keys}
    if mode == "v6":
        return compare(expected, {k:rows[k] for k in NAMES})
    for name, event in expected.items():
        for key in event.keys()-set(NUMERIC):
            if event[key] != rows[name][key]:
                raise ValueError("control case: "+name)


def run(batch=None):
    from verify_location_records import version
    dest = ROOT/("run_"+uuid4().hex[:12])
    if batch is not None and (not batch.is_relative_to(ROOT.resolve()) or batch.name != "frozen"):
        raise ValueError("expected replay frozen directory")
    dest.mkdir(parents=True, exist_ok=False)
    folder = batch or dest/"frozen"
    fingerprint = freeze(folder, batch is None)
    report = dict(source=SOURCE.name, frozen=str(folder), batch=fingerprint, code=version(),
                  atol=ATOL, rtol=0, top_mm=TOPS, source_manifest=PINS, modes={})
    for mode in MODES:
        out = dest/mode
        out.mkdir()
        results, elapsed = [], []
        for i in range(2):
            start = time.perf_counter()
            data = subprocess.check_output([sys.executable, "-B", "-X", "utf8", str(HERE),
                                            "--worker", mode, "--batch", str(folder),
                                            "--digest", fingerprint], cwd=out)
            elapsed.append(time.perf_counter()-start)
            trial = json.loads(data)
            if trial["batch"] != fingerprint or trial["mode"] != mode or trial["hardware_calls"] != 0:
                raise ValueError("wrong worker")
            results.append(trial["rows"])
            (out/f"pass_{i+1}.json").write_bytes(data)
        delta = compare(*results)
        old_delta = validate(results[0], mode)
        validate(results[1], mode)
        metrics = stats(results[0])
        if metrics["n"] != len(TOPS):
            raise ValueError(metrics)
        report["modes"][mode] = dict(seconds=elapsed, repeat_max_abs=delta, hardware_calls=0,
                                     archive_max_abs=old_delta, reference=metrics)
    freeze(folder, False)
    for name in NAMES:
        original(name)
    (dest/"summary.json").write_bytes(encode(report))
    print(dest)
    for mode, record in report["modes"].items():
        print(mode, record)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--batch", type=Path)
    parser.add_argument("--worker", choices=MODES)
    parser.add_argument("--digest")
    args = parser.parse_args()
    folder = args.batch.resolve() if args.batch else None
    if args.worker:
        if not folder or not folder.is_relative_to(ROOT.resolve()) or folder.name != "frozen":
            parser.error("invalid batch")
        print(encode(worker(folder, args.digest, args.worker)).decode(), end="")
    else:
        run(folder)
