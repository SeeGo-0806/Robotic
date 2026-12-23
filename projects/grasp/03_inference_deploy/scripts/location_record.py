"""One immutable offline localization trial per run. No control or hardware API."""
import hashlib
import io
import json
import queue
import threading
import time
from pathlib import Path

import numpy as np

FILES = ("inputs.json", "observation.npz", "events.jsonl", "metrics.json")
STATUSES = ("success", "failed", "interrupted")


def digest(data):
    return hashlib.sha256(data).hexdigest()


def encode(value):
    return (json.dumps(value, ensure_ascii=False, sort_keys=True, allow_nan=False) + "\n").encode()


def write_trial(directory, manifest, inputs, arrays, event):
    """Exclusive create. Missing completion marker means incomplete, including on I/O failure."""
    directory.mkdir(parents=True, exist_ok=False)
    status = event["status"]
    if status not in STATUSES:
        raise ValueError("invalid status")
    metrics = dict(attempts=1, valid=int(status != "interrupted"), successes=int(status == "success"),
                   interventions=int(status == "interrupted"), reason=event["reason"],
                   duration_s=event["duration_s"], incomplete=status == "interrupted")
    observation = io.BytesIO()
    np.savez(observation, **arrays)
    content = (encode(inputs), observation.getvalue(), encode(event), encode(metrics))
    hashes = {}
    for name, data in zip(FILES, content):
        (directory/name).write_bytes(data)
        hashes[name] = digest(data)
    metadata = encode(dict(manifest, status=status, files=hashes))
    (directory/"manifest.json").write_bytes(metadata)
    (directory/"COMMITTED").write_text(digest(metadata), encoding="ascii")


class RunWriter:
    """Bounded nonblocking submit. Only offline orchestration may call finish()."""

    def __init__(self, capacity=4):
        if capacity < 1:
            raise ValueError("invalid capacity")
        self.pending = queue.Queue(maxsize=capacity)
        self.errors = []
        self.dropped = 0
        self.peak = 0
        self.worker = threading.Thread(target=self._run, name="location-writer")
        self.worker.start()

    def submit(self, *trial):
        # Caller transfers exclusive ownership of a detached snapshot.
        try:
            self.pending.put_nowait(trial)
        except queue.Full:
            self.dropped += 1
            return False
        self.peak = max(self.peak, self.pending.qsize())
        return True

    def _run(self):
        while True:
            item = self.pending.get()
            if item is None:
                return
            try:
                write_trial(*item)
            except Exception as error:
                self.errors.append((str(item[0]), repr(error)))

    def finish(self):
        self.pending.put(None)
        self.worker.join()
        if self.errors or self.dropped:
            raise RuntimeError(f"incomplete: {self.errors}, dropped={self.dropped}")


def read_trial(directory: Path):
    marker = directory/"COMMITTED"
    if not marker.is_file():
        raise ValueError("incomplete")
    data = (directory/"manifest.json").read_bytes()
    if digest(data) != marker.read_text(encoding="ascii"):
        raise ValueError("manifest digest")
    manifest = json.loads(data)
    if (manifest["schema_version"] != 1 or manifest["source"] != "synthetic"
            or manifest["status"] not in STATUSES or set(manifest["files"]) != set(FILES)):
        raise ValueError("manifest schema")
    verified = {}
    for name in FILES:
        payload = (directory/name).read_bytes()
        if digest(payload) != manifest["files"][name]:
            raise ValueError("digest mismatch: " + name)
        verified[name] = payload
    inputs = json.loads(verified["inputs.json"])
    event = json.loads(verified["events.jsonl"])
    metrics = json.loads(verified["metrics.json"])
    if (event["status"] != manifest["status"] or event["trial_id"] != manifest["trial_id"]
            or metrics["successes"] != int(event["status"] == "success")
            or metrics["incomplete"] != (event["status"] == "interrupted")):
        raise ValueError("inconsistent trial")
    with np.load(io.BytesIO(verified["observation.npz"]), allow_pickle=False) as z:
        arrays = {name:z[name] for name in ("rgb", "depth_m", "mask")}
    return manifest, inputs, arrays, event, metrics
