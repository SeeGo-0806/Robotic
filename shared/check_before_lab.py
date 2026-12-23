"""Offline Windows L0 file-integrity gate for C:/Robotic (file verification only)."""
import hashlib, json, os, re, sys
from pathlib import Path

ROOT = Path("C:/Robotic")
EXPECTED_PY = Path("C:/AGY/Miniconda3/envs/msdk/python.exe")
MANIFEST_REL = "docs/reviews/R06_065_manifest.json"
MANIFEST_SHA256 = "CEBEB144EFAB688F2E07F6109359920771957D69AB268ABB1F2AAD5AC8EC8400"
BASELINE = "064"
GUARD_FILES = ("shared/__init__.py", "shared/env_guard.py")
HEX64 = re.compile(r"[0-9A-F]{64}")
RESERVED = frozenset({"CON", "PRN", "AUX", "NUL", *(f"COM{i}" for i in range(1, 10)), *(f"LPT{i}" for i in range(1, 10))})
NOTE = "NOTE: Offline file verification only; no device I/O, network, or motion permission granted."

def _norm(p): return os.path.normcase(str(p))

def _sha256_file(path):
    h = hashlib.sha256()
    with path.open("rb") as fh:
        while chunk := fh.read(65536):
            h.update(chunk)
    return h.hexdigest().upper()

def _no_dup_pairs(pairs):
    obj = {}
    for k, v in pairs:
        if k in obj: raise ValueError(f"duplicate JSON key: {k}")
        obj[k] = v
    return obj

def _safe_file(root, rel):
    if type(rel) is not str or not rel or "\\" in rel or ":" in rel or rel[0] == "/" or rel[-1] == "/":
        raise ValueError(f"unsafe path: {rel!r}")
    if any(ord(c) < 32 for c in rel): raise ValueError(f"control char in path: {rel!r}")
    cur = root
    for part in rel.split("/"):
        if part in ("", ".", "..") or part != part.strip() or part.endswith("."):
            raise ValueError(f"unsafe segment: {rel!r}")
        if part.split(".", 1)[0].upper() in RESERVED: raise ValueError(f"reserved name: {rel!r}")
        cur = cur / part
        if cur.is_symlink() or _norm(cur.resolve(strict=True)) != _norm(cur):
            raise ValueError(f"symlink or redirected path: {rel}")
    if not cur.is_file(): raise ValueError(f"not a regular file: {rel}")
    return cur

def _run_l0():
    if os.name != "nt" or sys.platform != "win32": raise RuntimeError("Windows only")
    if len(sys.argv) != 1: raise ValueError("CLI arguments are forbidden")
    if os.environ.get("ROBOTIC_SKIP_ENV_CHECK", "").strip(): raise RuntimeError("ROBOTIC_SKIP_ENV_CHECK is forbidden")
    f = sys.flags
    if not (f.isolated and f.no_site and f.dont_write_bytecode and f.utf8_mode):
        raise RuntimeError("requires python flags: -I -S -B -X utf8")
    if (_norm(os.path.abspath(sys.executable)) != _norm(os.path.abspath(str(EXPECTED_PY)))
            or _norm(Path(sys.executable).resolve(strict=True)) != _norm(EXPECTED_PY.resolve(strict=True))):
        raise RuntimeError("must run with C:/AGY/Miniconda3/envs/msdk/python.exe")
    root_real = ROOT.resolve(strict=True)
    if ROOT.is_symlink() or not root_real.is_dir() or _norm(root_real) != _norm("C:\\Robotic"):
        raise RuntimeError("invalid C:/Robotic root")
    if _norm(Path(__file__).resolve(strict=True)) != _norm(root_real / "shared" / "check_before_lab.py"):
        raise RuntimeError("invalid script location")
    if not HEX64.fullmatch(MANIFEST_SHA256): raise ValueError("manifest SHA256 pin not set")
    raw = _safe_file(root_real, MANIFEST_REL).read_bytes()
    if hashlib.sha256(raw).hexdigest().upper() != MANIFEST_SHA256: raise ValueError("manifest SHA256 mismatch")
    data = json.loads(raw.decode("utf-8"), object_pairs_hook=_no_dup_pairs)
    if type(data) is not dict or set(data) != {"baseline", "files"} or type(data["baseline"]) is not str or data["baseline"] != BASELINE:
        raise ValueError("invalid manifest schema or baseline")
    files = data["files"]
    if type(files) is not dict or not files or any(k not in files for k in GUARD_FILES):
        raise ValueError("invalid or incomplete manifest files")
    seen_ci, targets = set(), {}
    for rel, digest in files.items():
        if type(rel) is not str or type(digest) is not str or not HEX64.fullmatch(digest):
            raise ValueError("invalid manifest entry")
        if rel.lower() in seen_ci: raise ValueError(f"case-colliding path: {rel}")
        seen_ci.add(rel.lower())
        targets[rel] = _safe_file(root_real, rel)
    for rel in (*GUARD_FILES, *(k for k in files if k not in GUARD_FILES)):
        if _sha256_file(targets[rel]) != files[rel]: raise ValueError(f"SHA256 mismatch: {rel}")
    sys.path.insert(0, str(root_real))
    import shared.env_guard as env_guard
    env_guard.require_env("msdk", task_name="L0")
    return len(files)

def main():
    try:
        count = _run_l0()
    except BaseException as exc:
        msg = f"env_guard exited ({exc.code})" if isinstance(exc, SystemExit) else (str(exc) or type(exc).__name__)
        reason = " ".join(msg.splitlines()).encode("ascii", "replace").decode("ascii")
        print(f"L0 BLOCKED | REASON={reason} | DEVICE_IO=NONE | MOTION=BLOCKED | SCOPE=FILE_VERIFICATION_ONLY")
        print(NOTE)
        return 1
    print(f"L0 PASS | BASELINE={BASELINE} | FILES_VERIFIED={count} | DEVICE_IO=NONE | MOTION=BLOCKED | SCOPE=FILE_VERIFICATION_ONLY")
    print(NOTE)
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
