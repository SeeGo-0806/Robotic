"""
tests/test_m1_camera_and_calib.py — M1.2（Phase 1）完整离线验收与 P0/P1 反例回归测试套件

覆盖两轮评审 (`M1_ENGINEERING_REVIEW.md` + `M1_1_ENGINEERING_REVIEW.md`) 全部要求：
    - P0-1：写回 workbench 四重身份核验、缺绑/冲突拒写且逐字节不变、显式换机清理旧指标、腕部与外置全覆盖
    - P0-2：V2 样本溯源封包防篡改、历史裸列表禁靠 --base-profile/CLI 绑定、可追溯人工核验文件校验
    - P1-1：反序列化与新建默认值分离 + 准入表 8 项单点变异全拦截 + 任务显式区分 RGB-D / 单目
    - P1-2：UVC DirectShow 后端 DevicePath 映射（同数反序、首索引打开失败、切换后端、探测期间插拔）
    - P1-3：文件字节 SHA-256 与语义 SHA-256 明确拆分与变更检测
    - M1 原有项：SE(3) 校验、150×210 mm 四角联合误差、未舍入排序、LOO、未知畸变模型拒绝与 D405 反投影回归

运行命令（msdk 环境，在 01_camera_calibration 目录下）：
    C:\\AGY\\Miniconda3\\envs\\msdk\\python.exe -B -m unittest discover -s tests -v
"""

from __future__ import annotations

import copy
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import cv2
import numpy as np
import yaml

PHASE1_DIR = Path(__file__).resolve().parents[1]
ROBOTIC_ROOT = Path(__file__).resolve().parents[4]
for _p in (str(ROBOTIC_ROOT), str(PHASE1_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from shared.env_guard import HAND_EYE_SAMPLES_JSON

from calibration import (
    SCHEMA_VERSION,
    CameraProfile,
    CharucoBoardSpec,
    ExtrinsicCalibration,
    HandEyeSamplesProvenance,
    IntrinsicCalibrator,
    UnifiedHandEyeCalibrator,
    compute_intrinsics_sha256,
    compute_profile_file_sha256,
    compute_profile_semantic_sha256,
    cv_to_mujoco_cam_transform,
    get_board_outer_corners_m,
    import_extrinsic_from_workbench,
    invert_transform,
    load_camera_profile,
    make_transform,
    migrate_legacy_profile_dict,
    require_profile_ready_for_capture,
    save_camera_profile,
    sync_profile_to_workbench,
    validate_profile_for_capture,
    validate_se3_matrix,
)
from cameras import (
    DEFAULT_REGISTRY,
    BaseCameraAdapter,
    CameraFrame,
    CameraIntrinsics,
    CameraPluginRegistry,
    DeviceInfo,
    MockCameraAdapter,
    OpenCVUVCAdapter,
    annotate_uvc_duplicates,
)

CALIB_CLI = PHASE1_DIR / "scripts" / "run_camera_calibration.py"


def _run_cli(cmd: list[str]) -> subprocess.CompletedProcess:
    """显式统一子进程 UTF-8 编码，避免 Windows 下 PYTHONIOENCODING=utf-8 与默认 GBK 冲突。"""
    env = dict(os.environ)
    env["PYTHONIOENCODING"] = "utf-8"
    return subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        env=env,
    )


def _random_se3(rng: np.random.Generator, trans_scale: float = 0.25) -> np.ndarray:
    axis = rng.normal(size=3)
    axis /= max(1e-9, float(np.linalg.norm(axis)))
    angle = float(rng.uniform(0.25, 1.35))
    R, _ = cv2.Rodrigues(axis * angle)
    t = rng.uniform(-trans_scale, trans_scale, size=3)
    return make_transform(R, t)


def _make_verified_ready_profile(
    *,
    serial: str = "SYN_D405_001",
    mount_id: str = "wrist_link6",
    mount_revision: str = "rev_202612",
    mount_mode: str = "eye_in_hand",
    has_depth: bool = True,
) -> CameraProfile:
    intr = CameraIntrinsics(
        width=640,
        height=480,
        fx=393.542145,
        fy=393.124481,
        cx=321.670959,
        cy=241.632751,
        coeffs=(-0.04765045, 0.0479336, 0.00156071, -0.000177, -0.01448894),
        distortion_model="inverse_brown_conrady",
        calibrated=True,
        source="factory_eeprom",
    )
    parent_frame = "link6" if mount_mode == "eye_in_hand" else "base_link"
    ext = ExtrinsicCalibration(
        mount_mode=mount_mode,
        parent_frame=parent_frame,
        T_parent_cam_cv=make_transform(np.eye(3), [-0.064, 0.008, 0.058]),
        calibrated=True,
        source="hand_eye_solver",
        method=f"charuco_{mount_mode}_horaud",
        rmse_mm=1.25,
        corner_rmse_mm=1.40,
        loo_corner_rmse_mm=1.75,
        num_samples=10,
        camera_serial_bound=serial,
        mount_id=mount_id,
        mount_revision=mount_revision,
        samples_sha256="a" * 64,
    )
    return CameraProfile.create(
        camera={
            "adapter_type": "realsense" if has_depth else "uvc",
            "device_id": serial if has_depth else "0",
            "name": "Synthetic D405" if has_depth else "Synthetic UVC",
            "serial": serial,
            "firmware": "5.17.0.10" if has_depth else "",
            "has_depth": has_depth,
            "default_resolution": [640, 480],
            "default_fps": 30,
            "extra": {"depth_scale_m_per_unit": 0.0001} if has_depth else {},
        },
        intrinsics=intr,
        extrinsics=ext,
    )


def _create_synthetic_v2_samples(
    out_path: Path,
    *,
    profile: CameraProfile,
    mount_mode: str = "eye_in_hand",
    mount_id: str = "wrist_link6",
    mount_revision: str = "rev_202612",
    seed: int = 123,
) -> Path:
    rng = np.random.default_rng(seed)
    T_gt = _random_se3(rng, trans_scale=0.12)
    T_const_gt = _random_se3(rng, trans_scale=0.25)

    solver = UnifiedHandEyeCalibrator(mount_mode=mount_mode)
    for _ in range(8):
        T_bg = _random_se3(rng, trans_scale=0.22)
        if mount_mode == "eye_in_hand":
            T_cb = invert_transform(T_bg @ T_gt) @ T_const_gt
        else:
            T_cb = invert_transform(T_gt) @ T_bg @ T_const_gt
        solver.add_sample(T_bg, T_cb, check_diversity=False)

    prov = HandEyeSamplesProvenance(
        mount_mode=mount_mode,
        camera_adapter_type=str(profile.camera["adapter_type"]),
        camera_serial=str(profile.camera["serial"]),
        mount_id=mount_id,
        mount_revision=mount_revision,
        intrinsics_sha256=compute_intrinsics_sha256(profile.intrinsics),
        board_spec={"squares_x": 5, "squares_y": 7, "square_len_m": 0.030},
    )
    return solver.save_samples_json(out_path, provenance=prov)


class _FakeVideoCapture:
    def __init__(self, opened: bool, width: int = 640, height: int = 480, fps: float = 30.0) -> None:
        self._opened = opened
        self._w = width
        self._h = height
        self._fps = fps

    def isOpened(self) -> bool:
        return self._opened

    def read(self):
        if not self._opened:
            return False, None
        return True, np.zeros((self._h, self._w, 3), dtype=np.uint8)

    def get(self, prop: int) -> float:
        if prop == cv2.CAP_PROP_FPS:
            return self._fps
        return 0.0

    def release(self) -> None:
        self._opened = False


class TestM1P0Fixes(unittest.TestCase):
    def test_p0_1_sync_workbench_prevents_matrix_under_old_identity(self) -> None:
        """复现并关闭 M1.1 复审 P0-1：绝不允许无绑定/缺身份配置把新矩阵写入旧设备名下。"""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            wb_path = tmp_dir / "workbench.yaml"

            # 1) 精确复现评审构造：目标 wrist_camera 为 OTHER / OLD / OLD，T_link6_cam_cv=[]
            initial_wb = {
                "wrist_camera": {
                    "model": "Old Cam",
                    "serial_number": "OTHER",
                    "mount_id": "OLD",
                    "mount_revision": "OLD",
                    "calibrated": True,
                    "calibration_loo_corner_rmse_mm": 9.99,
                    "custom_bracket_tag": "keep_custom",
                    "T_link6_cam_cv": [],
                },
                "external_cameras": {
                    "uvc_0": {
                        "model": "Old Ext Cam",
                        "serial_number": "EXT_OTHER",
                        "mount_id": "EXT_OLD",
                        "mount_revision": "EXT_OLD",
                        "custom_lens_mm": 6.0,
                        "T_base_cam_cv": [],
                    }
                },
                "workspaces": {"default_mat": {"z_table_m": 0.01}},
            }
            wb_path.write_text(yaml.safe_dump(initial_wb, sort_keys=False), encoding="utf-8")
            before_bytes = wb_path.read_bytes()

            # 2) 用无绑定的离线 profile 尝试写回（无论是否开 allow_replace_identity 都必须拒绝，且文件逐字节不变）
            unbound_prof = CameraProfile.create(
                camera={"adapter_type": "realsense", "device_id": "offline_json", "serial": "", "name": "D405", "has_depth": True},
                intrinsics=CameraIntrinsics(width=640, height=480, fx=385.0, fy=385.0, cx=320.0, cy=240.0, calibrated=False, distortion_model="none", source="offline_placeholder"),
                extrinsics=ExtrinsicCalibration(
                    mount_mode="eye_in_hand",
                    parent_frame="link6",
                    T_parent_cam_cv=make_transform(np.eye(3), [-0.06, 0.01, 0.05]),
                    calibrated=True,
                    source="legacy_unverified_samples",
                    method="charuco_eye_in_hand_horaud",
                    rmse_mm=4.03,
                    corner_rmse_mm=4.30,
                    num_samples=10,
                ),
            )
            for allow_flag in (False, True):
                with self.assertRaises(ValueError):
                    sync_profile_to_workbench(unbound_prof, wb_path, allow_replace_identity=allow_flag)
                self.assertEqual(wb_path.read_bytes(), before_bytes)

            # 3) 通过 CLI 在历史样本上请求 --sync-workbench 也必须拒绝且退出码非零、目标逐字节不变
            if HAND_EYE_SAMPLES_JSON.exists():
                proc = _run_cli(
                    [
                        sys.executable,
                        str(CALIB_CLI),
                        "--mode",
                        "eye-in-hand",
                        "--from-json",
                        str(HAND_EYE_SAMPLES_JSON),
                        "--out-dir",
                        str(tmp_dir / "cli_out"),
                        "--workbench-yaml",
                        str(wb_path),
                        "--sync-workbench",
                    ]
                )
                self.assertNotEqual(proc.returncode, 0)
                self.assertEqual(wb_path.read_bytes(), before_bytes)

            # 4) 有效的新设备身份在未开启 allow_replace_identity 时亦必须拒绝覆盖 OTHER/OLD/OLD
            new_wrist = _make_verified_ready_profile(
                serial="NEW_SN_999", mount_id="wrist_link6", mount_revision="rev_2"
            )
            with self.assertRaises(ValueError):
                sync_profile_to_workbench(new_wrist, wb_path, allow_replace_identity=False)
            self.assertEqual(wb_path.read_bytes(), before_bytes)

            # 5) 显式开启 allow_replace_identity=True 且新身份完整：更新矩阵与身份，并清理旧标定指标、保留无关字段
            assert new_wrist.extrinsics is not None
            new_wrist.extrinsics.loo_corner_rmse_mm = None  # 故意置空以验证旧 9.99 被清理！
            sync_profile_to_workbench(new_wrist, wb_path, allow_replace_identity=True)
            merged = yaml.safe_load(wb_path.read_text(encoding="utf-8"))
            self.assertEqual(merged["wrist_camera"]["serial_number"], "NEW_SN_999")
            self.assertEqual(merged["wrist_camera"]["mount_id"], "wrist_link6")
            self.assertEqual(merged["wrist_camera"]["mount_revision"], "rev_2")
            self.assertNotIn("calibration_loo_corner_rmse_mm", merged["wrist_camera"])
            self.assertEqual(merged["wrist_camera"]["custom_bracket_tag"], "keep_custom")

            # 6) 单目外置相机（depth.available=False）写回外参独立于任务是否需要深度
            mono_ext = _make_verified_ready_profile(
                serial="EXT_NEW_01",
                mount_id="tripod_left",
                mount_revision="rev_1",
                mount_mode="eye_to_hand",
                has_depth=False,
            )
            with self.assertRaises(ValueError):
                sync_profile_to_workbench(mono_ext, wb_path, allow_replace_identity=False)
            sync_profile_to_workbench(mono_ext, wb_path, allow_replace_identity=True)
            merged2 = yaml.safe_load(wb_path.read_text(encoding="utf-8"))
            self.assertEqual(merged2["external_cameras"]["uvc_0"]["serial_number"], "EXT_NEW_01")
            self.assertEqual(merged2["external_cameras"]["uvc_0"]["custom_lens_mm"], 6.0)

    def test_p0_2_offline_samples_provenance_and_attestation(self) -> None:
        """复现并关闭 M1.1 复审 P0-2：离线裸样本绝不可借 --base-profile/CLI 标签变身 READY。"""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)

            # 构造一台 camera.serial=OTHER 的基准相机 profile（有真实已标定内参）
            other_base = _make_verified_ready_profile(serial="OTHER", mount_id="wrist_link6", mount_revision="rev_1")
            other_base.extrinsics = None
            other_base.mount = {
                "mount_id": "",
                "mount_mode": "",
                "mount_revision": "",
                "camera_serial_bound": "",
                "binding_status": "unbound_legacy_record",
                "unbound_reason": "test",
            }
            other_base_path = save_camera_profile(other_base, tmp_dir / "other_base.yaml")

            # 1) 精确复现：用 OTHER 基准配置 + 历史无身份 hand_eye_samples.json（即使附带 CLI 安装参数）→ 仍必须 BLOCKED！
            if HAND_EYE_SAMPLES_JSON.exists():
                out_legacy = tmp_dir / "legacy_run"
                proc = _run_cli(
                    [
                        sys.executable,
                        str(CALIB_CLI),
                        "--mode",
                        "eye-in-hand",
                        "--from-json",
                        str(HAND_EYE_SAMPLES_JSON),
                        "--base-profile",
                        str(other_base_path),
                        "--mount-id",
                        "wrist_link6",
                        "--mount-revision",
                        "rev_fake",
                        "--out-dir",
                        str(out_legacy),
                    ]
                )
                self.assertEqual(proc.returncode, 0, proc.stderr)
                prof_leg = load_camera_profile(out_legacy / "camera_profile.yaml")
                assert prof_leg.mount is not None and prof_leg.extrinsics is not None
                self.assertEqual(prof_leg.mount["binding_status"], "unbound_legacy_samples")
                self.assertEqual(prof_leg.extrinsics.camera_serial_bound, "")
                rgbd_ok, _ = validate_profile_for_capture(prof_leg, require_depth=True)
                mono_ok, _ = validate_profile_for_capture(prof_leg, require_depth=False)
                self.assertFalse(rgbd_ok)
                self.assertFalse(mono_ok)

                # 2) 为历史样本提供可追溯人工核验文件（绑定原始文件字节 SHA-256 + 内参指纹）→ READY
                samples_sha = hashlib.sha256(HAND_EYE_SAMPLES_JSON.read_bytes()).hexdigest()
                att_path = tmp_dir / "attestation.yaml"
                att_path.write_text(
                    yaml.safe_dump(
                        {
                            "samples_file_sha256": samples_sha,
                            "camera_serial": "OTHER",
                            "mount_id": "wrist_link6",
                            "mount_revision": "rev_attested",
                            "mount_mode": "eye_in_hand",
                            "intrinsics_sha256": compute_intrinsics_sha256(other_base.intrinsics),
                            "verified_by": "test_engineer",
                            "verified_at": "2026-12-16T13:35:00",
                            "verification_note": "Unit test traceable attestation",
                        }
                    ),
                    encoding="utf-8",
                )
                out_att = tmp_dir / "attested_run"
                proc_att = _run_cli(
                    [
                        sys.executable,
                        str(CALIB_CLI),
                        "--mode",
                        "eye-in-hand",
                        "--from-json",
                        str(HAND_EYE_SAMPLES_JSON),
                        "--base-profile",
                        str(other_base_path),
                        "--attestation-file",
                        str(att_path),
                        "--out-dir",
                        str(out_att),
                    ]
                )
                self.assertEqual(proc_att.returncode, 0, proc_att.stderr)
                prof_att = load_camera_profile(out_att / "camera_profile.yaml")
                rgbd_att_ok, reasons_att = validate_profile_for_capture(prof_att, require_depth=True)
                self.assertTrue(rgbd_att_ok, reasons_att)
                assert prof_att.extrinsics is not None
                self.assertEqual(len(prof_att.extrinsics.attestation_sha256), 64)

                # 清空人工核验记录摘要必须阻断准入与写回
                prof_att_no_sha = copy.deepcopy(prof_att)
                assert prof_att_no_sha.extrinsics is not None
                prof_att_no_sha.extrinsics.attestation_sha256 = ""
                self.assertFalse(validate_profile_for_capture(prof_att_no_sha, require_depth=True)[0])
                with self.assertRaises(ValueError):
                    sync_profile_to_workbench(prof_att_no_sha, tmp_dir / "att_wb.yaml")

                # 首次求解后修改/移走外部核验记录：保留归档可读，但准入与写回必须拒绝且不破坏现有工作台！
                existing_wb = tmp_dir / "existing_att_wb.yaml"
                existing_wb.write_text("workspaces:\n  default_mat:\n    z_table_m: 0.01\n", encoding="utf-8")
                wb_orig_bytes = existing_wb.read_bytes()

                # modified
                att_path.write_text(att_path.read_text(encoding="utf-8").replace("rev_attested", "rev_tampered"), encoding="utf-8")
                prof_att_reloaded = load_camera_profile(out_att / "camera_profile.yaml")
                self.assertFalse(validate_profile_for_capture(prof_att_reloaded, require_depth=True)[0])
                with self.assertRaises(ValueError):
                    sync_profile_to_workbench(prof_att_reloaded, existing_wb)
                self.assertEqual(existing_wb.read_bytes(), wb_orig_bytes)

                # missing
                att_path.rename(tmp_dir / "moved_att.yaml")
                prof_att_missing = load_camera_profile(out_att / "camera_profile.yaml")
                self.assertFalse(validate_profile_for_capture(prof_att_missing, require_depth=True)[0])
                with self.assertRaises(ValueError):
                    sync_profile_to_workbench(prof_att_missing, existing_wb)
                self.assertEqual(existing_wb.read_bytes(), wb_orig_bytes)

                # 恢复原文件内容以继续后续 bad_att 测试
                (tmp_dir / "moved_att.yaml").rename(att_path)
                att_path.write_text(att_path.read_text(encoding="utf-8").replace("rev_tampered", "rev_attested"), encoding="utf-8")

                # 篡改人工核验文件中的 samples_file_sha256 必须失败
                bad_att = tmp_dir / "bad_att.yaml"
                bad_att.write_text(att_path.read_text(encoding="utf-8").replace(samples_sha, "0" * 64), encoding="utf-8")
                proc_bad_att = _run_cli(
                    [
                        sys.executable,
                        str(CALIB_CLI),
                        "--mode",
                        "eye-in-hand",
                        "--from-json",
                        str(HAND_EYE_SAMPLES_JSON),
                        "--base-profile",
                        str(other_base_path),
                        "--attestation-file",
                        str(bad_att),
                        "--out-dir",
                        str(tmp_dir / "bad_att_run"),
                    ]
                )
                self.assertNotEqual(proc_bad_att.returncode, 0)

            # 3) 正例：合成带 V2 溯源封包的样本 + 匹配基准相机 → READY
            syn_base = _make_verified_ready_profile(serial="SYN_V2_777", mount_id="wrist_link6", mount_revision="rev_v2")
            syn_base.extrinsics = None
            syn_base.mount = {
                "mount_id": "",
                "mount_mode": "",
                "mount_revision": "",
                "camera_serial_bound": "",
                "binding_status": "unbound",
                "unbound_reason": "",
            }
            syn_base_path = save_camera_profile(syn_base, tmp_dir / "syn_base.yaml")
            v2_samples = _create_synthetic_v2_samples(
                tmp_dir / "v2_samples.json",
                profile=syn_base,
                mount_mode="eye_in_hand",
                mount_id="wrist_link6",
                mount_revision="rev_v2",
            )
            out_v2 = tmp_dir / "v2_run"
            proc_v2 = _run_cli(
                [
                    sys.executable,
                    str(CALIB_CLI),
                    "--mode",
                    "eye-in-hand",
                    "--from-json",
                    str(v2_samples),
                    "--base-profile",
                    str(syn_base_path),
                    "--out-dir",
                    str(out_v2),
                ]
            )
            self.assertEqual(proc_v2.returncode, 0, proc_v2.stderr)
            prof_v2 = load_camera_profile(out_v2 / "camera_profile.yaml")
            ok_v2, reasons_v2 = validate_profile_for_capture(prof_v2, require_depth=True)
            self.assertTrue(ok_v2, reasons_v2)

            # 4) V2 样本配错基准相机（OTHER）必须失败！
            proc_mismatch = _run_cli(
                [
                    sys.executable,
                    str(CALIB_CLI),
                    "--mode",
                    "eye-in-hand",
                    "--from-json",
                    str(v2_samples),
                    "--base-profile",
                    str(other_base_path),
                    "--out-dir",
                    str(tmp_dir / "v2_mismatch"),
                ]
            )
            self.assertNotEqual(proc_mismatch.returncode, 0)

            # 5) V2 样本被篡改位姿必须触发 samples_sha256 防篡改拦截
            tampered = json.loads(v2_samples.read_text(encoding="utf-8"))
            tampered["samples"][0]["T_cam_board"][0][3] += 0.05
            tampered_path = tmp_dir / "tampered_v2.json"
            tampered_path.write_text(json.dumps(tampered), encoding="utf-8")
            with self.assertRaises(ValueError):
                UnifiedHandEyeCalibrator(mount_mode="eye_in_hand").load_samples_json(tampered_path)

    def test_m1_2_review_all_8_freeze_blockers_and_matched_positive(self) -> None:
        """
        将 M1.2 复审诊断脚本 `m1_2_review_probe.py` 全部 8 个负例转为硬断言，并保留 matched 正例：
          previous_ready / direct_legacy / empty_hash / remounted /
          metadata_only / serial_only / negative_error / large_error
        """
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)

            # 1) previous_ready：无 samples_sha256 证据的历史 v1.1 可归档读取，但必须拒绝准入与写回
            old_path = PHASE1_DIR.parent / "workspace_runs" / "m1_1_verify_ready" / "camera_profile.yaml"
            if old_path.exists():
                old_prof = load_camera_profile(old_path)
                self.assertFalse(validate_profile_for_capture(old_prof, require_depth=True)[0])
                with self.assertRaises(ValueError):
                    sync_profile_to_workbench(old_prof, tmp_dir / "previous_ready.yaml")

            base = _make_verified_ready_profile(serial="OTHER", mount_id="wrist_link6", mount_revision="rev_other")

            # 2) direct_legacy：直接调用求解器加载裸列表，传入身份标签必须被拒；默认归档求解亦不可准入或写回
            if HAND_EYE_SAMPLES_JSON.exists():
                solver = UnifiedHandEyeCalibrator(mount_mode="eye_in_hand")
                solver.load_samples_json(HAND_EYE_SAMPLES_JSON)
                with self.assertRaises(ValueError):
                    solver.solve(camera_serial_bound="OTHER", mount_id="wrist_link6", mount_revision="rev_other")
                archival_ext = solver.solve().extrinsics
                assert archival_ext is not None
                self.assertEqual(archival_ext.source, "legacy_unverified_samples")
                self.assertEqual(archival_ext.camera_serial_bound, "")
                leg_prof = copy.deepcopy(base)
                leg_prof.extrinsics = archival_ext
                self.assertFalse(validate_profile_for_capture(leg_prof, require_depth=True)[0])
                with self.assertRaises(ValueError):
                    sync_profile_to_workbench(leg_prof, tmp_dir / "direct_legacy.yaml")

            v2_path = _create_synthetic_v2_samples(
                tmp_dir / "samples.json",
                profile=base,
                mount_mode="eye_in_hand",
                mount_id="wrist_link6",
                mount_revision="rev_other",
            )

            # 3) matched 正例：同机同内参同安装版本 → READY 且可写回临时工作台
            base_yaml = save_camera_profile(base, tmp_dir / "base_matched.yaml")
            out_matched = tmp_dir / "matched"
            proc_ok = _run_cli(
                [
                    sys.executable,
                    "-B",
                    str(CALIB_CLI),
                    "--mode",
                    "eye-in-hand",
                    "--from-json",
                    str(v2_path),
                    "--base-profile",
                    str(base_yaml),
                    "--out-dir",
                    str(out_matched),
                ]
            )
            self.assertEqual(proc_ok.returncode, 0, proc_ok.stderr)
            matched_prof = load_camera_profile(out_matched / "camera_profile.yaml")
            ok_m, reasons_m = validate_profile_for_capture(matched_prof, require_depth=True)
            self.assertTrue(ok_m, reasons_m)
            wb_matched = sync_profile_to_workbench(matched_prof, tmp_dir / "matched_wb.yaml")

            # 4) serial_only：工作台导入缺少当前 mount_id / mount_revision 时禁止宣称 bound！
            ext_so, st_so, _ = import_extrinsic_from_workbench(wb_matched, expected_serial="OTHER")
            self.assertIsNone(ext_so)
            self.assertEqual(st_so, "missing_current_mount_info")

            # 5) empty_hash / negative_error / large_error 均必须拒绝准入与写回！
            for label, field_name, bad_val in [
                ("empty_hash", "samples_sha256", ""),
                ("negative_error", "rmse_mm", -1.0),
                ("large_error", "rmse_mm", 999.0),
            ]:
                variant = copy.deepcopy(matched_prof)
                assert variant.extrinsics is not None
                setattr(variant.extrinsics, field_name, bad_val)
                self.assertFalse(
                    validate_profile_for_capture(variant, require_depth=True)[0],
                    f"{label} 必须拒绝准入",
                )
                with self.assertRaises(ValueError, msg=f"{label} 必须拒绝写回"):
                    sync_profile_to_workbench(variant, tmp_dir / f"{label}.yaml")

            # 6) remounted：同机同内参，基准安装版本已变为 new，样本仍为 rev_other → CLI 必须拒止！
            remounted_base = copy.deepcopy(base)
            assert remounted_base.mount is not None and remounted_base.extrinsics is not None
            remounted_base.mount["mount_revision"] = "new"
            remounted_base.extrinsics.mount_revision = "new"
            remounted_yaml = save_camera_profile(remounted_base, tmp_dir / "base_remounted.yaml")
            proc_remount = _run_cli(
                [
                    sys.executable,
                    "-B",
                    str(CALIB_CLI),
                    "--mode",
                    "eye-in-hand",
                    "--from-json",
                    str(v2_path),
                    "--base-profile",
                    str(remounted_yaml),
                    "--out-dir",
                    str(tmp_dir / "remounted"),
                ]
            )
            self.assertNotEqual(proc_remount.returncode, 0)

            # 7) metadata_only：仅篡改 V2 封包 provenance.mount_revision='changed' 保留原 samples_sha256 → 必须检出拒止！
            meta_tampered = json.loads(v2_path.read_text(encoding="utf-8"))
            meta_tampered["provenance"]["mount_revision"] = "changed"
            meta_path = tmp_dir / "metadata_only.json"
            meta_path.write_text(json.dumps(meta_tampered), encoding="utf-8")
            with self.assertRaises(ValueError):
                UnifiedHandEyeCalibrator(mount_mode="eye_in_hand").load_samples_json(meta_path)
            proc_meta = _run_cli(
                [
                    sys.executable,
                    "-B",
                    str(CALIB_CLI),
                    "--mode",
                    "eye-in-hand",
                    "--from-json",
                    str(meta_path),
                    "--base-profile",
                    str(base_yaml),
                    "--out-dir",
                    str(tmp_dir / "metadata_only"),
                ]
            )
            self.assertNotEqual(proc_meta.returncode, 0)


class TestM1P1ReadinessTableUVCAndHashing(unittest.TestCase):
    def test_p1_1_deserialization_and_full_readiness_table(self) -> None:
        """逐行验证 M1.1 复审 P1-1 准入表全部 8 项单点变异。"""
        base = _make_verified_ready_profile().to_dict()
        ok0, r0 = validate_profile_for_capture(CameraProfile.from_dict(base), require_depth=True)
        self.assertTrue(ok0, r0)

        # Row 1: mount.mount_revision 改为 other → 拒绝版本冲突
        d1 = copy.deepcopy(base)
        d1["mount"]["mount_revision"] = "other"
        ok, reasons = validate_profile_for_capture(CameraProfile.from_dict(d1), require_depth=True)
        self.assertFalse(ok)
        self.assertTrue(any("mount_revision" in x for x in reasons))

        # Row 2: mount.binding_status 改为 unbound → 拒绝未绑定
        d2 = copy.deepcopy(base)
        d2["mount"]["binding_status"] = "unbound"
        ok, reasons = validate_profile_for_capture(CameraProfile.from_dict(d2), require_depth=True)
        self.assertFalse(ok)
        self.assertTrue(any("binding_status" in x for x in reasons))

        # Row 3: camera.serial 清空 → 拒绝缺少 RealSense 身份
        d3 = copy.deepcopy(base)
        d3["camera"]["serial"] = ""
        ok, reasons = validate_profile_for_capture(CameraProfile.from_dict(d3), require_depth=True)
        self.assertFalse(ok)
        self.assertTrue(any("camera.serial" in x for x in reasons))

        # Row 4: extrinsics.mount_id 和 mount_revision 同时清空 → 拒绝缺少安装信息
        d4 = copy.deepcopy(base)
        d4["extrinsics"]["mount_id"] = ""
        d4["extrinsics"]["mount_revision"] = ""
        ok, reasons = validate_profile_for_capture(CameraProfile.from_dict(d4), require_depth=True)
        self.assertFalse(ok)
        self.assertTrue(any("mount_id" in x for x in reasons))

        # Row 5a: mount / stream / depth 分别置 null → 保留 None（不自动补全），且禁止准入
        for sec in ("mount", "stream", "depth"):
            d5 = copy.deepcopy(base)
            d5[sec] = None
            p5 = CameraProfile.from_dict(d5)
            self.assertIsNone(getattr(p5, sec))
            ok, _ = validate_profile_for_capture(p5, require_depth=True)
            self.assertFalse(ok, f"{sec}=null 必须禁止准入")

        # Row 5b: depth / mount / stream 改成字符串 "bad" → 拒绝解析
        for sec in ("mount", "stream", "depth"):
            d5b = copy.deepcopy(base)
            d5b[sec] = "bad"
            with self.assertRaises(ValueError, msg=f"{sec}='bad' 必须拒绝解析"):
                CameraProfile.from_dict(d5b)

        # Row 6: stream.fps 改为 -1 → 拒绝非法帧率
        d6 = copy.deepcopy(base)
        d6["stream"]["fps"] = -1
        with self.assertRaises(ValueError):
            CameraProfile.from_dict(d6)

        # Row 7: 原点和四角 RMSE 同时置 null → 拒绝缺失必需质量字段
        d7 = copy.deepcopy(base)
        d7["extrinsics"]["rmse_mm"] = None
        d7["extrinsics"]["corner_rmse_mm"] = None
        ok, reasons = validate_profile_for_capture(CameraProfile.from_dict(d7), require_depth=True)
        self.assertFalse(ok)
        self.assertTrue(any("rmse_mm" in x for x in reasons))

        # Row 8: depth.available 设为 false → RGB-D 固定 BLOCKED，单目允许 READY
        d8 = copy.deepcopy(base)
        d8["depth"]["available"] = False
        p8 = CameraProfile.from_dict(d8)
        ok_rgbd, _ = validate_profile_for_capture(p8, require_depth=True)
        ok_mono, reasons_mono = validate_profile_for_capture(p8, require_depth=False)
        self.assertFalse(ok_rgbd)
        self.assertTrue(ok_mono, reasons_mono)

    def test_p1_2_uvc_dshow_backend_mapping_reversed_failed_backend_replug(self) -> None:
        """覆盖 M1.1 复审 P1-2：同数量反序、某索引打开失败、切换非 DSHOW 后端、探测期间重新插拔。"""
        ep_a = {
            "dshow_index": 0,
            "friendly_name": "Cam A",
            "device_path": r"\\?\usb#vid_1111&pid_0001&mi_00#instA#{65e8}\global",
            "instance_id": r"USB\VID_1111&PID_0001&MI_00\INSTA",
            "container_id": "{11111111-1111-1111-1111-111111111111}",
            "vid": "1111",
            "pid": "0001",
        }
        ep_b = {
            "dshow_index": 1,
            "friendly_name": "Cam B",
            "device_path": r"\\?\usb#vid_2222&pid_0002&mi_00#instB#{65e8}\global",
            "instance_id": r"USB\VID_2222&PID_0002&MI_00\INSTB",
            "container_id": "{22222222-2222-2222-2222-222222222222}",
            "vid": "2222",
            "pid": "0002",
        }

        # 1) 同数量反序（DirectShow 列表 0=B, 1=A）且索引 0 打开失败 → 索引 1 仍精准映射到 dshow_index=1 (Cam A)
        reversed_list = [dict(ep_b, dshow_index=0), dict(ep_a, dshow_index=1)]
        devs = OpenCVUVCAdapter.probe(
            max_index=2,
            backend=int(cv2.CAP_DSHOW),
            capture_factory=lambda idx, _b: _FakeVideoCapture(opened=(idx == 1)),
            dshow_enumerator=lambda: reversed_list,
        )
        self.assertEqual(len(devs), 1)
        self.assertEqual(devs[0].device_id, "1")
        self.assertEqual(devs[0].name, "Cam A")
        self.assertTrue(devs[0].extra["identity_verified"])
        self.assertEqual(devs[0].extra["container_id"], ep_a["container_id"])
        self.assertEqual(devs[0].extra["dshow_failed_open_indices"], [0])

        # 2) 切换非 DSHOW 后端 (CAP_ANY) → 绝不强绑 DirectShow 路径，保留诊断并禁用自动选择
        devs_any = OpenCVUVCAdapter.probe(
            max_index=2,
            backend=int(cv2.CAP_ANY),
            capture_factory=lambda idx, _b: _FakeVideoCapture(opened=(idx == 0)),
            dshow_enumerator=lambda: [ep_a, ep_b],
        )
        self.assertEqual(len(devs_any), 1)
        self.assertFalse(devs_any[0].extra["identity_verified"])
        self.assertFalse(devs_any[0].extra["auto_select_allowed"])

        # 3) 探测期间发生重新插拔（前后 DirectShow 快照不一致）→ 禁用自动选择并标明原因
        snapshots = [[ep_a, ep_b], [dict(ep_b, dshow_index=0), dict(ep_a, dshow_index=1)]]
        call_idx = {"n": 0}

        def _replug_enum():
            res = snapshots[min(call_idx["n"], len(snapshots) - 1)]
            call_idx["n"] += 1
            return res

        devs_replug = OpenCVUVCAdapter.probe(
            max_index=2,
            backend=int(cv2.CAP_DSHOW),
            capture_factory=lambda idx, _b: _FakeVideoCapture(opened=(idx in (0, 1))),
            dshow_enumerator=_replug_enum,
        )
        self.assertEqual(len(devs_replug), 2)
        for d in devs_replug:
            self.assertFalse(d.extra["identity_verified"])
            self.assertFalse(d.extra["auto_select_allowed"])
            self.assertEqual(d.extra["identity_unverified_reason"], "replug_or_enumeration_changed_during_probe")

    def test_p1_3_sha256_file_vs_semantic_consistency(self) -> None:
        """覆盖 M1.1 复审 P1-3：原始快照字节摘要与语义摘要明确分离，文件变化即失配。"""
        prof = _make_verified_ready_profile()
        sem_before = compute_profile_semantic_sha256(prof)

        with tempfile.TemporaryDirectory() as tmp:
            p = save_camera_profile(prof, Path(tmp) / "camera_profile.yaml")
            file_sha_1 = compute_profile_file_sha256(p)
            reloaded = load_camera_profile(p)
            self.assertEqual(compute_profile_semantic_sha256(reloaded), sem_before)
            self.assertEqual(compute_profile_file_sha256(p), file_sha_1)

            # 文件追加注释/换行：原始字节摘要必须失配，语义摘要保持一致
            p.write_text(p.read_text(encoding="utf-8") + "\n# trailing comment\n", encoding="utf-8")
            self.assertNotEqual(compute_profile_file_sha256(p), file_sha_1)
            self.assertEqual(compute_profile_semantic_sha256(load_camera_profile(p)), sem_before)

            # 修改实际数值：两者均必须失配
            mutated = load_camera_profile(p)
            mutated.notes = "changed"
            save_camera_profile(mutated, p)
            self.assertNotEqual(compute_profile_file_sha256(p), file_sha_1)
            self.assertNotEqual(compute_profile_semantic_sha256(load_camera_profile(p)), sem_before)


class TestM1CoreContractsAndRegression(unittest.TestCase):
    def test_mock_rgbd_mono_and_plugin_registry(self) -> None:
        with MockCameraAdapter(width=320, height=240, has_depth=True, nominal_depth_m=0.30) as cam:
            frame = cam.get_frame()
            self.assertEqual(frame.rgb.shape, (240, 320, 3))
            self.assertTrue(frame.has_depth)
            self.assertAlmostEqual(frame.center_depth_mm() or 0.0, 270.0, delta=2.0)

        with MockCameraAdapter(width=320, height=240, has_depth=False) as mono:
            self.assertIsNone(mono.get_frame().depth_m)

        reg = CameraPluginRegistry()

        class DummyOrbbecAdapter(BaseCameraAdapter):
            ADAPTER_TYPE = "orbbec"
            SUPPORTS_DEPTH = True

            @classmethod
            def probe(cls):
                return [DeviceInfo(adapter_type="orbbec", device_id="orb-1", name="Orbbec Femto", has_depth=True)]

            def open(self):
                self._is_open = True
                return self.probe()[0]

            def get_frame(self, timeout_ms: int = 2000) -> CameraFrame:
                raise NotImplementedError

            def close(self) -> None:
                self._is_open = False

        reg.register(DummyOrbbecAdapter)
        devs, errs = reg.discover_all()
        self.assertEqual(errs, {})
        self.assertEqual(devs[0].adapter_type, "orbbec")

        default_types = DEFAULT_REGISTRY.list_adapter_types(include_mock=False)
        self.assertIn("realsense", default_types)
        self.assertIn("uvc", default_types)
        self.assertNotIn("mock", default_types)

    def test_uvc_duplicate_annotation(self) -> None:
        rs_dev = DeviceInfo(
            adapter_type="realsense",
            device_id="261922276712",
            name="RealSense D405",
            serial="261922276712",
            has_depth=True,
            extra={"container_id": "{6ab36280-2a59-569f-81df-c8ccb0da48c5}", "vid": "8086", "auto_select_allowed": True},
        )
        uvc_same = DeviceInfo(
            adapter_type="uvc",
            device_id="0",
            name="D405 Depth",
            extra={"identity_verified": True, "container_id": "{6ab36280-2a59-569f-81df-c8ccb0da48c5}", "vid": "8086"},
        )
        uvc_vid8086 = DeviceInfo(
            adapter_type="uvc",
            device_id="2",
            name="Intel Cam",
            extra={"identity_verified": True, "container_id": "{aaaaaaaa-bbbb-cccc-dddd-eeeeeeeeeeee}", "vid": "8086"},
        )
        uvc_unique = DeviceInfo(
            adapter_type="uvc",
            device_id="1",
            name="Integrated Webcam",
            extra={"identity_verified": True, "container_id": "{00000000-0000-0000-ffff-ffffffffffff}", "vid": "1BCF"},
        )
        out = {(d.adapter_type, d.device_id): d for d in annotate_uvc_duplicates([rs_dev, uvc_same, uvc_vid8086, uvc_unique])}
        self.assertEqual(out[("uvc", "0")].extra["duplicate_status"], "matched_sdk_endpoint")
        self.assertFalse(out[("uvc", "0")].extra["auto_select_allowed"])
        self.assertEqual(out[("uvc", "2")].extra["duplicate_status"], "suspected_duplicate_vid_8086_hint")
        self.assertFalse(out[("uvc", "2")].extra["auto_select_allowed"])
        self.assertEqual(out[("uvc", "1")].extra["duplicate_status"], "unique")
        self.assertTrue(out[("uvc", "1")].extra["auto_select_allowed"])

    def test_schema_version_nan_fake_bool_se3_and_mujoco_axis(self) -> None:
        base = _make_verified_ready_profile().to_dict()
        self.assertEqual(base["schema_version"], SCHEMA_VERSION)
        self.assertIn("T_parent_cam_cv", base["extrinsics"])
        self.assertNotIn("T_link6_cam_cv", base["extrinsics"])

        for mut_fn in [
            lambda d: d.__setitem__("schema_version", "99"),
            lambda d: d.pop("schema_version"),
            lambda d: d["intrinsics"].__setitem__("fx", float("nan")),
            lambda d: d["intrinsics"].__setitem__("calibrated", "false"),
            lambda d: d["extrinsics"].__setitem__("calibrated", "false"),
            lambda d: d["extrinsics"].__setitem__("parent_frame", "base_link"),
            lambda d: d["extrinsics"].__setitem__("T_base_cam_cv", np.eye(4).tolist()),
        ]:
            bad = copy.deepcopy(base)
            mut_fn(bad)
            with self.assertRaises(ValueError):
                CameraProfile.from_dict(bad)

        # 显式迁移缺失 schema_version 的旧配置
        missing = copy.deepcopy(base)
        del missing["schema_version"]
        self.assertEqual(CameraProfile.from_dict(migrate_legacy_profile_dict(missing)).schema_version, "1.0")

        # MuJoCo 轴向转换
        T_cv = np.asarray(base["extrinsics"]["T_parent_cam_cv"], dtype=np.float64)
        T_mj = cv_to_mujoco_cam_transform(T_cv)
        validate_se3_matrix(T_mj)
        np.testing.assert_allclose(T_mj[:3, 2], -T_cv[:3, 2])

    def test_workbench_import_swap_remount_and_atomic_failure_recovery(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            wb_path = Path(tmp) / "workbench.yaml"
            wb_data = {
                "wrist_camera": {
                    "model": "D405",
                    "serial_number": "SN_A",
                    "mount_id": "wrist_link6",
                    "mount_revision": "rev_1",
                    "mount_link": "link6",
                    "calibrated": True,
                    "calibration_rmse_mm": 4.03,
                    "T_link6_cam_cv": np.eye(4).tolist(),
                }
            }
            wb_path.write_text(yaml.safe_dump(wb_data, sort_keys=False), encoding="utf-8")

            for order in (["SN_B", "SN_A"], ["SN_A", "SN_B"]):
                st = {
                    sn: import_extrinsic_from_workbench(
                        wb_path, expected_serial=sn, expected_mount_id="wrist_link6", expected_mount_revision="rev_1"
                    )[1]
                    for sn in order
                }
                self.assertEqual(st["SN_A"], "bound")
                self.assertEqual(st["SN_B"], "serial_mismatch")

            self.assertEqual(
                import_extrinsic_from_workbench(
                    wb_path, expected_serial="SN_A", expected_mount_id="wrist_link6", expected_mount_revision="rev_2"
                )[1],
                "mount_revision_mismatch",
            )

            # 模拟原子写回失败恢复
            valid_same = _make_verified_ready_profile(serial="SN_A", mount_id="wrist_link6", mount_revision="rev_1")
            before_bytes = wb_path.read_bytes()
            with mock.patch("os.replace", side_effect=OSError("disk full")):
                with self.assertRaises(OSError):
                    sync_profile_to_workbench(valid_same, wb_path)
            self.assertEqual(wb_path.read_bytes(), before_bytes)
            self.assertEqual(list(Path(tmp).glob("*.tmp")), [])

    def test_hand_eye_4corner_loo_and_distortion_regression(self) -> None:
        corners = get_board_outer_corners_m(CharucoBoardSpec(squares_x=5, squares_y=7, square_len_m=0.030))
        np.testing.assert_allclose(
            corners, [[0, 0, 0], [0.15, 0, 0], [0.15, 0.21, 0], [0, 0.21, 0]], atol=1e-9
        )

        for mode, seed in (("eye_in_hand", 42), ("eye_to_hand", 99)):
            rng = np.random.default_rng(seed)
            T_gt = _random_se3(rng, trans_scale=0.15)
            T_const = _random_se3(rng, trans_scale=0.25)
            solver = UnifiedHandEyeCalibrator(mount_mode=mode)
            for _ in range(10):
                T_bg = _random_se3(rng, trans_scale=0.25)
                T_cb = invert_transform(T_bg @ T_gt) @ T_const if mode == "eye_in_hand" else invert_transform(T_gt) @ T_bg @ T_const
                solver.add_sample(T_bg, T_cb, check_diversity=False)
            res = solver.solve(run_leave_one_out=True)
            self.assertTrue(res.ok, res.message)
            assert res.extrinsics is not None and res.extrinsics.corner_rmse_mm is not None and res.extrinsics.loo_corner_rmse_mm is not None
            self.assertLess(res.extrinsics.corner_rmse_mm, 0.05)
            self.assertLess(res.extrinsics.loo_corner_rmse_mm, 0.05)
            self.assertEqual(res.extrinsics.loo_solve_failures, 0)

        # 未知畸变模型必须拒绝
        for bad_model in ("kannala_brandt4", "equidistant", "ftheta"):
            intr = CameraIntrinsics(width=640, height=480, fx=385.0, fy=385.0, cx=320.0, cy=240.0, distortion_model=bad_model)
            with self.assertRaises(ValueError):
                intr.to_dist_coeffs()

        # D405 pyrealsense2 vs OpenCV 反投影数值一致性回归
        try:
            import pyrealsense2 as rs
        except Exception:
            rs = None
        if rs is not None:
            intr = CameraIntrinsics(
                width=640, height=480, fx=393.542145, fy=393.124481, cx=321.670959, cy=241.632751,
                coeffs=(-0.04765045, 0.0479336, 0.00156071, -0.000177, -0.01448894),
                distortion_model="inverse_brown_conrady", calibrated=True, source="factory_eeprom",
            )
            rs_intr = rs.intrinsics()
            rs_intr.width, rs_intr.height = intr.width, intr.height
            rs_intr.fx, rs_intr.fy, rs_intr.ppx, rs_intr.ppy = intr.fx, intr.fy, intr.cx, intr.cy
            rs_intr.model = rs.distortion.inverse_brown_conrady
            rs_intr.coeffs = list(intr.coeffs)
            grid = np.array([[u, v] for v in np.linspace(0, 479, 25) for u in np.linspace(0, 639, 33)], dtype=np.float64)
            rs_xy = np.array([rs.rs2_deproject_pixel_to_point(rs_intr, [float(u), float(v)], 1.0)[:2] for u, v in grid])
            cv_with = cv2.undistortPoints(grid.reshape(-1, 1, 2), intr.to_matrix(), intr.to_dist_coeffs()).reshape(-1, 2)
            cv_none = cv2.undistortPoints(grid.reshape(-1, 1, 2), intr.to_matrix(), np.zeros(5)).reshape(-1, 2)
            self.assertLess(float(np.sqrt(np.mean((np.linalg.norm(rs_xy - cv_with, axis=1) * 320.0) ** 2))), 0.05)
            self.assertGreater(float(np.sqrt(np.mean((np.linalg.norm(rs_xy - cv_none, axis=1) * 320.0) ** 2))), 1.0)

        # OpenCV 5.1.0 ChArUco 角点检测与重投影验证
        spec = CharucoBoardSpec()
        rgb = cv2.cvtColor(spec.create_board().generateImage((500, 700), marginSize=40, borderBits=1), cv2.COLOR_GRAY2RGB)
        cal = IntrinsicCalibrator(spec=spec)
        ok, _, _, _, msg = cal.detect_corners(rgb)
        self.assertTrue(ok, msg)


if __name__ == "__main__":
    unittest.main()
