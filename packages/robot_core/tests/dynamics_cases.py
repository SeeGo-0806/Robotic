"""Offline numerical cases run by the guarded controller_baseline.py entry only."""
import json
from pathlib import Path
import re
import sys
from types import SimpleNamespace
from unittest.mock import patch
from concurrent.futures import ThreadPoolExecutor

import mujoco
import numpy as np


def check(root, args):
    logs = root / "runtime_logs"

    def directory(name):
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", name):
            raise ValueError(name)
        path = logs / name
        assert path.resolve().parent == logs.resolve()
        return path

    out = directory(args.dynamics)
    out.mkdir()
    if args.core_fixture:
        from robot_core import alicia_dynamics as dy
        from robot_core.alicia_fk import arm_dof_columns, update_fk_fields
        from robot_core.safety_guard import SafetyGuard
        src = directory(args.core_fixture)
        model = mujoco.MjModel.from_binary_path(str(src / "model.mjb"))
        data = mujoco.MjData(model)
        data.qpos[:] = np.load(src / "qpos.npy", allow_pickle=False)
        dofs = arm_dof_columns(model)
        def fk(q):
            return update_fk_fields(model, data, q)
        # Frozen numerical fixture only. No workspace or hardware calibration.
        guard = SafetyGuard(json.loads((src / "guard.json").read_text(encoding="utf8")), table_z_m=0.0)
    else:
        sys.path.insert(1, str(root / "apps"))
        from studio.calibration import dynamics_profiles
        from studio.drivers.real_robot_worker import RealRobotController
        from studio.core.safety_guard import SafetyGuard
        guard = SafetyGuard.load()
        missing = dynamics_profiles.DynamicsProfileManager(out / "absent.yaml")
        with patch.object(dynamics_profiles, "DynamicsProfileManager", return_value=missing):
            ctrl = RealRobotController(guard)
        assert ctrl._dyn_mgr is missing and ctrl.get_dynamics_profile() is None
        assert "studio.calibration.dynamics_sysid" not in sys.modules
        assert "studio.sim.scene_builder" not in sys.modules
        from studio.calibration import dynamics_sysid as dy
        asset = Path(sys.executable).parent / "Lib/site-packages/synriard/__init__.py"
        assert asset.is_file()
        from robot_core import alicia_workspace
        from robot_core.adapters.alicia_m import AliciaMArmAdapter
        assert guard.cfg == alicia_workspace.load_safety().cfg
        assert RealRobotController.from_workspace()._thread is None
        arm = AliciaMArmAdapter()
        assert arm.controller._thread is None
        with patch("importlib.util.find_spec", return_value=SimpleNamespace(origin=str(asset))):
            arm.controller._ensure_fk()
        with patch.dict(sys.modules, synriard=SimpleNamespace(__file__=str(asset))):
            ctrl._ensure_fk()
            model, data, dofs = ctrl._fk_model, ctrl._fk_data, ctrl._arm_dof_cols
        fk = ctrl._update_fk_fields
        created = []
        def provide():
            created.append(1)
            return model, mujoco.MjData(model)

        external = RealRobotController(guard, scene_factory=provide)
        assert not created and external._thread is None
        with ThreadPoolExecutor(max_workers=4) as executor:
            list(executor.map(lambda _: external._ensure_fk(), range(12)))
        assert len(created) == 1 and external._fk_model is model and external._fk_data is not data
        external._fk_data.qpos[:] = data.qpos
        another = mujoco.MjModel.from_xml_string("<mujoco/>")
        invalid = iter([(None, None), (another, mujoco.MjData(another)),
                        (model, mujoco.MjData(another)), (model, mujoco.MjData(model))])
        retry = RealRobotController(guard, scene_factory=lambda: next(invalid))
        for _ in range(3):
            try:
                retry._ensure_fk()
            except (KeyError, ValueError):
                assert retry._fk_model is retry._fk_data is None and not retry._arm_dof_cols
            else:
                raise AssertionError("invalid scene accepted")
        retry._ensure_fk()
        assert retry._fk_model is model
        src = out
        (out / "guard.json").write_text(json.dumps(guard.cfg), encoding="utf8")
        mujoco.mj_saveModel(model, str(out / "model.mjb"), None)
        np.save(out / "qpos.npy", data.qpos)
        ts, angles, velocities, accelerations = dy.generate_sysid_excitation_trajectory(
            duration_s=15., dt=.010, safety=guard)
        np.save(out / "input.npy", np.stack([angles, velocities, accelerations]))
        from robot_core import alicia_dynamics as core
        assert core.DynamicsProfile is dy.DynamicsProfile
        assert core.compute_urdf_gravity_and_payload_regressor is dy.compute_urdf_gravity_and_payload_regressor
        assert issubclass(dy.DynamicsProfileManager, core.DynamicsProfileManager)
        assert dy.DynamicsProfileManager is dynamics_profiles.DynamicsProfileManager

    raw = np.load(src / "input.npy", allow_pickle=False)
    assert raw.shape[0] == 3 and raw.shape[2] == 6 and raw.shape[1] >= 1500
    # Inputs from test_v4_modules.py 9.1 and 9.3, no fitting or live profiles.
    p = dy.DynamicsProfile(profile_id="synthetic", calibrated=True, gravity_scale_per_joint=[1.04]*6,
        payload_mass_kg=.28, payload_com_link6_m=[.025,-.015,.065],
        inertia_kgm2=[.035,.085,.055,.018,.014,.010], coulomb_nm=[.35,.55,.42,.22,.18,.15],
        viscous_nms_rad=[.18,.25,.20,.12,.10,.08], bias_nm=[.005,-.008,.006,-.004,.004,-.004])
    path = out / "synthetic.yaml"
    manager = dy.DynamicsProfileManager(path)
    assert not manager.get_active().calibrated
    manager.upsert_profile(p)
    loaded = dy.DynamicsProfileManager(path)
    assert loaded.get_active().to_yaml_dict() == p.to_yaml_dict()
    assert not loaded.set_active("absent", save_yaml=False)
    bad = out / "invalid.yaml"
    bad.write_text("profiles: [", encoding="utf8")
    assert not dy.DynamicsProfileManager(bad).get_active().calibrated
    fit = loaded.get_active()
    results = {"input": raw, "dofs": dofs, "theta": fit.payload_theta,
               "pd": [fit.suggest_physics_pd_priors(s, guard) for s in (5, 10, 30, 50)]}
    assert len(set(dofs)) == 6
    points = np.deg2rad(raw)
    rows, torques, fields, regressors = [], [], [], []
    if not args.core_fixture:
        with patch.object(dynamics_profiles, "DynamicsProfileManager", return_value=loaded):
            bound = RealRobotController(guard)
        assert bound.get_dynamics_profile() is fit and bound.robot_api is None
        ctrl._dynamics_profile = fit
        ctrl._gravity_comp = ctrl._friction_ff_enabled = ctrl._inertia_ff_enabled = True
        ctrl._gravity_scale = fit.ff_gravity_ratio
    for q, v, a in zip(*points):
        pos, link, rotation = fk(q)
        if not args.core_fixture:
            assert external._update_fk_fields(q) == (pos, link, rotation)
            assert arm.controller._update_fk_fields(q) == (pos, link, rotation)
        fields.append(pos + link + rotation)
        np.testing.assert_allclose(pos, np.array(link) + np.array(rotation).reshape(3,3) @
                                   model.site("grasp_center").pos, atol=1e-10, rtol=0)
        g, y = dy.compute_urdf_gravity_and_payload_regressor(model, data, dofs, q)
        rows.append(g)
        regressors.append(y)
        torques.append(fit.compute_feedforward_torque_7(model, data, dofs, q, v, a))
        if not args.core_fixture:
            np.testing.assert_array_equal(ctrl.compute_full_feedforward_torque_7(q, v, a), torques[-1])
    results.update(fk=fields, gravity=rows, regressor=regressors, torque=torques)
    assert np.asarray(fields).shape == (raw.shape[1], 15)
    torque = np.asarray(torques)
    assert np.all(torque[:,6] == 0) and np.all(np.abs(torque[:,:6]) <= dy.FF_TORQUE_HARD_LIMITS)
    q = np.deg2rad([15.,-50.,-65.,25.,-35.,40.])
    _, y = dy.compute_urdf_gravity_and_payload_regressor(model, data, dofs, q)

    def energy(angles):
        _, link, rot = fk(angles)
        z = (np.array(link) + np.array(rot).reshape(3,3) @ [.025,-.015,.065])[2]
        return .28 * 9.81 * z

    fd = [(energy(q+d)-energy(q-d))/2e-6 for d in np.eye(6)*1e-6]
    error = float(np.max(np.abs(y @ fit.payload_theta - fd)))
    assert error < 1e-5
    results["fd"] = fd
    flags = [fit.compute_feedforward_torque_7(model, data, dofs, q, [1.]*6, [-100.]*6,
             gravity_enabled=bool(i&1), friction_enabled=bool(i&2), inertia_enabled=bool(i&4))
             for i in range(8)]
    assert flags[0] == [0.]*7
    results["flags"] = flags
    assert all(np.isfinite(v).all() for v in results.values())
    np.savez(out / "outputs.npz", **results)
    if args.core_fixture:
        with np.load(src / "outputs.npz", allow_pickle=False) as previous:
            assert set(previous.files) == set(results)
            for name, actual in results.items():
                np.testing.assert_array_equal(previous[name], actual, err_msg=name)
        assert (src / "synthetic.yaml").read_bytes() == path.read_bytes()
        print("MATCH fixture", len(results), "arrays plus synthetic profile")
    print(json.dumps(dict(frames=len(rows), fd_max_nm=error, module=dy.DynamicsProfile.__module__,
                          mujoco=mujoco.__version__, path=str(out))))
