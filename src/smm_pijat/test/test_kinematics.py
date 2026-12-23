"""Firmware-replica kinematics and the kinematic arm simulator."""

import os
import re

import numpy as np
import pytest

from smm_pijat.core.config import config_dir, load_config, templates_dir
from smm_pijat.core.kinematics import AR4Kinematics, IKError, dhm, pose_to_xyzuvw, xyzuvw_to_pose
from smm_pijat.core.motion.coordinator import MassageCoordinator, coordinator_config
from smm_pijat.core.scan.body_model import build_body_model
from smm_pijat.core.sim_body import SimBody
from smm_pijat.core.templates.generator import generate_plan
from smm_pijat.core.templates.library import list_templates
from smm_pijat.hardware import ar4_protocol as proto
from smm_pijat.hardware.ar4_client import Ar4Alarm, Ar4Simulator
from smm_pijat.hardware.ar4_protocol import MotionProfile
from smm_pijat.hardware.gantry import SimGantry
from smm_pijat.hardware.robot_params import load_robot_params

PARAMS, _, _ = load_robot_params(os.path.join(config_dir(), "ar4_robot_params.yaml"))
KIN = AR4Kinematics.from_params(PARAMS)
HOME = [0.0, 0.0, 0.0, 0.0, 45.0, 0.0]          # Home.ar4 of the previous researcher
DOWN = [0.0, -175.0, 0.0]                        # "Rz 0 Ry -175 Rx 0" in their programs
HMI_DIR = os.path.expanduser("~/GUI-Robot-ARM-")


def test_dhm_matches_firmware_formula():
    # DHM_2_pose(rx, tx, rz, tz) written out element by element in main_67.2_massage.cpp
    rx, tx, rz, tz = 0.3, 64.2, -1.1, 160.0
    T = dhm(rx, tx, rz, tz)
    crx, srx, crz, srz = np.cos(rx), np.sin(rx), np.cos(rz), np.sin(rz)
    assert T[0].tolist() == pytest.approx([crz, -srz, 0.0, tx])
    assert T[1].tolist() == pytest.approx([crx * srz, crx * crz, -srx, -tz * srx])
    assert T[2].tolist() == pytest.approx([srx * srz, crz * srx, crx, tz * crx])


def test_rotation_vector_roundtrip():
    p = [100.0, -20.0, 300.0, 10.0, -170.0, 5.0]
    assert pose_to_xyzuvw(xyzuvw_to_pose(p)) == pytest.approx(p, abs=1e-6)


@pytest.mark.parametrize("q", [HOME, [15, 30, 10, 5, 60, 20], [-40, 60, -30, -90, 30, 100]])
def test_ik_inverts_fk(q):
    target = KIN.fk_xyzuvw(q)
    sol = KIN.ik(target, np.asarray(q) + 3.0)
    assert KIN.fk(sol)[:3, 3] == pytest.approx(KIN.fk(q)[:3, 3], abs=0.05)
    assert KIN.within_limits(sol)


def test_ik_rejects_unreachable_and_respects_limits():
    with pytest.raises(IKError):
        KIN.ik([344.0, 95.0, 400.0, *DOWN], HOME)          # tool down: z max ~260
    with pytest.raises(IKError):
        KIN.ik([1500.0, 0.0, 200.0, *DOWN], HOME)          # out of reach
    assert KIN.limit_violations([0, 0, 60, 0, 0, 0]) == [3]  # J3 +52 max (HMI)


@pytest.mark.skipif(not os.path.isdir(HMI_DIR), reason="HMI peneliti terdahulu tidak ada di PC ini")
def test_previous_researcher_massage_programs_are_reachable():
    poses = []
    for name in ("Massage Back.ar4", "Massage Legs.ar4"):
        for line in open(os.path.join(HMI_DIR, name)):
            m = re.search(r"X (\S+) Y (\S+) Z (\S+) Rz (\S+) Ry (\S+) Rx (\S+)", line)
            if m:
                poses.append([float(v) for v in m.groups()])
    q, ok = np.array(HOME), 0
    for p in poses:
        try:
            q = KIN.ik(p, q)
            ok += 1
        except IKError:
            pass
    assert ok >= len(poses) - 2      # 145 of 147 (two edge poses at x=398, y=170, z=230)


def kin_sim(**kw):
    kw.setdefault("start_joints", HOME)
    arm = Ar4Simulator(time_scale=0.0, log=lambda s: None, kinematics=KIN, **kw)
    return arm


def test_simulator_reports_fk_and_joints():
    arm = kin_sim()
    st = arm.move_joint_to_pose([344.0, 95.0, 230.0, *DOWN], MotionProfile(speed=15, speed_type="p"))
    assert st.pose[:3] == pytest.approx([344.0, 95.0, 230.0], abs=0.05)
    assert KIN.within_limits(st.joints)
    st2 = arm.move_linear([344.0, 60.0, 180.0, *DOWN], MotionProfile(speed=10))
    assert st2.pose[:3] == pytest.approx([344.0, 60.0, 180.0], abs=0.05)
    assert st2.joints != st.joints


def test_simulator_rejects_like_firmware():
    arm = kin_sim()
    arm.move_joint_to_pose([344.0, 95.0, 230.0, *DOWN], MotionProfile(speed=15, speed_type="p"))
    before = list(arm.last_status.joints)
    with pytest.raises(Ar4Alarm, match="unreachable"):
        arm.move_linear([344.0, 95.0, 420.0, *DOWN], MotionProfile(speed=10))
    with pytest.raises(Ar4Alarm, match="joint"):
        arm.move_joints([0, 0, 70, 0, 0, 0], MotionProfile(speed=10, speed_type="p"))
    assert arm.request_position().joints == pytest.approx(before)   # nothing moved


def test_ml_cannot_swing_orientation_but_mj_can():
    # firmware ML interpolates the 6 pose numbers linearly: from Home (rotvec y 135)
    # to tool-down (y -175) it passes unreachable orientations
    with pytest.raises(Ar4Alarm):
        kin_sim().move_linear([366.0, 0.0, 250.0, *DOWN], MotionProfile(speed=10))
    st = kin_sim().move_joint_to_pose([366.0, 0.0, 250.0, *DOWN], MotionProfile(speed=15, speed_type="p"))
    assert st.pose[:3] == pytest.approx([366.0, 0.0, 250.0], abs=0.05)


def test_simulator_configured_by_up_command():
    arm = Ar4Simulator(time_scale=0.0, log=lambda s: None, start_joints=HOME, use_up_params=True)
    arm.send_robot_params(PARAMS)
    assert arm.request_position().pose[:3] == pytest.approx(KIN.fk_xyzuvw(HOME)[:3], abs=0.01)
    decoded = proto.parse_update_params(proto.cmd_update_params(PARAMS))
    assert list(decoded.motor_dir) == list(PARAMS.motor_dir)
    assert np.allclose(decoded.dh, PARAMS.dh)


def test_full_plan_runs_with_kinematic_simulator():
    cfg = load_config()
    body = SimBody(head_x_mm=1800.0, head_toward="x_max")
    model = build_body_model(body.point_cloud(x_range=(0, 1650)))
    tpls, _ = list_templates(templates_dir())
    plan, _ = generate_plan([t for t in tpls if t.key in ("pinggang", "bahu")], model)
    arm = kin_sim()
    arm.send_robot_params(PARAMS)
    co = MassageCoordinator(arm, SimGantry(start=(800.0, 245.0), time_scale=0.0005),
                            cfg.arm_mount(), coordinator_config(cfg), log=lambda s: None)
    co._hold = lambda s: None
    joints = []
    orig = arm.move_linear

    def spy(*a, **k):
        st = orig(*a, **k)
        joints.append(st.joints)
        return st
    arm.move_linear = spy
    assert co.run(plan)["state"] == "complete"
    assert not co.skipped
    assert all(KIN.within_limits(q) for q in joints)
    assert any(c.startswith("MJ") for c in arm.commands)    # ready pose by joint move


def test_simulated_calibration_ends_like_firmware():
    """Firmware 6.7.x drives J1-J4, J6 to 0 deg and J5 to 45 deg after the limit switches."""
    arm = kin_sim(start_joints=[10.0, -20.0, 30.0, 5.0, 0.0, -10.0])
    arm.send_robot_params(PARAMS)
    st = arm.calibrate([1, 2, 3, 4, 5, 6], [0, 15, 15, 11.5, 90, 0])
    assert np.allclose(st.joints[:6], HOME)


@pytest.mark.parametrize("dry_run", [True, False])
def test_session_starts_with_tool_outside_workspace(dry_run):
    """Regression 5 Nov 2026: with all joints at 0 the tool points up (arm x ~ 70 mm);
    the session aborted with 'ketinggian transit tidak terjangkau' instead of moving
    to the ready pose (Move J) at the work centre first."""
    cfg = load_config()
    body = SimBody(head_x_mm=1800.0, head_toward="x_max")
    model = build_body_model(body.point_cloud(x_range=(0, 1650)))
    tpls, _ = list_templates(templates_dir())
    plan, _ = generate_plan([t for t in tpls if t.key == "pinggang"], model)
    arm = kin_sim(start_joints=[0.0] * 6, force_model=lambda pose: 0.0)
    arm.send_robot_params(PARAMS)
    arm.force_enabled = True
    assert not cfg.workspace().contains(np.array(arm.request_position().pose[:3]))
    co = MassageCoordinator(arm, SimGantry(start=(800.0, 245.0), time_scale=0.0005),
                            cfg.arm_mount(), coordinator_config(cfg, dry_run=dry_run),
                            log=lambda s: None)
    co._hold = lambda s: None
    assert co.run(plan)["state"] == "complete"
    assert arm.commands[[c[:2] for c in arm.commands].index("MJ") - 1][:2] != "ML"   # MJ first


def test_transit_clears_the_whole_body_not_only_the_plan():
    """Regression 9 Nov 2026 (found by the PA1 simulation experiment): transit height came
    from the plan's highest point, so a shoulder-only plan crossed the buttocks (higher)
    ~15 mm inside the body on the way from the thighs. Transit must clear body_max_z."""
    cfg = load_config()
    body = SimBody(head_x_mm=1800.0, head_toward="x_max")
    model = build_body_model(body.point_cloud(x_range=(0, 1650)))
    tpls, _ = list_templates(templates_dir())
    plan, _ = generate_plan([t for t in tpls if t.key == "akupresur_punggung"], model)
    task = plan.tasks[0]
    task.points = task.points[:1]                          # one upper-back point (BL13)
    plan.tasks = [task]
    assert plan.body_max_z > plan.max_z() + 25.0          # buttocks higher than the back point
    gantry = SimGantry(start=(800.0, 245.0), time_scale=0.0005)    # tool over the thighs
    mount = cfg.arm_mount()
    def force_model(pose):
        w = mount.arm_to_world(pose[:3], gantry.position())
        return max(0.0, float(body.surface_z(w[0], w[1])) - w[2])   # 1 N per mm inside the body

    arm = kin_sim(force_model=force_model)
    arm.send_robot_params(PARAMS)
    arm.force_enabled = True
    arm.set_force_limit(15.0)
    co = MassageCoordinator(arm, gantry, mount, coordinator_config(cfg, dry_run=False), log=lambda s: None)
    co._hold = lambda s: None
    orig = gantry.move_to
    inside = []                     # deepest point of the tool inside the body along every gantry move

    def spy(x, y):
        g0, tool = np.array(gantry.position()), arm.request_position().pose[:3]
        for s in np.linspace(0.0, 1.0, 200):
            w = mount.arm_to_world(tool, g0 + (np.array([x, y]) - g0) * s)
            inside.append(float(body.surface_z(w[0], w[1])) - w[2])
        orig(x, y)
    gantry.move_to = spy
    assert co.run(plan)["state"] == "complete"
    assert co._transit_z >= plan.body_max_z + cfg["safety"]["transit_clearance_mm"] - 1e-6
    assert inside and max(inside) < -20.0          # always >= 20 mm above the skin while traveling


def test_plan_file_keeps_body_max_z(tmp_path):
    body = SimBody(head_x_mm=1800.0, head_toward="x_max")
    model = build_body_model(body.point_cloud(x_range=(0, 1650)))
    tpls, _ = list_templates(templates_dir())
    plan, _ = generate_plan([t for t in tpls if t.key == "pinggang"], model)
    from smm_pijat.core.motion.tasks import MassagePlan
    loaded = MassagePlan.load(plan.save(str(tmp_path / "plan.json")))
    assert loaded.body_max_z == pytest.approx(model.max_z())
