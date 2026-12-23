"""Coordinator tests: arm + gantry together, safety rules.

Ported from massage_arm/test/test_executor.py and test_force.py, plus a
regression test for the simultaneous-path end condition."""

import numpy as np
import pytest

from smm_pijat.core.frames import ArmMount, GantryLimits, Workspace
from smm_pijat.core.motion.coordinator import (Aborted, ExecutorConfig, ForceLimitExceeded,
                                               MassageCoordinator)
from smm_pijat.core.motion.tasks import MassagePlan, MassageTask
from smm_pijat.core.motion.techniques import POINT_TECHNIQUES, validate_params
from smm_pijat.hardware.ar4_client import Ar4ForceStop, Ar4Simulator
from smm_pijat.hardware.ar4_protocol import MotionProfile
from smm_pijat.hardware.gantry import SimGantry

SURFACE_Z = 110.0
SURFACE_ARM_Z = 700.0 - SURFACE_Z     # mount z 700, arm z points down

POINTS = {"p1": np.array([900.0, 60.0, SURFACE_Z]),
          "p2": np.array([960.0, 80.0, SURFACE_Z + 5]),
          "far": np.array([5000.0, 0.0, SURFACE_Z])}
_xs = np.linspace(700.0, 1300.0, 61)
PATHS = {"spine": np.stack([_xs, np.full_like(_xs, 100.0), SURFACE_Z + 10 * np.sin(_xs / 200.0)], axis=1),
         "short": np.array([[900.0, 60.0, SURFACE_Z], [960.0, 60.0, SURFACE_Z]])}


def make_plan(steps, max_depth=20.0):
    tasks = []
    for i, raw in enumerate(steps):
        st = dict(raw)
        tech = st.pop("technique")
        targets, path = st.pop("targets", None), st.pop("path", None)
        params = validate_params(tech, st, max_depth, 15.0, f"step {i + 1}")
        if tech in POINT_TECHNIQUES:
            tasks.append(MassageTask(f"step {i + 1}", tech, params,
                                     points=[(t, POINTS[t]) for t in targets], index=i))
        else:
            tasks.append(MassageTask(f"step {i + 1}", tech, params, path=PATHS[path], index=i))
    return MassagePlan(tasks)


class Rig:
    def __init__(self, dry_run=True, force=None, gantry=None, **cfg_kw):
        self.arm = Ar4Simulator(start_pose=(330.0, -50.0, 450.0, 0.0, 90.0, 0.0), time_scale=0.0,
                                log=lambda s: None)
        self.gantry = gantry or SimGantry(start=(500.0, 100.0), speed_mm_s=30.0, time_scale=0.002)
        self.mount = ArmMount([0.0, 0.0, 700.0], [180.0, 0.0, 0.0])
        cfg = ExecutorConfig(dry_run=dry_run, workspace=Workspace(),
                             gantry_limits=GantryLimits(0, 1650, 0, 590), **cfg_kw)
        self.logs = []
        self.ex = MassageCoordinator(self.arm, self.gantry, self.mount, cfg, force_fn=force,
                                     log=self.logs.append)
        self.tool_z_at_gantry_move = []
        orig = self.gantry.move_to

        def spy(x, y):
            tool = self.ex._tool_world
            self.tool_z_at_gantry_move.append(None if tool is None else tool[2])
            orig(x, y)
        self.gantry.move_to = spy

    def run(self, steps, max_depth=20.0):
        return self.ex.run(make_plan(steps, max_depth))


def ml_z_values(arm):
    return np.array([float(c[c.index("Z") + 1:c.index("Rz")]) for c in arm.commands
                     if c.startswith("ML")])


# ---------------------------------------------------------------- motion
def test_pressing_dry_run_stays_in_air():
    rig = Rig(dry_run=True)
    rig.run([{"technique": "pressing", "targets": ["p1", "p2"], "cycles": 2, "hold_s": 0.0,
              "depth_mm": 8}])
    deepest_world = 700.0 - ml_z_values(rig.arm).max()
    assert deepest_world >= SURFACE_Z + 50 - 8 - 1e-6
    assert rig.ex._status["state"] == "complete"
    transit = rig.ex._transit_z
    assert rig.tool_z_at_gantry_move, "gantry should have been repositioned"
    assert all(z is None or z >= transit - 0.5 for z in rig.tool_z_at_gantry_move)


def test_pressing_contact_depth_and_steps():
    rig = Rig(dry_run=False)
    rig.run([{"technique": "pressing", "targets": ["p1"], "cycles": 1, "hold_s": 0.0,
              "depth_mm": 8, "press_step_mm": 2}])
    world = 700.0 - ml_z_values(rig.arm)
    assert world.min() == pytest.approx(SURFACE_Z - 8, abs=1e-3)
    assert np.sum(np.diff(world) < 0) >= 5


def test_force_limit_aborts_and_lifts():
    box = {}

    def force():
        return (20.0 if box["rig"].ex._in_contact else 0.5), 0.0

    rig = Rig(dry_run=False, force=force)
    box["rig"] = rig
    with pytest.raises(ForceLimitExceeded):
        rig.run([{"technique": "pressing", "targets": ["p1"], "hold_s": 0.0}])
    world = 700.0 - ml_z_values(rig.arm)
    assert world[-1] > world[-2], "last command must lift the tool"
    assert world[-1] >= SURFACE_Z + 29


def test_operator_abort():
    rig = Rig(dry_run=True)
    rig.ex.stop_event.set()
    rig.ex.stop_event.clear = lambda: None   # keep the abort flag through run()
    with pytest.raises(Aborted):
        rig.run([{"technique": "pressing", "targets": ["p1"]}])
    assert rig.ex._status["state"] == "aborted"


def test_unreachable_point_is_skipped_and_session_continues():
    rig = Rig(dry_run=True)
    rig.run([{"technique": "pressing", "targets": ["far", "p1"], "cycles": 1, "hold_s": 0}])
    assert any("far" in s for s in rig.ex.skipped)
    assert rig.ex._status["state"] == "complete"


def test_kneading_circle_count():
    rig = Rig(dry_run=True)
    rig.run([{"technique": "kneading", "targets": ["p1"], "circles": 2,
              "segments_per_circle": 8, "radius_mm": 10}])
    assert len([c for c in rig.arm.commands if c.startswith("ML")]) >= 16


def test_long_sweep_uses_gantry_simultaneously():
    rig = Rig(dry_run=True)
    rig.run([{"technique": "sweeping", "path": "spine", "depth_mm": 5,
              "sweep_gantry_speed_mm_s": 20}])
    assert any("mode=simultaneous" in l for l in rig.logs)
    assert rig.ex._status["state"] == "complete"
    xs = [m[0] for m in rig.gantry.moves]
    assert max(xs) - min(xs) > 450


def test_short_sweep_is_arm_only():
    rig = Rig(dry_run=True)
    rig.run([{"technique": "sweeping", "path": "short"}])
    assert any("mode=arm_only" in l for l in rig.logs)


def test_kneading_path_simultaneous():
    rig = Rig(dry_run=True)
    rig.run([{"technique": "kneading_path", "path": "spine", "radius_mm": 10,
              "segments_per_circle": 8, "sweep_gantry_speed_mm_s": 20}])
    assert rig.ex._status["state"] == "complete"


class ShortGantry(SimGantry):
    """Real gantries stop within tolerance, not exactly on the target."""

    def move_to(self, x, y):
        cur = self.position()
        dx = x - cur[0]
        super().move_to(x - np.sign(dx) * 1.0, y)


def test_simultaneous_finishes_when_gantry_stops_within_tolerance():
    # regression: massage_arm/executor.py looped until its timeout here
    rig = Rig(dry_run=True, gantry=ShortGantry(start=(500.0, 100.0), speed_mm_s=30.0, time_scale=0.0005))
    rig.run([{"technique": "kneading_path", "path": "spine", "radius_mm": 10,
              "segments_per_circle": 8, "sweep_gantry_speed_mm_s": 20, "mode": "simultaneous"}])
    assert rig.ex._status["state"] == "complete"


def test_gantry_estop_aborts_without_lifting():
    rig = Rig(dry_run=True)
    rig.gantry.estop = True
    with pytest.raises(Aborted, match="E-stop"):
        rig.run([{"technique": "pressing", "targets": ["p1"]}])
    assert not [c for c in rig.arm.commands if c.startswith("ML")]


# ---------------------------------------------------------------- load cell
def spring(k_n_per_mm, preload=0.0):
    return lambda pose: preload + k_n_per_mm * max(0.0, pose[2] - SURFACE_ARM_Z)


def force_rig(model, limit=15.0):
    rig = Rig(dry_run=False)
    rig.arm.force_model = model
    rig.arm.force_enabled = True
    rig.arm.set_force_limit(limit)
    rig.ex.force_fn = rig.arm.force_age
    return rig


def test_sim_firmware_force_stop_mid_move():
    arm = Ar4Simulator(start_pose=(300, 0, 580, 0, 90, 0), time_scale=0.0, force_model=spring(1.0),
                       log=lambda s: None)
    arm.set_force_limit(5.0)
    with pytest.raises(Ar4ForceStop) as e:
        arm.move_linear([300, 0, 610, 0, 90, 0], MotionProfile(speed=5))
    assert e.value.status.pose[2] == pytest.approx(596.0)
    st = arm.move_linear([300, 0, 560, 0, 90, 0], MotionProfile(speed=5))
    assert st.pose[2] == 560


def test_pressing_stops_at_force_target():
    rig = force_rig(spring(0.5))
    rig.run([{"technique": "pressing", "targets": ["p1"], "cycles": 1, "hold_s": 0.0,
              "depth_mm": 12, "force_target_n": 3.0, "press_step_mm": 2}])
    deepest_world = 700.0 - ml_z_values(rig.arm).max()
    assert deepest_world == pytest.approx(SURFACE_Z - 6.0)
    assert any("gaya target" in l for l in rig.logs)
    assert any(c == "FT" for c in rig.arm.commands)


def test_firmware_force_stop_aborts_and_lifts():
    rig = force_rig(spring(1.0), limit=15.0)
    rig.ex.cfg.force_limit_n = 30.0        # only the firmware limit (15 N) can stop it
    with pytest.raises(ForceLimitExceeded, match="firmware stopped the move"):
        rig.run([{"technique": "pressing", "targets": ["p1"], "cycles": 1, "hold_s": 0.0,
                  "depth_mm": 20, "press_step_mm": 2}], max_depth=20)
    assert 700.0 - rig.arm._status.pose[2] >= SURFACE_Z + 29


def test_tare_refused_when_tool_is_loaded():
    rig = force_rig(lambda pose: 6.0)
    with pytest.raises(Aborted, match="sebelum tare"):
        rig.run([{"technique": "pressing", "targets": ["p1"], "hold_s": 0.0}])
