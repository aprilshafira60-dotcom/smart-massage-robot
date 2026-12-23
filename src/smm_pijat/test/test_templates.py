"""Templates -> plan on a scanned body, plan files, config."""

import numpy as np
import pytest

from smm_pijat.core.config import ConfigError, load_config, templates_dir
from smm_pijat.core.motion.tasks import MassagePlan
from smm_pijat.core.motion.techniques import PlanError, validate_params
from smm_pijat.core.scan.body_model import build_body_model
from smm_pijat.core.sim_body import SimBody
from smm_pijat.core.templates.body_coords import BodyFrame
from smm_pijat.core.templates.generator import generate_plan
from smm_pijat.core.templates.library import list_templates, parse_template


@pytest.fixture(scope="module")
def scene():
    body = SimBody(head_x_mm=1700.0, head_toward="x_max")
    return body, build_body_model(body.point_cloud(x_range=(-100, 1800)))


def test_all_shipped_templates_are_valid():
    tpls, errors = list_templates(templates_dir())
    assert not errors
    assert {t.key for t in tpls} >= {"relaksasi_punggung", "bahu", "pinggang",
                                     "akupresur_punggung", "kaki_belakang", "bokong_paha"}


def test_plan_geometry_lies_on_the_body(scene):
    body, model = scene
    tpls, _ = list_templates(templates_dir())
    plan, warnings = generate_plan(tpls, model)
    assert len(plan.tasks) >= 10
    plan.validate(20.0, 15.0)
    for t in plan.tasks:
        g = t.geometry()
        assert np.all(body.height(g[:, 0], g[:, 1]) > 10), t.title       # on the body, not the bed
        err = np.abs(g[:, 2] - body.surface_z(g[:, 0], g[:, 1]))
        assert np.percentile(err, 90) < 8.0, t.title


def test_mirror_puts_points_on_both_sides(scene):
    _, model = scene
    tpl = parse_template({"name": "t", "steps": [{
        "technique": "pressing", "mirror": True,
        "points": [{"segment": ["shoulder", "hip"], "s": 0.5, "lateral_mm": 45, "label": "a"}]}]}, "t.yaml")
    plan, _ = generate_plan([tpl], model)
    (la, pa), (lb, pb) = plan.tasks[0].points
    spine = model.spine_y_at(pa[0])
    assert {la, lb} == {"a kiri", "a kanan"}
    assert pa[1] - spine == pytest.approx(45 * model.left_sign, abs=1)   # left first
    assert pb[1] - spine == pytest.approx(-45 * model.left_sign, abs=1)


def test_points_outside_body_are_dropped(scene):
    _, model = scene
    tpl = parse_template({"name": "t", "steps": [{
        "technique": "pressing",
        "points": [{"at": "waist", "lateral_mm": 500}, {"at": "waist", "lateral_mm": 30}]}]}, "t.yaml")
    plan, warnings = generate_plan([tpl], model)
    assert len(plan.tasks[0].points) == 1
    assert any("di luar tubuh" in w for w in warnings)


def test_path_across_body(scene):
    _, model = scene
    frame = BodyFrame(model)
    path, dropped = frame.path({"segment": ["shoulder", "waist"], "from": 0.1, "to": 0.1,
                                "lateral_mm": [40, 140], "step_mm": 10})
    assert len(path) >= 9
    assert np.ptp(path[:, 0]) < 1.0 and np.ptp(path[:, 1]) == pytest.approx(100, abs=2)


@pytest.mark.parametrize("bad, msg", [
    ({"technique": "pressing", "points": [{"at": "waist"}], "depthh_mm": 5}, "tidak dikenal"),
    ({"technique": "pressing", "points": [{"at": "pundak"}]}, "landmark"),
    ({"technique": "pressing", "points": [{"at": "waist"}], "depth_mm": 25}, "max_depth_mm"),
    ({"technique": "sweeping", "points": [{"at": "waist"}]}, "path"),
    ({"technique": "pressing", "points": [{"at": "waist"}], "contact_speed_mm_s": 50}, "30 mm/s"),
])
def test_bad_templates_rejected(bad, msg):
    with pytest.raises(PlanError, match=msg):
        parse_template({"name": "x", "steps": [bad]}, "x.yaml")


def test_plan_save_load_and_shift(tmp_path, scene):
    _, model = scene
    tpls, _ = list_templates(templates_dir())
    plan, _ = generate_plan([t for t in tpls if t.key == "pinggang"], model)
    path = plan.save(str(tmp_path / "plan.json"))
    again = MassagePlan.load(path)
    assert len(again.tasks) == len(plan.tasks)
    assert np.allclose(again.tasks[0].geometry(), plan.tasks[0].geometry(), atol=0.01)
    moved = again.tasks[0].shifted(10.0, 0.0, lambda x, y: float(model.surface_point(x, y)[2]))
    assert np.allclose(moved.geometry()[:, 0], again.tasks[0].geometry()[:, 0] + 10.0)
    assert moved.offset_mm == (10.0, 0.0)


def test_validate_params_force_target():
    with pytest.raises(PlanError, match="force_target_n"):
        validate_params("pressing", {"force_target_n": 20}, 20.0, 15.0)


def test_config_loads_and_validates(tmp_path):
    cfg = load_config()
    assert cfg.gantry_limits().x_max == 1650.0
    assert cfg["safety"]["dry_run"] is True
    with pytest.raises(ConfigError, match="60 mm/s"):
        cfg.with_overrides({"scan.speed_mm_s": 100})
    assert cfg.with_overrides({"safety.dry_run": False})["safety"]["dry_run"] is False
    p = tmp_path / "bad.yaml"
    p.write_text("gantry: {limits_mm: [0, 10, 0, 10], travel_speed_mm_s: 1, topics: {}}\n")
    with pytest.raises(ConfigError):
        load_config(str(p))


def test_massage_points_avoid_the_spine_and_knee(scene):
    """Every pressing/kneading point is at least 40 mm from the spine line, and no point is placed
    in the back of the knee (popliteal fossa, BL40)."""
    body, model = scene
    tpls, _ = list_templates(templates_dir())
    plan, _ = generate_plan(tpls, model)
    knee = model.landmarks["knee"]
    labels = set()
    for t in plan.tasks:
        if t.technique not in ("pressing", "kneading"):
            continue
        for label, p in t.points:
            labels.add(label.split()[0])
            assert abs(p[1] - model.spine_y_at(p[0])) >= 39.5, label
            assert abs(p[0] - knee) > 60.0, label
    assert labels >= {"BL13", "BL42", "BL52", "GB21", "SI11", "BL54", "GB30", "BL36", "BL37", "BL57",
                      "trapezius", "infraspinatus", "QL", "gluteus", "hamstring"}


def test_kidney_area_is_pressed_lightly(scene):
    """Points at the level of the kidneys / floating ribs (T11-L2) use a smaller depth."""
    _, model = scene
    tpls, _ = list_templates(templates_dir())
    plan, _ = generate_plan(tpls, model)
    for t in plan.tasks:
        for label, _p in t.points:
            if label.split()[0] in ("BL20", "BL21", "BL23", "BL52"):
                assert t.params["depth_mm"] <= 4, (t.title, label)
