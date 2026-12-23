"""Scan pipeline: LiDAR assembly, body model, panorama, sessions (no ROS)."""

import numpy as np
import pytest

from smm_pijat.core.config import load_config
from smm_pijat.core.frames import RigidMount
from smm_pijat.core.scan.assembler import PositionHistory, ScanAssembler
from smm_pijat.core.scan.body_model import (LANDMARK_ORDER, LANDMARK_RATIOS, BodyModel,
                                            BodyModelError, BodyParams, build_body_model,
                                            fit_bed_plane)
from smm_pijat.core.scan.panorama import CameraModel, PanoramaBuilder
from smm_pijat.core.scan.pcd import read_pcd_mm, write_pcd_mm
from smm_pijat.core.scan.session import list_sessions, load_session, new_session_dir, save_session
from smm_pijat.core.sim_body import SimBody

CFG = load_config()


def sweep(body: SimBody, x0=0.0, x1=1650.0, step=4.0):
    lid = CFG["lidar"]
    sc = CFG["scan"]
    mount = RigidMount(lid["mount_xyz_mm"], lid["mount_rpy_deg"])
    asm = ScanAssembler(mount, 150, 1500, 70, sc["crop_x_mm"], sc["crop_y_mm"], sc["crop_z_mm"])
    ang = -np.pi + 2 * np.pi * np.arange(360) / 360
    for gx in np.arange(x0, x1, step):
        asm.add_scan(body.raycast_scan(mount.origin((gx, 0)), mount.R, ang), ang[0], ang[1] - ang[0],
                     (gx, 245.0))
    return asm.points()


@pytest.fixture(scope="module")
def full_model():
    body = SimBody(head_x_mm=1700.0, head_toward="x_max", stature_mm=1700.0)
    return body, build_body_model(body.point_cloud(x_range=(-100, 1800)))


def test_lidar_mount_points_down():
    lid = CFG["lidar"]
    mount = RigidMount(lid["mount_xyz_mm"], lid["mount_rpy_deg"])
    # beam at 180 deg must point straight down onto the bed
    d = mount.R @ np.array([np.cos(np.pi), np.sin(np.pi), 0.0])
    assert d[2] == pytest.approx(-1.0, abs=1e-6)


def test_assembled_sweep_matches_body_surface():
    body = SimBody(head_x_mm=1800.0)
    pts = sweep(body, 700, 900, 10)
    on_body = pts[pts[:, 2] > 20]
    err = on_body[:, 2] - body.surface_z(on_body[:, 0], on_body[:, 1])
    assert len(on_body) > 200
    assert np.percentile(np.abs(err), 95) < 5.0


def test_position_history_interpolates():
    h = PositionHistory()
    h.add(0.0, 0.0, 10.0)
    h.add(1.0, 100.0, 10.0)
    assert h.at(0.25) == pytest.approx((25.0, 10.0))
    assert h.at(5.0) is None            # too old to extrapolate


def test_bed_plane_found_and_rejected_on_segmented_cloud():
    rng = np.random.default_rng(1)
    bed = np.c_[rng.uniform(0, 1000, 5000), rng.uniform(-400, 400, 5000), rng.normal(3, 1, 5000)]
    pl = fit_bed_plane(bed, 6, 10, 200)
    assert pl is not None and pl[2] > 0.99 and -pl[3] / pl[2] == pytest.approx(3, abs=1)
    body = SimBody(head_x_mm=1700).point_cloud(x_range=(800, 1300), y_range=(-150, 150))
    only_back = body[body[:, 2] > 150]
    # the back of an already segmented body must not be taken for the bed
    assert fit_bed_plane(only_back, 6, 10, 200) is None


def test_full_body_landmarks(full_model):
    body, m = full_model
    assert m.head_at == "x_max"
    assert not m.partial
    assert m.landmark_order_ok()
    for name in ("neck", "shoulder", "hip", "knee"):
        assert abs(m.landmarks[name] - body.landmark_x(LANDMARK_RATIOS[name][0])) < 60, name
    assert abs(m.landmarks["waist"] - body.landmark_x(LANDMARK_RATIOS["waist"][0])) < 100


def test_head_detected_at_x_min():
    body = SimBody(head_x_mm=50.0, head_toward="x_min")
    m = build_body_model(body.point_cloud(x_range=(-100, 1900)))
    assert m.head_at == "x_min"
    assert m.left_sign == -1.0
    assert abs(m.landmarks["shoulder"] - body.landmark_x(0.19)) < 60


def test_scan_cut_at_head_side_uses_feet():
    body = SimBody(head_x_mm=1800.0, head_toward="x_max")
    m = build_body_model(sweep(body))          # LiDAR reaches only x <= 1650
    assert any("kepala terpotong" in w for w in m.warnings)
    assert m.landmark_method["head_top"] == "luar scan"
    for name in ("shoulder", "hip", "knee"):
        assert abs(m.landmarks[name] - body.landmark_x(LANDMARK_RATIOS[name][0])) < 60, name


def test_surface_point_and_outside(full_model):
    body, m = full_model
    x = body.landmark_x(0.3)
    p = m.surface_point(x, 40.0)
    assert p[2] == pytest.approx(float(body.surface_z(x, 40.0)), abs=5)
    assert m.surface_point(x, 420.0) is None              # bed, not body
    n = m.surface_normal(x, 0.0)
    assert n[2] > 0.8


def test_landmark_edit_and_flip(full_model):
    _, m0 = full_model
    m = BodyModel(**{k: getattr(m0, k) for k in m0.__dataclass_fields__ if not k.startswith("_")})
    m.landmarks = dict(m0.landmarks)
    m.landmark_method = dict(m0.landmark_method)
    m.set_landmark("waist", m.landmarks["waist"] + 20)
    assert m.landmark_method["waist"] == "manual"
    lo, hi = m.x_range
    before = m.landmarks["shoulder"]
    m.flip_head()
    assert m.head_at == "x_min"
    assert m.landmarks["shoulder"] == pytest.approx(lo + hi - before)


def test_no_body_raises():
    rng = np.random.default_rng(0)
    bed = np.c_[rng.uniform(0, 1000, 5000), rng.uniform(-400, 400, 5000), rng.normal(0, 1, 5000)]
    with pytest.raises(BodyModelError):
        build_body_model(bed)


def test_pcd_roundtrip(tmp_path):
    pts = np.random.default_rng(0).uniform(-500, 500, (100, 3))
    p = tmp_path / "a.pcd"
    write_pcd_mm(str(p), pts)
    assert np.allclose(read_pcd_mm(str(p)), pts, atol=0.01)


def test_panorama_mapping():
    cam = CameraModel.pinhole(64, 48, f=60.0)
    b = PanoramaBuilder(cam, (0.0, 0.0, 600.0), "+y", "+x", undistort=False)
    # frame whose pixel (u, v) encodes world position: red = column, green = row
    v, u = np.mgrid[0:48, 0:64]
    img = np.stack([u * 3, v * 5, np.zeros_like(u)], axis=-1).astype(np.uint8)
    for gx in (100.0, 150.0, 200.0):
        b.add_frame(img, (gx, 0.0))
    pano = b.build(surface_z_mm=0.0)
    assert pano.ppm == pytest.approx(0.1)
    # world point under the camera at gx=150 -> image centre
    r, c = pano.world_to_px(150.0, 0.0)
    px = pano.image[int(round(r)), int(round(c))]
    assert px[0] == pytest.approx(32 * 3, abs=3) and px[1] == pytest.approx(24 * 5, abs=5)


def test_session_roundtrip(tmp_path, full_model):
    body, m = full_model
    folder = new_session_dir(str(tmp_path))
    s = save_session(folder, m.body_points, m, None, {"source": "test"})
    s2 = load_session(folder)
    assert s2.model.landmarks == pytest.approx(m.landmarks)
    assert s2.model.head_at == m.head_at
    assert list_sessions(str(tmp_path)) == [folder]
    assert set(s2.model.landmarks) == set(LANDMARK_ORDER)


def test_partial_scan_is_flagged():
    body = SimBody(head_x_mm=1700.0)
    pts = body.point_cloud(x_range=(950, 1450), y_range=(-300, 300))
    m = build_body_model(pts, BodyParams(detect_bed=True))
    assert m.partial
    assert all(v == "partial" for v in m.landmark_method.values())
