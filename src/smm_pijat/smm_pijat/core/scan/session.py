"""Scan sessions on disk: the reference data for planning massage moves.

    <data_dir>/sesi/<YYYYmmdd_HHMMSS>/
        session.json      scan parameters, counts, notes
        cloud.pcd         assembled LiDAR cloud (base_link, metres; opens in RViz/CloudCompare)
        body.json         body model: landmarks, head direction, bed plane
        body_model.npz    height map, mask, spine line, body points
        panorama.png      camera panorama (rows = X); panorama.json = pixel <-> world mapping
        heightmap.png     shaded height map (always available, also without camera)
        plans/            massage plans made from this scan (plan_*.json)
"""

import json
import os
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np
from PIL import Image

from .body_model import BodyModel, BodyParams, build_body_model
from .panorama import Panorama, heightmap_image
from .pcd import read_pcd_mm, write_pcd_mm

SESSIONS = "sesi"


def sessions_root(data_dir: str) -> str:
    return os.path.join(os.path.expanduser(data_dir), SESSIONS)


def new_session_dir(data_dir: str) -> str:
    stamp = time.strftime("%Y%m%d_%H%M%S")
    path = os.path.join(sessions_root(data_dir), stamp)
    n = 1
    while os.path.exists(path):
        path = os.path.join(sessions_root(data_dir), f"{stamp}_{n}")
        n += 1
    os.makedirs(os.path.join(path, "plans"))
    return path


@dataclass
class ScanSession:
    folder: str
    meta: Dict
    model: BodyModel
    panorama: Optional[Panorama] = None
    plans: List[str] = field(default_factory=list)

    @property
    def name(self) -> str:
        return os.path.basename(self.folder.rstrip("/"))

    @property
    def cloud_path(self) -> str:
        return os.path.join(self.folder, "cloud.pcd")

    def heightmap_rgb(self) -> np.ndarray:
        return heightmap_image(self.model.height, self.model.mask)

    def save_model(self) -> None:
        """Write the body model again (after the operator moved landmarks)."""
        self.model.save(self.folder)

    def plans_dir(self) -> str:
        d = os.path.join(self.folder, "plans")
        os.makedirs(d, exist_ok=True)
        return d


def save_session(folder: str, cloud_mm: np.ndarray, model: BodyModel,
                 panorama: Optional[Panorama], meta: Dict) -> ScanSession:
    os.makedirs(folder, exist_ok=True)
    write_pcd_mm(os.path.join(folder, "cloud.pcd"), cloud_mm)
    model.save(folder)
    Image.fromarray(heightmap_image(model.height, model.mask)).save(
        os.path.join(folder, "heightmap.png"))
    if panorama is not None:
        Image.fromarray(panorama.image).save(os.path.join(folder, "panorama.png"))
        with open(os.path.join(folder, "panorama.json"), "w") as f:
            json.dump(panorama.meta(), f, indent=2)
    full = dict(meta)
    full.setdefault("created", time.strftime("%Y-%m-%d %H:%M:%S"))
    full["n_points"] = int(len(cloud_mm))
    full["has_panorama"] = panorama is not None
    with open(os.path.join(folder, "session.json"), "w") as f:
        json.dump(full, f, indent=2)
    return load_session(folder)


def load_session(folder: str) -> ScanSession:
    folder = os.path.expanduser(folder)
    with open(os.path.join(folder, "session.json")) as f:
        meta = json.load(f)
    model = BodyModel.load(folder)
    pano = None
    pj, pp = os.path.join(folder, "panorama.json"), os.path.join(folder, "panorama.png")
    if os.path.exists(pj) and os.path.exists(pp):
        with open(pj) as f:
            m = json.load(f)
        pano = Panorama(np.array(Image.open(pp).convert("RGB")), m["x0"], m["y0"], m["ppm"],
                        m.get("distance_mm", 0.0))
    plans_dir = os.path.join(folder, "plans")
    plans = sorted(os.path.join(plans_dir, p) for p in os.listdir(plans_dir)
                   if p.endswith(".json")) if os.path.isdir(plans_dir) else []
    return ScanSession(folder, meta, model, pano, plans)


def list_sessions(data_dir: str) -> List[str]:
    root = sessions_root(data_dir)
    if not os.path.isdir(root):
        return []
    out = [os.path.join(root, d) for d in os.listdir(root)
           if os.path.exists(os.path.join(root, d, "session.json"))]
    return sorted(out, reverse=True)


def import_cloud(pcd_path: str, data_dir: str, body_params: Optional[BodyParams] = None,
                 panorama_png: Optional[str] = None, manifest: Optional[str] = None,
                 camera_y_mm: float = 35.0) -> ScanSession:
    """Make a session from an old scan (lidar_camera_fusion: scan_*.pcd / body_*.pcd,
    stitched_*.png + scan_session_*/manifest.json)."""
    pts = read_pcd_mm(pcd_path)
    model = build_body_model(pts, body_params)
    pano = None
    if panorama_png and manifest:
        with open(manifest) as f:
            man = json.load(f)
        img = np.array(Image.open(panorama_png).convert("RGB"))
        ppm = float(man["resolved_pixels_per_mm"])
        x_min = min(fr["x_mm"] for fr in man["frames"])
        frame_h = 480.0
        # old canvas: row of frame centre = (x_mm - x_min) * ppm + H/2 ; width = camera width
        x0 = x_min - frame_h / 2 / ppm
        y0 = camera_y_mm - img.shape[1] / 2 / ppm
        pano = Panorama(img, x0, y0, ppm, float(man.get("lidar_distance_mm", 0.0)))
    folder = new_session_dir(data_dir)
    meta = {"source": "import", "imported_from": os.path.abspath(pcd_path),
            "note": "diimpor dari scan lama; skala/arah panorama perlu dicek"}
    return save_session(folder, pts, model, pano, meta)
