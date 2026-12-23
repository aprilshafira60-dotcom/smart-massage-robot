"""Massage templates (config/templates/*.yaml).

    name: Relaksasi Punggung
    description: ...
    region: punggung
    defaults:                       # optional, applied to every step
      depth_mm: 6
    steps:
      - name: urut paravertebral
        technique: sweeping         # pressing | kneading | sweeping | kneading_path
        path: {segment: [shoulder, hip], from: 0.05, to: 0.95, lateral_mm: 45}
        mirror: true                # also on the other side of the spine
        passes: 3                   # technique parameters (see core/motion/techniques.py)
      - technique: pressing
        points:
          - {segment: [shoulder, hip], s: 0.3, lateral_mm: 45, label: BL18}
        mirror: true

Body coordinates are explained in body_coords.py. Unknown keys are rejected.
"""

import glob
import os
from dataclasses import dataclass, field
from typing import Any, Dict, List

import yaml

from ..motion.techniques import PATH_TECHNIQUES, POINT_TECHNIQUES, PlanError, validate_params
from .body_coords import BodyCoordError, check_path_spec, check_point_spec

TOP_KEYS = {"name", "description", "region", "defaults", "steps"}
STEP_GEOMETRY = {"technique", "name", "points", "path", "mirror"}


@dataclass
class Template:
    name: str
    path: str
    description: str = ""
    region: str = ""
    defaults: Dict[str, Any] = field(default_factory=dict)
    steps: List[Dict[str, Any]] = field(default_factory=list)

    @property
    def key(self) -> str:
        return os.path.splitext(os.path.basename(self.path))[0]


def parse_template(data: Dict, source: str, max_depth_mm: float = 20.0,
                   force_limit_n: float = 15.0) -> Template:
    if not isinstance(data, dict):
        raise PlanError(f"{source}: template harus mapping")
    unknown = set(data) - TOP_KEYS
    if unknown:
        raise PlanError(f"{source}: kunci tidak dikenal {sorted(unknown)}")
    if not data.get("name"):
        raise PlanError(f"{source}: 'name' wajib diisi")
    steps = data.get("steps") or []
    if not steps:
        raise PlanError(f"{source}: template tidak punya langkah")
    defaults = data.get("defaults") or {}
    for i, st in enumerate(steps):
        where = f"{os.path.basename(source)} langkah {i + 1}"
        if not isinstance(st, dict) or "technique" not in st:
            raise PlanError(f"{where}: butuh 'technique'")
        tech = st["technique"]
        params = {k: v for k, v in st.items() if k not in STEP_GEOMETRY}
        validate_params(tech, params, max_depth_mm, force_limit_n, where, defaults)
        try:
            if tech in POINT_TECHNIQUES:
                pts = st.get("points")
                if not isinstance(pts, list) or not pts or "path" in st:
                    raise PlanError(f"{where}: teknik {tech} butuh daftar 'points'")
                for k, p in enumerate(pts):
                    check_point_spec(p, f"{where} titik {k + 1}")
            elif tech in PATH_TECHNIQUES:
                if "path" not in st or "points" in st:
                    raise PlanError(f"{where}: teknik {tech} butuh 'path'")
                check_path_spec(st["path"], where)
        except BodyCoordError as e:
            raise PlanError(str(e))
        if not isinstance(st.get("mirror", False), bool):
            raise PlanError(f"{where}: mirror harus true/false")
    return Template(name=str(data["name"]), path=source, description=str(data.get("description", "")),
                    region=str(data.get("region", "")), defaults=dict(defaults), steps=list(steps))


def load_template(path: str, max_depth_mm: float = 20.0, force_limit_n: float = 15.0) -> Template:
    with open(os.path.expanduser(path)) as f:
        data = yaml.safe_load(f)
    return parse_template(data, path, max_depth_mm, force_limit_n)


def list_templates(folder: str, max_depth_mm: float = 20.0, force_limit_n: float = 15.0):
    """(templates, errors) — a broken file is reported, not fatal."""
    out, errors = [], []
    for path in sorted(glob.glob(os.path.join(os.path.expanduser(folder), "*.yaml"))):
        try:
            out.append(load_template(path, max_depth_mm, force_limit_n))
        except (PlanError, yaml.YAMLError, OSError) as e:
            errors.append(f"{os.path.basename(path)}: {e}")
    return out, errors
