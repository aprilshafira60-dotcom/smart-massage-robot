"""Place templates on a scanned body -> MassagePlan with world geometry."""

import time
from typing import List, Sequence, Tuple

from ..geometry import path_length
from ..motion.tasks import MassagePlan, MassageTask
from ..motion.techniques import POINT_TECHNIQUES, validate_params
from ..scan.body_model import BodyModel
from .body_coords import BodyFrame, mirror_spec
from .library import STEP_GEOMETRY, Template

SIDE_LABEL = {1: "kiri", -1: "kanan"}


def _side_of(spec: dict) -> int:
    v = spec.get("lateral_mm", spec.get("lateral_ratio", 0.0))
    if isinstance(v, (list, tuple)):
        v = v[-1]
    return 1 if float(v) >= 0 else -1


def generate_plan(templates: Sequence[Template], model: BodyModel, max_depth_mm: float = 20.0,
                  force_limit_n: float = 15.0, max_neighbor_mm: float = 30.0,
                  session: str = "", min_path_mm: float = 30.0) -> Tuple[MassagePlan, List[str]]:
    frame = BodyFrame(model, max_neighbor_mm)
    tasks: List[MassageTask] = []
    warnings: List[str] = []
    for tpl in templates:
        for i, st in enumerate(tpl.steps):
            tech = st["technique"]
            name = st.get("name") or f"{tpl.name} {i + 1}"
            params = validate_params(tech, {k: v for k, v in st.items() if k not in STEP_GEOMETRY},
                                     max_depth_mm, force_limit_n, name, tpl.defaults)
            mirror = bool(st.get("mirror", False))
            if tech in POINT_TECHNIQUES:
                pts = []
                for k, spec in enumerate(st["points"]):
                    variants = [spec, mirror_spec(spec)] if mirror else [spec]
                    for v in variants:
                        label = spec.get("label", f"p{k + 1}")
                        if mirror or v.get("lateral_mm", v.get("lateral_ratio", 0)) != 0:
                            label = f"{label} {SIDE_LABEL[_side_of(v)]}"
                        p = frame.point(v)
                        if p is None:
                            warnings.append(f"{name}: titik {label} di luar tubuh/scan, dilewati")
                            continue
                        pts.append((label, p))
                if not pts:
                    warnings.append(f"{name}: semua titik di luar tubuh, langkah dihapus")
                    continue
                tasks.append(MassageTask(name, tech, params, points=pts, template=tpl.key))
            else:
                variants = [st["path"], mirror_spec(st["path"])] if mirror else [st["path"]]
                for v in variants:
                    side = f" ({SIDE_LABEL[_side_of(v)]})" if mirror else ""
                    path, dropped = frame.path(v)
                    if len(path) < 2 or path_length(path) < min_path_mm:
                        warnings.append(f"{name}{side}: jalur di luar tubuh/scan, dihapus")
                        continue
                    if dropped:
                        warnings.append(f"{name}{side}: {dropped} sampel jalur di luar tubuh dipotong")
                    tasks.append(MassageTask(name + side, tech, dict(params), path=path,
                                             template=tpl.key))
    plan = MassagePlan(tasks, session=session, created=time.strftime("%Y-%m-%d %H:%M:%S"),
                       templates=[t.key for t in templates], body_max_z=model.max_z())
    plan.reindex()
    return plan, warnings

