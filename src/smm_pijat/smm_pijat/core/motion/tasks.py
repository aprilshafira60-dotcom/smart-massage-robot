"""A massage plan = ordered tasks with concrete world geometry (mm, base_link).

Tasks come from templates (core/templates/generator.py) placed on one scan,
and can be shifted by the operator before they are saved as plan_*.json and
executed. Executing a saved plan never re-reads the template.
"""

import json
import os
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from .techniques import PATH_TECHNIQUES, POINT_TECHNIQUES, PlanError, validate_params


@dataclass
class MassageTask:
    name: str
    technique: str
    params: Dict[str, Any]
    points: List[Tuple[str, np.ndarray]] = field(default_factory=list)   # pressing / kneading
    path: Optional[np.ndarray] = None                                    # sweeping / kneading_path
    template: str = ""
    index: int = 0
    enabled: bool = True
    offset_mm: Tuple[float, float] = (0.0, 0.0)    # operator shift already applied to geometry

    def __getattr__(self, item):
        params = self.__dict__.get("params", {})
        if item in params:
            return params[item]
        raise AttributeError(item)

    @property
    def title(self) -> str:
        return self.name or f"langkah {self.index + 1} ({self.technique})"

    @property
    def is_path(self) -> bool:
        return self.technique in PATH_TECHNIQUES

    def geometry(self) -> np.ndarray:
        if self.is_path:
            return np.asarray(self.path, float)
        return np.array([p for _, p in self.points], float).reshape(-1, 3)

    def shifted(self, dx: float, dy: float, z_fn=None) -> "MassageTask":
        """Copy moved by (dx, dy) mm; z_fn(x, y) -> surface z re-projects onto the body."""
        def move(p):
            q = np.array([p[0] + dx, p[1] + dy, p[2]], float)
            if z_fn is not None:
                z = z_fn(q[0], q[1])
                if z is None:
                    raise PlanError(f"{self.title}: titik ({q[0]:.0f}, {q[1]:.0f}) di luar tubuh")
                q[2] = z
            return q
        t = MassageTask(self.name, self.technique, dict(self.params),
                        [(lbl, move(p)) for lbl, p in self.points],
                        None if self.path is None else np.array([move(p) for p in self.path]),
                        self.template, self.index, self.enabled,
                        (self.offset_mm[0] + dx, self.offset_mm[1] + dy))
        return t

    def to_dict(self) -> Dict:
        d = {"name": self.name, "technique": self.technique, "params": self.params,
             "template": self.template, "enabled": self.enabled,
             "offset_mm": list(self.offset_mm)}
        if self.is_path:
            d["path"] = np.round(np.asarray(self.path, float), 2).tolist()
        else:
            d["points"] = [{"label": lbl, "xyz": np.round(p, 2).tolist()} for lbl, p in self.points]
        return d

    @classmethod
    def from_dict(cls, d: Dict, index: int = 0) -> "MassageTask":
        tech = d["technique"]
        points = [(p["label"], np.array(p["xyz"], float)) for p in d.get("points", [])]
        path = np.array(d["path"], float) if d.get("path") is not None else None
        return cls(d.get("name", ""), tech, dict(d.get("params", {})), points, path,
                   d.get("template", ""), index, d.get("enabled", True),
                   tuple(d.get("offset_mm", (0.0, 0.0))))


@dataclass
class MassagePlan:
    tasks: List[MassageTask]
    session: str = ""                 # scan session folder the geometry belongs to
    created: str = ""
    templates: List[str] = field(default_factory=list)
    source: str = ""
    # highest scanned point of the body (mm, base_link). The arm travels over the whole
    # body between steps, so transit height must clear this, not only the plan's points.
    body_max_z: Optional[float] = None

    @property
    def active(self) -> List[MassageTask]:
        return [t for t in self.tasks if t.enabled]

    def max_z(self) -> float:
        zs = [t.geometry()[:, 2].max() for t in self.active if len(t.geometry())]
        return float(max(zs)) if zs else 0.0

    def validate(self, max_depth_mm: float, force_limit_n: float) -> None:
        if not self.active:
            raise PlanError("rencana tidak punya langkah aktif")
        for i, t in enumerate(self.active):
            where = f"langkah {i + 1} ({t.title})"
            t.params = validate_params(t.technique, t.params, max_depth_mm, force_limit_n, where)
            g = t.geometry()
            if t.technique in POINT_TECHNIQUES and len(t.points) == 0:
                raise PlanError(f"{where}: tidak ada titik")
            if t.is_path and (t.path is None or len(t.path) < 2):
                raise PlanError(f"{where}: jalur butuh minimal 2 titik")
            if not np.all(np.isfinite(g)):
                raise PlanError(f"{where}: koordinat tidak valid")
            if g[:, 2].max() > 1000.0:
                raise PlanError(f"{where}: Z {g[:, 2].max():.0f} mm terlalu tinggi (cek satuan)")

    def to_dict(self) -> Dict:
        return {"version": 1, "units": "mm", "frame": "base_link", "session": self.session,
                "created": self.created or time.strftime("%Y-%m-%d %H:%M:%S"),
                "templates": self.templates, "body_max_z": self.body_max_z,
                "tasks": [t.to_dict() for t in self.tasks]}

    def save(self, path: str) -> str:
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, "w") as f:
            json.dump(self.to_dict(), f, indent=1)
        self.source = path
        return path

    @classmethod
    def load(cls, path: str) -> "MassagePlan":
        with open(os.path.expanduser(path)) as f:
            d = json.load(f)
        if d.get("units", "mm") != "mm":
            raise PlanError(f"{path}: satuan harus mm")
        tasks = [MassageTask.from_dict(t, i) for i, t in enumerate(d.get("tasks", []))]
        bz = d.get("body_max_z")
        return cls(tasks, d.get("session", ""), d.get("created", ""), d.get("templates", []), path,
                   None if bz is None else float(bz))

    def reindex(self) -> None:
        for i, t in enumerate(self.tasks):
            t.index = i
