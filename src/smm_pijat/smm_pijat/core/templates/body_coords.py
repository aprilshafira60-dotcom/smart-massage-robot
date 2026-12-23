"""Body coordinates for templates -> world points on the scanned body.

A template never contains millimetre positions on the bed. It says where on
the body, relative to the landmarks of the prone body model:

    point:  {segment: [shoulder, hip], s: 0.3, lateral_mm: 45}
            {at: shoulder, along_mm: 20, lateral_ratio: 0.6}
    path:   {segment: [shoulder, hip], from: 0.05, to: 0.95, lateral_mm: 45, step_mm: 10}
            {segment: [shoulder, waist], from: 0.2, to: 0.2, lateral_mm: [40, 140]}   (across)
            {points: [<point>, <point>, ...]}                                      (polyline)

  segment/s     position between two landmarks (0 = first, 1 = second)
  at/along_mm   a landmark, plus mm toward the feet (negative = toward the head)
  lateral_mm    distance from the spine line, + = patient's LEFT, - = RIGHT
  lateral_ratio the same as a fraction of the local torso half width
  [a, b]        lateral value that changes linearly along a path

Every point is projected on the scanned surface (z from the height map); a
point with no scan data nearby is outside the body and is dropped.
"""

from typing import Dict, List, Optional, Sequence, Tuple, Union

import numpy as np

from ..geometry import resample_path
from ..scan.body_model import LANDMARK_ORDER, BodyModel

POINT_KEYS = {"at", "segment", "s", "along_mm", "lateral_mm", "lateral_ratio", "label"}
PATH_KEYS = {"segment", "from", "to", "along_mm", "lateral_mm", "lateral_ratio", "step_mm", "points"}


class BodyCoordError(ValueError):
    pass


Lateral = Union[float, Sequence[float], None]


def _check_landmark(name: str) -> str:
    if name not in LANDMARK_ORDER:
        raise BodyCoordError(f"landmark {name!r} tidak dikenal (pakai {', '.join(LANDMARK_ORDER)})")
    return name


def check_point_spec(spec: Dict, where: str = "") -> None:
    if not isinstance(spec, dict):
        raise BodyCoordError(f"{where}: titik harus mapping, didapat {spec!r}")
    unknown = set(spec) - POINT_KEYS
    if unknown:
        raise BodyCoordError(f"{where}: kunci titik tidak dikenal {sorted(unknown)}")
    if ("at" in spec) == ("segment" in spec):
        raise BodyCoordError(f"{where}: titik butuh 'at' ATAU 'segment' + 's'")
    if "segment" in spec:
        seg = spec["segment"]
        if not (isinstance(seg, (list, tuple)) and len(seg) == 2):
            raise BodyCoordError(f"{where}: segment harus [landmark_a, landmark_b]")
        for n in seg:
            _check_landmark(n)
        if "s" not in spec:
            raise BodyCoordError(f"{where}: segment butuh 's' (0..1)")
    else:
        _check_landmark(spec["at"])
    if "lateral_mm" in spec and "lateral_ratio" in spec:
        raise BodyCoordError(f"{where}: pakai lateral_mm ATAU lateral_ratio")


def check_path_spec(spec: Dict, where: str = "") -> None:
    if not isinstance(spec, dict):
        raise BodyCoordError(f"{where}: jalur harus mapping")
    unknown = set(spec) - PATH_KEYS
    if unknown:
        raise BodyCoordError(f"{where}: kunci jalur tidak dikenal {sorted(unknown)}")
    if "points" in spec:
        if "segment" in spec:
            raise BodyCoordError(f"{where}: jalur pakai 'points' ATAU 'segment'")
        pts = spec["points"]
        if not isinstance(pts, list) or len(pts) < 2:
            raise BodyCoordError(f"{where}: 'points' butuh minimal 2 titik")
        for i, p in enumerate(pts):
            check_point_spec(p, f"{where} titik {i + 1}")
        return
    seg = spec.get("segment")
    if not (isinstance(seg, (list, tuple)) and len(seg) == 2):
        raise BodyCoordError(f"{where}: jalur butuh segment [a, b] dan from/to")
    for n in seg:
        _check_landmark(n)
    if "lateral_mm" in spec and "lateral_ratio" in spec:
        raise BodyCoordError(f"{where}: pakai lateral_mm ATAU lateral_ratio")


def mirror_spec(spec: Dict) -> Dict:
    """Same spec on the other side of the spine."""
    out = dict(spec)
    for k in ("lateral_mm", "lateral_ratio"):
        if k in out:
            v = out[k]
            out[k] = [-a for a in v] if isinstance(v, (list, tuple)) else -v
    if "points" in out:
        out["points"] = [mirror_spec(p) for p in out["points"]]
    return out


def _lerp(v: Lateral, t: float) -> float:
    if v is None:
        return 0.0
    if isinstance(v, (list, tuple)):
        return float(v[0]) + (float(v[1]) - float(v[0])) * t
    return float(v)


class BodyFrame:
    def __init__(self, model: BodyModel, max_neighbor_mm: float = 30.0):
        self.model = model
        self.max_neighbor_mm = max_neighbor_mm

    def lm(self, name: str) -> float:
        return self.model.landmarks[_check_landmark(name)]

    def x_of(self, spec: Dict) -> float:
        along = float(spec.get("along_mm", 0.0)) * self.model.head_dir
        if "at" in spec:
            return self.lm(spec["at"]) + along
        a, b = spec["segment"]
        s = float(spec["s"])
        return self.lm(a) + s * (self.lm(b) - self.lm(a)) + along

    def xy_at(self, x: float, lateral_mm: float = 0.0, lateral_ratio: float = 0.0
              ) -> Optional[Tuple[float, float]]:
        spine = self.model.spine_y_at(x)
        if spine is None:
            return None
        off = lateral_mm
        if lateral_ratio:
            hw = self.model.half_width_at(x)
            if hw is None:
                return None
            off = lateral_ratio * hw
        return x, spine + self.model.left_sign * off

    def surface(self, x: float, y: float) -> Optional[np.ndarray]:
        return self.model.surface_point(x, y, self.max_neighbor_mm)

    def point(self, spec: Dict, t: float = 0.0) -> Optional[np.ndarray]:
        x = self.x_of(spec)
        xy = self.xy_at(x, _lerp(spec.get("lateral_mm"), t), _lerp(spec.get("lateral_ratio"), t))
        return None if xy is None else self.surface(*xy)

    def path(self, spec: Dict) -> Tuple[np.ndarray, int]:
        """(N, 3) surface polyline and the number of samples that fell outside the body.

        Only the longest run of consecutive on-body samples is kept, so a path
        never jumps across a gap (e.g. between the legs)."""
        step = float(spec.get("step_mm", 10.0))
        if "points" in spec:
            n = len(spec["points"])
            anchors = []
            for i, p in enumerate(spec["points"]):
                x = self.x_of(p)
                xy = self.xy_at(x, float(p.get("lateral_mm", 0.0)), float(p.get("lateral_ratio", 0.0)))
                if xy is not None:
                    anchors.append([xy[0], xy[1]])
            if len(anchors) < 2:
                return np.zeros((0, 3)), n
            xy = resample_path(np.array(anchors), step)
            samples = [self.surface(x, y) for x, y in xy]
        else:
            a, b = spec["segment"]
            s0, s1 = float(spec.get("from", 0.0)), float(spec.get("to", 1.0))
            xa = self.lm(a) + s0 * (self.lm(b) - self.lm(a))
            xb = self.lm(a) + s1 * (self.lm(b) - self.lm(a))
            along = float(spec.get("along_mm", 0.0)) * self.model.head_dir
            # sample densely, then resample by arc length (lateral may change along the path)
            n = max(2, int(np.ceil(max(abs(xb - xa), 1.0) / 2.0)) + 1)
            lat_mm, lat_r = spec.get("lateral_mm"), spec.get("lateral_ratio")
            lat = lat_mm if lat_mm is not None else lat_r
            if abs(xb - xa) < 1.0 and isinstance(lat, (list, tuple)):
                n = 60  # a stroke across the body at one X
            pts2 = [self.xy_at(xa + t * (xb - xa) + along, _lerp(lat_mm, t), _lerp(lat_r, t))
                    for t in np.linspace(0.0, 1.0, n)]
            pts2 = [p for p in pts2 if p is not None]
            if len(pts2) < 2:
                return np.zeros((0, 3)), n
            xy = resample_path(np.array(pts2, float), step)
            samples = [self.surface(x, y) for x, y in xy]
        runs: List[List[np.ndarray]] = [[]]
        for p in samples:
            if p is None:
                runs.append([])
            else:
                runs[-1].append(p)
        best = max(runs, key=len)
        dropped = len(samples) - len(best)
        return (np.array(best) if best else np.zeros((0, 3))), dropped
