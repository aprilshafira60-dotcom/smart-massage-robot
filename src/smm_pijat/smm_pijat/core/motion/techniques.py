"""Massage techniques and their parameters (validation adapted from massage_arm/plan.py).

Unknown keys are rejected so a typo cannot silently fall back to a default.
"""

from typing import Any, Dict, Optional

COMMON = {
    "depth_mm": 6.0,              # how far below the scanned surface to press
    "approach_height_mm": 30.0,   # hover height above the surface before contact
    "travel_speed_mm_s": 40.0,    # arm speed in free space
    "contact_speed_mm_s": 8.0,    # arm speed while touching / pressing
    "force_target_n": None,       # stop pressing deeper once this force is reached
    "gantry_speed_mm_s": 30.0,    # gantry speed for repositioning
    "press_step_mm": 2.0,         # pressing descends in steps; force/abort checked between
}

TECHNIQUES = {
    "pressing": {                 # tekan: hover -> press -> hold -> release, N cycles
        "cycles": 3, "hold_s": 2.0, "release_height_mm": 5.0,
    },
    "kneading": {                 # remas melingkar di satu titik
        "radius_mm": 15.0, "circles": 3, "segments_per_circle": 12, "depth_wave_mm": 0.0,
    },
    "sweeping": {                 # urut sepanjang jalur
        "passes": 1, "spacing_mm": 10.0, "mode": "auto", "sweep_gantry_speed_mm_s": 10.0,
    },
    "kneading_path": {            # lingkaran kecil sambil berjalan sepanjang jalur
        "radius_mm": 12.0, "segments_per_circle": 10, "circle_spacing_mm": 20.0,
        "depth_wave_mm": 0.0, "passes": 1, "mode": "auto", "sweep_gantry_speed_mm_s": 4.0,
    },
}

POINT_TECHNIQUES = ("pressing", "kneading")
PATH_TECHNIQUES = ("sweeping", "kneading_path")
MODES = ("auto", "arm_only", "simultaneous")

TECHNIQUE_LABELS = {
    "pressing": "tekan (pressing)",
    "kneading": "remas melingkar (kneading)",
    "sweeping": "urut (sweeping)",
    "kneading_path": "remas sepanjang jalur",
}


class PlanError(ValueError):
    pass


def allowed_keys(technique: str) -> Dict[str, Any]:
    if technique not in TECHNIQUES:
        raise PlanError(f"teknik tidak dikenal {technique!r} (pakai {', '.join(TECHNIQUES)})")
    out = dict(COMMON)
    out.update(TECHNIQUES[technique])
    return out


def _positive(params: Dict[str, Any], key: str, where: str, allow_zero: bool = False) -> None:
    v = params.get(key)
    if v is None:
        return
    if isinstance(v, bool) or not isinstance(v, (int, float)) or v < 0 or (v == 0 and not allow_zero):
        raise PlanError(f"{where}: {key} harus {'>= 0' if allow_zero else '> 0'} (didapat {v!r})")


def validate_params(technique: str, raw: Dict[str, Any], max_depth_mm: float,
                    force_limit_n: float, where: str = "",
                    defaults: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """Merge defaults + raw over the technique's defaults and check safety limits."""
    allowed = allowed_keys(technique)
    merged: Dict[str, Any] = {}
    for src, strict in ((defaults or {}, False), (raw, True)):
        for k, v in src.items():
            if k not in allowed:
                if strict:
                    raise PlanError(f"{where} ({technique}): kunci tidak dikenal {k!r}")
                continue          # defaults may hold keys meant for other techniques
            merged[k] = v
    params = {k: merged.get(k, v) for k, v in allowed.items()}

    depth = params["depth_mm"]
    if isinstance(depth, bool) or not isinstance(depth, (int, float)) or depth < 0:
        raise PlanError(f"{where}: depth_mm harus >= 0")
    if depth > max_depth_mm:
        raise PlanError(f"{where}: depth_mm {depth} melebihi batas keamanan max_depth_mm={max_depth_mm}")
    wave = params.get("depth_wave_mm") or 0.0
    if depth + wave > max_depth_mm:
        raise PlanError(f"{where}: depth_mm + depth_wave_mm melebihi max_depth_mm")
    ft = params["force_target_n"]
    if ft is not None and (ft <= 0 or ft >= force_limit_n):
        raise PlanError(f"{where}: force_target_n harus di antara 0 dan batas gaya ({force_limit_n} N)")
    for key in ("approach_height_mm", "travel_speed_mm_s", "contact_speed_mm_s",
                "gantry_speed_mm_s", "radius_mm", "spacing_mm", "circle_spacing_mm",
                "press_step_mm", "sweep_gantry_speed_mm_s", "segments_per_circle",
                "circles", "cycles", "passes"):
        _positive(params, key, where)
    for key in ("hold_s", "release_height_mm", "depth_wave_mm"):
        _positive(params, key, where, allow_zero=True)
    if params["approach_height_mm"] < 10:
        raise PlanError(f"{where}: approach_height_mm minimal 10 mm")
    if params["contact_speed_mm_s"] > 30:
        raise PlanError(f"{where}: contact_speed_mm_s di atas 30 mm/s tidak diizinkan")
    if params["press_step_mm"] > 5:
        raise PlanError(f"{where}: press_step_mm maksimal 5 mm")
    if params.get("segments_per_circle", 8) < 6:
        raise PlanError(f"{where}: segments_per_circle minimal 6")
    if "mode" in params and params["mode"] not in MODES:
        raise PlanError(f"{where}: mode harus salah satu dari {MODES}")
    if "sweep_gantry_speed_mm_s" in params and params["sweep_gantry_speed_mm_s"] > 30:
        raise PlanError(f"{where}: sweep_gantry_speed_mm_s di atas 30 mm/s terlalu cepat untuk kontak")
    return params
