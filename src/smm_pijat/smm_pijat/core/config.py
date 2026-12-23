"""Load config/hardware.yaml (and friends) without ROS.

The file is the single place for ports, gantry limits, sensor mounts, arm mount
and safety limits. Nodes and the GUI read the same file, so a value changed
there is picked up everywhere.
"""

import copy
import os
from typing import Any, Dict, Optional

import yaml

from .frames import ArmMount, GantryLimits, Workspace

PACKAGE = "smm_pijat"


def config_dir() -> str:
    """Installed share/smm_pijat/config, or the source tree when not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory(PACKAGE), "config")
    except Exception:  # noqa: BLE001 - not installed / no ROS environment
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.normpath(os.path.join(here, "..", "..", "config"))


def default_config_file() -> str:
    return os.path.join(config_dir(), "hardware.yaml")


def templates_dir() -> str:
    return os.path.join(config_dir(), "templates")


class ConfigError(ValueError):
    pass


_REQUIRED = {
    "gantry": ["limits_mm", "travel_speed_mm_s", "topics"],
    "arm": ["port", "baud", "mount_xyz_mm", "mount_rpy_deg", "workspace_x_mm",
            "workspace_y_mm", "workspace_z_mm", "work_center_xy_mm"],
    "lidar": ["topic", "mount_xyz_mm", "mount_rpy_deg"],
    "camera": ["topic", "mount_xyz_mm", "u_axis", "v_axis"],
    "scan": ["start_mm", "end_mm", "speed_mm_s", "capture_spacing_mm"],
    "body": ["head_at", "grid_mm", "min_height_mm"],
    "safety": ["dry_run", "max_depth_mm", "force_limit_n"],
}


class Config:
    """Nested dict access: cfg["arm"]["port"] or cfg.get("arm.port")."""

    def __init__(self, data: Dict[str, Any], path: str = ""):
        self.data = data
        self.path = path
        self.base_dir = os.path.dirname(os.path.abspath(path)) if path else config_dir()
        self._validate()

    def _validate(self) -> None:
        for section, keys in _REQUIRED.items():
            if section not in self.data or not isinstance(self.data[section], dict):
                raise ConfigError(f"{self.path}: bagian '{section}' tidak ada")
            missing = [k for k in keys if k not in self.data[section]]
            if missing:
                raise ConfigError(f"{self.path}: {section} kurang {missing}")
        lim = self.data["gantry"]["limits_mm"]
        if len(lim) != 4 or lim[0] >= lim[1] or lim[2] >= lim[3]:
            raise ConfigError("gantry.limits_mm harus [x_min, x_max, y_min, y_max]")
        if self.data["body"]["head_at"] not in ("auto", "x_min", "x_max"):
            raise ConfigError("body.head_at harus auto | x_min | x_max")
        if float(self.data["scan"]["speed_mm_s"]) > 60.0:
            raise ConfigError("scan.speed_mm_s di atas 60 mm/s membuat irisan LiDAR terlalu jarang")

    def __getitem__(self, key: str) -> Any:
        return self.data[key]

    def get(self, dotted: str, default: Any = None) -> Any:
        node: Any = self.data
        for part in dotted.split("."):
            if not isinstance(node, dict) or part not in node:
                return default
            node = node[part]
        return node

    def resolve(self, path: Optional[str]) -> Optional[str]:
        """Expand ~ and make paths relative to the config file's folder."""
        if not path:
            return path
        p = os.path.expanduser(str(path))
        return p if os.path.isabs(p) else os.path.normpath(os.path.join(self.base_dir, p))

    @property
    def data_dir(self) -> str:
        return os.path.expanduser(self.data.get("data_dir", "~/smm_data"))

    def with_overrides(self, overrides: Dict[str, Any]) -> "Config":
        """Copy with dotted-key overrides, e.g. {"safety.dry_run": False}."""
        data = copy.deepcopy(self.data)
        for dotted, value in overrides.items():
            node = data
            parts = dotted.split(".")
            for part in parts[:-1]:
                node = node.setdefault(part, {})
            node[parts[-1]] = value
        return Config(data, self.path)

    # ---------------------------------------------------------------- builders
    def gantry_limits(self) -> GantryLimits:
        return GantryLimits(*[float(v) for v in self.data["gantry"]["limits_mm"]])

    def arm_mount(self) -> ArmMount:
        a = self.data["arm"]
        return ArmMount(a["mount_xyz_mm"], a["mount_rpy_deg"],
                        a.get("follows_gantry_x", True), a.get("follows_gantry_y", True),
                        a.get("gantry_x_sign", 1.0), a.get("gantry_y_sign", 1.0))

    def workspace(self) -> Workspace:
        a = self.data["arm"]
        return Workspace(tuple(a["workspace_x_mm"]), tuple(a["workspace_y_mm"]),
                         tuple(a["workspace_z_mm"]))


def load_config(path: Optional[str] = None) -> Config:
    path = os.path.expanduser(path or default_config_file())
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    return Config(data, path)
