"""Live arm view for the execution tab (forward kinematics of the reported joints).

Two world-aligned views, both in mm:
  * top view (X along the body, Y across): gantry carriage, arm, tool trace, plan
  * cross section (Y across the body, Z up): arm over the scanned body profile at
    the tool's X, so the clearance between tool and skin is visible
Joint angles are listed with their HMI limits; within 5 deg of a limit turns red.
"""

from collections import deque
from typing import Optional, Sequence

import numpy as np
import pyqtgraph as pg
from PyQt5.QtWidgets import QGridLayout, QLabel, QWidget

from ..core.frames import ArmMount
from ..core.kinematics import AR4Kinematics
from ..core.motion.tasks import MassagePlan
from ..core.scan.body_model import BodyModel, plane_z
from .body_view import TECH_COLORS


class ArmView(QWidget):
    def __init__(self, kin: Optional[AR4Kinematics], mount: ArmMount, parent=None):
        super().__init__(parent)
        self.kin = kin
        self.mount = mount
        self.model: Optional[BodyModel] = None
        self._trace = deque(maxlen=3000)
        lay = QGridLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        self.top = pg.PlotWidget(title="Tampak atas")
        self.side = pg.PlotWidget(title="Penampang melintang tubuh di posisi tool")
        for p, (bx, by) in ((self.top, ("X sepanjang tubuh (mm)", "Y (mm)")),
                            (self.side, ("Y melintang (mm)", "Z tinggi (mm)"))):
            p.setAspectLocked(True)
            p.showGrid(x=True, y=True, alpha=0.2)
            p.setLabel("bottom", bx)
            p.setLabel("left", by)
        lay.addWidget(self.top, 0, 0)
        lay.addWidget(self.side, 0, 1)
        self.lbl_joints = QLabel("sudut joint: -")
        lay.addWidget(self.lbl_joints, 1, 0, 1, 2)
        pen_arm = pg.mkPen((235, 235, 245), width=5)
        self.top_body = pg.ImageItem()
        self.top.addItem(self.top_body)
        self.top_plan = []
        self.top_trace = pg.PlotDataItem(pen=pg.mkPen((255, 140, 30), width=1))
        self.top_arm = pg.PlotDataItem(pen=pen_arm, symbol="o", symbolSize=7, symbolBrush=(255, 140, 30))
        self.top_gantry = pg.PlotDataItem(pen=pg.mkPen((120, 200, 120), width=2, style=2))
        for it in (self.top_trace, self.top_gantry, self.top_arm):
            self.top.addItem(it)
        self.side_bed = pg.PlotDataItem(pen=pg.mkPen((90, 110, 150), width=3))
        self.side_body = pg.PlotDataItem(pen=pg.mkPen((225, 175, 140), width=2),
                                         fillLevel=0.0, brush=(225, 175, 140, 90))
        self.side_arm = pg.PlotDataItem(pen=pen_arm, symbol="o", symbolSize=7, symbolBrush=(255, 140, 30))
        for it in (self.side_bed, self.side_body, self.side_arm):
            self.side.addItem(it)

    def set_model(self, model: Optional[BodyModel], body_rgb: Optional[np.ndarray] = None) -> None:
        self.model = model
        if model is not None and body_rgb is not None:
            from PyQt5.QtCore import QRectF
            self.top_body.setImage(body_rgb, autoLevels=False)
            nx, ny = model.height.shape
            self.top_body.setRect(QRectF(model.x0, model.y0, nx * model.res, ny * model.res))
            self.top_body.setOpacity(0.6)

    def set_plan(self, plan: Optional[MassagePlan]) -> None:
        for it in self.top_plan:
            self.top.removeItem(it)
        self.top_plan = []
        if plan is None:
            return
        for t in plan.active:
            g = t.geometry()
            color = TECH_COLORS.get(t.technique, (255, 255, 255))
            it = (pg.PlotDataItem(g[:, 0], g[:, 1], pen=pg.mkPen((*color, 160), width=2)) if t.is_path
                  else pg.ScatterPlotItem(g[:, 0], g[:, 1], size=7, brush=(*color, 160), pen=None))
            self.top.addItem(it)
            self.top_plan.append(it)

    def clear_trace(self) -> None:
        self._trace.clear()

    def update_arm(self, joints: Sequence[float], gantry_xy: Sequence[float],
                   limits_pos: Sequence[float], limits_neg: Sequence[float]) -> None:
        txt = []
        for i, q in enumerate(joints[:6]):
            near = q > limits_pos[i] - 5 or q < -limits_neg[i] + 5
            col = "#d32f2f" if near else "inherit"
            txt.append(f"<span style='color:{col}'>J{i + 1} {q:7.1f}° "
                       f"[{-limits_neg[i]:.0f}..{limits_pos[i]:.0f}]</span>")
        self.lbl_joints.setText("&nbsp;&nbsp;".join(txt))
        if self.kin is None or gantry_xy is None:
            return
        pts = np.array([self.mount.arm_to_world(p, gantry_xy) for p in self.kin.joint_positions(joints[:6])])
        tool = pts[-1]
        self._trace.append(tool.copy())
        tr = np.array(self._trace)
        self.top_arm.setData(pts[:, 0], pts[:, 1])
        self.top_trace.setData(tr[:, 0], tr[:, 1])
        base = self.mount.origin(gantry_xy)
        self.top_gantry.setData([base[0] - 60, base[0] + 60, base[0] + 60, base[0] - 60, base[0] - 60],
                                [base[1] - 60, base[1] - 60, base[1] + 60, base[1] + 60, base[1] - 60])
        self.side_arm.setData(pts[:, 1], pts[:, 2])
        if self.model is not None:
            m = self.model
            i = int(np.clip(np.floor((tool[0] - m.x0) / m.res), 0, m.height.shape[0] - 1))
            ys = m.y0 + (np.arange(m.height.shape[1]) + 0.5) * m.res
            zb = plane_z(m.plane, tool[0], ys)
            self.side_bed.setData(ys, zb)
            self.side_body.setData(ys, zb + np.where(m.mask[i], m.height[i], 0.0))
