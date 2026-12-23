"""Top view of the scanned body with landmarks and the massage plan (pyqtgraph).

World-aligned: horizontal axis = X (along the body, mm), vertical = Y (mm).
Landmark lines can be dragged; landmark_moved(name, x) is emitted on release.
"""

from typing import Dict, List, Optional

import numpy as np
import pyqtgraph as pg
from PyQt5.QtCore import QRectF, pyqtSignal
from PyQt5.QtWidgets import QWidget, QVBoxLayout

from ..core.motion.tasks import MassagePlan
from ..core.scan.body_model import LANDMARK_LABELS, LANDMARK_ORDER, BodyModel
from ..core.scan.panorama import Panorama, heightmap_image

TECH_COLORS = {"pressing": (255, 90, 30), "kneading": (255, 205, 30),
               "sweeping": (30, 190, 255), "kneading_path": (160, 100, 255)}


class BodyView(QWidget):
    landmark_moved = pyqtSignal(str, float)
    task_clicked = pyqtSignal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        pg.setConfigOptions(antialias=True, imageAxisOrder="col-major")
        self.plot = pg.PlotWidget()
        self.plot.setAspectLocked(True)
        self.plot.showGrid(x=True, y=True, alpha=0.15)
        self.plot.setLabel("bottom", "X sepanjang tubuh (mm)")
        self.plot.setLabel("left", "Y melintang (mm)")
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(self.plot)
        self.image = pg.ImageItem()
        self.plot.addItem(self.image)
        self.spine = pg.PlotDataItem(pen=pg.mkPen((255, 255, 255, 140), width=1, style=2))
        self.plot.addItem(self.spine)
        self._lm_items: Dict[str, pg.InfiniteLine] = {}
        self._plan_items: List[pg.GraphicsObject] = []
        self.model: Optional[BodyModel] = None
        self.selected: Optional[int] = None

    def show_model(self, model: BodyModel, panorama: Optional[Panorama] = None,
                   use_panorama: bool = False) -> None:
        self.model = model
        if use_panorama and panorama is not None:
            self.image.setImage(panorama.image, autoLevels=False)
            r, c = panorama.image.shape[:2]
            self.image.setRect(QRectF(panorama.x0, panorama.y0, r / panorama.ppm, c / panorama.ppm))
        else:
            img = heightmap_image(model.height, model.mask)
            self.image.setImage(img, autoLevels=False)
            nx, ny = model.height.shape
            self.image.setRect(QRectF(model.x0, model.y0, nx * model.res, ny * model.res))
        ok = np.isfinite(model.spine_y)
        self.spine.setData(model.profile_x[ok], model.spine_y[ok])
        self._draw_landmarks()
        self.plot.autoRange()

    def _draw_landmarks(self) -> None:
        for item in self._lm_items.values():
            self.plot.removeItem(item)
        self._lm_items = {}
        m = self.model
        for name in LANDMARK_ORDER:
            manual = m.landmark_method.get(name) == "manual"
            pen = pg.mkPen((80, 255, 120) if manual else (255, 230, 90), width=2)
            line = pg.InfiniteLine(pos=m.landmarks[name], angle=90, movable=True, pen=pen,
                                   hoverPen=pg.mkPen((255, 255, 255), width=3),
                                   label=LANDMARK_LABELS[name],
                                   labelOpts={"position": 0.95, "color": (255, 255, 255),
                                              "fill": (0, 0, 0, 120), "rotateAxis": (1, 0)})
            line.sigPositionChangeFinished.connect(
                lambda ln, n=name: self.landmark_moved.emit(n, float(ln.value())))
            self.plot.addItem(line)
            self._lm_items[name] = line

    def show_plan(self, plan: Optional[MassagePlan], selected: Optional[int] = None) -> None:
        for item in self._plan_items:
            self.plot.removeItem(item)
        self._plan_items = []
        self.selected = selected
        if plan is None:
            return
        for i, task in enumerate(plan.tasks):
            color = TECH_COLORS.get(task.technique, (255, 255, 255))
            alpha = 255 if task.enabled else 70
            width = 4 if i == selected else 2
            g = task.geometry()
            if task.is_path:
                item = pg.PlotDataItem(g[:, 0], g[:, 1], pen=pg.mkPen((*color, alpha), width=width))
                arrow = pg.ArrowItem(pos=(g[-1, 0], g[-1, 1]),
                                     angle=180 - np.degrees(np.arctan2(g[-1, 1] - g[-2, 1], g[-1, 0] - g[-2, 0])),
                                     brush=(*color, alpha), headLen=12, pen=None)
                self.plot.addItem(arrow)
                self._plan_items.append(arrow)
            else:
                item = pg.ScatterPlotItem(g[:, 0], g[:, 1], size=14 if i == selected else 10,
                                          brush=(*color, alpha), pen=pg.mkPen((0, 0, 0), width=1),
                                          symbol="o" if task.technique == "pressing" else "s")
            item.setZValue(10)
            item.setToolTip(f"{i + 1}. {task.title} ({task.technique})")
            if hasattr(item, "sigClicked"):
                item.sigClicked.connect(lambda *a, k=i: self.task_clicked.emit(k))
            self.plot.addItem(item)
            self._plan_items.append(item)
