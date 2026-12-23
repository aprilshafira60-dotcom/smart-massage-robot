"""Operator GUI (PyQt5): persiapan -> scan -> tubuh & template -> eksekusi.

    ros2 run smm_pijat gui [--config path/hardware.yaml]

The GUI only plans and sends commands; the scanner and massage nodes do the
work, so closing the GUI never leaves the robot half-way through a command.
"""

import argparse
import os
import signal
import sys
import time
from collections import deque
from typing import List, Optional

import numpy as np
import pyqtgraph as pg
from PyQt5.QtCore import Qt, QTimer, QUrl
from PyQt5.QtGui import QColor, QDesktopServices, QFont, QImage, QPixmap
from PyQt5.QtWidgets import (QAbstractItemView, QApplication, QCheckBox, QComboBox, QDoubleSpinBox,
                             QFileDialog, QFormLayout, QGridLayout, QGroupBox, QHBoxLayout,
                             QHeaderView, QLabel, QListWidget, QListWidgetItem, QMainWindow,
                             QMessageBox, QPlainTextEdit, QProgressBar, QPushButton, QSplitter,
                             QTableWidget, QTableWidgetItem, QTabWidget, QVBoxLayout, QWidget)

from ..core.config import load_config, templates_dir
from ..core.motion.tasks import MassagePlan
from ..core.motion.techniques import TECHNIQUE_LABELS, PlanError
from ..core.scan.body_model import BodyModelError, body_params_from, describe
from ..core.scan.session import ScanSession, import_cloud, list_sessions, load_session
from ..core.templates.generator import generate_plan
from ..core.templates.library import list_templates
from ..hardware.gantry import (FIRMWARE_NODE, LIMIT_PARAMS, SCALE_PARAMS, corrected_steps_per_mm,
                               limits_mismatch)
from ..hardware.robot_params import limit_search_dir, load_robot_params
from ..core.kinematics import AR4Kinematics
from .arm_view import ArmView
from .body_view import BodyView
from .ros_bridge import RosBridge

STYLE = """
QWidget { font-size: 11pt; }
QPushButton { padding: 6px 12px; }
QPushButton#estop { background: #c62828; color: white; font-weight: bold; font-size: 14pt;
                    padding: 10px 24px; border-radius: 6px; }
QPushButton#estop:pressed { background: #8e0000; }
QPushButton#primary { background: #1565c0; color: white; font-weight: bold; }
"""
BADGE_DRY = "background: #2e7d32; color: white; padding: 4px 10px; border-radius: 4px;"
BADGE_LIVE = "background: #c62828; color: white; padding: 4px 10px; border-radius: 4px;"

# editable task columns: header, param key
EDIT_COLS = [("dalam mm", "depth_mm"), ("kontak mm/s", "contact_speed_mm_s"), ("ulang", None)]
SHORT_TECH = {"pressing": "tekan", "kneading": "remas", "sweeping": "urut",
              "kneading_path": "remas-jalur"}
REPEAT_KEY = {"pressing": "cycles", "kneading": "circles", "sweeping": "passes",
              "kneading_path": "passes"}


def _button(text, slot, obj_name=None, tip=None) -> QPushButton:
    b = QPushButton(text)
    b.clicked.connect(slot)
    if obj_name:
        b.setObjectName(obj_name)
    if tip:
        b.setToolTip(tip)
    return b


def _spin(lo, hi, val, step=1.0, dec=1, suffix="") -> QDoubleSpinBox:
    s = QDoubleSpinBox()
    s.setRange(lo, hi)
    s.setDecimals(dec)
    s.setSingleStep(step)
    s.setValue(val)
    if suffix:
        s.setSuffix(suffix)
    return s


class MainWindow(QMainWindow):
    def __init__(self, cfg):
        super().__init__()
        self.cfg = cfg
        self.setWindowTitle("Smart Massage Machine — smm_pijat")
        self.resize(1400, 880)
        self.ros = RosBridge(cfg)
        self.session: Optional[ScanSession] = None
        self.plan: Optional[MassagePlan] = None
        self.templates = []
        self._force_hist = deque(maxlen=600)
        self._t0 = time.monotonic()
        self._dry_run = bool(cfg["safety"]["dry_run"])
        self._last_scan_state = ""
        self._last_massage_msg = ""
        self._plan_ready = False
        self._gantry_status = None
        self._gantry_xy = None
        self._fw_params = None
        self._cal_test = None
        try:
            rp = cfg.resolve(cfg["arm"].get("robot_params_file", "ar4_robot_params.yaml"))
            params, _, _ = load_robot_params(rp)
            self._kin = AR4Kinematics.from_params(params)
        except (OSError, ValueError, KeyError) as e:
            self._kin = None
            print(f"kinematika lengan tidak tersedia: {e}", file=sys.stderr)

        central = QWidget()
        root = QVBoxLayout(central)
        root.addLayout(self._header())
        self.tabs = QTabWidget()
        self.tabs.addTab(self._tab_setup(), "1. Persiapan")
        self.tabs.addTab(self._tab_scan(), "2. Scan")
        self.tabs.addTab(self._tab_plan(), "3. Tubuh && Template")
        self.tabs.addTab(self._tab_run(), "4. Eksekusi")
        self.tabs.addTab(self._tab_gantry_cal(), "Kalibrasi gantry")
        root.addWidget(self.tabs, 1)
        self.log_box = QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumBlockCount(2000)
        self.log_box.setFixedHeight(130)
        root.addWidget(self.log_box)
        self.setCentralWidget(central)

        r = self.ros
        r.gantry_position.connect(self._on_gantry)
        r.gantry_status.connect(self._on_gantry_status)
        r.params_received.connect(self._on_params_received)
        r.scan_status.connect(self._on_scan_status)
        r.massage_status.connect(self._on_massage_status)
        r.session_saved.connect(self._on_session_saved)
        r.force.connect(self._on_force)
        r.camera_image.connect(self._on_camera)
        r.lidar_scan.connect(self._on_lidar)
        r.service_result.connect(self._on_service_result)
        r.log.connect(self.log)                       # results reported by the nodes (/smm/log)
        self._seen = {"pijat": 0.0, "scanner": 0.0, "lidar": 0.0, "gantry": 0.0}   # last message per source
        self._watch = QTimer(self)
        self._watch.timeout.connect(self._check_nodes)
        self._watch.start(1000)
        self._reload_templates()
        self._refresh_sessions()
        self._plot_timer = QTimer(self)
        self._plot_timer.timeout.connect(self._update_force_plot)
        self._plot_timer.start(250)
        self.log(f"konfigurasi: {cfg.path}")

    # ================================================================ layout
    def _header(self):
        h = QHBoxLayout()
        self.lbl_gantry = QLabel("gantry: -")
        self.lbl_arm = QLabel("lengan: -")
        self.lbl_force = QLabel("gaya: -")
        self.lbl_mode = QLabel("DRY-RUN (di udara)" if self._dry_run else "KONTAK NYATA")
        self.lbl_mode.setStyleSheet(BADGE_DRY if self._dry_run else BADGE_LIVE)
        for w in (self.lbl_gantry, self.lbl_arm, self.lbl_force):
            w.setMinimumWidth(200)
            h.addWidget(w)
        h.addWidget(self.lbl_mode)
        h.addStretch(1)
        h.addWidget(_button("E-STOP", self._estop, "estop",
                            "Hentikan scan & pijat (software). E-stop fisik tetap pengaman utama."))
        return h

    def _tab_setup(self):
        w = QWidget()
        lay = QHBoxLayout(w)
        left = QVBoxLayout()
        arm = QGroupBox("Lengan AR4 (Teensy 4.1)")
        g = QVBoxLayout(arm)
        g.addWidget(_button("Hubungkan lengan", lambda: self.ros.call("/smm/arm/connect")))
        g.addWidget(QLabel("Kalibrasi limit switch satu joint\n(untuk memastikan arahnya benar):"))
        row = QHBoxLayout()
        for j in range(1, 7):
            row.addWidget(_button(f"J{j}", lambda _=False, j=j: self._calibrate(j)))
        g.addLayout(row)
        g.addWidget(_button("Kalibrasi semua joint (2 tahap)", lambda: self._calibrate(0),
                            tip="Ditolak sampai calibration.verified: true di ar4_robot_params.yaml"))
        for text, srv in (("Tare load cell (tool bebas)", "/smm/arm/tare"),
                          ("Parkir lengan", "/smm/arm/park")):
            g.addWidget(_button(text, lambda _=False, s=srv: self.ros.call(s)))
        left.addWidget(arm)
        gan = QGroupBox("Gantry XY (ESP32)")
        f = QFormLayout(gan)
        lim = self.cfg.gantry_limits()
        self.sp_gx = _spin(lim.x_min, lim.x_max, 800, 10, 0, " mm")
        self.sp_gy = _spin(lim.y_min, lim.y_max, 245, 10, 0, " mm")
        self.sp_gv = _spin(1, 200, float(self.cfg["gantry"]["travel_speed_mm_s"]), 5, 0, " mm/s")
        f.addRow("X", self.sp_gx)
        f.addRow("Y", self.sp_gy)
        f.addRow("kecepatan", self.sp_gv)
        f.addRow(_button("Gerakkan gantry (uji gerak ke X, Y)", lambda: self._move_gantry(),
                         tip="Untuk mencoba gantry bergerak ke posisi X, Y di atas.\n"
                             "Pastikan lengan di posisi aman / terangkat"))
        axis_row = QHBoxLayout()
        axis_row.addWidget(_button("Gerakkan X saja", lambda: self._move_gantry("x"),
                                   tip="Hanya motor bawah (X1 + X2) ke nilai X di atas; Y tetap di posisinya.\n"
                                       "Pastikan lengan di posisi aman / terangkat"))
        axis_row.addWidget(_button("Gerakkan Y saja", lambda: self._move_gantry("y"),
                                   tip="Hanya motor atas (ulir Y, kanan-kiri) ke nilai Y di atas; X tetap.\n"
                                       "Mulai dengan kecepatan kecil (3-5 mm/s). Parkir lengan dulu."))
        f.addRow(axis_row)
        f.addRow(_button("Homing gantry (kembali ke home 0, 0, cari limit switch)",
                         lambda: self.ros.call("/smm/gantry/home"),
                         tip="Gantry kembali ke home: X lalu Y bergerak cepat ke arah limit switch,\n"
                             "mundur sedikit (calibration_backoff_mm), lalu mendekat pelan lagi.\n"
                             "Setelah switch tersentuh, posisi = (0, 0). Firmware asli mencari sejauh\n"
                             "calibration_search_mm (bawaan 2000 mm): tangan di E-stop."))
        self.lbl_homing = QLabel("homing: -")
        self.lbl_homing.setWordWrap(True)
        f.addRow(self.lbl_homing)
        self.lbl_switch = QLabel("limit switch: -")
        f.addRow(self.lbl_switch)
        left.addWidget(gan)
        left.addStretch(1)
        lay.addLayout(left, 0)
        right = QVBoxLayout()
        lid = QGroupBox("LiDAR (live) - sensor scan tubuh")
        v = QVBoxLayout(lid)
        self.lbl_lidar = QLabel("LiDAR: menunggu data /scan ...")
        v.addWidget(self.lbl_lidar)
        self.lidar_plot = pg.PlotWidget()
        self.lidar_plot.setBackground("w")
        self.lidar_plot.showGrid(x=True, y=True, alpha=0.3)
        self.lidar_plot.setLabel("bottom", "melintang Y (mm)")
        self.lidar_plot.setLabel("left", "tinggi Z dari kasur (mm)")
        self.lidar_plot.setAspectLocked(True)
        self.lidar_plot.setMinimumSize(480, 300)
        self.lidar_plot.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen((150, 150, 150), style=Qt.DashLine),
                                                label="kasur"))
        self.lidar_points = pg.ScatterPlotItem(size=4, pen=None, brush=pg.mkBrush(21, 101, 192))
        self.lidar_plot.addItem(self.lidar_points)
        v.addWidget(self.lidar_plot)
        right.addWidget(lid, 2)
        # camera = panorama photo only (C922 on the gantry); shown once frames arrive
        self.cam_box = QGroupBox("Kamera C922 (opsional, hanya untuk foto panorama)")
        cv = QVBoxLayout(self.cam_box)
        self.lbl_camera = QLabel("")
        self.lbl_camera.setAlignment(Qt.AlignCenter)
        self.lbl_camera.setMinimumSize(320, 200)
        cv.addWidget(self.lbl_camera)
        self.cam_box.setVisible(False)
        right.addWidget(self.cam_box, 1)
        lay.addLayout(right, 1)
        return w

    def _tab_scan(self):
        w = QWidget()
        lay = QHBoxLayout(w)
        box = QGroupBox("Scan tubuh (pasien tengkurap)")
        f = QFormLayout(box)
        sc = self.cfg["scan"]
        lim = self.cfg.gantry_limits()
        self.sp_s0 = _spin(lim.x_min, lim.x_max, float(sc["start_mm"]), 10, 0, " mm")
        self.sp_s1 = _spin(lim.x_min, lim.x_max, float(sc["end_mm"]), 10, 0, " mm")
        self.sp_sv = _spin(1, 60, float(sc["speed_mm_s"]), 5, 0, " mm/s")
        f.addRow("mulai X", self.sp_s0)
        f.addRow("akhir X", self.sp_s1)
        f.addRow("kecepatan", self.sp_sv)
        f.addRow(QLabel("Sebelum scan: lengan diparkir/terangkat,\npasien diam & menahan napas pendek."))
        f.addRow(_button("Mulai scan", self._start_scan, "primary"))
        row = QHBoxLayout()
        row.addWidget(_button("Akhiri dan simpan", lambda: self.ros.call("/smm/scan/stop")))
        row.addWidget(_button("Batalkan", lambda: self.ros.call("/smm/scan/cancel")))
        f.addRow(row)
        self.pb_scan = QProgressBar()
        self.lbl_scan = QLabel("idle")
        self.lbl_scan.setWordWrap(True)
        f.addRow(self.pb_scan)
        f.addRow(self.lbl_scan)
        lay.addWidget(box, 0)
        ses = QGroupBox("Sesi scan tersimpan")
        v = QVBoxLayout(ses)
        self.list_sessions = QListWidget()
        self.list_sessions.itemDoubleClicked.connect(lambda it: self._load_session(it.data(Qt.UserRole)))
        v.addWidget(self.list_sessions)
        row = QHBoxLayout()
        row.addWidget(_button("Muat sesi", lambda: self._load_selected_session(), "primary"))
        row.addWidget(_button("Segarkan", self._refresh_sessions))
        row.addWidget(_button("Impor scan lama (.pcd)", self._import_pcd))
        v.addLayout(row)
        sessions_dir = os.path.join(self.cfg.data_dir, "sesi")
        os.makedirs(sessions_dir, exist_ok=True)
        folder_row = QHBoxLayout()
        lbl = QLabel(f"Folder data scan: {sessions_dir}")
        lbl.setTextInteractionFlags(Qt.TextSelectableByMouse)
        folder_row.addWidget(lbl, 1)
        folder_row.addWidget(_button("Buka folder", lambda: QDesktopServices.openUrl(
            QUrl.fromLocalFile(sessions_dir))))
        v.addLayout(folder_row)
        lay.addWidget(ses, 1)
        return w

    def _tab_plan(self):
        split = QSplitter()
        left = QWidget()
        lv = QVBoxLayout(left)
        lv.setContentsMargins(0, 0, 0, 0)
        top = QHBoxLayout()
        self.lbl_session = QLabel("belum ada sesi dimuat")
        top.addWidget(self.lbl_session, 1)
        self.cb_pano = QCheckBox("tampilkan panorama kamera")
        self.cb_pano.toggled.connect(lambda _: self._show_session())
        top.addWidget(self.cb_pano)
        top.addWidget(_button("Balik arah kepala", self._flip_head))
        lv.addLayout(top)
        self.body_view = BodyView()
        self.body_view.landmark_moved.connect(self._on_landmark_moved)
        self.body_view.task_clicked.connect(lambda i: self.tbl_tasks.selectRow(i))
        lv.addWidget(self.body_view, 1)
        self.lbl_body = QLabel("")
        self.lbl_body.setWordWrap(True)
        lv.addWidget(self.lbl_body)
        split.addWidget(left)

        right = QWidget()
        rv = QVBoxLayout(right)
        tb = QGroupBox("Template pijat (centang, seret untuk urutan)")
        tv = QVBoxLayout(tb)
        self.list_tpl = QListWidget()
        self.list_tpl.setDragDropMode(QAbstractItemView.InternalMove)
        tv.addWidget(self.list_tpl)
        row = QHBoxLayout()
        row.addWidget(_button("Buat rencana dari template", self._generate, "primary"))
        row.addWidget(_button("Muat ulang template", self._reload_templates))
        tv.addLayout(row)
        rv.addWidget(tb, 1)
        pb = QGroupBox("Rencana (langkah dieksekusi dari atas ke bawah)")
        pv = QVBoxLayout(pb)
        self.tbl_tasks = QTableWidget(0, 6)
        self.tbl_tasks.setHorizontalHeaderLabels(["aktif", "langkah", "teknik"] + [c for c, _ in EDIT_COLS])
        hdr = self.tbl_tasks.horizontalHeader()
        hdr.setSectionResizeMode(QHeaderView.ResizeToContents)
        hdr.setSectionResizeMode(1, QHeaderView.Stretch)
        hdr.setMinimumSectionSize(40)
        self.tbl_tasks.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.tbl_tasks.itemChanged.connect(self._on_task_edited)
        self.tbl_tasks.itemSelectionChanged.connect(self._on_task_selected)
        pv.addWidget(self.tbl_tasks)
        g = QGridLayout()
        self.sp_dx = _spin(-200, 200, 0, 5, 0, " mm")
        self.sp_dy = _spin(-200, 200, 0, 5, 0, " mm")
        g.addWidget(QLabel("geser langkah terpilih  ΔX"), 0, 0)
        g.addWidget(self.sp_dx, 0, 1)
        g.addWidget(QLabel("ΔY"), 0, 2)
        g.addWidget(self.sp_dy, 0, 3)
        g.addWidget(_button("Geser", self._shift_task), 0, 4)
        g.addWidget(_button("▲", lambda: self._move_task(-1)), 1, 0)
        g.addWidget(_button("▼", lambda: self._move_task(1)), 1, 1)
        pv.addLayout(g)
        pv.addWidget(_button("Simpan rencana dan kirim ke robot", self._save_plan, "primary"))
        rv.addWidget(pb, 2)
        split.addWidget(right)
        split.setSizes([740, 660])
        return split

    def _tab_run(self):
        w = QWidget()
        lay = QHBoxLayout(w)
        box = QGroupBox("Sesi pijat")
        v = QVBoxLayout(box)
        self.cb_contact = QCheckBox("Mode KONTAK nyata (matikan dry-run)")
        self.cb_contact.setChecked(not self._dry_run)
        self.cb_contact.clicked.connect(self._toggle_contact)
        v.addWidget(self.cb_contact)
        self.lbl_plan = QLabel("rencana: -")
        self.lbl_plan.setWordWrap(True)
        v.addWidget(self.lbl_plan)
        self.lbl_howto = QLabel("Belum ada rencana. Buat di tab 3: muat sesi scan, centang template,\n"
                                "'Buat rencana', lalu 'Simpan rencana dan kirim ke robot'.")
        self.lbl_howto.setStyleSheet("color: #b26a00;")
        v.addWidget(self.lbl_howto)
        row = QHBoxLayout()
        self.btn_start = _button("Mulai", self._start_massage, "primary")
        self.btn_start.setEnabled(False)
        row.addWidget(self.btn_start)
        row.addWidget(_button("Jeda", lambda: self.ros.call("/smm/massage/pause")))
        row.addWidget(_button("Lanjut", lambda: self.ros.call("/smm/massage/resume")))
        row.addWidget(_button("Abort", lambda: self.ros.call("/smm/massage/abort")))
        v.addLayout(row)
        self.pb_steps = QProgressBar()
        v.addWidget(self.pb_steps)
        self.lbl_step = QLabel("-")
        self.lbl_step.setWordWrap(True)
        f = QFont()
        f.setPointSize(13)
        self.lbl_step.setFont(f)
        v.addWidget(self.lbl_step)
        v.addStretch(1)
        lay.addWidget(box, 0)
        right = QSplitter(Qt.Vertical)
        arm_box = QGroupBox("Lengan (forward kinematics dari sudut joint yang dilaporkan)")
        av = QVBoxLayout(arm_box)
        self.arm_view = ArmView(self._kin, self.cfg.arm_mount())
        av.addWidget(self.arm_view)
        right.addWidget(arm_box)
        plot_box = QGroupBox("Gaya load cell (N)")
        pv = QVBoxLayout(plot_box)
        self.force_plot = pg.PlotWidget()
        self.force_plot.setLabel("bottom", "waktu", units="s")
        self.force_plot.setLabel("left", "gaya", units="N")
        lim = float(self.cfg["safety"]["force_limit_n"])
        self.force_plot.addItem(pg.InfiniteLine(pos=lim, angle=0, pen=pg.mkPen((220, 40, 40), width=2),
                                                label=f"batas {lim:.0f} N"))
        self.force_curve = self.force_plot.plot(pen=pg.mkPen((30, 190, 255), width=2))
        pv.addWidget(self.force_plot)
        right.addWidget(plot_box)
        right.setSizes([520, 220])
        lay.addWidget(right, 1)
        return w

    def _tab_gantry_cal(self):
        w = QWidget()
        lay = QHBoxLayout(w)
        left = QVBoxLayout()
        box = QGroupBox("Parameter ESP32 gantry (tersimpan di ESP32)")
        v = QVBoxLayout(box)
        v.addWidget(_button("Baca parameter ESP32", self._read_fw_params, "primary"))
        self.lbl_fw_params = QLabel("belum dibaca (jalankan hardware.launch.py)")
        self.lbl_fw_params.setFont(QFont("monospace", 9))
        self.lbl_fw_params.setTextInteractionFlags(Qt.TextSelectableByMouse)
        v.addWidget(self.lbl_fw_params)
        self.lbl_limits = QLabel("")
        self.lbl_limits.setWordWrap(True)
        v.addWidget(self.lbl_limits)
        lim = self.cfg.gantry_limits()
        v.addWidget(_button(f"Samakan batas ESP32 dengan hardware.yaml (X {lim.x_min:g}..{lim.x_max:g}, "
                            f"Y {lim.y_min:g}..{lim.y_max:g})", self._sync_limits,
                            tip="Ditulis ke ESP32 (NVS). Lakukan Homing lagi sesudahnya."))
        left.addWidget(box)
        left.addStretch(1)
        lay.addLayout(left, 1)

        right = QVBoxLayout()
        cal = QGroupBox("Kalibrasi skala mm (ukur dengan meteran)")
        f = QFormLayout(cal)
        how = QLabel(
            "1. Tandai posisi kereta gantry di rel (selotip / spidol).\n"
            "2. Pilih sumbu dan jarak uji, klik Gerak uji. Kereta bergerak sejauh itu menurut ESP32.\n"
            "3. Ukur jarak yang BENAR-BENAR ditempuh dengan meteran, isi di 'jarak terukur'.\n"
            "4. Klik Hitung & simpan. Ulangi sampai jarak terukur = jarak uji (selisih < 1 mm).\n"
            "Jika kereta tidak bergerak sama sekali tetapi angka posisi di atas berubah:\n"
            "masalahnya di driver/motor/kabel sumbu itu, bukan skala.")
        how.setWordWrap(True)
        f.addRow(how)
        self.cb_cal_axis = QComboBox()
        self.cb_cal_axis.addItems(["X", "Y"])
        f.addRow("sumbu", self.cb_cal_axis)
        self.sp_cal_dist = _spin(10, 1000, 100, 10, 0, " mm")
        f.addRow("jarak uji", self.sp_cal_dist)
        f.addRow(_button("Gerak uji", self._cal_test_move, "primary",
                         "Pastikan tidak ada orang / benda di jalur gantry"))
        self.lbl_cal_test = QLabel("-")
        self.lbl_cal_test.setWordWrap(True)
        f.addRow(self.lbl_cal_test)
        self.sp_cal_measured = _spin(0, 3000, 0, 1, 1, " mm")
        f.addRow("jarak terukur", self.sp_cal_measured)
        f.addRow(_button("Hitung && simpan skala", self._cal_apply))
        right.addWidget(cal)
        right.addStretch(1)
        lay.addLayout(right, 1)
        return w

    def _read_fw_params(self) -> None:
        names = list(SCALE_PARAMS.values()) + list(LIMIT_PARAMS) + [
            "microsteps_x", "microsteps_y", "invert_x1_dir", "invert_x2_dir", "invert_y_dir",
            "enable_homing", "speed_mm_s", "acceleration_mm_s2", "calibration_search_mm",
            "max_speed_y_mm_s", "max_acceleration_y_mm_s2"]
        self.ros.get_params(FIRMWARE_NODE, names)

    def _on_params_received(self, node: str, values) -> None:
        if node != FIRMWARE_NODE:
            return
        if values is None:
            self.lbl_fw_params.setText("ESP32 (gantry_controller) tidak menjawab: cek micro-ROS agent / "
                                       "homing status di tab Persiapan")
            return
        self._fw_params = values
        sx, sy = values["full_steps_per_mm_x"], values["full_steps_per_mm_y"]
        mx, my = values["microsteps_x"], values["microsteps_y"]
        self.lbl_fw_params.setText(
            f"X: {sx:g} langkah/mm x {mx} mikrostep = {sx * mx:g} pulsa/mm   "
            f"batas {values['min_x_mm']:g}..{values['max_x_mm']:g} mm\n"
            f"Y: {sy:g} langkah/mm x {my} mikrostep = {sy * my:g} pulsa/mm   "
            f"batas {values['min_y_mm']:g}..{values['max_y_mm']:g} mm\n"
            f"arah terbalik: X1 {values['invert_x1_dir']}  X2 {values['invert_x2_dir']}  "
            f"Y {values['invert_y_dir']}\n"
            f"kecepatan {values['speed_mm_s']:g} mm/s, akselerasi {values['acceleration_mm_s2']:g} mm/s2, "
            f"limit switch saat jalan: {'aktif' if values['enable_homing'] else 'TIDAK aktif'}\n"
            + (f"batas Y: {values['max_speed_y_mm_s']:g} mm/s, {values['max_acceleration_y_mm_s2']:g} mm/s2"
               if isinstance(values.get("max_speed_y_mm_s"), float) else
               "batas Y: TIDAK ADA (firmware lama, Y ikut kecepatan X dan bisa macet): upload firmware baru"))
        diff = limits_mismatch(values, self.cfg.gantry_limits())
        if diff:
            self.lbl_limits.setText("BATAS BERBEDA (koordinat GUI tidak sama dengan ESP32):\n" + "\n".join(diff))
            self.lbl_limits.setStyleSheet("color: #c62828; font-weight: bold;")
        else:
            self.lbl_limits.setText("batas ESP32 = hardware.yaml")
            self.lbl_limits.setStyleSheet("color: #2e7d32;")

    def _sync_limits(self) -> None:
        lim = self.cfg.gantry_limits()
        if QMessageBox.question(
                self, "smm_pijat",
                f"Tulis batas ke ESP32: X {lim.x_min:g}..{lim.x_max:g} mm, Y {lim.y_min:g}..{lim.y_max:g} mm?\n"
                "Batas ini harus muat di panjang rel sebenarnya. Sesudahnya lakukan Homing gantry.") \
                != QMessageBox.Yes:
            return
        self.ros.set_params(FIRMWARE_NODE, dict(zip(LIMIT_PARAMS, (float(lim.x_min), float(lim.x_max),
                                                                   float(lim.y_min), float(lim.y_max)))))
        QTimer.singleShot(1500, self._read_fw_params)

    def _cal_test_move(self) -> None:
        if self._gantry_xy is None:
            self._warn("belum ada posisi gantry (/current_position)")
            return
        axis = self.cb_cal_axis.currentText().lower()
        d = self.sp_cal_dist.value()
        lim = self.cfg.gantry_limits()
        lo, hi = (lim.x_min, lim.x_max) if axis == "x" else (lim.y_min, lim.y_max)
        x, y = self._gantry_xy
        start = x if axis == "x" else y
        target = start + d if start + d <= hi else start - d
        if not lo <= target <= hi:
            self._warn(f"jarak uji {d:.0f} mm tidak muat di batas {lo:g}..{hi:g} mm dari posisi {start:.0f}")
            return
        self._cal_test = (axis, start, target)
        tx, ty = (target, y) if axis == "x" else (x, target)
        self.ros.move_gantry(tx, ty, min(self.sp_gv.value(), 20.0))
        self.lbl_cal_test.setText(f"{axis.upper()} {start:.1f} -> {target:.1f} mm (perintah {abs(target - start):.0f} mm). "
                                  "Tunggu berhenti, lalu ukur.")

    def _cal_apply(self) -> None:
        if self._cal_test is None:
            self._warn("klik Gerak uji dulu")
            return
        if self._fw_params is None:
            self._warn("klik Baca parameter ESP32 dulu")
            return
        axis, start, target = self._cal_test
        name = SCALE_PARAMS[axis]
        old = float(self._fw_params[name])
        try:
            new = corrected_steps_per_mm(old, abs(target - start), self.sp_cal_measured.value())
        except ValueError as e:
            self._warn(str(e))
            return
        if QMessageBox.question(
                self, "smm_pijat",
                f"{name}: {old:g} -> {new:.4f}\n(perintah {abs(target - start):.0f} mm, terukur "
                f"{self.sp_cal_measured.value():.1f} mm)\nSimpan ke ESP32? Sesudahnya lakukan Homing lagi.") \
                != QMessageBox.Yes:
            return
        self.ros.set_params(FIRMWARE_NODE, {name: float(new)})
        self.log(f"skala gantry {axis.upper()}: {name} {old:g} -> {new:.4f}")
        self._cal_test = None
        QTimer.singleShot(1500, self._read_fw_params)

    # ================================================================ helpers
    def log(self, text: str) -> None:
        self.log_box.appendPlainText(time.strftime("%H:%M:%S ") + text)

    def _warn(self, text: str) -> None:
        QMessageBox.warning(self, "smm_pijat", text)
        self.log("! " + text)

    # ================================================================ ROS signals
    def _on_gantry(self, x, y, estop) -> None:
        self._gantry_xy = (x, y)
        self._seen["gantry"] = time.monotonic()
        self.lbl_gantry.setText(f"gantry: x={x:.1f} y={y:.1f} mm" + ("  E-STOP!" if estop else ""))
        self.lbl_gantry.setStyleSheet("color: #c62828; font-weight: bold;" if estop else "")

    def _on_force(self, f: float) -> None:
        self._force_hist.append((time.monotonic() - self._t0, f))
        lim = float(self.cfg["safety"]["force_limit_n"])
        self.lbl_force.setText(f"gaya: {f:.1f} N")
        self.lbl_force.setStyleSheet("color: #c62828; font-weight: bold;" if f > 0.8 * lim else "")

    def _update_force_plot(self) -> None:
        if self._force_hist:
            t, f = zip(*self._force_hist)
            self.force_curve.setData(t, f)

    def _on_lidar(self, pts: np.ndarray, hz: float) -> None:
        self._seen["lidar"] = time.monotonic()
        if self.tabs.currentIndex() != 0:
            return
        self.lbl_lidar.setText(f"LiDAR: {hz:.1f} Hz, {len(pts)} titik")
        self.lbl_lidar.setStyleSheet("")
        if len(pts):
            self.lidar_points.setData(pts[:, 0], pts[:, 1])
        else:
            self.lidar_points.clear()

    def _on_camera(self, img: np.ndarray) -> None:
        self.cam_box.setVisible(True)
        if self.tabs.currentIndex() != 0:
            return
        h, w = img.shape[:2]
        q = QImage(img.data, w, h, 3 * w, QImage.Format_RGB888).copy()
        self.lbl_camera.setPixmap(QPixmap.fromImage(q).scaled(
            self.lbl_camera.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def _check_nodes(self) -> None:
        """Tell the operator when a node is not running instead of failing silently."""
        now = time.monotonic()
        if now - self._seen["pijat"] > 3.0:
            self.lbl_arm.setText("lengan: node pijat TIDAK berjalan")
            self.lbl_arm.setStyleSheet("color: #c62828; font-weight: bold;")
            self.lbl_arm.setToolTip("Jalankan: ros2 launch smm_pijat sim.launch.py (simulasi) "
                                    "atau hardware.launch.py (mesin)")
        if now - self._seen["gantry"] > 3.0:
            self.lbl_gantry.setText("gantry: TIDAK ada /current_position")
            self.lbl_gantry.setStyleSheet("color: #c62828; font-weight: bold;")
            self.lbl_gantry.setToolTip("ESP32 belum tersambung ke micro-ROS agent. Firmware gantry hanya menyambung\n"
                                       "saat boot: tekan EN/RST ESP32 saat launch berjalan, atau jalankan\n"
                                       "ros2 run smm_pijat gantry_check (launch dihentikan dulu).")
        else:
            self.lbl_gantry.setToolTip("")
        if now - self._seen["lidar"] > 2.0:
            self.lbl_lidar.setText("LiDAR: TIDAK ada data /scan - cek kabel USB LiDAR dan lidar_port")
            self.lbl_lidar.setStyleSheet("color: #c62828; font-weight: bold;")
        if now - self._seen["scanner"] > 3.0:
            self.lbl_scan.setText("node scanner TIDAK berjalan: jalankan sim.launch.py / hardware.launch.py")

    def _on_scan_status(self, st: dict) -> None:
        self._seen["scanner"] = time.monotonic()
        state = st.get("state", "")
        self.pb_scan.setValue(int(100 * float(st.get("progress", 0.0) or 0.0)))
        self.lbl_scan.setText(f"{state}: {st.get('points', 0)} titik, {st.get('scans', 0)} scan, "
                              f"{st.get('frames', 0)} foto. {st.get('message', '')}")
        if state != self._last_scan_state:
            self._last_scan_state = state
            self.log(f"scan: {state} {st.get('message', '')}")

    def _on_massage_status(self, st: dict) -> None:
        self._seen["pijat"] = time.monotonic()
        arm = "terhubung" + (" (SIMULATOR)" if st.get("arm_simulated") else "") if st.get("arm_connected") \
            else "TIDAK terhubung"
        fw = st.get("firmware") or ""
        if st.get("arm_connected") and fw:
            arm += f", fw {fw}"
        bad_fw = bool(st.get("arm_connected")) and not st.get("firmware_ok", True)
        estop = bool(st.get("arm_estop"))
        if estop:
            arm = "E-STOP LENGAN AKTIF"
        self.lbl_arm.setText(f"lengan: {arm}")
        self.lbl_arm.setStyleSheet("color: #c62828; font-weight: bold;" if bad_fw or estop else "")
        if estop:
            self.lbl_arm.setToolTip("Lepaskan tombol E-stop lengan (pastikan tidak terjepit), cek kabel ke pin 39,\n"
                                    "lalu klik Hubungkan lengan lagi.")
        else:
            self.lbl_arm.setToolTip("Firmware ini tidak punya load cell + force stop saat bergerak: hanya dry-run.\n"
                                    "Upload Robot-ARM-Firmware-main env teensy41_massage." if bad_fw else "")
        dry = bool(st.get("dry_run", True))
        self._dry_run = dry
        self.lbl_mode.setText("DRY-RUN (di udara)" if dry else "KONTAK NYATA")
        self.lbl_mode.setStyleSheet(BADGE_DRY if dry else BADGE_LIVE)
        self.cb_contact.setChecked(not dry)     # setChecked does not emit clicked
        total = int(st.get("total_steps", 0) or 0)
        idx = st.get("step_index")
        if total:
            self.pb_steps.setMaximum(total)
            self.pb_steps.setValue((idx + 1) if isinstance(idx, int) else 0)
        self.lbl_step.setText(f"status: {st.get('state', '-')}\nlangkah: {st.get('step', '-')}\n"
                              f"fase: {st.get('phase', '-')}  target: {st.get('target', '-')}  "
                              f"siklus: {st.get('cycle', '-')}  mode: {st.get('mode', '-')}")
        if st.get("plan_file"):
            self.lbl_plan.setText(f"rencana: {st['plan_file']}")
        msg_now = st.get("message", "") or ""
        if msg_now.startswith("rencana ") and "tidak valid" not in msg_now:
            self._set_plan_ready(True)
        elif "rencana tidak valid" in msg_now:
            self._set_plan_ready(False)
        if st.get("arm_joints") and st.get("gantry_position") and self._kin is not None:
            self.arm_view.update_arm(st["arm_joints"], st["gantry_position"],
                                     self._kin.limits_pos, self._kin.limits_neg)
        msg = st.get("message", "")
        if msg and msg != self._last_massage_msg:
            self._last_massage_msg = msg
            self.log(f"pijat: {msg}")

    def _on_session_saved(self, folder: str) -> None:
        self._refresh_sessions()
        if self.session is not None and os.path.realpath(folder) == os.path.realpath(self.session.folder):
            return   # the latched topic repeats the session already open: keep the operator's plan
        if folder and os.path.isdir(folder):
            self.log(f"sesi scan baru: {folder}")
            self._load_session(folder)
            self.tabs.setCurrentIndex(2)

    def _on_service_result(self, name: str, ok: bool, message: str) -> None:
        self.log(f"{'OK' if ok else 'GAGAL'} {name}: {message}")
        if not ok and name in ("/smm/massage/start", "/smm/scan/start", "/smm/arm/calibrate",
                               "/smm_massage/set_parameters"):
            self._warn(f"{name}: {message}")

    # ================================================================ actions
    def _estop(self) -> None:
        self.ros.estop()
        self.log("E-STOP software dikirim")

    def _calibrate(self, joint: int) -> None:
        """joint 1..6 = only that joint, 0 = all stages (the node refuses until verified)."""
        try:
            path = self.cfg.resolve(self.cfg["arm"].get("robot_params_file", "ar4_robot_params.yaml"))
            params, stages, offsets = load_robot_params(path)
        except (OSError, ValueError, KeyError) as e:
            self._warn(f"ar4_robot_params.yaml tidak valid: {e}")
            return
        joints = [joint] if joint else [j for st in stages for j in st]
        lines = [f"J{j}: motor_dir={params.motor_dir[j - 1]} cal_dir={params.cal_dir[j - 1]} "
                 f"(DIR {limit_search_dir(params, j)}), offset {offsets[j - 1]:g}°" for j in joints]
        what = f"joint J{joint} saja" if joint else f"semua joint, tahap {stages}"
        msg = (f"Kalibrasi {what}.\n\n" + "\n".join(lines) + "\n\n"
               "Joint akan berputar MENCARI limit switch-nya dan baru berhenti saat switch tertekan.\n"
               "Jika joint bergerak MENJAUHI switch: tekan E-stop FISIK segera.\n\n"
               "Pastikan nilai di atas sama dengan HMI AR4 (ARconfig.json), tangan di E-stop.\nLanjutkan?")
        if QMessageBox.warning(self, "Kalibrasi limit switch", msg, QMessageBox.Yes | QMessageBox.No,
                               QMessageBox.No) != QMessageBox.Yes:
            return
        self.ros.set_params("smm_massage", {"calibrate_joint": int(joint)})
        QTimer.singleShot(300, lambda: self.ros.call("/smm/arm/calibrate"))

    def _move_gantry(self, axis: str = "") -> None:
        """axis "" = X and Y together, "x" / "y" = only that axis (the other keeps its position)."""
        tx, ty = self.sp_gx.value(), self.sp_gy.value()
        if axis:
            if self._gantry_xy is None:
                self._warn("belum ada posisi gantry (/current_position): ESP32 terhubung?")
                return
            cx, cy = self._gantry_xy
            tx, ty = (tx, cy) if axis == "x" else (cx, ty)
        st = self._gantry_status
        if st is not None and st.valid and not st.homed:
            ok = QMessageBox.question(
                self, "smm_pijat",
                "Gantry belum homing: angka X/Y belum mengacu ke limit switch (0 = posisi saat ESP32 menyala).\n"
                "Gerakkan tetap? Pakai hanya untuk uji arah dengan jarak kecil.") == QMessageBox.Yes
            if not ok:
                return
        self.ros.move_gantry(tx, ty, self.sp_gv.value())

    def _on_gantry_status(self, st) -> None:
        self._gantry_status = st
        if not st.valid:
            self.lbl_homing.setText("homing: belum dilakukan sejak GUI dibuka (firmware asli tidak "
                                    "melaporkan status homing) - klik Homing gantry")
            self.lbl_homing.setStyleSheet("color: #b26a00;")
            self.lbl_homing.setToolTip("")
            self.lbl_switch.setText("limit switch: tidak dilaporkan firmware")
            return
        if st.homing:
            text, style = "homing: BERJALAN...", "color: #b26a00; font-weight: bold;"
        elif st.homing_failed:
            text, style = "homing: GAGAL - switch tidak ditemukan", "color: #c62828; font-weight: bold;"
        elif st.homed:
            text, style = "homing: OK (posisi mengacu limit switch)", "color: #2e7d32; font-weight: bold;"
        else:
            text, style = "homing: BELUM - klik Homing gantry", "color: #c62828; font-weight: bold;"
        if st.inferred:
            # original firmware: the PC watched /calibrate and the position
            if st.homing_failed or (not st.homed and not st.homing):
                text = text.split(" - ")[0] + " - " + st.note
            if text != self.lbl_homing.text():
                self.log("gantry " + text)
            self.lbl_homing.setText(text)
            self.lbl_homing.setStyleSheet(style)
            self.lbl_homing.setToolTip(
                "Firmware asli tidak mengirim status homing; GUI menyimpulkannya dari perintah /calibrate\n"
                "dan gerak /current_position (selesai = berhenti tepat di home).\n"
                "Gagal: cek arah gerak (Gerakkan gantry -50 mm harus menuju switch) dan kabel switch.")
            self.lbl_switch.setText("limit switch: tidak dilaporkan firmware")
            return
        if text != self.lbl_homing.text():
            self.log("gantry " + text)
        self.lbl_homing.setText(text)
        self.lbl_homing.setStyleSheet(style)
        self.lbl_homing.setToolTip(
            "Homing gagal: gantry berhenti setelah sepanjang sumbu + 50 mm tanpa menyentuh switch,\n"
            "atau X1 dan X2 tidak menyentuh switch bersamaan (selisih > 20 mm).\n"
            "Cek: arah gerak (Gerakkan gantry -50 mm harus menuju switch) dan indikator switch di bawah\n"
            "(tekan switch dengan tangan -> harus 'tertekan')." if st.homing_failed else "")
        dot = lambda on: "● tertekan" if on else "○ lepas"
        self.lbl_switch.setText(f"limit switch: X1 {dot(st.x1_switch)}   X2 {dot(st.x2_switch)}   "
                                f"Y {dot(st.y_switch)}")

    def _start_scan(self) -> None:
        if self.sp_s1.value() == self.sp_s0.value():
            self._warn("mulai dan akhir scan sama")
            return
        self.ros.set_params("smm_scanner", {"scan_start_mm": self.sp_s0.value(),
                                            "scan_end_mm": self.sp_s1.value(),
                                            "scan_speed_mm_s": self.sp_sv.value()})
        QTimer.singleShot(300, lambda: self.ros.call("/smm/scan/start"))

    def _refresh_sessions(self) -> None:
        self.list_sessions.clear()
        for folder in list_sessions(self.cfg.data_dir):
            it = QListWidgetItem(os.path.basename(folder))
            it.setData(Qt.UserRole, folder)
            self.list_sessions.addItem(it)

    def _load_selected_session(self) -> None:
        it = self.list_sessions.currentItem()
        if it is None:
            self._warn("pilih sesi dulu")
            return
        self._load_session(it.data(Qt.UserRole))

    def _load_session(self, folder: str) -> None:
        try:
            self.session = load_session(folder)
        except (OSError, KeyError, ValueError) as e:
            self._warn(f"gagal memuat sesi {folder}: {e}")
            return
        self.plan = None
        self.cb_pano.setEnabled(self.session.panorama is not None)
        self.arm_view.set_model(self.session.model, self.session.heightmap_rgb())
        self._show_session()
        self._fill_tasks()
        self.tabs.setCurrentIndex(2)
        self.log(f"sesi dimuat: {self.session.name}")

    def _show_session(self) -> None:
        s = self.session
        if s is None:
            return
        self.lbl_session.setText(f"sesi: {s.name}")
        self.body_view.show_model(s.model, s.panorama, self.cb_pano.isChecked())
        self.body_view.show_plan(self.plan)
        self.lbl_body.setText("\n".join(describe(s.model)[:1] + describe(s.model)[9:]))

    def _import_pcd(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "Impor point cloud", os.path.expanduser("~"),
                                              "PCD (*.pcd)")
        if not path:
            return
        segmented = os.path.basename(path).startswith("body_")
        try:
            s = import_cloud(path, self.cfg.data_dir,
                             body_params_from(self.cfg["body"], {"detect_bed": not segmented}))
        except (BodyModelError, OSError, ValueError) as e:
            self._warn(f"impor gagal: {e}")
            return
        self._refresh_sessions()
        self._load_session(s.folder)

    def _flip_head(self) -> None:
        if self.session is None:
            return
        self.session.model.flip_head()
        self.session.save_model()
        self.log(f"arah kepala dibalik: sekarang {self.session.model.head_at}")
        self._regenerate_if_planned()
        self._show_session()

    def _on_landmark_moved(self, name: str, x: float) -> None:
        if self.session is None:
            return
        self.session.model.set_landmark(name, x)
        if not self.session.model.landmark_order_ok():
            self.log("! urutan landmark tidak lagi kepala -> kaki; periksa garis landmark")
        self.session.save_model()
        self.log(f"landmark {name} -> x={x:.0f} mm")
        self._regenerate_if_planned()
        self._show_session()

    # ---------------------------------------------------------------- templates / plan
    def _reload_templates(self) -> None:
        s = self.cfg["safety"]
        self.templates, errors = list_templates(templates_dir(), float(s["max_depth_mm"]),
                                                float(s["force_limit_n"]))
        checked = {self.list_tpl.item(i).data(Qt.UserRole) for i in range(self.list_tpl.count())
                   if self.list_tpl.item(i).checkState() == Qt.Checked}
        self.list_tpl.clear()
        for t in self.templates:
            it = QListWidgetItem(f"{t.name}  —  {t.description}")
            it.setData(Qt.UserRole, t.key)
            it.setFlags(it.flags() | Qt.ItemIsUserCheckable)
            it.setCheckState(Qt.Checked if t.key in checked else Qt.Unchecked)
            self.list_tpl.addItem(it)
        for e in errors:
            self.log(f"! template rusak: {e}")

    def _selected_templates(self) -> List:
        by_key = {t.key: t for t in self.templates}
        return [by_key[self.list_tpl.item(i).data(Qt.UserRole)] for i in range(self.list_tpl.count())
                if self.list_tpl.item(i).checkState() == Qt.Checked]

    def _generate(self) -> None:
        if self.session is None:
            self._warn("muat sesi scan dulu (tab Scan)")
            return
        tpls = self._selected_templates()
        if not tpls:
            self._warn("centang minimal satu template")
            return
        s = self.cfg["safety"]
        self.plan, warns = generate_plan(tpls, self.session.model, float(s["max_depth_mm"]),
                                         float(s["force_limit_n"]),
                                         float(self.cfg["body"].get("max_neighbor_mm", 30.0)),
                                         session=self.session.folder)
        for w in warns:
            self.log("! " + w)
        self.log(f"rencana dibuat: {len(self.plan.tasks)} langkah dari {[t.key for t in tpls]}")
        self._fill_tasks()
        self.body_view.show_plan(self.plan)

    def _regenerate_if_planned(self) -> None:
        if self.plan is not None and self._selected_templates():
            self.log("rencana dibuat ulang dari template (geseran manual direset)")
            self._generate()

    def _fill_tasks(self) -> None:
        tbl = self.tbl_tasks
        tbl.blockSignals(True)
        tbl.setRowCount(0)
        if self.plan:
            for i, t in enumerate(self.plan.tasks):
                tbl.insertRow(i)
                en = QTableWidgetItem()
                en.setFlags(Qt.ItemIsUserCheckable | Qt.ItemIsEnabled | Qt.ItemIsSelectable)
                en.setCheckState(Qt.Checked if t.enabled else Qt.Unchecked)
                tbl.setItem(i, 0, en)
                name = QTableWidgetItem(t.title)
                name.setToolTip(t.title)
                name.setFlags(Qt.ItemIsEnabled | Qt.ItemIsSelectable)
                tbl.setItem(i, 1, name)
                tech = QTableWidgetItem(f"{SHORT_TECH.get(t.technique, t.technique)} ({len(t.geometry())})")
                tech.setToolTip(TECHNIQUE_LABELS.get(t.technique, t.technique))
                tech.setFlags(Qt.ItemIsEnabled | Qt.ItemIsSelectable)
                tbl.setItem(i, 2, tech)
                for c, (_, key) in enumerate(EDIT_COLS):
                    key = key or REPEAT_KEY[t.technique]
                    tbl.setItem(i, 3 + c, QTableWidgetItem(str(t.params.get(key))))
        tbl.blockSignals(False)

    def _on_task_edited(self, item: QTableWidgetItem) -> None:
        if self.plan is None:
            return
        t = self.plan.tasks[item.row()]
        col = item.column()
        if col == 0:
            t.enabled = item.checkState() == Qt.Checked
        elif col >= 3:
            key = EDIT_COLS[col - 3][1] or REPEAT_KEY[t.technique]
            try:
                val = float(item.text())
                t.params[key] = int(val) if key in ("cycles", "circles", "passes") else val
            except ValueError:
                self._warn(f"nilai {item.text()!r} bukan angka")
                self._fill_tasks()
                return
        self.body_view.show_plan(self.plan, item.row())

    def _on_task_selected(self) -> None:
        rows = self.tbl_tasks.selectionModel().selectedRows()
        if rows and self.plan:
            self.body_view.show_plan(self.plan, rows[0].row())

    def _current_row(self) -> Optional[int]:
        rows = self.tbl_tasks.selectionModel().selectedRows()
        return rows[0].row() if rows else None

    def _shift_task(self) -> None:
        i = self._current_row()
        if i is None or self.plan is None or self.session is None:
            self._warn("pilih langkah di tabel dulu")
            return
        model = self.session.model
        mnb = float(self.cfg["body"].get("max_neighbor_mm", 30.0))

        def z_fn(x, y):
            p = model.surface_point(x, y, mnb)
            return None if p is None else float(p[2])
        try:
            self.plan.tasks[i] = self.plan.tasks[i].shifted(self.sp_dx.value(), self.sp_dy.value(), z_fn)
        except PlanError as e:
            self._warn(str(e))
            return
        self.plan.reindex()
        self.log(f"langkah {i + 1} digeser ΔX={self.sp_dx.value():.0f} ΔY={self.sp_dy.value():.0f} mm")
        self._fill_tasks()
        self.tbl_tasks.selectRow(i)

    def _move_task(self, d: int) -> None:
        i = self._current_row()
        if i is None or self.plan is None:
            return
        j = i + d
        if not 0 <= j < len(self.plan.tasks):
            return
        t = self.plan.tasks
        t[i], t[j] = t[j], t[i]
        self.plan.reindex()
        self._fill_tasks()
        self.tbl_tasks.selectRow(j)

    def _save_plan(self) -> None:
        if self.plan is None or self.session is None:
            self._warn("buat rencana dulu")
            return
        s = self.cfg["safety"]
        try:
            self.plan.validate(float(s["max_depth_mm"]), float(s["force_limit_n"]))
        except PlanError as e:
            self._warn(f"rencana tidak valid: {e}")
            return
        path = os.path.join(self.session.plans_dir(), f"plan_{time.strftime('%Y%m%d_%H%M%S')}.json")
        self.plan.save(path)
        self.ros.publish_plan(path)
        self.arm_view.set_plan(self.plan)
        self.log(f"rencana disimpan & dikirim: {path}")
        self.lbl_plan.setText(f"rencana: {path}")
        self.tabs.setCurrentIndex(3)

    def _toggle_contact(self, checked: bool) -> None:
        if checked:
            ok = QMessageBox.question(
                self, "Mode kontak nyata",
                "Lengan AKAN menyentuh tubuh pasien.\n\n"
                "Lanjutkan hanya jika:\n• dry-run di udara sudah terbukti benar\n"
                "• load cell sudah dikalibrasi\n• E-stop fisik terjangkau\n\nAktifkan mode kontak?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if ok != QMessageBox.Yes:
                self.cb_contact.setChecked(False)
                return
        self.ros.set_params("smm_massage", {"dry_run": not checked})

    def _start_massage(self) -> None:
        mode = "DRY-RUN (di udara)" if self._dry_run else "KONTAK NYATA"
        if QMessageBox.question(self, "Mulai pijat", f"Mulai sesi pijat dalam mode {mode}?",
                                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) == QMessageBox.Yes:
            self.arm_view.clear_trace()
            self.ros.call("/smm/massage/start")

    def _set_plan_ready(self, ready: bool) -> None:
        if ready != self._plan_ready:
            self._plan_ready = ready
            self.btn_start.setEnabled(ready)
            self.lbl_howto.setVisible(not ready)

    def closeEvent(self, ev) -> None:
        self.ros.shutdown()
        super().closeEvent(ev)
        QApplication.instance().quit()


def main(argv=None):
    parser = argparse.ArgumentParser(description="GUI Smart Massage Machine")
    parser.add_argument("--config", default=None, help="hardware.yaml (default: terpasang)")
    args, qt_args = parser.parse_known_args(argv if argv is not None else sys.argv[1:])
    cfg = load_config(args.config)
    app = QApplication([sys.argv[0]] + [a for a in qt_args if not a.startswith("--ros-args")])
    app.setStyleSheet(STYLE)
    win = MainWindow(cfg)
    win.show()
    # Ctrl+C / SIGTERM (ros2 launch) must close the window: Qt's event loop blocks
    # Python signal handlers, so wake the interpreter regularly with a timer.
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: win.close())
    wake = QTimer()
    wake.timeout.connect(lambda: None)
    wake.start(200)
    code = app.exec_()
    win.ros.shutdown()
    sys.exit(code)
