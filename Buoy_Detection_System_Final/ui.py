"""Maritime Ground Control Station (PySide6) untuk Buoy Detection System.

Seluruh keputusan thruster ada di ControlCore (control_core.py) - modul ini hanya
menampilkan status dan meneruskan aksi operator (ARM/DISARM/AUTO/MANUAL/E-STOP).
"""
from __future__ import annotations
from pathlib import Path
from PySide6.QtCore import QUrl
from PySide6.QtWebEngineWidgets import QWebEngineView
from PySide6.QtWebEngineCore import QWebEngineSettings

import html
import time
from datetime import datetime

import cv2
from PySide6.QtCore import QSize, Qt, QTimer
from PySide6.QtGui import QCloseEvent, QImage, QKeySequence, QPixmap, QShortcut
from PySide6.QtWidgets import (
    QScrollArea, QComboBox, QFrame, QGridLayout, QHBoxLayout, QLabel, QMainWindow, QMessageBox,
    QPushButton, QSlider, QTextEdit, QVBoxLayout, QWidget,
)

from camera_manager import CameraManager
from config import (
    AVAILABLE_IMAGE_SIZES, CAMERA_STALE_S, CAPTURES_DIR, DEFAULT_CONFIDENCE, DEFAULT_IMAGE_SIZE,
    FRONT_CAMERA_INDEX, MAVLINK_CONNECTION, MODEL_PATH, REAR_CAMERA_INDEX, STARTUP_THRUST_PERCENT,
    STEERING_OUTPUT_ENABLED, THRUST_LIMIT_PERCENT, VEHICLE_MODE,
)
from control_core import MODE_AUTO, MODE_MANUAL, ControlCore
from decision import FORWARD, GUIDE_CENTER, GUIDE_LEFT, GUIDE_RIGHT, NEUTRAL, REVERSE
from widgets import (
    AMBER, BG, BORDER, CYAN, GREEN, MUTED, PANEL, PANEL_2, RED, TEXT,
    ArtificialHorizon, BidirectionalBar, Chip, Compass, DofCard,
)
from worker import DetectionWorker

ROLES = ("front", "rear")
ROLE_TITLES = {"front": "KAMERA DEPAN", "rear": "KAMERA BELAKANG"}
NOT_USED = -1
LEVEL_COLORS = {"INFO": "#cbd5e1", "WARNING": AMBER, "ERROR": RED, "SUCCESS": GREEN}

APP_STYLE = f"""
QWidget {{ background-color: {BG}; color: {TEXT}; font-family: 'Segoe UI'; font-size: 10pt; }}
QFrame#header {{ background: {PANEL}; border: 1px solid {BORDER}; border-radius: 12px; }}
QFrame#panel, QFrame#videoPanel {{ background: {PANEL}; border: 1px solid {BORDER}; border-radius: 12px; }}
QFrame#videoPanel {{ background: #09090b; }}
QFrame#dofCard, QFrame#card {{ background: {PANEL_2}; border: 1px solid {BORDER}; border-radius: 9px; }}
QLabel {{ background: transparent; }}
QLabel#appTitle {{ font-size: 15pt; font-weight: 800; letter-spacing: 2px; color: {TEXT}; }}
QLabel#subtitle {{ color: {MUTED}; font-size: 8pt; }}
QLabel#sectionTitle {{ color: {CYAN}; font-size: 8pt; font-weight: 800; letter-spacing: 2px; }}
QLabel#metricLabel {{ color: {MUTED}; font-size: 8pt; font-weight: 700; letter-spacing: 1px; }}
QLabel#dofValue {{ font-size: 14pt; font-weight: 800; }}
QLabel#smallInfo {{ color: {MUTED}; font-size: 8pt; }}
QLabel#tag {{ font-size: 7pt; font-weight: 800; }}
QLabel#chip {{ background: {PANEL_2}; border: 1px solid {BORDER}; border-radius: 8px; padding: 4px 10px; }}
QLabel#bigDecision {{ font-size: 24pt; font-weight: 900; letter-spacing: 1px; }}
QLabel#badge {{ border-radius: 8px; padding: 4px 12px; font-weight: 800; }}
QLabel#videoPlaceholder {{ color: #52525b; font-size: 12pt; font-weight: 700; }}
QPushButton {{ background: #1f1f24; color: {TEXT}; border: 1px solid #3f3f46; border-radius: 8px; padding: 8px 12px; font-weight: 700; }}
QPushButton:hover {{ background: #27272e; }}
QPushButton:disabled {{ color: #52525b; background: #121215; border-color: #202024; }}
QPushButton:checked {{ background: #431407; border-color: {CYAN}; }}
QPushButton#armBtn {{ background: #0f5a43; border-color: #1f9a73; }}
QPushButton#armBtn:hover {{ background: #137354; }}
QPushButton#disarmBtn {{ background: #6b3b14; border-color: #b4691f; }}
QPushButton#autoBtn:checked {{ background: #0f766e; border-color: {GREEN}; }}
QPushButton#estopBtn {{ background: #b3122c; border: 2px solid #ff6b81; border-radius: 10px; font-size: 12pt; font-weight: 900; padding: 8px 18px; }}
QPushButton#estopBtn:hover {{ background: #d11a38; }}
QPushButton#resetBtn {{ background: #7c5a05; border-color: {AMBER}; }}
QComboBox {{ background: #0f0f12; border: 1px solid #3f3f46; border-radius: 7px; padding: 5px; min-height: 18px; }}
QComboBox QAbstractItemView {{ background: {PANEL_2}; selection-background-color: #c2410c; }}
QSlider::groove:horizontal {{ height: 6px; background: #27272a; border-radius: 3px; }}
QSlider::handle:horizontal {{ background: {CYAN}; width: 16px; margin: -5px 0; border-radius: 8px; }}
QTextEdit {{ background: #09090b; border: 1px solid {BORDER}; border-radius: 8px; font-family: Consolas, 'Courier New', monospace; font-size: 8.5pt; }}
"""


def _badge(label: QLabel, text: str, color: str) -> None:
    label.setText(text)
    label.setStyleSheet(f"background:{color}33; color:{color}; border:1px solid {color}; border-radius:8px; "
                        f"padding:4px 12px; font-weight:800;")


def _panel(title: str) -> tuple[QFrame, QVBoxLayout]:
    frame = QFrame(objectName="panel")
    lay = QVBoxLayout(frame)
    lay.setContentsMargins(12, 10, 12, 10)
    lay.setSpacing(6)
    lay.addWidget(QLabel(title, objectName="sectionTitle"))
    return frame, lay


class MainWindow(QMainWindow):
    def __init__(self, core: ControlCore | None = None) -> None:
        super().__init__()
        self.setWindowTitle("BUOY DETECTION SYSTEM · Maritime GCS")
        self.setMinimumSize(QSize(1280, 780))
        self.resize(1680, 960)
        self.setStyleSheet(APP_STYLE)

        self.core = core or ControlCore(thrust_percent=STARTUP_THRUST_PERCENT)
        self.workers: dict[str, DetectionWorker | None] = {r: None for r in ROLES}
        self.last_images: dict[str, QImage | None] = {r: None for r in ROLES}
        self.role_errors: dict[str, str] = {}
        self.camera_messages: dict[str, str] = {}
        self.closing = False
        self.link_requested = False
        self._last_snap: dict | None = None

        self._build()
        self._refresh_model_path_status()
        QTimer.singleShot(300, self.refresh_cameras)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(100)       # 10 Hz: core.tick() + refresh tampilan

        for key in (Qt.Key.Key_Escape, Qt.Key.Key_Space):   # E-STOP di mana pun fokusnya
            sc = QShortcut(QKeySequence(key), self)
            sc.setContext(Qt.ShortcutContext.ApplicationShortcut)
            sc.activated.connect(self.emergency_stop)

    # ================================================================ layout
    def _build(self) -> None:
        root = QWidget()
        v = QVBoxLayout(root)
        v.setContentsMargins(14, 12, 14, 10)
        v.setSpacing(8)
        v.addWidget(self._build_header())

        body = QHBoxLayout()
        body.setSpacing(10)
        body.addLayout(self._build_left(), 1)
        body.addWidget(self._build_right())
        v.addLayout(body, 1)
        v.addWidget(self._build_log())
        self.setCentralWidget(root)

    # ---- header
    def _build_header(self) -> QFrame:
        header = QFrame(objectName="header")
        col = QVBoxLayout(header)
        col.setContentsMargins(14, 8, 14, 8)
        col.setSpacing(6)

        row1 = QHBoxLayout()
        tb = QVBoxLayout()
        tb.setSpacing(0)
        tb.addWidget(QLabel("BUOY DETECTION SYSTEM", objectName="appTitle"))
        tb.addWidget(QLabel("AUTONOMOUS SURFACE VEHICLE · PX4 · YOLO", objectName="subtitle"))
        row1.addLayout(tb)
        row1.addSpacing(18)
        self.chips = {k: Chip(k) for k in ("PIXHAWK", "MAVLINK", "FLIGHT MODE", "ARM", "STATE", "BATTERY", "VOLTAGE", "CAMERA FPS", "TIME")}
        for chip in self.chips.values():
            row1.addWidget(chip)
        row1.addStretch(1)
        col.addLayout(row1)

        row2 = QHBoxLayout()
        row2.setSpacing(8)
        self.connect_btn = QPushButton("⟳ CONNECT PIXHAWK")
        self.connect_btn.clicked.connect(self.toggle_link)
        self.arm_btn = QPushButton("ARM", objectName="armBtn")
        self.arm_btn.clicked.connect(self.arm_vehicle)
        self.disarm_btn = QPushButton("DISARM", objectName="disarmBtn")
        self.disarm_btn.clicked.connect(self.core.request_disarm)
        self.manual_btn = QPushButton("MANUAL")
        self.manual_btn.setCheckable(True)
        self.manual_btn.setChecked(True)
        self.manual_btn.clicked.connect(lambda: self.set_mode(MODE_MANUAL))
        self.auto_btn = QPushButton("AUTO", objectName="autoBtn")
        self.auto_btn.setCheckable(True)
        self.auto_btn.clicked.connect(lambda: self.set_mode(MODE_AUTO))
        for b in (self.connect_btn, self.arm_btn, self.disarm_btn, self.manual_btn, self.auto_btn):
            row2.addWidget(b)
        self.mode_note = QLabel("", objectName="smallInfo")
        row2.addWidget(self.mode_note, 1)
        self.reset_btn = QPushButton("RESET E-STOP", objectName="resetBtn")
        self.reset_btn.clicked.connect(self.core.reset_estop)
        self.reset_btn.hide()
        row2.addWidget(self.reset_btn)
        self.estop_btn = QPushButton("⛔ EMERGENCY STOP  (Esc / Space)", objectName="estopBtn")
        self.estop_btn.setMinimumWidth(300)
        self.estop_btn.clicked.connect(self.emergency_stop)
        row2.addWidget(self.estop_btn)
        col.addLayout(row2)
        return header

    # ---- kiri: kamera
    def _build_left(self) -> QVBoxLayout:
        left = QVBoxLayout()
        left.setSpacing(8)

        cam_panel = QFrame(objectName="videoPanel")
        cv = QVBoxLayout(cam_panel)
        cv.setContentsMargins(10, 8, 10, 8)
        top = QHBoxLayout()
        top.addWidget(QLabel("LIVE CAMERA", objectName="sectionTitle"))
        self.cam_stats = QLabel("Detections: 0   ·   Status: kamera mati", objectName="smallInfo")
        top.addWidget(self.cam_stats)
        top.addStretch(1)
        top.addWidget(QLabel("Tampilan", objectName="smallInfo"))
        self.view_combo = QComboBox()
        self.view_combo.addItem("Depan", "front")
        self.view_combo.addItem("Belakang", "rear")
        self.view_combo.addItem("Keduanya", "both")
        self.view_combo.currentIndexChanged.connect(self._apply_view)
        top.addWidget(self.view_combo)
        cv.addLayout(top)

        vids = QHBoxLayout()
        vids.setSpacing(8)
        self.video_labels: dict[str, QLabel] = {}
        self.video_titles: dict[str, QLabel] = {}
        self.video_boxes: dict[str, QWidget] = {}
        for role in ROLES:
            box = QWidget()
            bl = QVBoxLayout(box)
            bl.setContentsMargins(0, 0, 0, 0)
            bl.setSpacing(2)
            t = QLabel(f"{ROLE_TITLES[role]} · OFF", objectName="smallInfo")
            lab = QLabel("NO CAMERA", objectName="videoPlaceholder")
            lab.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lab.setMinimumSize(360, 270)
            lab.setStyleSheet("background:#09090b; border-radius:8px;")
            bl.addWidget(t)
            bl.addWidget(lab, 1)
            self.video_titles[role], self.video_labels[role], self.video_boxes[role] = t, lab, box
            vids.addWidget(box, 1)
        cv.addLayout(vids, 1)
        self.guidance_strip = QLabel("", objectName="smallInfo")
        cv.addWidget(self.guidance_strip)
        left.addWidget(cam_panel, 1)
        self._apply_view()

        # kontrol kamera & deteksi
        ctrl = QFrame(objectName="panel")
        g = QGridLayout(ctrl)
        g.setContentsMargins(12, 8, 12, 8)
        g.setHorizontalSpacing(10)
        self.camera_combos: dict[str, QComboBox] = {}
        for i, role in enumerate(ROLES):
            g.addWidget(QLabel(ROLE_TITLES[role].title(), objectName="smallInfo"), 0, i)
            c = QComboBox()
            c.setMinimumWidth(190)
            self.camera_combos[role] = c
            g.addWidget(c, 1, i)
        self.refresh_btn = QPushButton("↻ Refresh")
        self.refresh_btn.clicked.connect(self.refresh_cameras)
        self.start_btn = QPushButton("▶ Start Detection", objectName="armBtn")
        self.start_btn.clicked.connect(self.start_detection)
        self.stop_btn = QPushButton("■ Stop", objectName="disarmBtn")
        self.stop_btn.clicked.connect(self.stop_detection)
        self.stop_btn.setEnabled(False)
        self.capture_btn = QPushButton("◎ Capture")
        self.capture_btn.clicked.connect(self.capture_image)
        self.capture_btn.setEnabled(False)
        g.addWidget(self.refresh_btn, 1, 2)
        g.addWidget(self.start_btn, 1, 3)
        g.addWidget(self.stop_btn, 1, 4)
        g.addWidget(self.capture_btn, 1, 5)
        self.conf_label = QLabel(f"Confidence {int(DEFAULT_CONFIDENCE * 100)}%", objectName="smallInfo")
        g.addWidget(self.conf_label, 0, 6)
        self.conf_slider = QSlider(Qt.Orientation.Horizontal)
        self.conf_slider.setRange(10, 95)
        self.conf_slider.setValue(int(DEFAULT_CONFIDENCE * 100))
        self.conf_slider.valueChanged.connect(self._on_conf)
        g.addWidget(self.conf_slider, 1, 6)
        g.addWidget(QLabel("Input size", objectName="smallInfo"), 0, 7)
        self.size_combo = QComboBox()
        for s in AVAILABLE_IMAGE_SIZES:
            self.size_combo.addItem(f"{s}", s)
        self.size_combo.setCurrentIndex(max(0, self.size_combo.findData(DEFAULT_IMAGE_SIZE)))
        self.size_combo.currentIndexChanged.connect(self._on_settings)
        g.addWidget(self.size_combo, 1, 7)
        self.model_label = QLabel("MODEL: -", objectName="smallInfo")
        self.model_label.setWordWrap(True)
        g.addWidget(self.model_label, 2, 0, 1, 8)
        left.addWidget(ctrl)
        return left

    # ---- kanan: 6-DOF, navigasi, thruster
    def _build_right(self) -> QWidget:
        inner = QWidget()
        inner.setObjectName("rightInner")
        v = QVBoxLayout(inner)
        v.setContentsMargins(0, 0, 6, 0)
        v.setSpacing(8)

        # 6-DOF
        dof, dv = _panel("6-DOF TELEMETRY")
        inst = QHBoxLayout()
        self.horizon = ArtificialHorizon()
        self.compass = Compass()
        inst.addWidget(self.horizon)
        inst.addWidget(self.compass)
        dv.addLayout(inst)
        self.att_label = QLabel("Roll N/A · Pitch N/A · Yaw N/A", objectName="smallInfo")
        dv.addWidget(self.att_label)
        grid = QGridLayout()
        grid.setSpacing(6)
        self.cards = {
            "roll": DofCard("ROLL", "kanan ↓", "kiri ↓", 45),
            "pitch": DofCard("PITCH", "hidung ↑", "hidung ↓", 30),
            "yaw": DofCard("YAW", "", "", 180),
            "surge": DofCard("SURGE", "maju", "mundur", 2),
            "sway": DofCard("SWAY", "kanan", "kiri", 2),
            "heave": DofCard("HEAVE", "naik", "turun", 2),
        }
        for i, key in enumerate(("surge", "sway", "heave", "roll", "pitch", "yaw")):
            grid.addWidget(self.cards[key], i // 3, i % 3)
        dv.addLayout(grid)
        self.dof_note = QLabel("MEAS = dibaca langsung dari estimator PX4 · EST = estimasi (bukan pengukuran langsung)",
                               objectName="smallInfo")
        self.dof_note.setWordWrap(True)
        dv.addWidget(self.dof_note)
        v.addWidget(dof)

        # Navigasi
        nav, nv = _panel("AUTONOMOUS NAVIGATION")
        self.decision_label = QLabel("STOP", objectName="bigDecision")
        nv.addWidget(self.decision_label)
        self.guidance_label = QLabel("Panduan arah: -", objectName="smallInfo")
        nv.addWidget(self.guidance_label)
        self.pos_bar = BidirectionalBar(1.0)
        self.pos_bar.neg_color = self.pos_bar.pos_color
        nv.addWidget(self.pos_bar)
        self.nav_info = QLabel("", objectName="smallInfo")
        self.nav_info.setWordWrap(True)
        nv.addWidget(self.nav_info)
        self.map_view = QWebEngineView()
        self.map_view.settings().setAttribute(QWebEngineSettings.WebAttribute.LocalContentCanAccessRemoteUrls, True)
        self.map_view.setMinimumHeight(220)
        self.map_view.load(QUrl.fromLocalFile(str(Path(__file__).resolve().parent / "map_leaflet.html")))
        nv.addWidget(self.map_view)
        v.addWidget(nav)

        # Thruster
        th, tv = _panel("THRUSTER MONITOR")
        tv.addWidget(QLabel("Nilai = COMMANDED (perintah dikirim), BUKAN feedback terukur dari ESC/motor", objectName="smallInfo"))
        row = QHBoxLayout()
        self.thr_badge = QLabel("DISARMED", objectName="badge")
        row.addWidget(self.thr_badge)
        row.addStretch(1)
        self.arm_badge = QLabel("DISARMED", objectName="badge")
        row.addWidget(self.arm_badge)
        tv.addLayout(row)
        self.thr_bar = BidirectionalBar(1.0)
        self.thr_bar.setFixedHeight(18)
        tv.addWidget(self.thr_bar)
        self.thr_info = QLabel("", objectName="smallInfo")
        self.thr_info.setWordWrap(True)
        tv.addWidget(self.thr_info)
        trow = QHBoxLayout()
        trow.addWidget(QLabel("Tenaga", objectName="smallInfo"))
        self.thrust_slider = QSlider(Qt.Orientation.Horizontal)
        self.thrust_slider.setRange(0, int(THRUST_LIMIT_PERCENT))
        self.thrust_slider.setValue(int(STARTUP_THRUST_PERCENT))
        self.thrust_slider.valueChanged.connect(self._on_thrust)
        self.thrust_label = QLabel(f"{int(STARTUP_THRUST_PERCENT)}%  (maks {int(THRUST_LIMIT_PERCENT)}%)", objectName="smallInfo")
        trow.addWidget(self.thrust_slider, 1)
        trow.addWidget(self.thrust_label)
        tv.addLayout(trow)
        mrow = QHBoxLayout()
        self.rev_btn = QPushButton("◀ MUNDUR (tahan)")
        self.fwd_btn = QPushButton("MAJU (tahan) ▶")
        self.rev_btn.pressed.connect(lambda: self._manual_press(REVERSE))
        self.fwd_btn.pressed.connect(lambda: self._manual_press(FORWARD))
        for b in (self.rev_btn, self.fwd_btn):
            b.released.connect(lambda: self._manual_press(NEUTRAL))
            mrow.addWidget(b)
        tv.addLayout(mrow)
        v.addWidget(th)
        v.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidget(inner)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setFixedWidth(560)
        scroll.setStyleSheet("QScrollArea { background: transparent; border: none; }"
                             f"QWidget#rightInner {{ background: {BG}; }}")
        return scroll

    # ---- log
    def _build_log(self) -> QFrame:
        frame = QFrame(objectName="panel")
        lv = QVBoxLayout(frame)
        lv.setContentsMargins(12, 6, 12, 8)
        head = QHBoxLayout()
        head.addWidget(QLabel("SYSTEM LOG", objectName="sectionTitle"))
        head.addStretch(1)
        self.log_toggle = QPushButton("▼ Collapse")
        self.log_toggle.clicked.connect(self._toggle_log)
        clear = QPushButton("Clear")
        clear.clicked.connect(lambda: self.log_view.clear())
        for b in (self.log_toggle, clear):
            b.setStyleSheet("padding:3px 10px;")
            head.addWidget(b)
        lv.addLayout(head)
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.document().setMaximumBlockCount(800)
        self.log_view.setFixedHeight(110)
        lv.addWidget(self.log_view)
        return frame

    def _toggle_log(self) -> None:
        show = not self.log_view.isVisible()
        self.log_view.setVisible(show)
        self.log_toggle.setText("▼ Collapse" if show else "▲ Expand")

    def log(self, text: str, level: str = "INFO", tag: str = "SYSTEM", ts: str | None = None) -> None:
        ts = ts or datetime.now().strftime("%H:%M:%S")
        color = LEVEL_COLORS.get(level, "#cbd5e1")
        self.log_view.append(
            f"<span style='color:#71717a'>{ts}</span> <span style='color:{color}'>[{level[:4]}]</span> "
            f"<span style='color:{CYAN}'>[{html.escape(tag)}]</span> <span style='color:{color}'>{html.escape(text)}</span>"
        )

    # ================================================================ aksi operator
    def toggle_link(self) -> None:
        if self.core.link is None:
            from thruster_controller import ThrusterController

            self.core.attach_link(ThrusterController(thrust_percent=self.core.thrust_percent))
            self.log(f"Menghubungkan Pixhawk ({MAVLINK_CONNECTION}) ...", "INFO", "PX4")
        else:
            self.core.detach_link()
            self.manual_btn.setChecked(True)
        self._update_buttons()

    def arm_vehicle(self) -> None:
        ans = QMessageBox.question(
            self, "ARM thruster",
            "Pastikan tidak ada tangan/benda di dekat baling-baling.\n"
            "ARM sekarang? (thruster tetap diam sampai Anda menggerakkan manual atau mengaktifkan AUTO)")
        if ans == QMessageBox.StandardButton.Yes:
            ok, why = self.core.request_arm()
            if not ok:
                QMessageBox.warning(self, "ARM", why)

    def set_mode(self, mode: str) -> None:
        ok, why = self.core.request_mode(mode)
        if not ok:
            QMessageBox.warning(self, "Mode", f"{mode} ditolak: {why}")
        self.manual_btn.setChecked(self.core.mode == MODE_MANUAL)
        self.auto_btn.setChecked(self.core.mode == MODE_AUTO)

    def emergency_stop(self) -> None:
        self.core.emergency_stop()      # tanpa dialog konfirmasi: harus instan
        self.manual_btn.setChecked(True)
        self.auto_btn.setChecked(False)

    def _manual_press(self, cmd: str) -> None:
        self.core.set_manual_command(cmd)

    def _on_thrust(self, value: int) -> None:
        p = self.core.set_thrust_percent(value)
        self.thrust_label.setText(f"{int(p)}%  (maks {int(THRUST_LIMIT_PERCENT)}%)")

    def _on_conf(self, value: int) -> None:
        self.conf_label.setText(f"Confidence {value}%")
        self.core.set_detection_confidence(value / 100.0)
        self._on_settings()

    def _on_settings(self, *_a) -> None:
        for w in self.workers.values():
            if w is not None and w.isRunning():
                w.update_settings(self.conf_slider.value() / 100.0, int(self.size_combo.currentData()))

    def _apply_view(self) -> None:
        mode = self.view_combo.currentData()
        self.video_boxes["front"].setVisible(mode in ("front", "both"))
        self.video_boxes["rear"].setVisible(mode in ("rear", "both"))

    def _update_buttons(self) -> None:
        has = self.core.link is not None
        self.connect_btn.setText("✕ DISCONNECT" if has else "⟳ CONNECT PIXHAWK")
        for b in (self.arm_btn, self.disarm_btn, self.auto_btn, self.rev_btn, self.fwd_btn):
            b.setEnabled(has)

    # ================================================================ kamera
    def _refresh_model_path_status(self) -> None:
        if MODEL_PATH.is_file():
            self.model_label.setText(f"MODEL: {MODEL_PATH.name} ditemukan (dimuat saat Start Detection)")
        else:
            self.model_label.setText(f"MODEL: {MODEL_PATH} TIDAK ADA - preview kamera tetap jalan tanpa deteksi")

    def refresh_cameras(self) -> None:
        if any(self.workers.values()):
            return
        previous = {r: c.currentData() for r, c in self.camera_combos.items()}
        defaults = {"front": FRONT_CAMERA_INDEX, "rear": REAR_CAMERA_INDEX}
        self.refresh_btn.setEnabled(False)
        try:
            cams = CameraManager.list_available_cameras()
            for role, combo in self.camera_combos.items():
                combo.clear()
                combo.addItem("— Tidak dipakai —", NOT_USED)
                for c in cams:
                    combo.addItem(f"{c['name']} · {c['backend']}", int(c["index"]))
                wanted = previous[role] if previous[role] not in (None, NOT_USED) else defaults[role]
                idx = combo.findData(wanted)
                if idx < 0:
                    taken = {c.currentData() for r, c in self.camera_combos.items() if r != role}
                    free = [int(c["index"]) for c in cams if int(c["index"]) not in taken]
                    idx = combo.findData(free[0]) if free else 0
                combo.setCurrentIndex(idx)
            self.log(f"{len(cams)} kamera terdeteksi", "INFO" if cams else "WARNING", "CAMERA")
        except Exception as exc:
            self.log(f"Scan kamera gagal: {exc}", "ERROR", "CAMERA")
        finally:
            self.refresh_btn.setEnabled(True)

    def start_detection(self) -> None:
        if any(self.workers.values()):
            return
        sel = {r: self.camera_combos[r].currentData() for r in ROLES}
        sel = {r: i for r, i in sel.items() if i not in (None, NOT_USED)}
        if not sel:
            QMessageBox.warning(self, "Camera", "Pilih minimal satu kamera.")
            return
        if len(set(sel.values())) != len(sel):
            QMessageBox.warning(self, "Camera", "Kamera depan dan belakang tidak boleh indeks yang sama.")
            return
        self.role_errors.clear()
        self.core.decision.reset()
        for role, index in sel.items():
            w = DetectionWorker(camera_index=int(index), role=role, confidence=self.conf_slider.value() / 100.0,
                                image_size=int(self.size_combo.currentData()))
            w.frame_ready.connect(self._on_frame)
            w.stats_updated.connect(self._on_stats)
            w.model_status.connect(self._on_model_status)
            w.camera_status.connect(self._on_camera_status)
            w.error_occurred.connect(self._on_worker_error)
            w.finished.connect(lambda r=role: self._on_worker_finished(r))
            self.workers[role] = w
            self.video_titles[role].setText(f"{ROLE_TITLES[role]} · OPENING {index}")
            w.start()
        self.start_btn.setEnabled(False)
        self.stop_btn.setEnabled(True)
        self.refresh_btn.setEnabled(False)

    def stop_detection(self) -> None:
        for w in self.workers.values():
            if w is not None and w.isRunning():
                w.stop()
        self.stop_btn.setEnabled(False)

    def _on_frame(self, role: str, image: QImage) -> None:
        self.last_images[role] = image
        self._show_image(role)
        self.capture_btn.setEnabled(True)

    def _show_image(self, role: str) -> None:
        img, label = self.last_images.get(role), self.video_labels[role]
        if img is not None and label.isVisible():
            label.setPixmap(QPixmap.fromImage(img).scaled(label.size(), Qt.AspectRatioMode.KeepAspectRatio,
                                                          Qt.TransformationMode.SmoothTransformation))

    def _on_stats(self, role: str, stats: dict) -> None:
        self.core.ingest_stats(role, stats)
        self.video_titles[role].setText(
            f"{ROLE_TITLES[role]} · R {stats.get('red', 0)}  G {stats.get('green', 0)} · {float(stats.get('fps', 0)):.1f} FPS")

    def _on_model_status(self, role: str, loaded: bool, message: str) -> None:
        first = message.splitlines()[0]
        self.model_label.setText(("MODEL: " if loaded else "") + message.replace("\n", "  ·  "))
        self.log(first if loaded else message, "SUCCESS" if loaded else "ERROR", "YOLO")

    def _on_camera_status(self, role: str, message: str) -> None:
        self.camera_messages[role] = message
        if message != "CAMERA STOPPED":
            self.log(f"{ROLE_TITLES[role]}: {message}", "SUCCESS" if "CONNECTED" in message else "INFO", "CAMERA")

    def _on_worker_error(self, role: str, message: str) -> None:
        self.role_errors[role] = message
        self.log(f"{ROLE_TITLES[role]}: {message}", "ERROR", "CAMERA")

    def _on_worker_finished(self, role: str) -> None:
        w = self.workers.get(role)
        self.workers[role] = None
        if w is not None:
            w.deleteLater()
        self.core.forget_camera(role)
        self.video_titles[role].setText(f"{ROLE_TITLES[role]} · OFF")
        if self.closing or any(self.workers.values()):
            return
        self.start_btn.setEnabled(True)
        self.stop_btn.setEnabled(False)
        self.capture_btn.setEnabled(False)
        self.refresh_btn.setEnabled(True)

    def capture_image(self) -> None:
        CAPTURES_DIR.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        saved = []
        for role, w in self.workers.items():
            frame = w.get_latest_frame() if w is not None else None
            if frame is not None and cv2.imwrite(str(CAPTURES_DIR / f"buoy_{role}_{stamp}.jpg"), frame):
                saved.append(f"buoy_{role}_{stamp}.jpg")
        self.log("CAPTURE: " + ", ".join(saved) if saved else "Belum ada frame untuk disimpan", "SUCCESS" if saved else "WARNING", "CAMERA")

    # ================================================================ loop 10 Hz
    def _tick(self) -> None:
        snap = self.core.tick()
        self._last_snap = snap
        for ts, level, tag, text in self.core.pop_events():
            self.log(text, level, tag, ts)
        self.update_view(snap)

    def update_view(self, s: dict) -> None:
        st, tel = s["link"], s["telemetry"]
        state = s["state"]
        state_color = {"EMERGENCY STOP": RED, "FAILSAFE": RED, "DISCONNECTED": MUTED, "DISARMED": AMBER,
                       "THRUSTER MOVING": CYAN, "AUTO ACTIVE": GREEN, "IDLE": GREEN, "ARMED": AMBER}.get(state, TEXT)

        # header
        link_ok = bool(st and st["link_ok"])
        self.chips["PIXHAWK"].set_state("CONNECTED" if link_ok else "DISCONNECTED" if not st or not st["connected"] else "LOST",
                                        GREEN if link_ok else RED if st else MUTED)
        self.chips["MAVLINK"].set_state(f"{st['autopilot'].upper()} · {st['heartbeat_age']:.1f}s" if link_ok else "NO HEARTBEAT",
                                        GREEN if link_ok else MUTED)
        self.chips["FLIGHT MODE"].set_state(st["mode"] if link_ok else "N/A",
                                            GREEN if link_ok and st["mode"].upper() == VEHICLE_MODE else AMBER if link_ok else MUTED)
        armed = bool(st and st["armed"])
        self.chips["ARM"].set_state("ARMED" if armed else "DISARMED", AMBER if armed else GREEN if link_ok else MUTED)
        self.chips["STATE"].set_state(state, state_color)
        bv, bp = tel.get("battery_voltage"), tel.get("battery_percent")
        self.chips["VOLTAGE"].set_state(f"{bv.value:.2f} V" if bv and bv.available else "N/A", TEXT if bv and bv.available else MUTED)
        self.chips["BATTERY"].set_state(f"{bp.value:.0f}%{' (est)' if bp.kind == 'ESTIMATED' else ''}" if bp and bp.available else "N/A",
                                        TEXT if bp and bp.available else MUTED)
        fps = s["fps"]
        self.chips["CAMERA FPS"].set_state(" / ".join(f"{v:.0f}" for v in fps.values()) if fps else "OFF", TEXT if fps else MUTED)
        self.chips["TIME"].set_state(datetime.now().strftime("%H:%M:%S"), TEXT)

        # tombol
        self.manual_btn.setChecked(s["mode"] == MODE_MANUAL)
        self.auto_btn.setChecked(s["mode"] == MODE_AUTO)
        self.reset_btn.setVisible(s["estop"])
        self.mode_note.setText(
            "E-STOP TERKUNCI - tekan RESET E-STOP" if s["estop"]
            else (f"AUTO diblokir: {s['auto_block']}" if s["mode"] == MODE_MANUAL and s["auto_block"] and st else
                  "AUTO aktif: keputusan YOLO mengontrol thruster" if s["mode"] == MODE_AUTO else ""))
        self.mode_note.setStyleSheet(f"color:{RED if s['estop'] else MUTED};")
        manual_ok = s["mode"] == MODE_MANUAL and armed and not s["estop"]
        self.rev_btn.setEnabled(manual_ok)
        self.fwd_btn.setEnabled(manual_ok)
        self._update_buttons()
        if self.fwd_btn.isDown():
            self.core.set_manual_command(FORWARD)
        elif self.rev_btn.isDown():
            self.core.set_manual_command(REVERSE)

        # kamera
        cams_on = any(self.workers.values())
        status = "MODEL ERROR" if self.role_errors else ("OK" if cams_on else "kamera mati")
        self.cam_stats.setText(f"Detections: {s['total']}  (R {s['red']} / G {s['green']})   ·   FPS {' / '.join(f'{v:.0f}' for v in fps.values()) or '-'}   ·   Status: {status}")
        t = s["target"]
        self.guidance_strip.setText(
            f"Target: {t.class_name} {t.confidence * 100:.0f}% · {t.guidance} (x={t.x_norm:+.2f}) · "
            f"{'panduan saja - 1 thruster tidak bisa berbelok' if not STEERING_OUTPUT_ENABLED else 'steering aktif'}"
            if t else "Target: tidak ada deteksi valid")

        # 6-DOF
        r, p_, y = tel["roll"], tel["pitch"], tel["yaw"]
        self.horizon.set_values(r.value if r.available else None, p_.value if p_.available else None)
        self.compass.set_heading(y.value if y.available else None)
        for key in ("roll", "pitch", "yaw", "surge", "sway", "heave"):
            self.cards[key].set_field(tel.get(key), 1 if key in ("roll", "pitch", "yaw") else 2)
        self.att_label.setText(
            "Roll " + (f"{r.value:+.1f}°" if r.available else "N/A") + " · Pitch " + (f"{p_.value:+.1f}°" if p_.available else "N/A")
            + " · Yaw " + (f"{y.value:.1f}°" if y.available else "N/A"))

        # navigasi
        dec = s["decision"]
        dcolor = {"MAJU": GREEN, "MUNDUR": RED, "HOLD": AMBER}.get(dec, MUTED if dec == "STOP" else TEXT)
        self.decision_label.setText({"MAJU": "▲ MAJU", "MUNDUR": "▼ MUNDUR", "HOLD": "⏸ HOLD", "STOP": "■ STOP"}.get(dec, dec))
        self.decision_label.setStyleSheet(f"color:{dcolor};")
        if t:
            gcolor = {GUIDE_LEFT: AMBER, GUIDE_RIGHT: AMBER, GUIDE_CENTER: GREEN}.get(t.guidance, MUTED)
            self.guidance_label.setText(f"Panduan arah: <b style='color:{gcolor}'>{t.guidance}</b> (informasi, tidak dikirim ke thruster)")
            self.pos_bar.set_value(t.x_norm)
        else:
            self.guidance_label.setText("Panduan arah: -")
            self.pos_bar.set_value(None)
        thr = s["thruster"]
        self.nav_info.setText(
            f"Objek: {t.class_name if t else '-'} · Confidence: {f'{t.confidence * 100:.0f}%' if t else '-'} · "
            f"Posisi x: {f'{t.x_norm:+.2f}' if t else '-'}<br>"
            f"Mode: <b>{s['mode']}</b> · Alasan: {s['decision_reason']}<br>"
            f"Transmisi perintah: {thr['signal']} · {thr['tx_count']} paket terkirim")

        # thruster
        tcolor = {"DISARMED": AMBER, "IDLE": GREEN, "FORWARD": GREEN, "REVERSE": RED, "FAILSAFE": RED, "DISCONNECTED": MUTED}[thr["state"]]
        _badge(self.thr_badge, thr["state"], tcolor)
        _badge(self.arm_badge, "ARMED" if thr["armed"] else "DISARMED", AMBER if thr["armed"] else GREEN)
        self.thr_bar.set_value(thr["throttle_cmd"] if st else None)
        ack = st["arm_ack_result"] if st else None
        self.thr_info.setText(
            f"Commanded: <b>{thr['percent_cmd']:+.0f}%</b> · ~PWM {thr['pwm_est']} µs (perkiraan, bukan terukur)<br>"
            f"Arah: {dict(forward='MAJU', reverse='MUNDUR', neutral='NETRAL').get(st['output'], '-') if st else '-'} · "
            f"Perintah terakhir: {thr['last_command']}<br>"
            f"ESC: status tidak tersedia · Feedback: {thr['feedback']}<br>"
            f"Komunikasi: ARM {thr['arm_state']}"
            f"{' · ACK ' + ('OK' if ack == 0 else str(ack)) if ack is not None else ''}"
            f"{' · ' + thr['arm_detail'] if thr['arm_detail'] else ''}")

    # ================================================================ window
    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        for r in ROLES:
            self._show_image(r)

    def closeEvent(self, event: QCloseEvent) -> None:
        self.closing = True
        self.timer.stop()
        self.core.shutdown()           # netral + disarm + tutup link
        for w in self.workers.values():
            if w is not None and w.isRunning():
                w.stop()
        for w in self.workers.values():
            if w is not None:
                w.wait()
        event.accept()
