"""Widget kustom GCS maritim: artificial horizon, kompas, bar dua arah, kartu DOF.

Semua widget aman dipakai ketika data tidak ada (None -> tampil "N/A", tanpa crash).
"""
from __future__ import annotations

import math
from typing import Optional

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QBrush, QColor, QFont, QPainter, QPainterPath, QPen, QPolygonF
from PySide6.QtWidgets import QFrame, QHBoxLayout, QLabel, QSizePolicy, QVBoxLayout, QWidget

BG = "#0b0b0d"
PANEL = "#141417"
PANEL_2 = "#1c1c21"
BORDER = "#27272a"
CYAN = "#ff6b00"
GREEN = "#34d399"
RED = "#f43f5e"
AMBER = "#fbbf24"
TEXT = "#e5edf7"
MUTED = "#8ea3bd"
SKY = QColor("#2b6fb3")
GROUND = QColor("#7a5230")


def font(size: int, bold: bool = False) -> QFont:
    f = QFont("Segoe UI")
    f.setPointSizeF(size)
    f.setBold(bold)
    return f


class ArtificialHorizon(QWidget):
    """Roll (derajat, + = miring kanan) dan pitch (derajat, + = hidung naik)."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.roll: Optional[float] = None
        self.pitch: Optional[float] = None
        self.setMinimumSize(170, 170)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

    def set_values(self, roll: Optional[float], pitch: Optional[float]) -> None:
        if (roll, pitch) != (self.roll, self.pitch):
            self.roll, self.pitch = roll, pitch
            self.update()

    def paintEvent(self, _e) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        side = min(self.width(), self.height())
        p.translate(self.width() / 2, self.height() / 2)
        r = side / 2 - 6
        circle = QRectF(-r, -r, 2 * r, 2 * r)
        ok = self.roll is not None and self.pitch is not None

        p.save()
        path = QPainterPath()
        path.addEllipse(circle)
        p.setClipPath(path)
        if ok:
            p.rotate(-self.roll)
            ppd = r / 30.0                      # piksel per derajat pitch
            off = self.pitch * ppd
            p.fillRect(QRectF(-2 * r, -2 * r + off, 4 * r, 2 * r), SKY)
            p.fillRect(QRectF(-2 * r, off, 4 * r, 2 * r), GROUND)
            p.setPen(QPen(QColor("white"), 2))
            p.drawLine(QPointF(-2 * r, off), QPointF(2 * r, off))
            p.setFont(font(7))
            for deg in (-20, -10, 10, 20):
                y = off - deg * ppd
                w = r * (0.35 if abs(deg) == 10 else 0.5)
                p.setPen(QPen(QColor(255, 255, 255, 210), 1.5))
                p.drawLine(QPointF(-w / 2, y), QPointF(w / 2, y))
                p.drawText(QPointF(w / 2 + 4, y + 4), f"{abs(deg)}")
        else:
            p.fillRect(circle, QColor("#18181b"))
        p.restore()

        p.setPen(QPen(QColor(BORDER), 3))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawEllipse(circle)

        # skala roll (tetap)
        p.setPen(QPen(QColor(MUTED), 1.5))
        for deg in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):
            a = math.radians(deg)
            r1, r2 = r - (10 if deg % 30 == 0 else 6), r - 1
            p.drawLine(QPointF(r1 * math.sin(a), -r1 * math.cos(a)), QPointF(r2 * math.sin(a), -r2 * math.cos(a)))
        # simbol kapal (tetap)
        p.setPen(QPen(QColor(AMBER), 3))
        p.drawLine(QPointF(-r * 0.45, 0), QPointF(-r * 0.12, 0))
        p.drawLine(QPointF(r * 0.12, 0), QPointF(r * 0.45, 0))
        p.drawLine(QPointF(-r * 0.12, 0), QPointF(-r * 0.12, r * 0.08))
        p.drawLine(QPointF(r * 0.12, 0), QPointF(r * 0.12, r * 0.08))
        p.setBrush(QBrush(QColor(AMBER)))
        p.drawEllipse(QPointF(0, 0), 3, 3)
        # penunjuk roll
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QBrush(QColor(CYAN)))
        p.drawPolygon(QPolygonF([QPointF(0, -r + 2), QPointF(-6, -r + 13), QPointF(6, -r + 13)]))

        if not ok:
            p.setPen(QColor(MUTED))
            p.setFont(font(11, True))
            p.drawText(circle, Qt.AlignmentFlag.AlignCenter, "N/A")
        p.end()


class Compass(QWidget):
    """Heading 0..360 derajat, utara (N) ditandai."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.heading: Optional[float] = None
        self.setMinimumSize(170, 170)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

    def set_heading(self, heading: Optional[float]) -> None:
        if heading != self.heading:
            self.heading = heading
            self.update()

    def paintEvent(self, _e) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        side = min(self.width(), self.height())
        p.translate(self.width() / 2, self.height() / 2)
        r = side / 2 - 6
        p.setBrush(QBrush(QColor("#111114")))
        p.setPen(QPen(QColor(BORDER), 3))
        p.drawEllipse(QPointF(0, 0), r, r)

        ok = self.heading is not None
        p.save()
        if ok:
            p.rotate(-self.heading)
        for deg in range(0, 360, 10):
            major = deg % 30 == 0
            p.save()
            p.rotate(deg)
            p.setPen(QPen(QColor(CYAN if deg == 0 else MUTED), 2 if major else 1))
            p.drawLine(QPointF(0, -r + 2), QPointF(0, -r + (12 if major else 7)))
            if deg % 90 == 0:
                label = {0: "N", 90: "E", 180: "S", 270: "W"}[deg]
                p.setFont(font(11, True))
                p.setPen(QColor(RED if deg == 0 else TEXT))
                p.drawText(QRectF(-14, -r + 14, 28, 22), Qt.AlignmentFlag.AlignCenter, label)
            p.restore()
        p.restore()

        # jarum tetap (arah haluan)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QBrush(QColor(AMBER)))
        p.drawPolygon(QPolygonF([QPointF(0, -r + 1), QPointF(-7, -r + 15), QPointF(7, -r + 15)]))
        # ikon kapal kecil
        p.setBrush(QBrush(QColor(CYAN)))
        p.drawPolygon(QPolygonF([QPointF(0, -16), QPointF(9, 12), QPointF(0, 7), QPointF(-9, 12)]))
        box = QRectF(-34, 18, 68, 22)
        p.setBrush(QBrush(QColor("#0b0b0d")))
        p.setPen(QPen(QColor(BORDER), 1))
        p.drawRoundedRect(box, 6, 6)
        p.setPen(QColor(TEXT if ok else MUTED))
        p.setFont(font(11, True))
        p.drawText(box, Qt.AlignmentFlag.AlignCenter, f"{self.heading:05.1f}°" if ok else "N/A")
        p.end()


class BidirectionalBar(QWidget):
    """Bar tengah-nol: nilai negatif ke kiri, positif ke kanan."""

    def __init__(self, full_scale: float = 1.0, parent=None) -> None:
        super().__init__(parent)
        self.full_scale = full_scale
        self.value: Optional[float] = None
        self.pos_color = QColor(GREEN)
        self.neg_color = QColor(RED)
        self.setFixedHeight(14)
        self.setMinimumWidth(80)

    def set_value(self, value: Optional[float]) -> None:
        if value != self.value:
            self.value = value
            self.update()

    def paintEvent(self, _e) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        p.setBrush(QBrush(QColor("#0f0f12")))
        p.setPen(QPen(QColor(BORDER), 1))
        p.drawRoundedRect(QRectF(0.5, 0.5, w - 1, h - 1), 6, 6)
        mid = w / 2
        if self.value is not None:
            frac = max(-1.0, min(1.0, self.value / self.full_scale))
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QBrush(self.pos_color if frac >= 0 else self.neg_color))
            x0, x1 = (mid, mid + frac * (mid - 3)) if frac >= 0 else (mid + frac * (mid - 3), mid)
            p.drawRoundedRect(QRectF(x0, 3, max(2.0, x1 - x0), h - 6), 3, 3)
        p.setPen(QPen(QColor(MUTED), 1))
        p.drawLine(QPointF(mid, 1), QPointF(mid, h - 1))
        p.end()


class DofCard(QFrame):
    """Kartu satu derajat kebebasan: nama, nilai, satuan, tag sumber, bar, arah."""

    def __init__(self, name: str, positive: str, negative: str, full_scale: float, parent=None) -> None:
        super().__init__(parent)
        self.setObjectName("dofCard")
        self.setMinimumHeight(86)
        self.positive, self.negative = positive, negative
        v = QVBoxLayout(self)
        v.setContentsMargins(10, 7, 10, 7)
        v.setSpacing(3)
        top = QHBoxLayout()
        self.name = QLabel(name)
        self.name.setObjectName("metricLabel")
        self.tag = QLabel("N/A")
        self.tag.setObjectName("tag")
        top.addWidget(self.name)
        top.addStretch(1)
        top.addWidget(self.tag)
        v.addLayout(top)
        row = QHBoxLayout()
        self.value = QLabel("N/A")
        self.value.setObjectName("dofValue")
        self.unit = QLabel("")
        self.unit.setObjectName("smallInfo")
        row.addWidget(self.value)
        row.addWidget(self.unit, 0, Qt.AlignmentFlag.AlignBottom)
        row.addStretch(1)
        self.direction = QLabel("")
        self.direction.setObjectName("smallInfo")
        row.addWidget(self.direction)
        v.addLayout(row)
        self.bar = BidirectionalBar(full_scale)
        v.addWidget(self.bar)

    def set_field(self, field, decimals: int = 2) -> None:
        if field is None or not field.available:
            self.value.setText("N/A")
            self.unit.setText("")
            self.direction.setText("")
            self.bar.set_value(None)
            self.tag.setText("N/A")
            self.tag.setStyleSheet(f"color:{MUTED};")
            self.setToolTip(field.source if field is not None else "tidak ada data")
            return
        val = field.value
        self.value.setText(f"{val:+.{decimals}f}")
        self.unit.setText(field.unit)
        self.bar.set_value(val)
        if abs(val) < 10 ** (-decimals):
            self.direction.setText("")
        else:
            self.direction.setText(self.positive if val > 0 else self.negative)
        est = field.kind == "ESTIMATED"
        self.tag.setText("EST" if est else "MEAS")
        self.tag.setStyleSheet(f"color:{AMBER if est else GREEN};")
        self.setToolTip(f"{field.kind} · {field.source} · umur {field.age:.1f}s")


class Chip(QLabel):
    """Label status berwarna (header)."""

    def __init__(self, title: str, parent=None) -> None:
        super().__init__(parent)
        self.title = title
        self.setObjectName("chip")
        self.set_state("-", MUTED)

    def set_state(self, text: str, color: str) -> None:
        self.setText(f"<span style='color:{MUTED};font-size:8pt'>{self.title}</span><br>"
                     f"<span style='color:{color};font-weight:700'>{text}</span>")
