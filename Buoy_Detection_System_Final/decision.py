"""Aturan keputusan thruster dari hasil deteksi buoy.

ATURAN PROYEK (dipertahankan dari versi lama, tidak diubah):
    - Buoy HIJAU saja terlihat           -> MAJU
    - Buoy MERAH saja terlihat           -> MUNDUR
    - Tidak ada buoy                     -> STOP (netral)
    - Merah DAN hijau terlihat bersamaan -> STOP (netral)
    - Data kamera basi / kamera putus    -> STOP (netral)

Tambahan pada versi ini:
    - Confidence threshold + ukuran box minimum (filter noise).
    - Deteksi harus STABIL selama N frame berturut-turut per kamera.
    - Deteksi tidak stabil / hilang sesaat  -> HOLD (menahan aksi terakhir
      paling lama LOST_HOLD_S) lalu STOP.
    - Panduan arah KIRI / TENGAH / KANAN dari posisi buoy di frame (dead zone).
      Ini HANYA informasi: hardware 1 thruster tidak bisa berbelok, jadi
      panduan arah tidak pernah dikirim ke thruster (lihat config.py).

Hasil kamera depan dan belakang digabung. Modul ini murni Python (tanpa Qt /
MAVLink) sehingga mudah diuji.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable, Optional

FORWARD = "forward"
REVERSE = "reverse"
NEUTRAL = "neutral"
MOVING = (FORWARD, REVERSE)

COMMAND_LABELS = {
    FORWARD: "MAJU",
    REVERSE: "MUNDUR",
    NEUTRAL: "STOP",
}

# Keputusan "tampilan" (untuk GUI/log). HOLD = menahan aksi terakhir sesaat.
STATE_FORWARD = "MAJU"
STATE_REVERSE = "MUNDUR"
STATE_STOP = "STOP"
STATE_HOLD = "HOLD"

GUIDE_LEFT = "SISI KIRI"
GUIDE_RIGHT = "SISI KANAN"
GUIDE_CENTER = "LURUS (TENGAH)"
GUIDE_NONE = "-"


@dataclass(frozen=True)
class Detection:
    """Satu bounding box hasil YOLO."""

    kind: str                 # "red" | "green" | "other"
    class_name: str
    confidence: float         # 0..1
    x1: float
    y1: float
    x2: float
    y2: float
    frame_w: int
    frame_h: int

    @property
    def cx_norm(self) -> float:
        """Posisi x pusat box: -1 (tepi kiri) .. 0 (tengah) .. +1 (tepi kanan)."""
        if self.frame_w <= 0:
            return 0.0
        half = self.frame_w / 2.0
        return ((self.x1 + self.x2) / 2.0 - half) / half

    @property
    def area_fraction(self) -> float:
        if self.frame_w <= 0 or self.frame_h <= 0:
            return 0.0
        return max(0.0, (self.x2 - self.x1) * (self.y2 - self.y1)) / float(self.frame_w * self.frame_h)


@dataclass
class _CameraReading:
    red: int = 0
    green: int = 0
    timestamp: float = float("-inf")
    signature: tuple[bool, bool] = (False, False)
    streak: int = 0
    best_red: Optional[Detection] = None
    best_green: Optional[Detection] = None


@dataclass
class Target:
    """Buoy yang sedang dijadikan acuan keputusan (untuk panel navigasi)."""

    camera: str
    kind: str
    class_name: str
    confidence: float
    x_norm: float            # sudah dikoreksi untuk kamera belakang (kiri/kanan kapal)
    guidance: str


@dataclass
class ThrustDecision:
    """Mengubah deteksi per kamera menjadi perintah thruster yang stabil."""

    cameras: tuple[str, ...] = ("front", "rear")
    confirm_time_s: float = 0.3
    lost_hold_s: float = 0.3
    stale_timeout_s: float = 1.0
    min_confidence: float = 0.0
    stable_frames: int = 1
    min_box_area_fraction: float = 0.0
    dead_zone: float = 0.15

    _readings: dict[str, _CameraReading] = field(default_factory=dict, init=False)
    _active: str = field(default=NEUTRAL, init=False)
    _candidate: str = field(default=NEUTRAL, init=False)
    _candidate_since: float = field(default=0.0, init=False)
    _last_support: float = field(default=float("-inf"), init=False)
    _holding: bool = field(default=False, init=False)
    _target: Optional[Target] = field(default=None, init=False)
    reason: str = field(default="Belum ada data kamera", init=False)

    # ------------------------------------------------------------ input
    def update(self, camera: str, red: int, green: int, now: float) -> None:
        """API lama: simpan JUMLAH buoy terbaru dari satu kamera (tanpa posisi)."""
        self._store(camera, int(red), int(green), None, None, float(now))

    def update_detections(
        self, camera: str, detections: Iterable[Detection], now: float
    ) -> None:
        """API baru: simpan daftar deteksi (dengan confidence & posisi)."""
        best_red: Optional[Detection] = None
        best_green: Optional[Detection] = None
        red = green = 0
        for det in detections:
            if det.kind not in ("red", "green"):
                continue
            if det.confidence < self.min_confidence:
                continue
            if det.area_fraction < self.min_box_area_fraction:
                continue
            if det.kind == "red":
                red += 1
                if best_red is None or det.confidence > best_red.confidence:
                    best_red = det
            else:
                green += 1
                if best_green is None or det.confidence > best_green.confidence:
                    best_green = det
        self._store(camera, red, green, best_red, best_green, float(now))

    def _store(self, camera, red, green, best_red, best_green, now) -> None:
        if camera not in self.cameras:
            return
        signature = (red > 0, green > 0)
        prev = self._readings.get(camera)
        streak = prev.streak + 1 if prev is not None and prev.signature == signature else 1
        self._readings[camera] = _CameraReading(
            red, green, now, signature, streak, best_red, best_green
        )

    def forget(self, camera: str) -> None:
        """Hapus data kamera (misalnya saat kamera dihentikan)."""
        self._readings.pop(camera, None)

    def reset(self) -> None:
        self._readings.clear()
        self._active = NEUTRAL
        self._candidate = NEUTRAL
        self._last_support = float("-inf")
        self._holding = False
        self._target = None
        self.reason = "Reset"

    # ------------------------------------------------------------ query
    def _fresh(self, now: float) -> dict[str, _CameraReading]:
        return {
            n: r for n, r in self._readings.items() if now - r.timestamp <= self.stale_timeout_s
        }

    def totals(self, now: float) -> tuple[int, int, list[str]]:
        """Jumlah merah & hijau (mentah, setelah filter) dari kamera yang datanya segar."""
        red = green = 0
        fresh = self._fresh(now)
        for reading in fresh.values():
            red += reading.red
            green += reading.green
        return red, green, list(fresh)

    def _raw_command(self, now: float) -> tuple[str, str]:
        fresh = self._fresh(now)
        if not fresh:
            return NEUTRAL, "no_camera"

        s_red = s_green = u_red = u_green = 0
        any_unstable = False
        for r in fresh.values():
            if r.streak >= max(1, self.stable_frames):
                s_red += r.red
                s_green += r.green
            else:
                any_unstable = True
                u_red += r.red
                u_green += r.green

        if s_green > 0 and s_red > 0:
            return NEUTRAL, "both"
        if s_green > 0:
            return (NEUTRAL, "unstable") if u_red > 0 else (FORWARD, "green")
        if s_red > 0:
            return (NEUTRAL, "unstable") if u_green > 0 else (REVERSE, "red")
        if any_unstable and (u_red > 0 or u_green > 0):
            return NEUTRAL, "unstable"
        return NEUTRAL, "none"

    def compute(self, now: float) -> str:
        """Hitung perintah thruster saat ini (FORWARD / REVERSE / NEUTRAL)."""
        raw, why = self._raw_command(now)
        self._holding = False

        if raw != self._candidate:
            self._candidate = raw
            self._candidate_since = now

        if raw in MOVING:
            if raw == self._active:
                self._last_support = now
                self.reason = self._reason_text(why)
            else:
                if self._active in MOVING:
                    # Arah berlawanan muncul -> berhenti dulu, baru konfirmasi.
                    self._active = NEUTRAL
                if now - self._candidate_since >= self.confirm_time_s:
                    self._active = raw
                    self._last_support = now
                    self.reason = self._reason_text(why)
                else:
                    self.reason = f"Konfirmasi {COMMAND_LABELS[raw]}..."
        else:
            if why in ("both", "no_camera"):
                # Kondisi tidak aman -> STOP seketika.
                self._active = NEUTRAL
                self.reason = self._reason_text(why)
            elif self._active in MOVING and now - self._last_support <= self.lost_hold_s:
                self._holding = True
                self.reason = (
                    "Deteksi tidak stabil, HOLD aksi terakhir"
                    if why == "unstable"
                    else "Buoy hilang sesaat, HOLD aksi terakhir"
                )
            else:
                self._active = NEUTRAL
                self.reason = self._reason_text(why)

        self._target = self._pick_target(now)
        return self._active

    # --------------------------------------------------------- guidance
    def _pick_target(self, now: float) -> Optional[Target]:
        """Buoy dengan confidence tertinggi sesuai warna keputusan aktif/kandidat."""
        color_of = {FORWARD: "green", REVERSE: "red"}
        kind = color_of.get(self._active) or color_of.get(self._candidate)
        best: Optional[tuple[str, Detection]] = None
        for name, reading in self._fresh(now).items():
            if reading.streak < max(1, self.stable_frames):
                continue
            if kind == "green":
                det = reading.best_green
            elif kind == "red":
                det = reading.best_red
            else:
                det = reading.best_green or reading.best_red
            if det is None:
                continue
            if best is None or det.confidence > best[1].confidence:
                best = (name, det)
        if best is None:
            return None
        name, det = best
        x = det.cx_norm
        if name == "rear":
            x = -x   # kamera menghadap belakang: kiri gambar = kanan kapal
        if x < -self.dead_zone:
            guide = GUIDE_LEFT
        elif x > self.dead_zone:
            guide = GUIDE_RIGHT
        else:
            guide = GUIDE_CENTER
        return Target(name, det.kind, det.class_name, det.confidence, x, guide)

    @property
    def target(self) -> Optional[Target]:
        return self._target

    @staticmethod
    def _reason_text(why: str) -> str:
        return {
            "green": "Buoy HIJAU terdeteksi",
            "red": "Buoy MERAH terdeteksi",
            "both": "Merah & hijau terlihat -> STOP",
            "none": "Tidak ada deteksi valid",
            "no_camera": "Tidak ada data kamera",
            "unstable": "Deteksi tidak stabil -> STOP",
        }.get(why, why)

    @property
    def active(self) -> str:
        return self._active

    @property
    def holding(self) -> bool:
        return self._holding

    @property
    def state_label(self) -> str:
        """MAJU / MUNDUR / STOP / HOLD untuk tampilan."""
        if self._holding:
            return STATE_HOLD
        return {FORWARD: STATE_FORWARD, REVERSE: STATE_REVERSE}.get(self._active, STATE_STOP)
