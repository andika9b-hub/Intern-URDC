"""Background QThread for camera capture and YOLO inference."""
from __future__ import annotations

import threading
import time

import cv2
from PySide6.QtCore import QThread, Signal
from PySide6.QtGui import QImage

from camera_manager import CameraManager
from config import (
    CAMERA_FRAME_HEIGHT,
    CAMERA_FRAME_WIDTH,
    DEFAULT_CONFIDENCE,
    DEFAULT_IMAGE_SIZE,
)
from detector import BuoyDetector


class DetectionWorker(QThread):
    """Satu worker = satu kamera. `role` = "front" atau "rear".

    Semua signal membawa `role` sebagai argumen pertama agar GUI tahu
    data berasal dari kamera mana.
    """

    frame_ready = Signal(str, QImage)
    stats_updated = Signal(str, object)
    model_status = Signal(str, bool, str)
    camera_status = Signal(str, str)
    error_occurred = Signal(str, str)

    def __init__(
        self,
        camera_index: int,
        role: str = "front",
        confidence: float = DEFAULT_CONFIDENCE,
        image_size: int = DEFAULT_IMAGE_SIZE,
        parent=None,
    ) -> None:
        super().__init__(parent)
        self.camera_index = int(camera_index)
        self.role = str(role)
        self._confidence = float(confidence)
        self._image_size = int(image_size)
        self._settings_lock = threading.Lock()
        self._frame_lock = threading.Lock()
        self._latest_frame = None
        self._stop_event = threading.Event()
        self.last_error = ""

    def stop(self) -> None:
        self._stop_event.set()

    def update_settings(self, confidence: float, image_size: int) -> None:
        with self._settings_lock:
            self._confidence = float(confidence)
            self._image_size = int(image_size)

    def get_latest_frame(self):
        with self._frame_lock:
            return self._latest_frame.copy() if self._latest_frame is not None else None

    def _get_settings(self) -> tuple[float, int]:
        with self._settings_lock:
            return self._confidence, self._image_size

    @staticmethod
    def _draw_guides(frame, stats) -> None:
        """Garis tengah + penanda arah tipis (tidak menutupi objek)."""
        h, w = frame.shape[:2]
        cx = w // 2
        for y in range(0, h, 24):
            cv2.line(frame, (cx, y), (cx, min(h, y + 10)), (230, 200, 80), 1, cv2.LINE_AA)
        n = int(stats.get("total", 0))
        txt = f"{n} obj  {stats.get('fps', 0.0):.0f} FPS"
        cv2.putText(frame, txt, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, txt, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (235, 240, 245), 1, cv2.LINE_AA)

    def run(self) -> None:
        capture = None
        try:
            capture, backend = CameraManager.open_camera(self.camera_index)
            if capture is None:
                message = (
                    f"Kamera indeks {self.camera_index} gagal dibuka. "
                    "Periksa koneksi, izin kamera, atau tutup aplikasi lain yang memakai kamera."
                )
                self.last_error = message
                self.error_occurred.emit(self.role, message)
                return

            capture.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_FRAME_WIDTH)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_FRAME_HEIGHT)
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.camera_status.emit(self.role, f"CAMERA {self.camera_index} CONNECTED · {backend}")

            detector = None
            try:
                detector = BuoyDetector()
                class_summary = ", ".join(detector.class_names.values()) or "No class names"
                self.model_status.emit(
                    self.role,
                    True,
                    f"LOADED · {detector.model_path.name} · {detector.device_label}\nClasses: {class_summary}",
                )
            except Exception as exc:
                # Keep preview usable even if the custom model is absent or invalid.
                self.model_status.emit(self.role, False, f"MODEL ERROR · {exc}")

            previous_time = time.perf_counter()
            smoothed_fps = 0.0

            while not self._stop_event.is_set():
                ok, frame = capture.read()
                if not ok or frame is None:
                    message = "Kamera terhubung, tetapi frame gagal dibaca. Periksa kabel atau driver kamera."
                    self.last_error = message
                    self.error_occurred.emit(self.role, message)
                    break

                if detector is not None:
                    confidence, image_size = self._get_settings()
                    processed_frame, stats = detector.detect(frame, confidence, image_size)
                else:
                    processed_frame = frame
                    stats = {"red": 0, "green": 0, "total": 0, "classes": [], "device": "Unavailable"}

                current_time = time.perf_counter()
                instantaneous_fps = 1.0 / max(current_time - previous_time, 1e-6)
                previous_time = current_time
                smoothed_fps = instantaneous_fps if smoothed_fps == 0 else (0.82 * smoothed_fps + 0.18 * instantaneous_fps)
                stats["fps"] = smoothed_fps
                stats["model_loaded"] = detector is not None
                stats["timestamp"] = current_time
                self._draw_guides(processed_frame, stats)

                with self._frame_lock:
                    self._latest_frame = processed_frame.copy()

                height, width = processed_frame.shape[:2]
                rgb_frame = cv2.cvtColor(processed_frame, cv2.COLOR_BGR2RGB)
                image = QImage(
                    rgb_frame.data,
                    width,
                    height,
                    int(rgb_frame.strides[0]),
                    QImage.Format.Format_RGB888,
                ).copy()
                self.frame_ready.emit(self.role, image)
                self.stats_updated.emit(self.role, stats)

        except Exception as exc:
            self.last_error = f"Kesalahan proses kamera/deteksi: {exc}"
            self.error_occurred.emit(self.role, self.last_error)
        finally:
            if capture is not None:
                capture.release()
            self.camera_status.emit(self.role, "CAMERA STOPPED")
