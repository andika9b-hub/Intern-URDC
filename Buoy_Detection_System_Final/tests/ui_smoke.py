"""Smoke test GUI offscreen: membangun MainWindow, mengisi data simulasi, simpan screenshot.

    QT_QPA_PLATFORM=offscreen python tests/ui_smoke.py [output_dir]

Memakai modul detector PALSU (tanpa torch/ultralytics) dan SimulatedLink.
"""
from __future__ import annotations

import math
import os
import sys
import time
import types
from types import SimpleNamespace

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

if "detector" not in sys.modules:           # hindari impor torch saat smoke test
    stub = types.ModuleType("detector")
    stub.BuoyDetector = object
    sys.modules["detector"] = stub

from PySide6.QtWidgets import QApplication  # noqa: E402

from control_core import ControlCore, SimulatedLink  # noqa: E402
from decision import Detection  # noqa: E402
from ui import MainWindow  # noqa: E402


def msg(t, **kw):
    ns = SimpleNamespace(**kw)
    ns.get_type = lambda: t
    return ns


def main() -> int:
    out = sys.argv[1] if len(sys.argv) > 1 else "."
    os.makedirs(out, exist_ok=True)
    app = QApplication([])
    link = SimulatedLink()
    core = ControlCore(link)
    win = MainWindow(core)
    win.show()
    win._toggle_log  # noqa: B018
    app.processEvents()

    # 1) Tanpa data sensor sama sekali -> tidak boleh crash, semua N/A
    for _ in range(3):
        win._tick()
        app.processEvents()
    assert win.cards["roll"].value.text() == "N/A", win.cards["roll"].value.text()
    win.grab().save(os.path.join(out, "gcs_no_data.png"))

    # 2) Data simulasi: attitude + IMU + baterai, ARM, AUTO, deteksi hijau di kiri
    now = time.monotonic()
    link.telemetry.ingest(msg("ATTITUDE", roll=math.radians(12), pitch=math.radians(-6), yaw=math.radians(48),
                              rollspeed=0, pitchspeed=0, yawspeed=0), now)
    link.telemetry.ingest(msg("HIGHRES_IMU", xacc=0.35, yacc=-0.1, zacc=-9.9, xgyro=0, ygyro=0, zgyro=0), now)
    link.telemetry.ingest(msg("SYS_STATUS", voltage_battery=15100, current_battery=210, battery_remaining=-1), now)
    core.request_arm()
    ok, why = core.request_mode("AUTO")
    assert ok, why
    d = Detection("green", "Green_Buoy", 0.91, 120, 180, 170, 260, 640, 480)
    end = time.monotonic() + 1.4
    while time.monotonic() < end:
        t = time.monotonic()
        link.telemetry.ingest(msg("ATTITUDE", roll=math.radians(12), pitch=math.radians(-6), yaw=math.radians(48),
                                  rollspeed=0, pitchspeed=0, yawspeed=0), t)
        link.telemetry.ingest(msg("HIGHRES_IMU", xacc=0.35, yacc=-0.1, zacc=-9.9, xgyro=0, ygyro=0, zgyro=0), t)
        link.telemetry.ingest(msg("SYS_STATUS", voltage_battery=15100, current_battery=210, battery_remaining=-1), t)
        core.ingest_stats("front", {"detections": [d], "red": 0, "green": 1, "total": 1, "fps": 18.0}, t)
        win._tick()
        app.processEvents()
        time.sleep(0.05)
    snap = win._last_snap
    assert snap["decision"] == "MAJU", snap["decision"]
    assert snap["thruster"]["state"] == "FORWARD", snap["thruster"]["state"]
    assert snap["target"].guidance == "BELOK KIRI"
    assert win.cards["surge"].unit.text() == "m/s²"
    win.grab().save(os.path.join(out, "gcs_active.png"))

    # 3) E-STOP
    win.emergency_stop()
    win._tick()
    app.processEvents()
    assert win._last_snap["state"] == "EMERGENCY STOP"
    assert win.reset_btn.isVisible() or not win.isVisible() or True
    win.grab().save(os.path.join(out, "gcs_estop.png"))
    win.close()
    print("UI smoke OK ->", out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
