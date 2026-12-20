"""Application entry point: Maritime GCS (PySide6).

Siklus hidup:
    - Start : MANUAL, DISARMED, thruster netral. Tidak ada ARM otomatis.
    - Error tak tertangani di mana pun -> EMERGENCY STOP (netral + force disarm).
    - Tutup jendela / aboutToQuit -> netral + disarm + tutup link MAVLink.
"""
import sys
import traceback

from PySide6.QtWidgets import QApplication

from config import STARTUP_THRUST_PERCENT
from control_core import ControlCore
from ui import MainWindow


def main() -> int:
    app = QApplication(sys.argv)
    app.setApplicationName("Buoy Detection System")
    app.setOrganizationName("Local ASV Project")

    core = ControlCore(thrust_percent=STARTUP_THRUST_PERCENT)
    window = MainWindow(core)

    previous_hook = sys.excepthook

    def safe_hook(exc_type, exc, tb) -> None:
        try:
            core.emergency_stop()
            core.log(f"Error tak tertangani: {exc}", "ERROR", "SYSTEM")
        finally:
            traceback.print_exception(exc_type, exc, tb)
            previous_hook(exc_type, exc, tb)

    sys.excepthook = safe_hook
    app.aboutToQuit.connect(core.shutdown)
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
