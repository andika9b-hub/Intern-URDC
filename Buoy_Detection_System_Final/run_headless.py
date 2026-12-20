"""Mode TANPA GUI (mini PC di kapal): kamera + YOLO + MAVLink + keputusan + thruster.

Memakai ControlCore YANG SAMA dengan GUI -> logika kontrol thruster tidak terduplikasi.

Contoh:
    python run_headless.py --dry-run --show         # hanya kamera+YOLO+keputusan, TANPA Pixhawk
    python run_headless.py --simulate               # link palsu (tanpa hardware), uji alur lengkap
    python run_headless.py --port COM5 --percent 15 # sambung Pixhawk; tetap MANUAL & DISARMED

Aplikasi TIDAK PERNAH ARM sendiri. Ketik perintah di terminal:
    arm        minta ARM (konfirmasi 'ya'; thruster tetap netral)
    auto       aktifkan AUTO (ditolak jika belum ARMED / link tidak sehat / dsb.)
    manual     kembali ke MANUAL (keputusan otomatis berhenti mengontrol thruster)
    f / r / n  (MANUAL) maju / mundur / netral selama ~0.5 s per ketikan
    disarm     DISARM            estop / s  EMERGENCY STOP (terkunci)
    reset      reset E-STOP      status     cetak status       quit  keluar (netral + disarm)
Ctrl+C = netral + disarm + keluar.
"""
from __future__ import annotations

import argparse
import queue
import sys
import threading
import time

import cv2

from camera_manager import CameraManager
from config import (
    CAMERA_FRAME_HEIGHT,
    CAMERA_FRAME_WIDTH,
    DEFAULT_CONFIDENCE,
    DEFAULT_IMAGE_SIZE,
    FRONT_CAMERA_INDEX,
    MAVLINK_CONNECTION,
    REAR_CAMERA_INDEX,
    STARTUP_THRUST_PERCENT,
    THRUST_LIMIT_PERCENT,
)
from control_core import MODE_AUTO, ControlCore, SimulatedLink
from decision import FORWARD, NEUTRAL, REVERSE


class CameraLoop(threading.Thread):
    """Baca kamera + YOLO di thread sendiri, teruskan hasil ke ControlCore."""

    def __init__(self, role, index, core, confidence, imgsz, show):
        super().__init__(name=f"cam-{role}", daemon=True)
        self.role, self.index, self.core = role, index, core
        self.confidence, self.imgsz, self.show = confidence, imgsz, show
        self.stop_event = threading.Event()
        self.latest_frame = None
        self.fps = 0.0
        self.error = ""

    def run(self) -> None:
        from detector import BuoyDetector  # import berat (torch), di thread

        cap, backend = CameraManager.open_camera(self.index)
        if cap is None:
            self.error = f"Kamera {self.role} (indeks {self.index}) gagal dibuka"
            self.core.log(self.error, "ERROR", "CAMERA")
            return
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_FRAME_WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_FRAME_HEIGHT)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.core.log(f"Kamera {self.role} indeks {self.index} terbuka ({backend})", "SUCCESS", "CAMERA")
        try:
            detector = BuoyDetector()
            self.core.log(f"Model {detector.model_path.name} dimuat · {detector.device_label} · "
                          f"kelas: {', '.join(detector.class_names.values())}", "SUCCESS", "YOLO")
        except Exception as exc:
            self.error = f"Model gagal dimuat: {exc}"
            self.core.log(self.error, "ERROR", "YOLO")
            cap.release()
            return
        prev = time.perf_counter()
        try:
            while not self.stop_event.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    self.error = f"Kamera {self.role} gagal membaca frame"
                    self.core.log(self.error, "ERROR", "CAMERA")
                    break
                annotated, stats = detector.detect(frame, self.confidence, self.imgsz)
                now = time.perf_counter()
                inst = 1.0 / max(now - prev, 1e-6)
                prev = now
                self.fps = inst if self.fps == 0 else 0.85 * self.fps + 0.15 * inst
                stats["fps"] = self.fps
                self.core.ingest_stats(self.role, stats)
                if self.show:
                    self.latest_frame = annotated
        finally:
            cap.release()
            self.core.forget_camera(self.role)


def stdin_reader(q: "queue.Queue[str]") -> None:
    for line in sys.stdin:
        q.put(line.strip().lower())


def handle_command(cmd: str, core: ControlCore, state: dict) -> None:
    if cmd == "arm":
        if input("ARM? Pastikan area thruster aman. Ketik 'ya': ").strip().lower() == "ya":
            ok, why = core.request_arm()
            print(f">> {why}")
    elif cmd == "disarm":
        core.request_disarm()
    elif cmd == "auto":
        ok, why = core.request_mode("AUTO")
        print(f">> AUTO {'AKTIF' if ok else 'DITOLAK: ' + why}")
    elif cmd == "manual":
        core.request_mode("MANUAL")
    elif cmd in ("f", "r", "n"):
        core.set_manual_command({"f": FORWARD, "r": REVERSE, "n": NEUTRAL}[cmd])
    elif cmd in ("estop", "s"):
        core.emergency_stop()
    elif cmd == "reset":
        core.reset_estop()
    elif cmd == "status":
        state["print_now"] = True
    elif cmd in ("quit", "q", "exit"):
        state["quit"] = True


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--front", type=int, default=FRONT_CAMERA_INDEX, help="indeks kamera depan (-1 = tidak dipakai)")
    p.add_argument("--rear", type=int, default=REAR_CAMERA_INDEX, help="indeks kamera belakang (-1 = tidak dipakai)")
    p.add_argument("--port", default=MAVLINK_CONNECTION, help="COM5, /dev/ttyACM0, auto, udpin:...")
    p.add_argument("--percent", type=float, default=STARTUP_THRUST_PERCENT,
                   help=f"tenaga thruster %% (maks {THRUST_LIMIT_PERCENT})")
    p.add_argument("--conf", type=float, default=DEFAULT_CONFIDENCE)
    p.add_argument("--imgsz", type=int, default=DEFAULT_IMAGE_SIZE)
    p.add_argument("--dry-run", action="store_true", help="tanpa Pixhawk sama sekali (hanya keputusan)")
    p.add_argument("--simulate", action="store_true", help="link PALSU (tanpa hardware) agar alur AUTO bisa dicoba")
    p.add_argument("--show", action="store_true", help="tampilkan jendela video")
    args = p.parse_args()

    core = ControlCore(thrust_percent=args.percent)
    core.set_detection_confidence(args.conf)
    loops = [
        CameraLoop(role, idx, core, args.conf, args.imgsz, args.show)
        for role, idx in (("front", args.front), ("rear", args.rear)) if idx >= 0
    ]
    if not loops:
        print("Tidak ada kamera dipilih.")
        return 1
    if len({l.index for l in loops}) != len(loops):
        print("Indeks kamera depan dan belakang tidak boleh sama.")
        return 1

    if args.simulate:
        core.attach_link(SimulatedLink(args.percent))
    elif not args.dry_run:
        from thruster_controller import ThrusterController

        core.attach_link(ThrusterController(connection=args.port, thrust_percent=args.percent))
    core.log("Mulai dalam mode MANUAL, DISARMED. Ketik 'arm' lalu 'auto' bila siap.", "INFO", "SYSTEM")

    for l in loops:
        l.start()
    cmds: "queue.Queue[str]" = queue.Queue()
    threading.Thread(target=stdin_reader, args=(cmds,), daemon=True).start()

    state = {"quit": False, "print_now": False}
    last_print = 0.0
    try:
        while not state["quit"]:
            now = time.monotonic()
            try:
                while True:
                    handle_command(cmds.get_nowait(), core, state)
            except queue.Empty:
                pass
            snap = core.tick(now)
            for ts, level, tag, text in core.pop_events():
                print(f"\n{ts} [{level[:4]}] [{tag}] {text}")
            if state["print_now"] or now - last_print > 1.0:
                state["print_now"], last_print = False, now
                st = snap["link"]
                link = (f"{st['autopilot'].upper()} {'OK' if st['link_ok'] else '--'} {st['mode']} "
                        f"{'ARMED' if st['armed'] else 'DISARMED'} {st['signal']}") if st else "NO LINK"
                fps = " ".join(f"{r}:{v:4.1f}fps" for r, v in snap["fps"].items())
                print(f"\r{snap['mode']:<6} {snap['state']:<16} R={snap['red']} G={snap['green']} "
                      f"{snap['decision']:<6} {snap['guidance']:<15} | {link} | {fps}   ", end="", flush=True)
            if args.show:
                for l in loops:
                    if l.latest_frame is not None:
                        cv2.imshow(f"Kamera {l.role}", l.latest_frame)
                if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                    core.emergency_stop()   # ESC di jendela video = E-STOP
                    state["quit"] = True
            if all(not l.is_alive() for l in loops):
                print("\nSemua kamera berhenti.")
                break
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\nCtrl+C -> netral + disarm + keluar")
    finally:
        core.shutdown()
        for ts, level, tag, text in core.pop_events():
            print(f"{ts} [{level[:4]}] [{tag}] {text}")
        for l in loops:
            l.stop_event.set()
        for l in loops:
            l.join(timeout=3)
        if args.show:
            cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
