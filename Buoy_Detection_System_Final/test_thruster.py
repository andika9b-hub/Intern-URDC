"""Uji bertahap Pixhawk + thruster TANPA kamera.

Default (AMAN, thruster TIDAK bergerak, tidak ARM):
    python test_thruster.py
      1) koneksi + heartbeat        2) firmware/mode/ARM terbaca
      3) telemetri masuk (roll/pitch/yaw/baterai)
      4) netral dikirim 3 s -> pastikan thruster DIAM

Tahap lanjutan (menggerakkan perangkat; lepas baling-baling / amankan dulu):
    python test_thruster.py --actuator-test       # MAV_CMD_ACTUATOR_TEST Motor (DISARMED, nilai kecil)
    python test_thruster.py --motion --percent 15 # ARM -> maju -> netral -> mundur -> netral -> DISARM
    python test_thruster.py --failsafe            # (butuh --motion) uji watchdog: berhenti kirim perintah

Uji tanpa hardware (memakai PX4 palsu, hanya memeriksa skrip & protokol):
    python test_thruster.py --selftest

Ctrl+C kapan saja = EMERGENCY STOP (netral + force disarm).
Hasil PASS/FAIL hanya menyatakan apa yang BISA diverifikasi dari data MAVLink.
Gerakan fisik thruster/ESC harus Anda amati sendiri; skrip tidak bisa mengukurnya.
"""
from __future__ import annotations

import argparse
import sys
import time

from config import MAVLINK_CONNECTION, THRUST_LIMIT_PERCENT, VEHICLE_MODE
from decision import COMMAND_LABELS, FORWARD, NEUTRAL, REVERSE
from thruster_controller import ThrusterController

results: list[tuple[str, bool, str]] = []


def report(name: str, ok: bool, detail: str = "") -> bool:
    results.append((name, ok, detail))
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}" + (f" - {detail}" if detail else ""))
    return ok


def drain(ctrl: ThrusterController) -> None:
    for line in ctrl.pop_messages():
        print("      " + line)


def wait_for(ctrl, cond, timeout: float) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        ctrl.set_command(NEUTRAL)
        drain(ctrl)
        if cond():
            return True
        time.sleep(0.1)
    return cond()


def hold(ctrl, command: str, seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        ctrl.set_command(command)
        drain(ctrl)
        st = ctrl.status()
        print(f"\r      {COMMAND_LABELS[command]:<7} {st['signal']:<20} armed={st['armed']} mode={st['mode']}   ", end="")
        time.sleep(0.1)
    print()


def confirm(text: str, assume_yes: bool) -> bool:
    if assume_yes:
        return True
    return input(f"{text} ketik 'ya' untuk lanjut: ").strip().lower() == "ya"


def run(args) -> int:
    ctrl = ThrusterController(connection=args.port, thrust_percent=min(args.percent, THRUST_LIMIT_PERCENT))
    ctrl.start()
    print(f"\n== 1. KONEKSI ({args.port}) ==")
    if not report("Heartbeat Pixhawk diterima", wait_for(ctrl, lambda: ctrl.status()["link_ok"], 20),
                  "tutup QGC/Mission Planner & cek port jika gagal"):
        ctrl.stop()
        return summary()

    st = ctrl.status()
    print("\n== 2. STATUS KENDARAAN ==")
    report("Firmware dikenali", st["autopilot"] in ("px4", "ardupilot"), f"{st['autopilot'].upper()}")
    print(f"      mode={st['mode']} armed={st['armed']} heartbeat_age={st['heartbeat_age']:.2f}s")
    report(f"Mode saat ini = {VEHICLE_MODE}", st["mode"].upper() == VEHICLE_MODE.upper(),
           "jika tidak, ARM akan mencoba memindahkan mode")

    print("\n== 3. TELEMETRI ==")
    time.sleep(2.5)
    snap = ctrl.telemetry.snapshot()
    for key in ("roll", "pitch", "yaw", "battery_voltage"):
        f = snap[key]
        report(f"{key} tersedia", f.available, f"{f.value:.2f} {f.unit} ({f.kind})" if f.available else f.source)
    for key in ("surge", "sway", "heave"):
        f = snap[key]
        print(f"      {key}: " + (f"{f.value:.3f} {f.unit} [{f.kind}] {f.source}" if f.available else f"N/A - {f.source}"))

    print("\n== 4. NETRAL (tanpa ARM) ==")
    hold(ctrl, NEUTRAL, 3)
    st = ctrl.status()
    report("Output netral dikirim", st["output"] == NEUTRAL and st["tx_count"] > 10, f"{st['tx_count']} paket terkirim")
    print("      >> PERIKSA FISIK: thruster harus DIAM, ESC tidak boleh berbunyi error.")

    try:
        if args.actuator_test:
            print("\n== 5. ACTUATOR TEST (jalur terpisah dari MANUAL_CONTROL; kendaraan harus DISARMED) ==")
            if st["armed"]:
                report("Kendaraan DISARMED untuk actuator test", False, "disarm dulu")
            elif confirm("Motor akan berputar sebentar (nilai kecil, 2 s). Area aman?", args.yes):
                ctrl.actuator_test(0.1, 2.0)
                time.sleep(2.5)
                drain(ctrl)
                report("Perintah actuator test dikirim (cek ACK di log atas)", True,
                       "AMATI motor sendiri; jika diam: cek QGC > Actuators (fungsi output, PWM min/disarmed/max)")

        if args.motion:
            print("\n== 6. MANUAL THRUST (ARM -> maju -> netral -> mundur -> netral) ==")
            if not confirm("Thruster AKAN berputar. Baling-baling aman / tertahan?", args.yes):
                ctrl.stop()
                return summary()
            ctrl.arm()
            ok = wait_for(ctrl, lambda: ctrl.status()["armed"], 10)
            st = ctrl.status()
            report("ARM terverifikasi dari heartbeat", ok, st["arm_detail"] or st["arm_state"])
            if ok:
                print("   NETRAL");  hold(ctrl, NEUTRAL, 2)
                print("   MAJU");    hold(ctrl, FORWARD, args.seconds)
                print("   NETRAL");  hold(ctrl, NEUTRAL, 2)
                print("   MUNDUR");  hold(ctrl, REVERSE, args.seconds)
                print("   NETRAL");  hold(ctrl, NEUTRAL, 2)
                print("      >> Arah terbalik? set REVERSE_THRUSTER_DIRECTION = True di config.py")
                if args.failsafe:
                    print("\n== 7. FAILSAFE WATCHDOG ==")
                    print("   Mengirim MAJU 1 s lalu BERHENTI mengirim perintah 2 s...")
                    hold(ctrl, FORWARD, 1.0)
                    time.sleep(2.0)
                    st = ctrl.status()
                    report("Watchdog -> output netral", st["output"] == NEUTRAL and st["watchdog"],
                           "thruster harus berhenti dalam < COMMAND_TIMEOUT_S")
    except KeyboardInterrupt:
        print("\nEMERGENCY STOP")
        ctrl.emergency_stop()
        time.sleep(0.5)
    finally:
        ctrl.stop(disarm=True)
        drain(ctrl)
    return summary()


def summary() -> int:
    bad = [r for r in results if not r[1]]
    print(f"\n== RINGKASAN: {len(results) - len(bad)} PASS, {len(bad)} FAIL ==")
    for name, _ok, detail in bad:
        print(f"  FAIL: {name} {detail}")
    return 1 if bad else 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=MAVLINK_CONNECTION, help="COM5, udpin:0.0.0.0:14550, auto ...")
    ap.add_argument("--percent", type=float, default=15.0, help="tenaga uji (%%), dibatasi THRUST_LIMIT_PERCENT")
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--motion", action="store_true", help="ARM dan gerakkan thruster (tahap berisiko)")
    ap.add_argument("--actuator-test", action="store_true", help="MAV_CMD_ACTUATOR_TEST (disarmed)")
    ap.add_argument("--failsafe", action="store_true", help="uji watchdog (dengan --motion)")
    ap.add_argument("--yes", action="store_true", help="lewati pertanyaan konfirmasi (hanya untuk --selftest)")
    ap.add_argument("--selftest", action="store_true", help="jalankan terhadap PX4 palsu (tanpa hardware)")
    args = ap.parse_args()

    if args.selftest:
        from tools.fake_px4 import FakePX4

        sim = FakePX4(14690).start()
        args.port, args.yes, args.motion, args.actuator_test, args.failsafe = "udpin:127.0.0.1:14690", True, True, True, True
        args.seconds = 1.0
        try:
            rc = run(args)
        finally:
            sim.stop()
        print("\n(SELFTEST memakai PX4 PALSU: bukan bukti thruster/PX4 asli bekerja)")
        return rc
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
