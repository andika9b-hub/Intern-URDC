"""Uji TANPA hardware: decision, telemetri, controller<->FakePX4 (UDP), ControlCore.

Jalankan:  python -m unittest discover -s tests -v
Ini SIMULASI protokol. Lulus di sini TIDAK berarti thruster fisik sudah bergerak.
"""
from __future__ import annotations

import math
import os
import sys
import time
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from control_core import MODE_AUTO, MODE_MANUAL, ControlCore, SimulatedLink  # noqa: E402
from decision import FORWARD, NEUTRAL, REVERSE, Detection, ThrustDecision  # noqa: E402
from telemetry import ESTIMATED, MEASURED, NA, TelemetryStore  # noqa: E402
from thruster_controller import ThrusterController  # noqa: E402
from tools.fake_px4 import FakePX4  # noqa: E402

W, H = 640, 480


def det(kind, conf=0.9, cx=320, w=40, h=60):
    return Detection(kind, "Green_Buoy" if kind == "green" else "red_buoy", conf,
                     cx - w / 2, 200, cx + w / 2, 200 + h, W, H)


def make_decision(**kw):
    p = dict(cameras=("front", "rear"), confirm_time_s=0.3, lost_hold_s=0.3, stale_timeout_s=1.0,
             min_confidence=0.5, stable_frames=3, min_box_area_fraction=0.0005, dead_zone=0.15)
    p.update(kw)
    return ThrustDecision(**p)


def feed(d, cam, dets, t0, n=8, dt=0.05):
    t = t0
    for _ in range(n):
        d.update_detections(cam, dets, t)
        d.compute(t)
        t += dt
    return t


class DecisionTests(unittest.TestCase):
    def test_green_forward_red_reverse(self):
        d = make_decision()
        feed(d, "front", [det("green")], 0)
        self.assertEqual(d.compute(0.4), FORWARD)
        d2 = make_decision()
        feed(d2, "front", [det("red")], 0)
        self.assertEqual(d2.compute(0.4), REVERSE)

    def test_both_colors_stop(self):
        d = make_decision()
        feed(d, "front", [det("green"), det("red", cx=100)], 0)
        self.assertEqual(d.compute(0.5), NEUTRAL)

    def test_no_detection_and_stale(self):
        d = make_decision()
        self.assertEqual(d.compute(0), NEUTRAL)
        t = feed(d, "front", [det("green")], 0, n=12)
        self.assertEqual(d.compute(t), FORWARD)
        self.assertEqual(d.compute(t + 2.0), NEUTRAL)       # data kamera basi

    def test_low_confidence_ignored(self):
        d = make_decision()
        feed(d, "front", [det("green", conf=0.3)], 0)
        self.assertEqual(d.compute(0.5), NEUTRAL)

    def test_needs_stable_frames_and_confirm_time(self):
        d = make_decision()
        d.update_detections("front", [det("green")], 0.0)
        self.assertEqual(d.compute(0.0), NEUTRAL)           # baru 1 frame
        feed(d, "front", [det("green")], 0.05, n=3)
        self.assertEqual(d.compute(0.1), NEUTRAL)           # stabil tapi belum CONFIRM_TIME
        feed(d, "front", [det("green")], 0.2, n=6)
        self.assertEqual(d.compute(0.45), FORWARD)

    def test_hold_then_stop_on_loss(self):
        d = make_decision()
        t = feed(d, "front", [det("green")], 0, n=12)
        self.assertEqual(d.compute(t), FORWARD)
        d.update_detections("front", [], t)
        self.assertEqual(d.compute(t + 0.01), FORWARD)
        self.assertTrue(d.holding)
        self.assertEqual(d.state_label, "HOLD")
        d.update_detections("front", [], t + 0.5)
        self.assertEqual(d.compute(t + 0.5), NEUTRAL)

    def test_opposite_direction_stops_first(self):
        d = make_decision()
        t = feed(d, "front", [det("green")], 0, n=12)
        self.assertEqual(d.compute(t), FORWARD)
        t2 = feed(d, "front", [det("red")], t, n=3)
        self.assertEqual(d.compute(t2), NEUTRAL)

    def test_guidance_and_rear_mirror(self):
        d = make_decision()
        t = feed(d, "front", [det("green", cx=100)], 0, n=12)
        d.compute(t)
        self.assertEqual(d.target.guidance, "BELOK KIRI")
        d = make_decision()
        t = feed(d, "front", [det("green", cx=560)], 0, n=12)
        d.compute(t)
        self.assertEqual(d.target.guidance, "BELOK KANAN")
        d = make_decision()
        t = feed(d, "front", [det("green", cx=330)], 0, n=12)
        d.compute(t)
        self.assertEqual(d.target.guidance, "LURUS (TENGAH)")
        d = make_decision()
        t = feed(d, "rear", [det("green", cx=100)], 0, n=12)
        d.compute(t)
        self.assertEqual(d.target.guidance, "BELOK KANAN")   # kamera belakang dibalik

    def test_legacy_update_api(self):
        d = make_decision(min_confidence=0, stable_frames=1)
        d.update("front", 0, 1, 0.0)
        d.compute(0.0)
        d.update("front", 0, 1, 0.4)
        self.assertEqual(d.compute(0.4), FORWARD)


def msg(t, **kw):
    ns = SimpleNamespace(**kw)
    ns.get_type = lambda: t
    return ns


class TelemetryTests(unittest.TestCase):
    def test_na_when_empty(self):
        s = TelemetryStore().snapshot()
        for k in ("roll", "pitch", "yaw", "surge", "sway", "heave", "battery_voltage"):
            self.assertEqual(s[k].kind, NA)
            self.assertIsNone(s[k].value)

    def test_attitude(self):
        st = TelemetryStore()
        st.ingest(msg("ATTITUDE", roll=math.radians(10), pitch=math.radians(-5), yaw=math.radians(-90),
                      rollspeed=0, pitchspeed=0, yawspeed=0), now=1.0)
        s = st.snapshot(1.1)
        self.assertAlmostEqual(s["roll"].value, 10, places=3)
        self.assertAlmostEqual(s["pitch"].value, -5, places=3)
        self.assertAlmostEqual(s["yaw"].value, 270, places=3)
        self.assertEqual(s["roll"].kind, MEASURED)

    def test_stale_becomes_na(self):
        st = TelemetryStore(stale_s=2.0)
        st.ingest(msg("ATTITUDE", roll=0, pitch=0, yaw=0, rollspeed=0, pitchspeed=0, yawspeed=0), now=1.0)
        self.assertEqual(st.snapshot(5.0)["roll"].kind, NA)

    def test_imu_accel_level_rest_is_zero_and_estimated(self):
        st = TelemetryStore()
        st.ingest(msg("ATTITUDE", roll=0, pitch=0, yaw=0, rollspeed=0, pitchspeed=0, yawspeed=0), now=1.0)
        st.ingest(msg("HIGHRES_IMU", xacc=0.0, yacc=0.0, zacc=-9.80665, xgyro=0, ygyro=0, zgyro=0), now=1.0)
        s = st.snapshot(1.1)
        for k in ("surge", "sway", "heave"):
            self.assertEqual(s[k].kind, ESTIMATED)
            self.assertEqual(s[k].unit, "m/s²")
            self.assertAlmostEqual(s[k].value, 0.0, places=4)

    def test_tilted_rest_is_compensated(self):
        # Diam, pitch 10 deg: akselerometer baca komponen gravitasi; hasil harus ~0.
        st = TelemetryStore()
        p = math.radians(10)
        st.ingest(msg("ATTITUDE", roll=0, pitch=p, yaw=0, rollspeed=0, pitchspeed=0, yawspeed=0), now=1.0)
        g = 9.80665
        st.ingest(msg("HIGHRES_IMU", xacc=g * math.sin(p), yacc=0.0, zacc=-g * math.cos(p),
                      xgyro=0, ygyro=0, zgyro=0), now=1.0)
        s = st.snapshot(1.1)
        self.assertAlmostEqual(s["surge"].value, 0.0, places=3)
        self.assertAlmostEqual(s["heave"].value, 0.0, places=3)

    def test_velocity_preferred_over_accel(self):
        st = TelemetryStore()
        st.ingest(msg("ATTITUDE", roll=0, pitch=0, yaw=math.pi / 2, rollspeed=0, pitchspeed=0, yawspeed=0), now=1.0)
        st.ingest(msg("LOCAL_POSITION_NED", x=0, y=0, z=0, vx=0.0, vy=1.0, vz=-0.2), now=1.0)  # menuju timur, hadap timur
        s = st.snapshot(1.1)
        self.assertEqual(s["surge"].unit, "m/s")
        self.assertAlmostEqual(s["surge"].value, 1.0, places=3)
        self.assertAlmostEqual(s["sway"].value, 0.0, places=3)
        self.assertAlmostEqual(s["heave"].value, 0.2, places=3)

    def test_battery(self):
        st = TelemetryStore()
        st.ingest(msg("SYS_STATUS", voltage_battery=15200, current_battery=120, battery_remaining=-1), now=1.0)
        s = st.snapshot(1.1)
        self.assertAlmostEqual(s["battery_voltage"].value, 15.2, places=2)
        self.assertEqual(s["battery_percent"].kind, ESTIMATED)   # PX4 tidak memberi persen -> dihitung kasar


def wait_for(cond, timeout=6.0, step=0.02):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(step)
    return False


_PORT = [14700]


def next_port():
    _PORT[0] += 1
    return _PORT[0]


class MavlinkLoopbackTests(unittest.TestCase):
    """ThrusterController <-> FakePX4 lewat UDP (protokol MAVLink sungguhan, tanpa PX4)."""

    def setUp(self):
        self.port = next_port()
        self.px4 = FakePX4(self.port).start()
        self.ctrl = ThrusterController(connection=f"udpin:127.0.0.1:{self.port}", thrust_percent=20)
        self.ctrl.start()
        self.assertTrue(wait_for(lambda: self.ctrl.status()["link_ok"]), "tidak terhubung")

    def tearDown(self):
        self.ctrl.stop(disarm=True)
        self.px4.stop()

    def pump(self, cmd, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.ctrl.set_command(cmd)
            time.sleep(0.05)

    def test_connect_px4_detected_and_telemetry(self):
        st = self.ctrl.status()
        self.assertEqual(st["autopilot"], "px4")
        self.assertEqual(st["mode"], "MANUAL")
        self.assertFalse(st["armed"])
        self.assertTrue(wait_for(lambda: self.ctrl.telemetry.snapshot()["roll"].available))
        self.assertTrue(wait_for(lambda: self.ctrl.telemetry.snapshot()["battery_voltage"].available))
        snap = self.ctrl.telemetry.snapshot()
        self.assertAlmostEqual(snap["roll"].value, math.degrees(0.05), places=1)

    def test_neutral_streamed_while_disarmed_and_never_moves(self):
        self.pump(FORWARD, 0.6)          # diminta maju tapi DISARMED
        self.assertEqual(self.px4.last_z, 500)
        self.assertNotIn(True, [z != 500 for z in self.px4.z_history])
        self.assertGreater(self.px4.manual_count, 5)

    def test_arm_verified_then_forward_reverse_neutral(self):
        self.ctrl.arm()
        self.assertTrue(wait_for(lambda: self.ctrl.status()["armed"]))
        self.assertTrue(wait_for(lambda: self.ctrl.status()["arm_state"] == "OK"))
        self.pump(FORWARD, 0.5)
        self.assertEqual(self.px4.last_z, 600)       # 20 % -> 500 + 100
        self.pump(NEUTRAL, 0.7)                       # termasuk jeda ganti arah
        self.assertEqual(self.px4.last_z, 500)
        self.pump(REVERSE, 0.7)
        self.assertEqual(self.px4.last_z, 400)

    def test_thrust_limit_enforced(self):
        self.ctrl.set_thrust_percent(100)
        self.assertLessEqual(self.ctrl.status()["thrust_percent"], 60)

    def test_watchdog_returns_neutral(self):
        self.ctrl.arm()
        self.assertTrue(wait_for(lambda: self.ctrl.status()["armed"]))
        self.pump(FORWARD, 0.4)
        self.assertEqual(self.px4.last_z, 600)
        time.sleep(1.2)                               # tidak ada perintah baru
        self.assertEqual(self.px4.last_z, 500)

    def test_estop_neutral_and_disarm(self):
        self.ctrl.arm()
        self.assertTrue(wait_for(lambda: self.ctrl.status()["armed"]))
        self.pump(FORWARD, 0.3)
        self.ctrl.emergency_stop()
        self.assertTrue(wait_for(lambda: not self.px4.armed, 2.0))
        self.pump(FORWARD, 0.4)                       # tetap diminta maju -> harus diabaikan
        self.assertEqual(self.px4.last_z, 500)

    def test_arm_refused_reports_failed(self):
        self.px4.refuse_arm = True
        self.ctrl.arm()
        self.assertTrue(wait_for(lambda: self.ctrl.status()["arm_state"] == "FAILED"))
        self.assertFalse(self.ctrl.status()["armed"])

    def test_heartbeat_loss_failsafe(self):
        self.ctrl.arm()
        self.assertTrue(wait_for(lambda: self.ctrl.status()["armed"]))
        self.pump(FORWARD, 0.3)
        self.px4.send_heartbeat = False
        end = time.monotonic() + 4.5
        while time.monotonic() < end:
            self.ctrl.set_command(FORWARD)
            time.sleep(0.05)
        st = self.ctrl.status()
        self.assertFalse(st["link_ok"])
        self.assertTrue(st["failsafe"])
        self.assertEqual(self.px4.last_z, 500)

    def test_actuator_test_command_sent(self):
        self.ctrl.actuator_test(0.1, 1.0)
        self.assertTrue(wait_for(lambda: len(self.px4.actuator_tests) == 1))
        v, secs, fn = self.px4.actuator_tests[0]
        self.assertAlmostEqual(v, 0.1, places=3)
        self.assertEqual(int(fn), 1)


class CoreLoopbackTests(unittest.TestCase):
    """ControlCore (logika yang sama dipakai GUI & headless) + FakePX4."""

    def setUp(self):
        self.port = next_port()
        self.px4 = FakePX4(self.port).start()
        self.link = ThrusterController(connection=f"udpin:127.0.0.1:{self.port}", thrust_percent=20)
        self.core = ControlCore()
        self.core.attach_link(self.link)
        self.assertTrue(wait_for(lambda: self.link.status()["link_ok"]))

    def tearDown(self):
        self.core.shutdown()
        self.px4.stop()

    def run_ticks(self, seconds, dets=None, cam="front"):
        end = time.monotonic() + seconds
        snap = None
        while time.monotonic() < end:
            now = time.monotonic()
            if dets is not None:
                self.core.ingest_stats(cam, {"detections": dets, "red": 0, "green": 0, "total": len(dets), "fps": 20}, now)
            snap = self.core.tick(now)
            time.sleep(0.05)
        return snap

    def arm(self):
        ok, _ = self.core.request_arm()
        self.assertTrue(ok)
        self.assertTrue(wait_for(lambda: self.link.status()["armed"]))

    def test_starts_manual_disarmed_no_autoarm(self):
        snap = self.run_ticks(0.5)
        self.assertEqual(snap["mode"], MODE_MANUAL)
        self.assertFalse(self.px4.armed)
        self.assertEqual(snap["state"], "DISARMED")
        self.assertEqual(self.px4.last_z, 500)

    def test_auto_refused_when_disarmed(self):
        ok, why = self.core.request_mode("AUTO")
        self.assertFalse(ok)
        self.assertIn("ARMED", why)
        self.assertEqual(self.core.mode, MODE_MANUAL)

    def test_manual_mode_ignores_detections(self):
        self.arm()
        self.run_ticks(1.0, [det("green")])
        self.assertEqual(self.px4.last_z, 500)

    def test_manual_command_moves_and_expires(self):
        self.arm()
        end = time.monotonic() + 0.6
        while time.monotonic() < end:
            self.core.set_manual_command(FORWARD)
            self.core.tick()
            time.sleep(0.05)
        self.assertEqual(self.px4.last_z, 600)
        self.run_ticks(1.5)                           # tombol dilepas / tidak di-refresh
        self.assertEqual(self.px4.last_z, 500)

    def test_auto_full_chain(self):
        self.arm()
        ok, why = self.core.request_mode("AUTO")
        self.assertTrue(ok, why)
        snap = self.run_ticks(1.5, [det("green")])
        self.assertEqual(self.px4.last_z, 600)
        self.assertEqual(snap["decision"], "MAJU")
        self.assertEqual(snap["state"], "THRUSTER MOVING")
        self.run_ticks(1.2, [det("red")])
        self.assertEqual(self.px4.last_z, 400)
        snap = self.run_ticks(1.0, [])                # tidak ada deteksi
        self.assertEqual(self.px4.last_z, 500)
        self.assertEqual(snap["decision"], "STOP")
        self.assertEqual(snap["mode"], MODE_AUTO)     # no-detection = STOP, bukan keluar dari AUTO

    def test_auto_drops_to_manual_on_disarm(self):
        self.arm()
        self.core.request_mode("AUTO")
        self.run_ticks(0.8, [det("green")])
        self.px4.armed = False                        # mis. di-disarm dari sumber lain
        snap = self.run_ticks(1.2, [det("green")])
        self.assertEqual(snap["mode"], MODE_MANUAL)
        self.assertEqual(self.px4.last_z, 500)

    def test_auto_drops_on_heartbeat_loss(self):
        self.arm()
        self.core.request_mode("AUTO")
        self.run_ticks(0.8, [det("green")])
        self.px4.send_heartbeat = False
        snap = self.run_ticks(4.5, [det("green")])
        self.assertEqual(snap["mode"], MODE_MANUAL)
        self.assertEqual(self.px4.last_z, 500)

    def test_estop_latch(self):
        self.arm()
        self.core.request_mode("AUTO")
        self.run_ticks(0.8, [det("green")])
        self.core.emergency_stop()
        snap = self.run_ticks(1.0, [det("green")])
        self.assertEqual(snap["state"], "EMERGENCY STOP")
        self.assertFalse(self.px4.armed)
        self.assertEqual(self.px4.last_z, 500)
        ok, _ = self.core.request_arm()
        self.assertFalse(ok)                          # terkunci
        self.core.reset_estop()
        self.assertTrue(self.core.request_arm()[0])

    def test_low_battery_blocks_auto(self):
        self.px4.battery_v = 13.0                     # 3.25 V/sel < cutoff
        self.arm()
        self.assertTrue(wait_for(lambda: self.link.telemetry.snapshot()["battery_voltage"].available))
        time.sleep(0.4)
        ok, why = self.core.request_mode("AUTO")
        self.assertFalse(ok)
        self.assertIn("Baterai", why)

    def test_events_have_readable_logs(self):
        self.arm()
        self.core.request_mode("AUTO")
        self.run_ticks(1.2, [det("green")])
        text = " | ".join(f"[{tag}] {t}" for _, _, tag, t in self.core.pop_events())
        for needle in ("[PX4] Connected", "[PX4] Vehicle Armed", "[AUTO] Green_Buoy detected", "[DECISION] FORWARD"):
            self.assertIn(needle, text)


class SimulatedLinkTests(unittest.TestCase):
    def test_core_with_simulated_link_same_logic(self):
        core = ControlCore(SimulatedLink())
        core.link.start()
        self.assertFalse(core.request_mode("AUTO")[0])
        core.request_arm()
        self.assertTrue(core.request_mode("AUTO")[0])
        end = time.monotonic() + 1.0
        snap = None
        while time.monotonic() < end:
            now = time.monotonic()
            core.ingest_stats("front", {"detections": [det("green")], "fps": 20}, now)
            snap = core.tick(now)
            time.sleep(0.05)
        self.assertEqual(snap["link"]["output"], FORWARD)


if __name__ == "__main__":
    unittest.main(verbosity=2)
