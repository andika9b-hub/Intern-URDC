"""PX4 PALSU (simulasi MAVLink via UDP) untuk menguji aplikasi TANPA hardware.

Ini hanya meniru perilaku protokol yang kita pakai: HEARTBEAT, ATTITUDE, HIGHRES_IMU,
SYS_STATUS, balasan COMMAND_ACK untuk DO_SET_MODE / ARM / SET_MESSAGE_INTERVAL /
ACTUATOR_TEST, dan merekam MANUAL_CONTROL yang diterima.
TIDAK membuktikan perilaku PX4, ESC, atau thruster sungguhan.

Jalankan manual (terminal 1):   python tools/fake_px4.py --port 14660
Lalu di config.py / --port:     MAVLINK_CONNECTION = "udpin:127.0.0.1:14660"
"""
from __future__ import annotations

import argparse
import math
import threading
import time

from pymavlink import mavutil

M = mavutil.mavlink


class FakePX4:
    def __init__(self, port: int, with_local_position: bool = False, refuse_arm: bool = False,
                 battery_v: float = 15.2) -> None:
        self.port = port
        self.with_local_position = with_local_position
        self.refuse_arm = refuse_arm
        self.battery_v = battery_v
        self.armed = False
        self.main_mode = 1            # MANUAL
        self.send_heartbeat = True
        self.send_telemetry = True
        self.last_z = None            # z MANUAL_CONTROL terakhir (500 = netral)
        self.last_z_time = 0.0
        self.z_history: list[int] = []
        self.manual_count = 0
        self.commands: list[tuple[int, float, float]] = []
        self.actuator_tests: list[tuple[float, float, float]] = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="FakePX4")
        self.conn = None

    def start(self) -> "FakePX4":
        self.conn = mavutil.mavlink_connection(f"udpout:127.0.0.1:{self.port}", source_system=1, source_component=1)
        self._thread.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(2)
        try:
            self.conn.close()
        except Exception:
            pass

    def _hb(self) -> None:
        base = M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (M.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
        self.conn.mav.heartbeat_send(M.MAV_TYPE_SURFACE_BOAT, M.MAV_AUTOPILOT_PX4, base,
                                     self.main_mode << 16, M.MAV_STATE_ACTIVE)

    def _telemetry(self, t: float) -> None:
        ms = int(t * 1000) & 0xFFFFFFFF
        yaw = (t * 0.2) % (2 * math.pi)
        self.conn.mav.attitude_send(ms, 0.05, -0.03, yaw - math.pi if yaw > math.pi else yaw, 0, 0, 0)
        # diam datar: accel FRD = [0, 0, -g]
        self.conn.mav.highres_imu_send(int(t * 1e6), 0.0, 0.0, -9.80665, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xFFF)
        self.conn.mav.sys_status_send(0, 0, 0, 500, int(self.battery_v * 1000), 120, 80, 0, 0, 0, 0, 0, 0)
        if self.with_local_position:
            self.conn.mav.local_position_ned_send(ms, 0, 0, 0, 1.0, 0.0, 0.0)

    def _ack(self, cmd: int, result: int) -> None:
        self.conn.mav.command_ack_send(cmd, result)

    def _handle(self, msg) -> None:
        t = msg.get_type()
        if t == "COMMAND_LONG":
            c = msg.command
            self.commands.append((c, msg.param1, msg.param2))
            if c == 176:      # DO_SET_MODE
                self.main_mode = int(msg.param2)
                self._ack(c, M.MAV_RESULT_ACCEPTED)
            elif c == 400:    # ARM/DISARM
                if msg.param1 == 1:
                    if self.refuse_arm:
                        self.conn.mav.statustext_send(M.MAV_SEVERITY_CRITICAL, b"Arming denied: simulated refusal")
                        self._ack(c, M.MAV_RESULT_DENIED)
                    else:
                        self.armed = True
                        self._ack(c, M.MAV_RESULT_ACCEPTED)
                else:
                    self.armed = False
                    self._ack(c, M.MAV_RESULT_ACCEPTED)
            elif c == 310:    # ACTUATOR_TEST
                self.actuator_tests.append((msg.param1, msg.param2, msg.param5))
                self._ack(c, M.MAV_RESULT_ACCEPTED)
            else:
                self._ack(c, M.MAV_RESULT_ACCEPTED)
        elif t == "MANUAL_CONTROL":
            self.last_z = int(msg.z)
            self.last_z_time = time.monotonic()
            self.z_history.append(self.last_z)
            self.manual_count += 1

    def _run(self) -> None:
        last_hb = last_tel = 0.0
        t0 = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            if self.send_heartbeat and now - last_hb >= 0.5:
                self._hb()
                last_hb = now
            if self.send_telemetry and now - last_tel >= 0.1:
                self._telemetry(now - t0)
                last_tel = now
            while True:
                msg = self.conn.recv_match(blocking=False)
                if msg is None:
                    break
                self._handle(msg)
            time.sleep(0.005)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=14660)
    ap.add_argument("--local-position", action="store_true")
    a = ap.parse_args()
    sim = FakePX4(a.port, with_local_position=a.local_position).start()
    print(f"FakePX4 aktif -> udpin:127.0.0.1:{a.port}  (Ctrl+C untuk berhenti)")
    try:
        while True:
            time.sleep(1)
            print(f"\rarmed={sim.armed} mode={sim.main_mode} z={sim.last_z} frames={sim.manual_count}   ", end="")
    except KeyboardInterrupt:
        sim.stop()
