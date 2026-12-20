"""Pengelola TUNGGAL koneksi MAVLink ke Pixhawk: kontrol 1 thruster + telemetri.

Semua baca/tulis serial/UDP dikerjakan oleh SATU thread internal ("MavlinkIO"),
sehingga method publik aman dipanggil dari thread GUI / worker / headless.

Metode kontrol (HANYA SATU per firmware, tidak ada perintah yang bertabrakan):
    PX4       : MANUAL_CONTROL (seperti joystick QGroundControl), mode PX4 MANUAL.
                z = 0..1000, 500 = netral (PX4 memetakan ke throttle -1..+1).
                Syarat PX4: COM_RC_IN_MODE mengizinkan joystick/MAVLink.
    ArduRover : RC_CHANNELS_OVERRIDE channel throttle (jalur lama dipertahankan).
    Offboard / ACTUATOR_CONTROL TIDAK dipakai (tidak diperlukan & berisiko konflik).

Keamanan:
    - Output non-netral HANYA dikirim jika link sehat DAN kendaraan ARMED.
    - ARM/mode tidak dianggap berhasil hanya karena terkirim: diverifikasi dari
      COMMAND_ACK + status HEARTBEAT (armed flag, custom_mode).
    - Watchdog: set_command() tidak dipanggil selama COMMAND_TIMEOUT_S -> netral.
    - Heartbeat hilang -> netral + flag failsafe, lalu sambung ulang.
    - emergency_stop(): netral + force-disarm, diulang ESTOP_REPEAT kali; diproses
      lebih dulu daripada pekerjaan lain di loop.
    - Program mati total: PX4 memicu failsafe kehilangan manual control setelah
      COM_RC_LOSS_T; ArduPilot melepas override setelah RC_OVERRIDE_TIME.

Nilai PWM/persen di status() adalah COMMANDED (yang diminta/dikirim), BUKAN feedback
terukur dari ESC/motor. PX4 tidak mengirim PWM output lewat jalur ini.
"""
from __future__ import annotations

import queue
import threading
import time
from collections import deque
from typing import Any, Optional

from config import (
    ACTUATOR_TEST_FUNCTION,
    AUTOPILOT,
    COMMAND_ACK_TIMEOUT_S,
    COMMAND_TIMEOUT_S,
    CONTROL_RATE_HZ,
    DEFAULT_THRUST_PERCENT,
    DIRECTION_CHANGE_PAUSE_S,
    ESTOP_REPEAT,
    HEARTBEAT_TIMEOUT_S,
    MAVLINK_BAUD,
    MAVLINK_CONNECTION,
    MAVLINK_SOURCE_COMPONENT,
    MAVLINK_SOURCE_SYSTEM,
    PWM_MAX,
    PWM_MIN,
    PWM_NEUTRAL,
    REVERSE_THRUSTER_DIRECTION,
    TELEMETRY_RATES_HZ,
    THROTTLE_RC_CHANNEL,
    THRUST_LIMIT_PERCENT,
    VEHICLE_MODE,
)
from decision import FORWARD, MOVING, NEUTRAL, REVERSE
from telemetry import TelemetryStore

LEVEL_INFO, LEVEL_WARN, LEVEL_ERROR, LEVEL_OK = "INFO", "WARNING", "ERROR", "SUCCESS"

_PIXHAWK_USB_VIDS = {0x1209, 0x26AC, 0x2DAE, 0x3162}
_PIXHAWK_KEYWORDS = ("pixhawk", "ardupilot", "px4", "cube", "holybro", "fmu", "mavlink")

_ROVER_MODES = {"MANUAL": 0, "ACRO": 1, "STEERING": 3, "HOLD": 4, "LOITER": 5}
_PX4_MAIN_MODES = {"MANUAL": 1, "ALTCTL": 2, "POSCTL": 3, "POSITION": 3, "ACRO": 5, "STABILIZED": 7}
_PX4_MAIN_NAMES = {1: "MANUAL", 2: "ALTCTL", 3: "POSCTL", 4: "AUTO", 5: "ACRO",
                   6: "OFFBOARD", 7: "STABILIZED", 8: "RATTITUDE"}
_PX4_AUTO_SUB = {1: "READY", 2: "TAKEOFF", 3: "HOLD", 4: "MISSION", 5: "RTL", 6: "LAND"}

_FORCE_DISARM_MAGIC = 21196
_MAV_AUTOPILOT_PX4 = 12
_MAV_CMD_DO_SET_MODE = 176
_MAV_CMD_ACTUATOR_TEST = 310
_MAV_CMD_SET_MESSAGE_INTERVAL = 511


def px4_mode_name(custom_mode: int) -> str:
    main = (custom_mode >> 16) & 0xFF
    sub = (custom_mode >> 24) & 0xFF
    name = _PX4_MAIN_NAMES.get(main, f"MODE{main}")
    if main == 4:
        name = f"AUTO.{_PX4_AUTO_SUB.get(sub, sub)}"
    return name


def throttle_for(command: str, thrust_percent: float) -> float:
    """Perintah + persen tenaga -> throttle ternormalisasi -1.0 .. +1.0 (dibatasi THRUST_LIMIT_PERCENT)."""
    pct = max(0.0, min(float(THRUST_LIMIT_PERCENT), float(thrust_percent))) / 100.0
    if REVERSE_THRUSTER_DIRECTION and command in MOVING:
        command = REVERSE if command == FORWARD else FORWARD
    if command == FORWARD:
        return pct
    if command == REVERSE:
        return -pct
    return 0.0


def pwm_from_throttle(throttle: float) -> int:
    """Throttle -1..1 -> PWM µs (ArduPilot; untuk PX4 hanya PERKIRAAN tampilan)."""
    t = max(-1.0, min(1.0, float(throttle)))
    pwm = PWM_NEUTRAL + (PWM_MAX - PWM_NEUTRAL) * t if t >= 0 else PWM_NEUTRAL + (PWM_NEUTRAL - PWM_MIN) * t
    return int(round(max(PWM_MIN, min(PWM_MAX, pwm))))


def px4_z_from_throttle(throttle: float) -> int:
    """Throttle -1..1 -> MANUAL_CONTROL.z 0..1000 (500 = netral)."""
    t = max(-1.0, min(1.0, float(throttle)))
    return int(round(500 + 500 * t))


def pwm_for(command: str, thrust_percent: float) -> int:
    return pwm_from_throttle(throttle_for(command, thrust_percent))


class ThrusterController:
    def __init__(
        self,
        connection: str = MAVLINK_CONNECTION,
        baud: int = MAVLINK_BAUD,
        thrust_percent: float = DEFAULT_THRUST_PERCENT,
        autopilot: str = AUTOPILOT,
    ) -> None:
        if not 1 <= int(THROTTLE_RC_CHANNEL) <= 8:
            raise ValueError("THROTTLE_RC_CHANNEL harus 1..8")
        self.connection = str(connection)
        self.baud = int(baud)
        self._autopilot_setting = str(autopilot).lower()
        self.telemetry = TelemetryStore()

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._requests: "queue.Queue[tuple]" = queue.Queue()
        self._events: deque[tuple[str, str, str, str]] = deque(maxlen=500)
        self._thread: Optional[threading.Thread] = None
        self._master = None
        self._mavutil = None
        self._disarm_on_exit = True

        self._command = NEUTRAL
        self._command_time = float("-inf")
        self._thrust_percent = min(float(thrust_percent), float(THRUST_LIMIT_PERCENT))

        self._connected = False
        self._port = ""
        self._autopilot = ""
        self._armed = False
        self._mode = "-"
        self._vehicle_type: Optional[int] = None
        self._last_heartbeat = float("-inf")
        self._throttle = 0.0
        self._pwm = PWM_NEUTRAL
        self._signal = "-"
        self._output = NEUTRAL
        self._watchdog_active = False
        self._failsafe = False
        self._error = ""
        self._tx_count = 0
        self._acks: dict[int, tuple[int, float]] = {}
        self._arm_state = "IDLE"       # IDLE / SETTING_MODE / ARMING / OK / FAILED
        self._arm_detail = ""
        self._op: Optional[dict] = None
        self._estop_active = False
        self._last_dir = NEUTRAL
        self._last_dir_time = float("-inf")
        self._actuator_test: Optional[dict] = None

    # ------------------------------------------------------------------ API
    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run, name="MavlinkIO", daemon=True)
        self._thread.start()

    def stop(self, disarm: bool = True, timeout: float = 3.0) -> None:
        with self._lock:
            self._command = NEUTRAL
            self._command_time = time.monotonic()
        self._disarm_on_exit = disarm
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout)
        self._thread = None

    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def set_command(self, command: str) -> None:
        """Panggil terus (>= 5x/detik). Jika berhenti dipanggil -> watchdog netral."""
        if command not in (FORWARD, REVERSE, NEUTRAL):
            command = NEUTRAL
        with self._lock:
            if self._estop_active:
                command = NEUTRAL
            self._command = command
            self._command_time = time.monotonic()

    def set_thrust_percent(self, percent: float) -> None:
        with self._lock:
            self._thrust_percent = max(0.0, min(float(THRUST_LIMIT_PERCENT), float(percent)))

    def arm(self) -> None:
        """Minta mode VEHICLE_MODE lalu ARM; hasil diverifikasi (lihat status()['arm_state'])."""
        with self._lock:
            self._estop_active = False
        self._requests.put(("arm",))

    def disarm(self) -> None:
        self._requests.put(("disarm",))

    def emergency_stop(self) -> None:
        """Netral seketika + force disarm. Diprioritaskan di loop I/O."""
        with self._lock:
            self._estop_active = True
            self._command = NEUTRAL
            self._command_time = time.monotonic()
        self._requests.put(("estop",))

    def clear_estop(self) -> None:
        with self._lock:
            self._estop_active = False

    def actuator_test(self, value: float, seconds: float) -> None:
        """MAV_CMD_ACTUATOR_TEST pada ACTUATOR_TEST_FUNCTION (hanya untuk test_thruster.py)."""
        self._requests.put(("actuator_test", float(value), float(seconds)))

    def status(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            hb_age = now - self._last_heartbeat
            link_ok = self._connected and hb_age <= HEARTBEAT_TIMEOUT_S
            arm_ack = self._acks.get(400)
            return {
                "connected": self._connected,
                "link_ok": link_ok,
                "port": self._port,
                "autopilot": self._autopilot or "-",
                "armed": self._armed,
                "mode": self._mode,
                "heartbeat_age": hb_age,
                "throttle": self._throttle,
                "pwm": self._pwm,
                "signal": self._signal,
                "output": self._output,
                "requested": self._command,
                "watchdog": self._watchdog_active,
                "failsafe": self._failsafe,
                "thrust_percent": self._thrust_percent,
                "error": self._error,
                "tx_count": self._tx_count,
                "arm_state": self._arm_state,
                "arm_detail": self._arm_detail,
                "arm_ack_result": arm_ack[0] if arm_ack else None,
                "estop": self._estop_active,
                "vehicle_type": self._vehicle_type,
            }

    def pop_events(self) -> list[tuple[str, str, str, str]]:
        """[(HH:MM:SS, level, tag, teks)]"""
        out = []
        while self._events:
            try:
                out.append(self._events.popleft())
            except IndexError:
                break
        return out

    def pop_messages(self) -> list[str]:
        """Kompatibilitas lama: daftar string log."""
        return [f"{t}  [{tag}] {text}" for t, _lvl, tag, text in self.pop_events()]

    # ------------------------------------------------------------ internal
    def _log(self, text: str, level: str = LEVEL_INFO, tag: str = "PX4") -> None:
        self._events.append((time.strftime("%H:%M:%S"), level, tag, text))

    def _set_error(self, text: str) -> None:
        with self._lock:
            changed = text != self._error
            self._error = text
        if text and changed:
            self._log(text, LEVEL_ERROR)

    def _run(self) -> None:
        period = 1.0 / max(1.0, float(CONTROL_RATE_HZ))
        last_send = 0.0
        last_gcs_hb = 0.0
        while not self._stop_event.is_set():
            if self._master is None:
                if not self._try_connect():
                    self._stop_event.wait(2.0)
                continue
            try:
                # 1) E-STOP / permintaan operator lebih dulu, 2) baca, 3) kirim
                self._process_requests()
                self._read_messages()
                self._advance_operation()
                now = time.monotonic()
                throttle = self._compute_output(now)
                if now - last_send >= period:
                    self._send_throttle(throttle)
                    last_send = now
                if now - last_gcs_hb >= 1.0:
                    self._send_gcs_heartbeat()
                    last_gcs_hb = now
                self._update_link(now)
            except Exception as exc:
                self._set_error(f"Link Pixhawk error: {exc}. Mencoba sambung ulang...")
                self._close_master()
            time.sleep(0.005)
        self._shutdown()

    def _update_link(self, now: float) -> None:
        age = now - self._last_heartbeat
        with self._lock:
            was = self._connected
            self._connected = age <= HEARTBEAT_TIMEOUT_S
            now_ok = self._connected
        if was and not now_ok:
            self._log("Heartbeat hilang -> NETRAL (failsafe)", LEVEL_ERROR, "FAILSAFE")
        elif not was and now_ok:
            self._log("Heartbeat pulih", LEVEL_OK)
        if age > 10.0:
            self._log("Tidak ada heartbeat >10 s, menyambung ulang", LEVEL_WARN)
            self._close_master()

    # ---- koneksi
    def _import_mavutil(self):
        if self._mavutil is None:
            from pymavlink import mavutil

            self._mavutil = mavutil
        return self._mavutil

    def _candidate_devices(self) -> list[str]:
        if self.connection.lower() != "auto":
            return [self.connection]
        try:
            from serial.tools import list_ports
        except ImportError as exc:
            raise RuntimeError("pyserial belum terinstal: pip install pyserial") from exc
        found: list[str] = []
        others: list[str] = []
        for port in list_ports.comports():
            text = " ".join(
                str(x) for x in (port.description, port.manufacturer, port.product, port.hwid) if x
            ).lower()
            if (port.vid in _PIXHAWK_USB_VIDS) or any(k in text for k in _PIXHAWK_KEYWORDS):
                found.append(port.device)
            else:
                others.append(f"{port.device} ({port.description})")
        if not found:
            raise RuntimeError(
                "Pixhawk tidak ditemukan otomatis. Port yang ada: "
                + (", ".join(others) or "tidak ada")
                + ". Isi MAVLINK_CONNECTION di config.py (mis. 'COM5')."
            )
        return sorted(found, key=lambda d: (len(d), d))

    def _resolve_autopilot(self, hb) -> str:
        if self._autopilot_setting in ("px4", "ardupilot"):
            return self._autopilot_setting
        return "px4" if int(hb.autopilot) == _MAV_AUTOPILOT_PX4 else "ardupilot"

    def _mode_of(self, hb) -> str:
        if self._autopilot == "px4":
            return px4_mode_name(int(hb.custom_mode))
        return self._mavutil.mode_string_v10(hb)

    def _try_connect(self) -> bool:
        try:
            mavutil = self._import_mavutil()
        except ImportError:
            self._set_error("pymavlink belum terinstal: pip install pymavlink pyserial")
            self._stop_event.wait(3.0)
            return False
        try:
            devices = self._candidate_devices()
        except Exception as exc:
            self._set_error(str(exc))
            return False

        for device in devices:
            if self._stop_event.is_set():
                return False
            master = None
            try:
                self._log(f"Menghubungkan ke {device} ...")
                master = mavutil.mavlink_connection(
                    device, baud=self.baud,
                    source_system=MAVLINK_SOURCE_SYSTEM, source_component=MAVLINK_SOURCE_COMPONENT,
                )
                hb = self._wait_autopilot_heartbeat(master, timeout=5.0)
                if hb is None:
                    self._log(f"Tidak ada heartbeat dari {device}", LEVEL_WARN)
                    master.close()
                    continue
                master.target_system = hb.get_srcSystem()
                master.target_component = hb.get_srcComponent()
                self._master = master
                autopilot = self._resolve_autopilot(hb)
                with self._lock:
                    self._port = device
                    self._autopilot = autopilot
                    self._connected = True
                    self._vehicle_type = int(hb.type)
                    self._last_heartbeat = time.monotonic()
                    self._armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    self._mode = self._mode_of(hb)
                    self._error = ""
                self.telemetry.clear()
                self._log("Connected", LEVEL_OK)
                self._log(f"{device} · {autopilot.upper()} · sysid {master.target_system} · mode {self._mode}")
                if int(hb.type) not in (mavutil.mavlink.MAV_TYPE_SURFACE_BOAT, mavutil.mavlink.MAV_TYPE_GROUND_ROVER):
                    self._log(f"Tipe kendaraan MAVLink = {hb.type} (bukan Boat/Rover). Periksa Airframe di QGC.", LEVEL_WARN)
                self._request_telemetry()
                return True
            except Exception as exc:
                self._log(f"Gagal buka {device}: {exc}", LEVEL_WARN)
                if master is not None:
                    try:
                        master.close()
                    except Exception:
                        pass
        self._set_error("Pixhawk belum terhubung. Tutup QGC/Mission Planner, cek kabel USB / port di config.py.")
        return False

    def _wait_autopilot_heartbeat(self, master, timeout: float):
        mavutil = self._mavutil
        deadline = time.monotonic() + timeout
        try:
            master.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        except Exception:
            pass
        while time.monotonic() < deadline and not self._stop_event.is_set():
            msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if msg is None:
                continue
            if msg.type == mavutil.mavlink.MAV_TYPE_GCS:
                continue
            if msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                continue
            return msg
        return None

    def _close_master(self) -> None:
        if self._master is not None:
            try:
                self._master.close()
            except Exception:
                pass
        self._master = None
        with self._lock:
            self._connected = False
            self._armed = False

    def _request_telemetry(self) -> None:
        """Minta laju pesan telemetri (PX4 & ArduPilot mendukung SET_MESSAGE_INTERVAL)."""
        mavutil = self._mavutil
        for name, hz in TELEMETRY_RATES_HZ.items():
            msg_id = getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{name}", None)
            if msg_id is None or hz <= 0:
                continue
            self._master.mav.command_long_send(
                self._master.target_system, self._master.target_component,
                _MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, int(1e6 / hz), 0, 0, 0, 0, 0,
            )
        self._log("Telemetri diminta: " + ", ".join(TELEMETRY_RATES_HZ), tag="TELEMETRY")

    # ---- baca pesan
    def _read_messages(self) -> None:
        mavutil = self._mavutil
        master = self._master
        for _ in range(300):
            msg = master.recv_match(blocking=False)
            if msg is None:
                break
            mtype = msg.get_type()
            if mtype == "BAD_DATA" or msg.get_srcSystem() != master.target_system:
                continue
            if mtype == "HEARTBEAT":
                if msg.get_srcComponent() != master.target_component:
                    continue
                with self._lock:
                    self._last_heartbeat = time.monotonic()
                    was_armed = self._armed
                    self._armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    mode = self._mode_of(msg)
                    mode_changed = mode != self._mode
                    self._mode = mode
                    armed = self._armed
                if was_armed != armed:
                    self._log("Vehicle Armed" if armed else "Vehicle Disarmed", LEVEL_OK if armed else LEVEL_INFO)
                if mode_changed:
                    self._log(f"Mode: {mode}")
            elif mtype == "STATUSTEXT":
                text = str(msg.text)
                level = LEVEL_ERROR if msg.severity <= 3 else LEVEL_WARN if msg.severity == 4 else LEVEL_INFO
                self._log(text, level)
            elif mtype == "COMMAND_ACK":
                self._handle_ack(msg)
            else:
                self.telemetry.ingest(msg)

    def _handle_ack(self, msg) -> None:
        mavutil = self._mavutil
        ok = msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED
        with self._lock:
            self._acks[int(msg.command)] = (int(msg.result), time.monotonic())
        names = {400: "ARM/DISARM", _MAV_CMD_DO_SET_MODE: "SET_MODE",
                 _MAV_CMD_ACTUATOR_TEST: "ACTUATOR_TEST", _MAV_CMD_SET_MESSAGE_INTERVAL: "MSG_INTERVAL"}
        name = names.get(int(msg.command))
        if name is None:
            return
        if int(msg.command) == _MAV_CMD_SET_MESSAGE_INTERVAL and ok:
            return
        self._log(f"{name} {'diterima (ACK ACCEPTED)' if ok else f'DITOLAK/GAGAL (result={msg.result})'}",
                  LEVEL_OK if ok else LEVEL_ERROR)

    # ---- permintaan operator
    def _process_requests(self) -> None:
        while True:
            try:
                req = self._requests.get_nowait()
            except queue.Empty:
                return
            kind = req[0]
            if kind == "estop":
                self._op = None
                for _ in range(max(1, int(ESTOP_REPEAT))):
                    self._send_throttle(0.0)
                    self._send_arm(False, force=True, quiet=True)
                    time.sleep(0.01)
                with self._lock:
                    self._arm_state, self._arm_detail = "IDLE", "E-STOP"
                self._log("EMERGENCY STOP: netral + force disarm terkirim", LEVEL_ERROR, "FAILSAFE")
            elif kind == "disarm":
                self._op = None
                self._send_throttle(0.0)
                self._send_arm(False)
            elif kind == "arm":
                self._op = {"name": "arm", "step": "mode", "t0": time.monotonic(), "sent": False}
                with self._lock:
                    self._arm_state, self._arm_detail = "SETTING_MODE", f"Minta mode {VEHICLE_MODE}"
            elif kind == "actuator_test":
                self._send_actuator_test(req[1], req[2])

    def _mode_is_target(self) -> bool:
        return self._mode.upper() == VEHICLE_MODE.upper()

    def _advance_operation(self) -> None:
        """State machine ARM: set mode -> tunggu mode benar -> ARM -> tunggu armed (diverifikasi)."""
        op = self._op
        if op is None or op.get("name") != "arm":
            return
        now = time.monotonic()
        if op["step"] == "mode":
            if self._mode_is_target():
                op["step"], op["t0"], op["sent"] = "arm", now, False
                with self._lock:
                    self._arm_state, self._arm_detail = "ARMING", "Mode OK, mengirim ARM"
                return
            if not op["sent"]:
                self._send_set_mode(VEHICLE_MODE)
                op["sent"] = True
            if now - op["t0"] > COMMAND_ACK_TIMEOUT_S:
                self._fail_op(f"Mode tidak berubah ke {VEHICLE_MODE} (sekarang {self._mode}). Periksa airframe/parameter PX4.")
        elif op["step"] == "arm":
            if self._armed:
                with self._lock:
                    self._arm_state, self._arm_detail = "OK", "ARMED terverifikasi dari heartbeat"
                self._op = None
                return
            if not op["sent"]:
                self._send_arm(True)
                op["sent"] = True
            ack = self._acks.get(400)
            if ack and ack[1] >= op["t0"] and ack[0] != 0:
                self._fail_op(f"ARM ditolak Pixhawk (result={ack[0]}). Baca pesan PreArm/Arming denied di log.")
            elif now - op["t0"] > COMMAND_ACK_TIMEOUT_S + 2.0:
                self._fail_op("ARM tidak terverifikasi (heartbeat tidak menunjukkan ARMED).")

    def _fail_op(self, text: str) -> None:
        self._op = None
        with self._lock:
            self._arm_state, self._arm_detail = "FAILED", text
        self._log(text, LEVEL_ERROR)

    def _send_set_mode(self, mode_name: str) -> None:
        mavutil = self._mavutil
        name = mode_name.upper()
        if self._autopilot == "px4":
            main_mode = _PX4_MAIN_MODES.get(name)
            if main_mode is None:
                self._fail_op(f"Mode PX4 {mode_name} tidak dikenal")
                return
            self._master.mav.command_long_send(
                self._master.target_system, self._master.target_component, _MAV_CMD_DO_SET_MODE, 0,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main_mode, 0, 0, 0, 0, 0,
            )
        else:
            mapping = None
            if self._vehicle_type is not None:
                try:
                    mapping = mavutil.mode_mapping_byname(self._vehicle_type)
                except Exception:
                    mapping = None
            mode_id = (mapping or _ROVER_MODES).get(name)
            if mode_id is None:
                self._fail_op(f"Mode {mode_name} tidak dikenal")
                return
            self._master.mav.set_mode_send(
                self._master.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, int(mode_id)
            )
        self._log(f"Minta mode {name}")

    def _send_arm(self, arm: bool, force: bool = False, quiet: bool = False) -> None:
        mavutil = self._mavutil
        self._master.mav.command_long_send(
            self._master.target_system, self._master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1 if arm else 0, _FORCE_DISARM_MAGIC if force else 0, 0, 0, 0, 0, 0,
        )
        if not quiet:
            self._log("Minta ARM" if arm else ("Minta FORCE DISARM" if force else "Minta DISARM"))

    def _send_actuator_test(self, value: float, seconds: float) -> None:
        """PX4: MAV_CMD_ACTUATOR_TEST. param1=nilai -1..1 (NaN=lepas), param2=timeout, param5=fungsi output."""
        nan = float("nan")
        v = max(-1.0, min(1.0, value)) if value == value else nan
        self._master.mav.command_long_send(
            self._master.target_system, self._master.target_component, _MAV_CMD_ACTUATOR_TEST, 0,
            v, max(0.0, seconds), 0, 0, float(ACTUATOR_TEST_FUNCTION), 0, 0,
        )
        self._log(f"Actuator test fungsi {ACTUATOR_TEST_FUNCTION}: nilai {v}, {seconds}s", tag="THRUSTER")

    # ---- output thruster
    def _compute_output(self, now: float) -> float:
        with self._lock:
            command = self._command
            command_time = self._command_time
            percent = self._thrust_percent
            armed = self._armed
            link_ok = (now - self._last_heartbeat) <= HEARTBEAT_TIMEOUT_S
            estop = self._estop_active

        watchdog = now - command_time > COMMAND_TIMEOUT_S
        failsafe = not link_ok
        if watchdog or failsafe or estop or not armed:
            command = NEUTRAL   # gerak hanya jika ARMED, link sehat, perintah segar

        effective = NEUTRAL
        if command in MOVING:
            opposite_recent = (
                self._last_dir in MOVING and command != self._last_dir
                and now - self._last_dir_time < DIRECTION_CHANGE_PAUSE_S
            )
            if not opposite_recent:
                effective = command
                self._last_dir = command
                self._last_dir_time = now

        throttle = throttle_for(effective, percent)
        with self._lock:
            if watchdog and not self._watchdog_active and self._output != NEUTRAL:
                self._log("Watchdog: tidak ada perintah baru -> NETRAL", LEVEL_WARN, "FAILSAFE")
            if failsafe and not self._failsafe:
                pass
            self._watchdog_active = watchdog
            self._failsafe = failsafe
            self._output = effective
            self._throttle = throttle
            self._pwm = pwm_from_throttle(throttle)
            self._signal = (f"joystick z={px4_z_from_throttle(throttle)}" if self._autopilot == "px4"
                            else f"PWM {self._pwm}")
        return throttle

    def _send_throttle(self, throttle: float) -> None:
        if self._master is None:
            return
        if self._autopilot == "px4":
            # MANUAL_CONTROL: x=pitch, y=roll, z=throttle 0..1000 (500=netral), r=yaw, buttons
            self._master.mav.manual_control_send(
                self._master.target_system, 0, 0, px4_z_from_throttle(throttle), 0, 0
            )
        else:
            channels = [0] * 8
            channels[int(THROTTLE_RC_CHANNEL) - 1] = pwm_from_throttle(throttle)
            self._master.mav.rc_channels_override_send(
                self._master.target_system, self._master.target_component, *channels
            )
        with self._lock:
            self._tx_count += 1

    def _release_override(self) -> None:
        if self._autopilot == "px4":
            return
        self._master.mav.rc_channels_override_send(
            self._master.target_system, self._master.target_component, *([0] * 8)
        )

    def _send_gcs_heartbeat(self) -> None:
        mavutil = self._mavutil
        self._master.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def _shutdown(self) -> None:
        if self._master is None:
            return
        try:
            for _ in range(5):
                self._send_throttle(0.0)
                time.sleep(0.05)
            if self._disarm_on_exit:
                self._send_arm(False)
                for _ in range(4):
                    self._send_throttle(0.0)
                    time.sleep(0.05)
            self._release_override()
        except Exception:
            pass
        with self._lock:
            self._throttle = 0.0
            self._pwm = PWM_NEUTRAL
            self._output = NEUTRAL
        self._close_master()
        self._log("Koneksi Pixhawk ditutup", tag="PX4")
