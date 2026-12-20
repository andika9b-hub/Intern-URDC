"""Inti kontrol TUNGGAL: dipakai GUI (ui.py) DAN headless (run_headless.py).

    deteksi YOLO -> ThrustDecision -> [gerbang keselamatan] -> link (ThrusterController)

Hanya modul ini yang memutuskan perintah akhir ke thruster. Tidak ada logika
kontrol thruster lain di GUI maupun headless (keduanya hanya memanggil
ingest_*, tick(), dan tombol-tombol aksi di bawah).

Mode:
    MANUAL (default saat start) : operator yang menggerakkan thruster (manual_command).
                                  Deteksi tetap dihitung & ditampilkan, TIDAK menggerakkan thruster.
    AUTO                        : keputusan dari decision engine. Hanya boleh aktif jika link sehat,
                                  ARMED, mode PX4 benar, baterai tidak di bawah cutoff, tidak E-STOP.
                                  Jika syarat hilang saat AUTO -> STOP dan kembali ke MANUAL.

Modul ini tidak bergantung pada Qt dan thread-safe (RLock).
"""
from __future__ import annotations

import threading
import time
from collections import deque
from typing import Any, Iterable, Optional

from config import (
    AUTO_REQUIRE_ARMED,
    AUTO_REQUIRE_MODE,
    BATTERY_CELLS,
    BATTERY_CUTOFF_CELL_V,
    BATTERY_WARN_CELL_V,
    CAMERA_STALE_S,
    CONFIRM_TIME_S,
    DECISION_CAMERAS,
    DECISION_MIN_CONFIDENCE,
    DEFAULT_CONFIDENCE,
    ESTOP_LATCH,
    GUIDANCE_DEAD_ZONE,
    HEARTBEAT_TIMEOUT_S,
    LOST_HOLD_S,
    MIN_BOX_AREA_FRACTION,
    PWM_NEUTRAL,
    REQUIRE_BATTERY_TELEMETRY,
    STABLE_FRAMES,
    STARTUP_THRUST_PERCENT,
    THRUST_LIMIT_PERCENT,
    VEHICLE_MODE,
)
from decision import (
    COMMAND_LABELS,
    FORWARD,
    GUIDE_NONE,
    MOVING,
    NEUTRAL,
    REVERSE,
    Detection,
    ThrustDecision,
)
from telemetry import TelemetryStore
from thruster_controller import (
    LEVEL_ERROR,
    LEVEL_INFO,
    LEVEL_OK,
    LEVEL_WARN,
    pwm_from_throttle,
    px4_z_from_throttle,
    throttle_for,
)

MODE_MANUAL = "MANUAL"
MODE_AUTO = "AUTO"

ST_DISCONNECTED = "DISCONNECTED"
ST_DISARMED = "DISARMED"
ST_ARMED = "ARMED"
ST_IDLE = "IDLE"
ST_AUTO = "AUTO ACTIVE"
ST_MANUAL = "MANUAL ACTIVE"
ST_MOVING = "THRUSTER MOVING"
ST_FAILSAFE = "FAILSAFE"
ST_ESTOP = "EMERGENCY STOP"

MANUAL_HOLD_S = 0.6   # perintah manual kedaluwarsa jika tidak di-refresh (tombol dilepas / GUI macet)


class SimulatedLink:
    """Pengganti ThrusterController TANPA hardware (untuk dry-run & uji logika).

    Meniru antarmuka yang sama. Tidak mengirim apa pun ke Pixhawk dan
    TIDAK bisa membuktikan perilaku PX4/ESC asli.
    """

    def __init__(self, thrust_percent: float = STARTUP_THRUST_PERCENT, connected: bool = True) -> None:
        self.telemetry = TelemetryStore()
        self._lock = threading.Lock()
        self._connected = connected
        self._armed = False
        self._mode = "MANUAL"
        self._cmd = NEUTRAL
        self._cmd_t = 0.0
        self._pct = thrust_percent
        self._estop = False
        self._events: deque = deque(maxlen=200)
        self.sent: list[str] = []

    def start(self) -> None:  # noqa: D401
        self._events.append((time.strftime("%H:%M:%S"), LEVEL_WARN, "SIM", "SIMULATED link (tidak ada hardware)"))

    def stop(self, disarm: bool = True, timeout: float = 3.0) -> None:
        self._cmd = NEUTRAL
        self._armed = False

    def set_command(self, command: str) -> None:
        with self._lock:
            self._cmd = NEUTRAL if self._estop else command
            self._cmd_t = time.monotonic()
            self.sent.append(self._cmd)

    def set_thrust_percent(self, p: float) -> None:
        self._pct = min(p, THRUST_LIMIT_PERCENT)

    def arm(self) -> None:
        self._estop = False
        self._armed = True
        self._events.append((time.strftime("%H:%M:%S"), LEVEL_OK, "PX4", "Vehicle Armed (SIMULATED)"))

    def disarm(self) -> None:
        self._armed = False

    def emergency_stop(self) -> None:
        self._estop, self._cmd, self._armed = True, NEUTRAL, False

    def clear_estop(self) -> None:
        self._estop = False

    def pop_events(self):
        out = list(self._events)
        self._events.clear()
        return out

    def status(self) -> dict[str, Any]:
        eff = self._cmd if (self._armed and not self._estop and time.monotonic() - self._cmd_t < 0.7) else NEUTRAL
        thr = throttle_for(eff, self._pct)
        return {
            "connected": self._connected, "link_ok": self._connected, "port": "SIMULATED",
            "autopilot": "sim", "armed": self._armed, "mode": self._mode, "heartbeat_age": 0.0,
            "throttle": thr, "pwm": pwm_from_throttle(thr), "signal": f"joystick z={px4_z_from_throttle(thr)}",
            "output": eff, "requested": self._cmd, "watchdog": False, "failsafe": False,
            "thrust_percent": self._pct, "error": "", "tx_count": len(self.sent),
            "arm_state": "OK" if self._armed else "IDLE", "arm_detail": "", "arm_ack_result": 0 if self._armed else None,
            "estop": self._estop, "vehicle_type": None,
        }


class ControlCore:
    def __init__(self, link=None, thrust_percent: float = STARTUP_THRUST_PERCENT) -> None:
        self._lock = threading.RLock()
        self.link = link
        self.decision = ThrustDecision(
            cameras=tuple(DECISION_CAMERAS), confirm_time_s=CONFIRM_TIME_S, lost_hold_s=LOST_HOLD_S,
            stale_timeout_s=CAMERA_STALE_S, min_confidence=DECISION_MIN_CONFIDENCE,
            stable_frames=STABLE_FRAMES, min_box_area_fraction=MIN_BOX_AREA_FRACTION,
            dead_zone=GUIDANCE_DEAD_ZONE,
        )
        self.mode = MODE_MANUAL
        self.estop_latched = False
        self._manual_cmd = NEUTRAL
        self._manual_t = float("-inf")
        self._thrust_percent = min(float(thrust_percent), float(THRUST_LIMIT_PERCENT))
        self._events: deque[tuple[str, str, str, str]] = deque(maxlen=1000)
        self._stats: dict[str, dict] = {}
        self._auto_block = ""
        self._last_decision_label = ""
        self._last_target_key = None
        self._last_out = NEUTRAL
        self._last_cmd_text = "-"
        self._last_cmd_time = 0.0
        self._warned_batt = False
        self._detect_conf = DEFAULT_CONFIDENCE
        self._link_seen_ok = False

    # ------------------------------------------------------------ logging
    def log(self, text: str, level: str = LEVEL_INFO, tag: str = "SYSTEM") -> None:
        self._events.append((time.strftime("%H:%M:%S"), level, tag, text))

    def pop_events(self) -> list[tuple[str, str, str, str]]:
        with self._lock:
            out: list = []
            if self.link is not None:
                out.extend(self.link.pop_events())
            while self._events:
                out.append(self._events.popleft())
            out.sort(key=lambda e: e[0])
            return out

    # ------------------------------------------------------------ link
    def attach_link(self, link) -> None:
        with self._lock:
            self.link = link
            link.set_thrust_percent(self._thrust_percent)
            link.start()

    def detach_link(self) -> None:
        with self._lock:
            link, self.link = self.link, None
            self.mode = MODE_MANUAL
            self._manual_cmd = NEUTRAL
        if link is not None:
            link.stop(disarm=True)
            self.log("Link Pixhawk ditutup (netral + disarm)", LEVEL_INFO, "PX4")

    # ------------------------------------------------------------ input
    def ingest_stats(self, role: str, stats: dict, now: Optional[float] = None) -> None:
        """Terima statistik satu frame dari kamera `role` (dict dari detector/worker)."""
        now = time.monotonic() if now is None else now
        dets = []
        for d in stats.get("detections", ()):
            dets.append(d if isinstance(d, Detection) else Detection(**d))
        with self._lock:
            if "detections" in stats:
                self.decision.update_detections(role, dets, now)
            else:
                self.decision.update(role, int(stats.get("red", 0)), int(stats.get("green", 0)), now)
            self._stats[role] = {**stats, "received": now}

    def forget_camera(self, role: str) -> None:
        with self._lock:
            self.decision.forget(role)
            self._stats.pop(role, None)

    def set_detection_confidence(self, conf: float) -> None:
        with self._lock:
            self._detect_conf = float(conf)
            self.decision.min_confidence = max(DECISION_MIN_CONFIDENCE, float(conf))

    # ------------------------------------------------------------ actions
    def set_thrust_percent(self, percent: float) -> float:
        p = max(0.0, min(float(THRUST_LIMIT_PERCENT), float(percent)))
        with self._lock:
            self._thrust_percent = p
            if self.link is not None:
                self.link.set_thrust_percent(p)
        return p

    @property
    def thrust_percent(self) -> float:
        return self._thrust_percent

    def set_manual_command(self, command: str) -> None:
        """Dipanggil terus selama tombol manual ditahan. Hanya berlaku di mode MANUAL."""
        if command not in (FORWARD, REVERSE, NEUTRAL):
            command = NEUTRAL
        with self._lock:
            self._manual_cmd = command
            self._manual_t = time.monotonic()

    def request_arm(self) -> tuple[bool, str]:
        with self._lock:
            if self.link is None or not self.link.status()["link_ok"]:
                return False, "Pixhawk belum terhubung"
            if self.estop_latched:
                return False, "E-STOP masih terkunci - tekan RESET E-STOP dulu"
            self._manual_cmd = NEUTRAL
            self.log("Minta ARM (thruster tetap netral)", LEVEL_INFO, "PX4")
            self.link.arm()
            return True, "ARM diminta"

    def request_disarm(self) -> None:
        with self._lock:
            self._drop_to_manual("DISARM diminta operator", LEVEL_INFO)
            self._manual_cmd = NEUTRAL
            if self.link is not None:
                self.link.set_command(NEUTRAL)
                self.link.disarm()

    def request_mode(self, mode: str) -> tuple[bool, str]:
        """Pindah MANUAL <-> AUTO. AUTO ditolak jika gerbang keselamatan tidak terpenuhi."""
        mode = mode.upper()
        with self._lock:
            if mode == MODE_MANUAL:
                if self.mode != MODE_MANUAL:
                    self.mode = MODE_MANUAL
                    self._manual_cmd = NEUTRAL
                    self.log("Mode MANUAL aktif (keputusan otomatis tidak mengontrol thruster)", LEVEL_INFO, "MODE")
                return True, "MANUAL"
            if mode != MODE_AUTO:
                return False, f"Mode tidak dikenal: {mode}"
            if self.estop_latched:
                return False, "E-STOP terkunci"
            reason = self._auto_gate_reason()
            if reason:
                self.log(f"AUTO ditolak: {reason}", LEVEL_WARN, "AUTO")
                return False, reason
            self.mode = MODE_AUTO
            self._manual_cmd = NEUTRAL
            self.decision.reset()
            self.log("Mode AUTO aktif", LEVEL_OK, "AUTO")
            return True, "AUTO"

    def emergency_stop(self) -> None:
        with self._lock:
            self.mode = MODE_MANUAL
            self._manual_cmd = NEUTRAL
            if ESTOP_LATCH:
                self.estop_latched = True
            self.log("EMERGENCY STOP", LEVEL_ERROR, "FAILSAFE")
            if self.link is not None:
                self.link.emergency_stop()

    def reset_estop(self) -> None:
        with self._lock:
            if self.estop_latched:
                self.estop_latched = False
                if self.link is not None:
                    self.link.clear_estop()
                self.log("E-STOP direset. Kendaraan masih DISARMED; ARM ulang manual.", LEVEL_INFO, "FAILSAFE")

    # ------------------------------------------------------------ gates
    def _battery_cell_v(self, tel: dict) -> Optional[float]:
        f = tel.get("battery_voltage")
        if f is None or not f.available:
            return None
        return f.value / max(1, BATTERY_CELLS)

    def _auto_gate_reason(self) -> str:
        """String alasan jika AUTO TIDAK boleh aktif; '' jika boleh."""
        if self.link is None:
            return "Pixhawk belum terhubung"
        st = self.link.status()
        if not st["link_ok"]:
            return "Heartbeat Pixhawk tidak sehat"
        if AUTO_REQUIRE_ARMED and not st["armed"]:
            return "Kendaraan belum ARMED"
        if AUTO_REQUIRE_MODE and st["mode"].upper() != VEHICLE_MODE.upper():
            return f"Mode PX4 {st['mode']} (harus {VEHICLE_MODE})"
        tel = self.link.telemetry.snapshot()
        cell = self._battery_cell_v(tel)
        if cell is None and REQUIRE_BATTERY_TELEMETRY:
            return "Telemetri baterai tidak ada"
        if cell is not None and cell < BATTERY_CUTOFF_CELL_V:
            return f"Baterai terlalu rendah ({cell:.2f} V/sel)"
        return ""

    def _drop_to_manual(self, why: str, level: str = LEVEL_WARN) -> None:
        if self.mode == MODE_AUTO:
            self.mode = MODE_MANUAL
            self.log(f"AUTO dimatikan -> MANUAL: {why}", level, "FAILSAFE")

    # ------------------------------------------------------------ loop
    def tick(self, now: Optional[float] = None) -> dict[str, Any]:
        """Panggil 10-20x/detik dari timer GUI / loop headless. Mengembalikan snapshot untuk tampilan."""
        now = time.monotonic() if now is None else now
        with self._lock:
            decision_cmd = self.decision.compute(now)
            label = self.decision.state_label
            target = self.decision.target

            self._log_decision(label, target)

            if self.link is not None:
                st = self.link.status()
            else:
                st = None

            # --- gerbang keselamatan berjalan terus
            if st is not None:
                if self.mode == MODE_AUTO:
                    reason = self._auto_gate_reason()
                    if reason:
                        self._drop_to_manual(reason)
                        decision_cmd = NEUTRAL
                if st["link_ok"]:
                    self._link_seen_ok = True
                cell = self._battery_cell_v(self.link.telemetry.snapshot(now)) if st["link_ok"] else None
                if cell is not None and cell < BATTERY_WARN_CELL_V and not self._warned_batt:
                    self._warned_batt = True
                    self.log(f"Baterai rendah: {cell:.2f} V/sel", LEVEL_WARN, "BATTERY")

            # --- perintah akhir
            if self.estop_latched:
                final = NEUTRAL
            elif self.mode == MODE_AUTO:
                final = decision_cmd
            else:
                final = self._manual_cmd if now - self._manual_t <= MANUAL_HOLD_S else NEUTRAL

            if self.link is not None:
                self.link.set_command(final)
                st = self.link.status()
            self._log_output(final, st)
            return self._snapshot(now, st, decision_cmd, label, target, final)

    # ------------------------------------------------------------ logging helpers
    def _log_decision(self, label: str, target) -> None:
        key = (label, target.kind if target else None)
        if key == self._last_target_key:
            return
        if target is not None and (self._last_target_key is None or self._last_target_key[1] != target.kind):
            self.log(f"{target.class_name} detected ({target.confidence * 100:.0f}%, {target.camera})", LEVEL_INFO,
                     "AUTO" if self.mode == MODE_AUTO else "DETECT")
        if self._last_target_key is None or self._last_target_key[0] != label:
            self.log(f"{ {'MAJU': 'FORWARD', 'MUNDUR': 'REVERSE'}.get(label, label) } ({self.decision.reason})",
                     LEVEL_INFO, "DECISION")
        self._last_target_key = key

    def _log_output(self, final: str, st: Optional[dict]) -> None:
        if st is None:
            return
        out = st["output"]
        if out != self._last_out:
            if out == NEUTRAL:
                self.log("Neutral command sent", LEVEL_INFO, "THRUSTER")
            else:
                self.log(f"{COMMAND_LABELS[out]} · {st['signal']} (~PWM {st['pwm']})", LEVEL_INFO, "THRUSTER")
            self._last_out = out
        if final in MOVING:
            self._last_cmd_text = COMMAND_LABELS[final]
            self._last_cmd_time = time.monotonic()

    # ------------------------------------------------------------ snapshot
    def _diag_state(self, st: Optional[dict], out: str) -> str:
        if self.estop_latched:
            return ST_ESTOP
        if st is None or not st["connected"]:
            return ST_DISCONNECTED if not self._link_seen_ok or st is None else ST_FAILSAFE
        if st["failsafe"]:
            return ST_FAILSAFE
        if not st["armed"]:
            return ST_DISARMED
        if out in MOVING:
            return ST_MOVING
        if self.mode == MODE_AUTO:
            return ST_AUTO
        if st["mode"].upper() != VEHICLE_MODE.upper():
            return ST_ARMED
        return ST_IDLE

    def _snapshot(self, now, st, decision_cmd, label, target, final) -> dict[str, Any]:
        tel = self.link.telemetry.snapshot(now) if self.link is not None else TelemetryStore().snapshot(now)
        red, green, fresh = self.decision.totals(now)
        out = st["output"] if st else NEUTRAL
        armed = bool(st and st["armed"])
        if not st or not st["connected"]:
            thr_state = "DISCONNECTED"
        elif st["failsafe"] or self.estop_latched:
            thr_state = "FAILSAFE"
        elif not armed:
            thr_state = "DISARMED"
        elif out == FORWARD:
            thr_state = "FORWARD"
        elif out == REVERSE:
            thr_state = "REVERSE"
        else:
            thr_state = "IDLE"
        fps = {r: float(s.get("fps", 0.0)) for r, s in self._stats.items() if now - s["received"] <= CAMERA_STALE_S}
        total = sum(int(s.get("total", 0)) for s in self._stats.values() if now - s["received"] <= CAMERA_STALE_S)
        return {
            "now": now,
            "mode": self.mode,
            "state": self._diag_state(st, out),
            "estop": self.estop_latched,
            "link": st,
            "telemetry": tel,
            "red": red, "green": green, "total": total, "cameras_fresh": fresh, "fps": fps,
            "decision": label,
            "decision_cmd": decision_cmd,
            "decision_reason": self.decision.reason,
            "target": target,
            "guidance": target.guidance if target else GUIDE_NONE,
            "final_cmd": final,
            "auto_block": self._auto_gate_reason() if self.mode != MODE_AUTO and self.link is not None else "",
            "thruster": {
                "state": thr_state,
                "armed": armed,
                "throttle_cmd": st["throttle"] if st else 0.0,
                "percent_cmd": (st["throttle"] * 100.0) if st else 0.0,
                "pwm_est": st["pwm"] if st else PWM_NEUTRAL,
                "signal": st["signal"] if st else "-",
                "last_command": self._last_cmd_text,
                "tx_count": st["tx_count"] if st else 0,
                "arm_state": st["arm_state"] if st else "IDLE",
                "arm_detail": st["arm_detail"] if st else "",
                "feedback": "N/A (tidak ada feedback ESC/RPM pada jalur ini)",
            },
        }

    # ------------------------------------------------------------ lifecycle
    def shutdown(self) -> None:
        with self._lock:
            self.mode = MODE_MANUAL
            self._manual_cmd = NEUTRAL
        self.detach_link()
