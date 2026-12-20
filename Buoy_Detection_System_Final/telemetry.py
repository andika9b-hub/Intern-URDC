"""Telemetri Pixhawk (MAVLink) -> 6-DOF + baterai. Murni Python, thread-safe.

Prinsip kejujuran data:
    - Roll/Pitch/Yaw   : dari ATTITUDE (estimasi attitude EKF2 PX4)  -> "EKF"
    - Surge/Sway/Heave : TIDAK ada sensor kecepatan langsung. Urutan sumber:
        1. LOCAL_POSITION_NED vx/vy/vz (kecepatan estimasi EKF2, butuh GPS/optical
           flow/dll; dirotasi ke sumbu badan kapal)        -> ESTIMATED, m/s
        2. HIGHRES_IMU akselerasi (dikompensasi gravitasi memakai roll/pitch)
           -> ESTIMATED, m/s^2 (akselerasi, BUKAN kecepatan; bias & noise tinggi)
        3. tidak ada data -> N/A
    - Data yang lebih tua dari TELEMETRY_STALE_S ditampilkan N/A (tidak ada angka
      palsu / angka lama yang dibiarkan seolah-olah terbaru).

Konvensi: sumbu badan FRD (X maju, Y kanan, Z bawah).
    Surge + = maju, Sway + = kanan, Heave + = NAIK (dibalik dari Z bawah).
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Optional

from config import (
    BATTERY_CELLS,
    BATTERY_CELL_EMPTY_V,
    BATTERY_CELL_FULL_V,
    TELEMETRY_STALE_S,
)

G = 9.80665

MEASURED = "MEASURED"     # nilai langsung dari estimator/sensor yang dilaporkan PX4
ESTIMATED = "ESTIMATED"   # hasil hitung di aplikasi / estimasi EKF
NA = "N/A"


@dataclass
class Field:
    value: Optional[float]
    unit: str
    kind: str        # MEASURED / ESTIMATED / N/A
    source: str      # penjelasan singkat asal data / alasan N/A
    age: float = float("inf")

    @property
    def available(self) -> bool:
        return self.value is not None


def _na(unit: str, why: str) -> Field:
    return Field(None, unit, NA, why)


class TelemetryStore:
    def __init__(self, stale_s: float = TELEMETRY_STALE_S) -> None:
        self._lock = threading.Lock()
        self._stale = float(stale_s)
        self._msgs: dict[str, tuple[float, dict]] = {}

    def clear(self) -> None:
        with self._lock:
            self._msgs.clear()

    # ------------------------------------------------------------ input
    def ingest(self, msg, now: Optional[float] = None) -> None:
        """Dipanggil oleh thread MAVLink untuk setiap pesan masuk."""
        t = msg.get_type()
        now = time.monotonic() if now is None else now
        data: Optional[dict] = None
        if t == "ATTITUDE":
            data = dict(roll=msg.roll, pitch=msg.pitch, yaw=msg.yaw,
                        rollspeed=msg.rollspeed, pitchspeed=msg.pitchspeed, yawspeed=msg.yawspeed)
        elif t == "VFR_HUD":
            data = dict(groundspeed=msg.groundspeed, airspeed=msg.airspeed,
                        heading=msg.heading, throttle=msg.throttle, climb=msg.climb)
        elif t == "LOCAL_POSITION_NED":
            data = dict(x=msg.x, y=msg.y, z=msg.z, vx=msg.vx, vy=msg.vy, vz=msg.vz)
        elif t == "GLOBAL_POSITION_INT":
            data = dict(lat=msg.lat / 1e7, lon=msg.lon / 1e7, relative_alt=msg.relative_alt / 1000.0,
                        vx=msg.vx / 100.0, vy=msg.vy / 100.0, vz=msg.vz / 100.0,
                        hdg=(msg.hdg / 100.0) if msg.hdg != 65535 else None)
        elif t == "HIGHRES_IMU":
            data = dict(xacc=msg.xacc, yacc=msg.yacc, zacc=msg.zacc,
                        xgyro=msg.xgyro, ygyro=msg.ygyro, zgyro=msg.zgyro)
        elif t == "SYS_STATUS":
            data = dict(voltage=msg.voltage_battery / 1000.0 if msg.voltage_battery != 0xFFFF else None,
                        current=msg.current_battery / 100.0 if msg.current_battery != -1 else None,
                        remaining=msg.battery_remaining if msg.battery_remaining != -1 else None)
        elif t == "BATTERY_STATUS":
            volts = [v for v in msg.voltages if v != 0xFFFF]
            total = sum(volts) / 1000.0 if volts else None
            data = dict(voltage=total,
                        current=msg.current_battery / 100.0 if msg.current_battery != -1 else None,
                        remaining=msg.battery_remaining if msg.battery_remaining != -1 else None,
                        cells=len(volts))
        if data is not None:
            with self._lock:
                self._msgs[t] = (now, data)

    # ------------------------------------------------------------ output
    def _get(self, name: str, now: float) -> Optional[tuple[dict, float]]:
        item = self._msgs.get(name)
        if item is None:
            return None
        age = now - item[0]
        if age > self._stale:
            return None
        return item[1], age

    def snapshot(self, now: Optional[float] = None) -> dict[str, Field]:
        now = time.monotonic() if now is None else now
        with self._lock:
            return self._build(now)

    def _build(self, now: float) -> dict[str, Field]:
        out: dict[str, Field] = {}
        att = self._get("ATTITUDE", now)
        if att:
            d, age = att
            out["roll"] = Field(math.degrees(d["roll"]), "°", MEASURED, "ATTITUDE (EKF2)", age)
            out["pitch"] = Field(math.degrees(d["pitch"]), "°", MEASURED, "ATTITUDE (EKF2)", age)
            out["yaw"] = Field(math.degrees(d["yaw"]) % 360.0, "°", MEASURED, "ATTITUDE (EKF2)", age)
        else:
            why = "ATTITUDE tidak diterima / basi"
            out["roll"], out["pitch"], out["yaw"] = _na("°", why), _na("°", why), _na("°", why)

        # ---- translasi
        lpos = self._get("LOCAL_POSITION_NED", now)
        imu = self._get("HIGHRES_IMU", now)
        yaw = att[0]["yaw"] if att else None
        roll = att[0]["roll"] if att else None
        pitch = att[0]["pitch"] if att else None

        if lpos and yaw is not None:
            d, age = lpos
            c, s = math.cos(yaw), math.sin(yaw)
            vx_body = d["vx"] * c + d["vy"] * s        # NED -> FRD (hanya yaw; roll/pitch kecil)
            vy_body = -d["vx"] * s + d["vy"] * c
            heave_up = -d["vz"]
            src = "LOCAL_POSITION_NED (kecepatan estimasi EKF2)"
            out["surge"] = Field(vx_body, "m/s", ESTIMATED, src, age)
            out["sway"] = Field(vy_body, "m/s", ESTIMATED, src, age)
            out["heave"] = Field(heave_up, "m/s", ESTIMATED, src, age)
        elif imu and roll is not None and pitch is not None:
            d, age = imu
            gx = -G * math.sin(pitch)
            gy = G * math.sin(roll) * math.cos(pitch)
            gz = G * math.cos(roll) * math.cos(pitch)
            ax, ay, az = d["xacc"] + gx, d["yacc"] + gy, d["zacc"] + gz
            src = "HIGHRES_IMU akselerasi - gravitasi (BUKAN kecepatan)"
            out["surge"] = Field(ax, "m/s²", ESTIMATED, src, age)
            out["sway"] = Field(ay, "m/s²", ESTIMATED, src, age)
            out["heave"] = Field(-az, "m/s²", ESTIMATED, src, age)
        else:
            why = "Tidak ada LOCAL_POSITION_NED / HIGHRES_IMU (sensor/estimator tidak tersedia)"
            out["surge"], out["sway"], out["heave"] = _na("m/s", why), _na("m/s", why), _na("m/s", why)

        # ---- tambahan
        vfr = self._get("VFR_HUD", now)
        out["groundspeed"] = (Field(vfr[0]["groundspeed"], "m/s", MEASURED, "VFR_HUD", vfr[1])
                              if vfr else _na("m/s", "VFR_HUD tidak diterima"))
        gp = self._get("GLOBAL_POSITION_INT", now)
        out["gps"] = (Field(1.0, "", MEASURED, "GLOBAL_POSITION_INT", gp[1]) if gp
                      else _na("", "Tidak ada posisi global (indoor / tanpa GPS)"))

        # ---- baterai (BATTERY_STATUS diutamakan, lalu SYS_STATUS)
        bat = self._get("BATTERY_STATUS", now)
        sysst = self._get("SYS_STATUS", now)
        volt = cur = pct = None
        age = float("inf")
        src = "-"
        for item, name in ((bat, "BATTERY_STATUS"), (sysst, "SYS_STATUS")):
            if item and item[0].get("voltage"):
                volt, cur, pct = item[0]["voltage"], item[0].get("current"), item[0].get("remaining")
                age, src = item[1], name
                break
        if volt is None:
            out["battery_voltage"] = _na("V", "Telemetri baterai tidak diterima (cek power module/BAT1_SOURCE)")
            out["battery_percent"] = _na("%", "Telemetri baterai tidak diterima")
            out["battery_current"] = _na("A", "Telemetri baterai tidak diterima")
        else:
            out["battery_voltage"] = Field(volt, "V", MEASURED, src, age)
            if pct is not None:
                out["battery_percent"] = Field(float(pct), "%", MEASURED, f"{src} (estimasi PX4)", age)
            else:
                span = BATTERY_CELLS * (BATTERY_CELL_FULL_V - BATTERY_CELL_EMPTY_V)
                est = (volt - BATTERY_CELLS * BATTERY_CELL_EMPTY_V) / span * 100.0
                out["battery_percent"] = Field(max(0.0, min(100.0, est)), "%", ESTIMATED,
                                               "dihitung dari tegangan (kasar)", age)
            out["battery_current"] = (Field(cur, "A", MEASURED, src, age) if cur is not None
                                      else _na("A", "Arus tidak dilaporkan"))
        return out
