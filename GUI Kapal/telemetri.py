# telemetri.py
# Membaca data kapal dari Pixhawk lewat MAVLink.
# Dipakai oleh gui.py dan server_ws.py; file ini tidak dijalankan sendiri.

import math
import time

from pymavlink import mavutil


PESAN = {
    "ATTITUDE": 5,
    "VFR_HUD": 5,
    "SYS_STATUS": 2,
    "GPS_RAW_INT": 2,
    "SERVO_OUTPUT_RAW": 5,
}
BATAS_PUTUS = 3.0


class Kapal:
    def __init__(self, port):
        print(f"Menyambung ke Pixhawk di {port} ...")
        try:
            self.master = mavutil.mavlink_connection(port)
        except Exception as galat:
            raise SystemExit(f"Gagal membuka {port}: {galat}") from galat

        # Tunggu HEARTBEAT valid dari autopilot, paling lama 10 detik.
        heartbeat = None
        batas = time.time() + 10
        while heartbeat is None and time.time() < batas:
            pesan = self.master.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
            if (
                pesan is not None
                and pesan.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID
            ):
                heartbeat = pesan

        if heartbeat is None:
            raise SystemExit(
                "Tidak ada jawaban dari Pixhawk. Cek kabel USB dan nama port, "
                "lalu pastikan QGroundControl sudah ditutup."
            )

        self.sistem = heartbeat.get_srcSystem()
        self.komponen = heartbeat.get_srcComponent()
        print("Pixhawk tersambung.")

        # None berarti data belum diterima atau Pixhawk tidak mengetahuinya.
        self.data = {
            "terhubung": True,
            "armed": False,
            "mode": None,
            "arah": None,
            "kecepatan": None,
            "baterai_volt": None,
            "baterai_persen": None,
            "gps_fix": None,
            "satelit": None,
            "lat": None,
            "lon": None,
            "motor1": None,
            "motor2": None,
            "pesan": "",
        }
        self.parameter = {}
        self.heartbeat_masuk = time.time()
        self.heartbeat_kirim = 0.0

        # Minta Pixhawk mengirim jenis pesan dengan frekuensi yang ditentukan.
        for nama, per_detik in PESAN.items():
            nomor = getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{nama}")
            self.kirim_perintah(
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                nomor,
                1_000_000 / per_detik,
            )

    def kirim_perintah(self, kode, p1=0, p2=0):
        self.master.mav.command_long_send(
            self.sistem,
            self.komponen,
            kode,
            0,
            p1,
            p2,
            0,
            0,
            0,
            0,
            0,
        )

    def perbarui(self):
        """Baca semua pesan yang sudah tersedia tanpa menunggu pesan baru."""
        while True:
            pesan = self.master.recv_match(blocking=False)
            if pesan is None:
                break

            jenis = pesan.get_type()

            if jenis == "HEARTBEAT" and pesan.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                self.heartbeat_masuk = time.time()
                self.data["armed"] = bool(
                    pesan.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )
                self.data["mode"] = pesan.custom_mode

            elif jenis == "ATTITUDE":
                self.data["arah"] = round(math.degrees(pesan.yaw) % 360, 1)

            elif jenis == "VFR_HUD":
                self.data["kecepatan"] = pesan.groundspeed

            elif jenis == "SYS_STATUS":
                if pesan.voltage_battery == 65535:
                    self.data["baterai_volt"] = None
                else:
                    self.data["baterai_volt"] = pesan.voltage_battery / 1000.0

                if pesan.battery_remaining == -1:
                    self.data["baterai_persen"] = None
                else:
                    self.data["baterai_persen"] = pesan.battery_remaining

            elif jenis == "GPS_RAW_INT":
                self.data["gps_fix"] = pesan.fix_type
                self.data["satelit"] = (
                    None if pesan.satellites_visible == 255 else pesan.satellites_visible
                )
                if pesan.fix_type >= 2:
                    self.data["lat"] = round(pesan.lat / 1e7, 6)
                    self.data["lon"] = round(pesan.lon / 1e7, 6)
                else:
                    self.data["lat"] = None
                    self.data["lon"] = None

            elif jenis == "SERVO_OUTPUT_RAW":
                self.data["motor1"] = pesan.servo1_raw
                self.data["motor2"] = pesan.servo2_raw

            elif jenis == "STATUSTEXT":
                teks = pesan.text
                if isinstance(teks, bytes):
                    teks = teks.decode("utf-8", errors="replace")
                self.data["pesan"] = str(teks).strip("\x00 ")

            elif jenis == "PARAM_VALUE":
                nama = pesan.param_id
                if isinstance(nama, bytes):
                    nama = nama.decode("utf-8", errors="replace")
                nama = str(nama).strip("\x00")
                self.parameter[nama] = pesan.param_value

        sekarang = time.time()
        self.data["terhubung"] = sekarang - self.heartbeat_masuk < BATAS_PUTUS

        # Laptop mengirim HEARTBEAT sebagai Ground Control Station setiap 1 detik.
        if sekarang - self.heartbeat_kirim >= 1.0:
            self.master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0,
                0,
                0,
            )
            self.heartbeat_kirim = sekarang

    def minta_parameter(self, nama):
        """Minta satu parameter; nilai lama dibuang agar jawaban baru bisa dibedakan."""
        nama = nama.strip().upper()[:16]
        if not nama:
            return
        self.parameter.pop(nama, None)
        self.master.mav.param_request_read_send(
            self.sistem,
            self.komponen,
            nama.encode(),
            -1,
        )

    def disarm(self):
        """Kirim perintah DISARM ke autopilot."""
        self.kirim_perintah(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)
