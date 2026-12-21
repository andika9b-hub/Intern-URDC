"""Central configuration for the Buoy Detection System."""
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent

# Place your trained Roboflow/Ultralytics weights here.
MODEL_PATH = PROJECT_DIR / "weights" / "best.pt"
CAPTURES_DIR = PROJECT_DIR / "captures"

# Camera indices to scan when Refresh Camera is clicked.
CAMERA_SCAN_RANGE = range(0, 6)

# ---------------------------------------------------------------------------
# Dua kamera: depan (front) dan belakang (rear).
# Indeks default; di GUI bisa dipilih ulang lewat dropdown.
# ---------------------------------------------------------------------------
FRONT_CAMERA_INDEX = 0
REAR_CAMERA_INDEX = 1
# Resolusi capture. Turunkan ke 640x480 jika mini PC berat / USB bandwidth
# tidak cukup untuk dua kamera sekaligus.
CAMERA_FRAME_WIDTH = 1280
CAMERA_FRAME_HEIGHT = 720

# Detection defaults.
DEFAULT_CONFIDENCE = 0.45
DEFAULT_IMAGE_SIZE = 640
AVAILABLE_IMAGE_SIZES = (320, 416, 512, 640, 800, 960)

# Optional explicit mapping from the EXACT class names in your model to a
# canonical target. Use lowercase keys; accepted values are "red" or "green".
# Example if model.names is {0: "buoy_merah", 1: "buoy_hijau"}:
# CLASS_NAME_MAP = {"buoy_merah": "red", "buoy_hijau": "green"}
CLASS_NAME_MAP = {"red_buoy": "red", "green_buoy": "green"}

# Automatic aliases are checked after CLASS_NAME_MAP. Extend these tuples if
# your Roboflow class names use another naming convention.
RED_CLASS_ALIASES = (
    "red buoy", "buoy red", "red", "buoy merah", "merah", "red_buoy",
    "buoy_red", "redbuoy",
)
GREEN_CLASS_ALIASES = (
    "green buoy", "buoy green", "green", "buoy hijau", "hijau", "green_buoy",
    "buoy_green", "greenbuoy",
)

# OpenCV camera backend preference on Windows.
CAMERA_BACKENDS = ("DSHOW", "MSMF", "ANY")

# Keep the video preview responsive on high-resolution displays.
MAX_PREVIEW_WIDTH = 1200
MAX_PREVIEW_HEIGHT = 900


# ===========================================================================
# PIXHAWK / MAVLINK
# ===========================================================================
# Port koneksi ke Pixhawk:
#   "auto"                 -> cari port USB Pixhawk otomatis
#   "COM5"                 -> Windows (lihat Device Manager > Ports)
#   "/dev/ttyACM0"         -> Linux (USB) ; "/dev/ttyUSB0" untuk adaptor USB-serial
#   "udpin:0.0.0.0:14550"  -> Pixhawk pakai modul WiFi telemetry (ESP8266/ESP32)
#   "udpin:0.0.0.0:14551"  -> lewat MAVProxy di mini PC (lihat README)
MAVLINK_CONNECTION = "COM17"
MAVLINK_BAUD = 115200
# Program tampil sebagai "ground station" dengan sysid 255 (sama seperti QGC).
MAVLINK_SOURCE_SYSTEM = 255
MAVLINK_SOURCE_COMPONENT = 190
HEARTBEAT_TIMEOUT_S = 3.0          # link dianggap putus jika tidak ada heartbeat

# Firmware Pixhawk:
#   "auto"      -> dikenali otomatis dari heartbeat (disarankan)
#   "px4"       -> PX4 (perintah lewat MANUAL_CONTROL, seperti joystick QGC)
#   "ardupilot" -> ArduRover (perintah lewat RC override channel throttle)
AUTOPILOT = "auto"

# Mode yang dipilih saat ARM. Untuk PX4 dan ArduRover sama-sama "MANUAL".
VEHICLE_MODE = "MANUAL"

# Frekuensi kirim perintah ke Pixhawk. PX4 menganggap joystick hilang jika
# tidak ada perintah selama COM_RC_LOSS_T (default 0.5 s), jadi kirim 20x/detik.
CONTROL_RATE_HZ = 20

# ===========================================================================
# THRUSTER (1 thruster, ESC bidirectional)
# ===========================================================================
DEFAULT_THRUST_PERCENT = 20        # tenaga awal (0-100 %). Mulai kecil! (lihat juga THRUST_LIMIT_PERCENT)
MAX_THRUST_PERCENT = 60            # batas atas slider di GUI (disamakan dengan THRUST_LIMIT_PERCENT di bawah)
# True jika thruster terpasang terbalik (hijau malah mundur).
REVERSE_THRUSTER_DIRECTION = False

# Khusus ArduRover (diabaikan untuk PX4): channel 3 = throttle, RC3_TRIM = 1500.
THROTTLE_RC_CHANNEL = 3
PWM_NEUTRAL = 1500                 # thruster diam
PWM_MIN = 1100                     # mundur penuh
PWM_MAX = 1900                     # maju penuh
# Khusus PX4: PWM diatur di QGC > Configure > Actuators (Disarmed 1500,
# Minimum 1100, Maximum 1900). Program mengirim nilai joystick 0..1000,
# 500 = diam, >500 = maju, <500 = mundur.

# Watchdog: jika program tidak memberi perintah baru selama ini -> NETRAL.
COMMAND_TIMEOUT_S = 0.7
# Saat pindah maju <-> mundur, thruster ditahan netral dulu (melindungi ESC).
DIRECTION_CHANGE_PAUSE_S = 0.5

# ===========================================================================
# LOGIKA KEPUTUSAN  (aturan lama DIPERTAHANKAN: hijau=MAJU, merah=MUNDUR)
# ===========================================================================
# Kamera yang dipakai untuk keputusan: ("front", "rear") atau ("front",).
DECISION_CAMERAS = ("front", "rear")
# Buoy harus terlihat terus selama ini sebelum thruster bergerak (anti-flicker).
CONFIRM_TIME_S = 0.3
# Jika buoy hilang sesaat (deteksi kedip), aksi terakhir ditahan (HOLD) selama
# ini lalu thruster NETRAL/STOP.
LOST_HOLD_S = 0.3
# Data kamera lebih tua dari ini dianggap tidak valid (kamera macet/putus).
CAMERA_STALE_S = 1.0

# Deteksi di bawah nilai ini DIABAIKAN oleh decision engine (independen dari
# slider confidence YOLO di GUI; efektif = max(keduanya)).
DECISION_MIN_CONFIDENCE = 0.50
# Jumlah frame berturut-turut (per kamera) dengan hasil sama sebelum dianggap stabil.
STABLE_FRAMES = 3
# Buoy dengan bounding box lebih kecil dari ini (fraksi luas frame) dianggap noise.
MIN_BOX_AREA_FRACTION = 0.0005

# Dead zone panduan arah: |posisi x ternormalisasi| < nilai ini => TENGAH.
# Posisi x: -1.0 (tepi kiri frame) .. 0 (tengah) .. +1.0 (tepi kanan frame).
GUIDANCE_DEAD_ZONE = 0.15

# PENTING: hardware saat ini hanya 1 thruster, jadi TIDAK ADA aktuator untuk
# berbelok. Panduan KIRI/KANAN hanya DITAMPILKAN (GUI/log), tidak dikirim ke
# Pixhawk. Jangan ubah ke True sebelum ada aktuator kemudi + mapping PX4-nya
# diverifikasi (lihat README bagian "Batasan hardware").
STEERING_OUTPUT_ENABLED = False

# ===========================================================================
# KESELAMATAN / ARMING / FAILSAFE
# ===========================================================================
# Batas keras tenaga (0-100 %). Slider GUI & argumen --percent TIDAK bisa melampaui ini.
THRUST_LIMIT_PERCENT = 60
# Tenaga awal ketika aplikasi dibuka. Mulai kecil!
STARTUP_THRUST_PERCENT = 20
# Aplikasi TIDAK PERNAH ARM otomatis saat startup. ARM selalu aksi manual operator.
AUTO_ARM_ON_STARTUP = False
# AUTO baru boleh aktif jika link Pixhawk sehat, ARMED, dan mode = VEHICLE_MODE.
AUTO_REQUIRE_ARMED = True
AUTO_REQUIRE_MODE = True
# Baterai 4S LiPo (14.8 V nominal). Di bawah WARN -> peringatan; di bawah CUTOFF -> STOP otomatis.
BATTERY_CELLS = 4
BATTERY_CELL_FULL_V = 4.20
BATTERY_CELL_EMPTY_V = 3.50          # perkiraan kosong untuk persentase (tegangan, bukan coulomb counter)
BATTERY_WARN_CELL_V = 3.65
BATTERY_CUTOFF_CELL_V = 3.40
# Jika telemetri baterai tidak pernah masuk, AUTO tetap boleh (baterai ditampilkan N/A)
# kecuali ini True.
REQUIRE_BATTERY_TELEMETRY = False
# Telemetri dianggap basi (ditampilkan N/A) jika lebih tua dari ini.
TELEMETRY_STALE_S = 2.0
# Perintah (MANUAL_CONTROL) dianggap tidak "terbukti diterima" jika tidak ada bukti
# link hidup (heartbeat) selama HEARTBEAT_TIMEOUT_S. Link hilang => AUTO dimatikan + STOP.
# Verifikasi ARM/mode memakai COMMAND_ACK + status heartbeat, bukan sekadar "terkirim".
COMMAND_ACK_TIMEOUT_S = 3.0
# Setelah EMERGENCY STOP, sistem terkunci sampai operator menekan RESET E-STOP.
ESTOP_LATCH = True
# Berapa kali neutral+force-disarm dikirim berturut-turut saat E-STOP (redundansi).
ESTOP_REPEAT = 5

# ===========================================================================
# TELEMETRI 6-DOF
# ===========================================================================
# Laju pesan MAVLink yang diminta (Hz) lewat MAV_CMD_SET_MESSAGE_INTERVAL.
TELEMETRY_RATES_HZ = {
    "ATTITUDE": 20,
    "VFR_HUD": 5,
    "LOCAL_POSITION_NED": 10,
    "GLOBAL_POSITION_INT": 5,
    "HIGHRES_IMU": 20,
    "SYS_STATUS": 2,
    "BATTERY_STATUS": 2,
}

# Uji aktuator langsung (MAV_CMD_ACTUATOR_TEST) hanya dijalankan oleh
# test_thruster.py --actuator-test dan HANYA dengan konfirmasi operator.
# Fungsi output PX4 yang diuji (1 = Motor 1). Sesuaikan dengan QGC > Actuators.
ACTUATOR_TEST_FUNCTION = 1
