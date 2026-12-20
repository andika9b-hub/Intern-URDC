# BUOY DETECTION SYSTEM - Maritime GCS + PX4 Autonomous Thruster

Python · PySide6 · OpenCV · YOLO (`weights/best.pt`, kelas `Green_Buoy`, `red_buoy`) · PyMAVLink · Pixhawk 6C (PX4) · ESC + 1 thruster.

```
Kamera -> OpenCV -> YOLO -> Decision -> ControlCore (gerbang keselamatan) -> ThrusterController
       -> MAVLink -> Pixhawk PX4 -> ESC -> Thruster
```

## STATUS JUJUR

| Hal | Status |
|---|---|
| Logika decision, telemetri, controller, ControlCore | diuji otomatis **[SIM]** (36 tes lulus; PX4 palsu via UDP) |
| GUI | dirender & diuji offscreen **[SIM]** |
| YOLO `best.pt` + kamera nyata | **belum diuji di sini** (tanpa torch/kamera) |
| Pixhawk, ESC, thruster fisik | **BELUM diuji** - belum ada klaim thruster bergerak |

Baca `docs/ANALISIS_MASALAH.md` (penyebab & hal yang perlu diverifikasi di PX4) dan `docs/PENGUJIAN.md`.

## Aturan keselamatan bawaan
- Start = **MANUAL + DISARMED + netral**. Tidak ada ARM otomatis (di GUI maupun headless).
- Gerak hanya jika **ARMED**, heartbeat sehat, perintah segar. Selain itu netral (500 / ~PWM 1500).
- AUTO ditolak/dimatikan jika: link putus, DISARM, mode PX4 salah, baterai < cutoff, E-STOP.
- **E-STOP** (tombol / Esc / Space): netral + force-disarm (diulang), **terkunci** sampai RESET E-STOP.
- Tenaga dibatasi `THRUST_LIMIT_PERCENT` (60 %), awal 20 %.
- GUI **bukan** satu-satunya E-STOP: pasang kill switch hardware pada baterai/ESC.
- Nilai PWM/persen di GUI = **commanded**, bukan feedback ESC.

## Aturan keputusan (aturan proyek lama dipertahankan)
Hijau saja = MAJU · Merah saja = MUNDUR · tidak ada / keduanya / kamera basi = STOP · deteksi tidak stabil = HOLD lalu STOP.
KIRI/KANAN hanya **panduan tampilan** (1 thruster tidak bisa berbelok; `STEERING_OUTPUT_ENABLED=False`).

## Instalasi Windows (VS Code Terminal)
```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1          # jika diblokir: Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
python -m pip install --upgrade pip
pip install -r requirements.txt       # GPU NVIDIA: pasang PyTorch CUDA resmi dulu
```
Cek port COM Pixhawk:
```powershell
python -m serial.tools.list_ports -v
```
Atau Device Manager > Ports. Pixhawk biasanya punya 2 port COM; coba yang lain jika tidak ada heartbeat.
Set di `config.py`: `MAVLINK_CONNECTION = "COM5"` (atau `"auto"`), `MAVLINK_BAUD = 115200`. **Tutup QGroundControl/Mission Planner** sebelum menjalankan (satu port = satu program).

## Menjalankan
```powershell
python -m unittest discover -s tests -v       # uji tanpa hardware
python test_thruster.py                       # AMAN: koneksi+telemetri+netral, TIDAK ARM
python test_thruster.py --actuator-test       # motor berputar sebentar (disarmed)
python test_thruster.py --motion --percent 15 # ARM + maju/mundur (BERISIKO)
python main.py                                # GUI
python run_headless.py --port COM5 --percent 15   # tanpa GUI (ketik: arm, auto, manual, estop, quit)
python run_headless.py --dry-run --show       # kamera+YOLO+keputusan saja
python test_thruster.py --selftest            # skrip diuji ke PX4 palsu
```

## GUI
Header: status Pixhawk/MAVLink/mode/ARM/state/baterai/FPS/jam + tombol CONNECT, ARM, DISARM, MANUAL, AUTO, EMERGENCY STOP.
Kiri: live camera (Depan/Belakang/Keduanya) + kontrol deteksi. Kanan: 6-DOF (artificial horizon, kompas, kartu), navigasi, thruster monitor. Bawah: log (Collapse/Clear).
Status: DISCONNECTED · DISARMED · ARMED · IDLE · AUTO ACTIVE · THRUSTER MOVING · FAILSAFE · EMERGENCY STOP.

## 6-DOF: dari mana datanya
Roll/Pitch/Yaw: `ATTITUDE` (**MEAS**). Surge/Sway/Heave: tidak ada sensor kecepatan langsung. Jika `LOCAL_POSITION_NED` ada -> kecepatan estimasi EKF2 (m/s, **EST**); jika tidak, `HIGHRES_IMU` akselerasi - gravitasi (m/s², **EST**, bukan kecepatan); jika tidak ada -> **N/A**. Data > `TELEMETRY_STALE_S` -> N/A.

## Setup PX4 minimal (verifikasi di QGC, jangan ditebak)
Airframe (mis. Generic Rover Differential, PX4 1.16+) · Actuators: output ESC = Motor, PWM Disarmed/Min/Max sesuai ESC · `COM_RC_IN_MODE` mengizinkan joystick/MAVLink · failsafe loss = Hold/Disarm (bukan Return). Detail & urutan debug: `docs/ANALISIS_MASALAH.md`.

## Struktur
`main.py` GUI · `ui.py`/`widgets.py` tampilan · `control_core.py` **satu-satunya** logika kontrol · `decision.py` aturan buoy · `thruster_controller.py` MAVLink (1 thread) · `telemetry.py` · `worker.py`/`detector.py`/`camera_manager.py` kamera+YOLO · `run_headless.py` · `test_thruster.py` · `tests/` · `tools/fake_px4.py` · `docs/`.
