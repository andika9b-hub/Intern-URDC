# Analisis masalah: kenapa thruster tidak bergerak otomatis

Dibuat dari audit kode (bukan dari pengujian hardware). Status tiap temuan:
**[KODE]** = terbukti dari membaca kode lama, **[PERLU VERIFIKASI]** = hanya bisa dipastikan di Pixhawk Anda.

## A. Temuan pada kode lama (sudah diperbaiki)

| # | Temuan | Dampak | Perbaikan |
|---|---|---|---|
| 1 [KODE] | Alur AUTO hanya `Connect -> ARM -> AUTO` manual, dan `AUTO` boleh ON walau kendaraan **DISARMED** / mode salah. Output di GUI tetap tampil "MAJU" padahal Pixhawk tidak menggerakkan apa pun. | Tampak "tidak bergerak otomatis" tanpa alasan terlihat | `ControlCore` menolak AUTO jika tidak ARMED / link tidak sehat / mode salah / baterai rendah, dan menampilkan alasannya. |
| 2 [KODE] | ARM mengirim `set mode` lalu `ARM` **beruntun** tanpa menunggu mode benar-benar berubah; tidak ada verifikasi. | ARM bisa ditolak/balapan, tidak ada status jelas | State machine: set mode -> tunggu heartbeat menunjukkan mode benar -> ARM -> tunggu flag ARMED di heartbeat. Gagal -> `arm_state=FAILED` + alasan. |
| 3 [KODE] | Perintah dianggap sukses setelah "terkirim"; `COMMAND_ACK` hanya dicetak. | Sulit tahu penolakan PX4 | ACK disimpan & dipakai untuk keputusan; log `[PX4] ARM/DISARM DITOLAK (result=..)`. |
| 4 [KODE] | Logika kontrol ada **dua**: loop `_control_tick` di `ui.py` dan loop `while` di `run_headless.py`. | Perilaku GUI vs headless bisa berbeda | Satu `control_core.py` dipakai keduanya. |
| 5 [KODE] | `run_headless.py --arm` ARM otomatis saat start. | Melanggar aturan keselamatan | Dihapus. ARM selalu manual (`arm` + konfirmasi). |
| 6 [KODE] | Tidak ada mode MANUAL sama sekali, tidak ada E-STOP latch, tidak ada gerbang baterai. | - | Ditambahkan (MANUAL default, E-STOP terkunci, cutoff baterai). |
| 7 [KODE] | Decision hanya menerima **jumlah** buoy; tidak ada confidence, stabilitas frame, posisi. | Tidak bisa kiri/kanan, rawan kedip | `Detection` + filter confidence/ukuran, `STABLE_FRAMES`, HOLD, dead zone. |
| 8 [KODE] | Tidak ada telemetri apa pun (hanya heartbeat). | - | `telemetry.py` + `SET_MESSAGE_INTERVAL`. |
| 9 [KODE] | Thread: koneksi MAVLink **sudah** hanya diakses satu thread (bagus, dipertahankan). Tidak ditemukan konflik serial antar thread. | - | Tetap satu thread `MavlinkIO`; E-STOP diproses lebih dulu di loop. |

Metode kontrol PX4 di kode lama (`MANUAL_CONTROL`, z 0..1000, 500=netral) **sudah sesuai** dokumentasi PX4
(MAVLink z 0..1000 dipetakan ke throttle -1..+1). Itu dipertahankan; OFFBOARD / ACTUATOR_CONTROL / RC override
**tidak** ditambahkan agar tidak ada perintah bertabrakan.

## B. Hal yang TIDAK bisa dipastikan dari kode (kandidat penyebab fisik) [PERLU VERIFIKASI]

Jika setelah semua perbaikan thruster masih diam, periksa **berurutan** (QGroundControl):

1. **Airframe & versi PX4** (Configure > Airframe): README lama mengasumsikan *Generic Rover Differential* PX4 1.16+. Versi/airframe sebenarnya belum diketahui.
2. **Actuators**: output tempat sinyal ESC dicolok harus diberi fungsi *Motor*; PWM Disarmed/Min/Max sesuai ESC (mis. 1500/1100/1900 untuk ESC dua arah). Uji dengan slider *Actuator Testing* QGC.
3. **`COM_RC_IN_MODE`**: harus mengizinkan input joystick/MAVLink (tanpa receiver RC). Nilai pastinya tergantung versi PX4: baca deskripsi parameter di QGC.
4. **Failsafe kehilangan manual control** (`COM_RC_LOSS_T`, aksi failsafe) & **preflight checks** yang menolak ARM (lihat pesan `Arming denied` di System Log).
5. **Safety switch / buzzer**, kalibrasi sensor, dan **power**: ESC & rail servo Pixhawk (output PWM butuh daya sendiri dari ESC/BEC; Pixhawk tidak memberi daya rail servo lewat USB).
6. **ESC**: tipe (satu arah vs dua arah), prosedur kalibrasi/arming ESC, urutan beep.
7. **Wiring**: dari foto terlihat Pixhawk, ESC (papan hijau), 1 thruster, baterai 4S, dan laptop; **pinout/koneksi internal tidak dapat dipastikan dari foto** - tidak diasumsikan.

Gunakan `python test_thruster.py --actuator-test` untuk memisahkan masalah: jika motor berputar lewat actuator test
tetapi tidak lewat `--motion`, masalahnya di jalur manual-control/mode/ARM; jika keduanya diam, masalahnya di
konfigurasi Actuators/ESC/power.

## C. Batasan hardware: BELOK KIRI / KANAN

Hardware hanya **1 thruster** tanpa kemudi. Aturan proyek lama juga hanya MAJU/MUNDUR/STOP. Maka KIRI/KANAN
**hanya panduan tampilan** (`STEERING_OUTPUT_ENABLED = False`). Tidak ada perintah belok yang dikirim ke Pixhawk.
Mengaktifkannya butuh aktuator kemudi + mapping PX4-nya (belum ada) - jangan diaktifkan sebelum itu.
