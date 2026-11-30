# deteksi_thruster.py
# Menghubungkan model YOLO best.pt dengan penggerak 1 thruster.
# Aturan:
#   buoy merah saja                 -> mundur
#   buoy hijau saja                 -> maju
#   kedua warna / tidak ada buoy    -> diam
#
# Jalankan dari folder "1 Thruster":
#   python deteksi_thruster.py --sumber buoy.mp4
#   python deteksi_thruster.py --sumber 0
#   python deteksi_thruster.py --sumber buoy.mp4 --port COM5

import argparse
import time

import cv2
from ultralytics import YOLO

from penggerak import Pixhawk, KECEPATAN_KIRIM, MODE_GUIDED

GAS = 0.3
KEYAKINAN = 0.5


def lihat_buoy(model, gambar):
    """Kembalikan (ada_merah, ada_hijau) untuk satu frame."""
    hasil = model(gambar, conf=KEYAKINAN, verbose=False)[0]
    ada_merah = False
    ada_hijau = False

    for kelas in hasil.boxes.cls.tolist():
        nama = model.names[int(kelas)].lower()
        if "red" in nama or "merah" in nama:
            ada_merah = True
        if "green" in nama or "hijau" in nama:
            ada_hijau = True

    return ada_merah, ada_hijau


def tentukan_gas(ada_merah, ada_hijau):
    """Gas positif = maju, negatif = mundur, 0 = diam."""
    if ada_merah and not ada_hijau:
        return -GAS
    if ada_hijau and not ada_merah:
        return GAS
    return 0.0


def siapkan_pixhawk(pixhawk):
    """Tunggu yaw, pindah GUIDED, kemudian ARM sesuai kerangka tugas."""
    if not pixhawk.tunggu(lambda: pixhawk.yaw is not None, 10):
        raise SystemExit("Pixhawk tidak mengirim data arah (yaw).")

    pixhawk.atur_mode(MODE_GUIDED)
    if not pixhawk.tunggu(lambda: pixhawk.mode == MODE_GUIDED, 10):
        raise SystemExit("Pixhawk gagal masuk mode GUIDED.")

    pixhawk.arm()
    if not pixhawk.tunggu(lambda: pixhawk.armed, 10):
        raise SystemExit("Pixhawk gagal ARM. Periksa safety switch dan pesan Pixhawk.")


def main():
    parser = argparse.ArgumentParser(description="Thruster mengikuti warna buoy.")
    parser.add_argument(
        "--sumber", required=True,
        help="nomor webcam (contoh: 0) atau nama file video",
    )
    parser.add_argument("--model", default="best.pt", help="file model YOLO")
    parser.add_argument("--port", help="port Pixhawk, contoh COM5. Tanpa ini hanya inferensi")
    args = parser.parse_args()

    model = YOLO(args.model)
    sumber_adalah_kamera = args.sumber.isdigit()
    video = cv2.VideoCapture(int(args.sumber) if sumber_adalah_kamera else args.sumber)
    if not video.isOpened():
        video.release()
        raise SystemExit(f"Gagal membuka sumber video/kamera: {args.sumber}")

    if args.port:
        print("PERINGATAN: thruster akan berputar. Kapal harus diangkat dari air atau propeller dilepas.")
        if input("Sudah aman? Ketik y lalu Enter untuk lanjut: ").strip().lower() != "y":
            print("Dibatalkan.")
            video.release()
            return

    pixhawk = None
    try:
        if args.port:
            pixhawk = Pixhawk(args.port, 115200)
            siapkan_pixhawk(pixhawk)

        while True:
            ada, gambar = video.read()
            if not ada:
                break

            ada_merah, ada_hijau = lihat_buoy(model, gambar)
            gas = tentukan_gas(ada_merah, ada_hijau)

            if pixhawk is not None:
                pixhawk.perbarui()
                pixhawk.kirim_heartbeat()
                # Thruster tunggal hanya bergerak maju/mundur; yaw selalu 0.
                pixhawk.gerak(gas, 0.0)

            merah = "ada" if ada_merah else "-"
            hijau = "ada" if ada_hijau else "-"
            print(f"\rMerah: {merah} Hijau: {hijau} Gas: {gas:+.2f}", end="", flush=True)
            time.sleep(1.0 / KECEPATAN_KIRIM)

        print()

    except KeyboardInterrupt:
        print("\nDihentikan.")
    finally:
        try:
            if pixhawk is not None:
                print("Berhenti: thruster 0 lalu DISARM.")
                pixhawk.berhenti()
        finally:
            video.release()
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
