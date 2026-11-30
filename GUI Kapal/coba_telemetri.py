# Tes telemetri.py: cetak data kapal 2 kali per detik selama 10 detik.
# Jalankan dari folder "GUI Kapal":
#   python coba_telemetri.py --port COM5
#   python coba_telemetri.py --port /dev/ttyACM0

import argparse
import time

from telemetri import Kapal


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", required=True)
    args = parser.parse_args()

    kapal = Kapal(args.port)
    for _ in range(20):
        kapal.perbarui()
        print(kapal.data)
        time.sleep(0.5)


if __name__ == "__main__":
    main()
