# server_ws.py
# Mengirim telemetri kapal ke browser melalui WebSocket dan menerima perintah terbatas.
# Jalankan dari folder "GUI Kapal":
#   python server_ws.py --port COM5
#   python server_ws.py --port /dev/ttyACM0

import argparse
import asyncio
import json

from websockets.asyncio.server import broadcast, serve

from telemetri import Kapal

INTERVAL = 0.2


async def kirim_data(kapal, klien):
    """Baca Pixhawk dan broadcast JSON ke seluruh browser yang tersambung."""
    while True:
        kapal.perbarui()
        teks = json.dumps({**kapal.data, "parameter": kapal.parameter})
        broadcast(klien, teks)
        await asyncio.sleep(INTERVAL)


async def layani(websocket, kapal, klien):
    klien.add(websocket)
    print(f"GUI tersambung ({len(klien)} GUI).")
    try:
        async for teks in websocket:
            try:
                perintah = json.loads(teks)
                aksi = perintah.get("aksi")
            except (ValueError, AttributeError, TypeError):
                continue

            if aksi == "baca_parameter":
                nama = perintah.get("nama")
                if isinstance(nama, str):
                    nama = nama.strip().upper()[:16]
                    if nama:
                        kapal.minta_parameter(nama)

            elif aksi == "disarm":
                kapal.disarm()
                print("Perintah DISARM darurat dikirim dari dashboard.")
    finally:
        klien.discard(websocket)
        print(f"GUI terputus ({len(klien)} GUI).")


async def jalankan(kapal, host, port_ws):
    klien = set()
    async with serve(
        lambda websocket: layani(websocket, kapal, klien),
        host,
        port_ws,
    ):
        print(f"Server berjalan di ws://{host}:{port_ws}")
        await kirim_data(kapal, klien)


def main():
    parser = argparse.ArgumentParser(description="Server WebSocket data kapal.")
    parser.add_argument(
        "--port", required=True,
        help="port Pixhawk, contoh: COM5 atau /dev/ttyACM0",
    )
    parser.add_argument(
        "--host", default="0.0.0.0",
        help="alamat server, bawaan 0.0.0.0 (bisa diakses dari laptop lain)",
    )
    parser.add_argument("--ws", type=int, default=8765, help="port WebSocket")
    args = parser.parse_args()

    kapal = Kapal(args.port)
    try:
        asyncio.run(jalankan(kapal, args.host, args.ws))
    except KeyboardInterrupt:
        print("\nDihentikan.")


if __name__ == "__main__":
    main()
