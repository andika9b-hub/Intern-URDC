# gui.py
# Jendela Tkinter untuk menampilkan telemetri kapal dan membaca parameter Pixhawk.
# Jalankan dari folder "GUI Kapal":
#   python gui.py --port COM5
#   python gui.py --port /dev/ttyACM0

import argparse
import time
import tkinter as tk

from telemetri import Kapal

REFRESH_MS = 200
TUNGGU_PARAMETER = 3.0

# (kunci di Kapal.data, tulisan di GUI, satuan)
BARIS = [
    ("armed", "Status motor", ""),
    ("mode", "Mode (nomor)", ""),
    ("arah", "Arah kapal", "derajat"),
    ("kecepatan", "Kecepatan", "m/s"),
    ("baterai_volt", "Tegangan baterai", "V"),
    ("baterai_persen", "Sisa baterai", "%"),
    ("gps_fix", "GPS fix", ""),
    ("satelit", "Jumlah satelit", ""),
    ("lat", "Lintang", ""),
    ("lon", "Bujur", ""),
    ("motor1", "Motor 1 (kanan)", "PWM"),
    ("motor2", "Motor 2 (kiri)", "PWM"),
    ("pesan", "Pesan Pixhawk", ""),
]


def tulis(kunci, nilai, satuan):
    if kunci == "armed":
        return "ARM (aktif)" if nilai else "DISARM (mati)"
    if nilai is None or nilai == "":
        return "-"
    return f"{nilai} {satuan}".strip()


class AplikasiKapal:
    def __init__(self, jendela, kapal):
        self.kapal = kapal
        self.jendela = jendela
        self.parameter_diminta = None
        self.waktu_minta = 0.0

        jendela.title("GUI Kapal")
        jendela.resizable(False, False)

        self.status = tk.Label(jendela, text="", font=("Arial", 14, "bold"))
        self.status.grid(row=0, column=0, columnspan=2, pady=6)

        self.nilai = {}
        for nomor, (kunci, nama, _satuan) in enumerate(BARIS, start=1):
            tk.Label(jendela, text=nama + ":", anchor="e", width=20).grid(
                row=nomor, column=0, sticky="e", padx=4, pady=2
            )
            label_nilai = tk.Label(jendela, text="-", anchor="w", width=28)
            label_nilai.grid(row=nomor, column=1, sticky="w", padx=4, pady=2)
            self.nilai[kunci] = label_nilai

        baris = len(BARIS) + 1
        tk.Label(jendela, text="Baca parameter:", anchor="e", width=20).grid(
            row=baris, column=0, sticky="e", padx=4, pady=6
        )
        self.isian = tk.Entry(jendela, width=20)
        self.isian.grid(row=baris, column=1, sticky="w")
        tk.Button(jendela, text="Baca", command=self.baca_parameter).grid(
            row=baris, column=1, sticky="e", padx=4
        )

        self.hasil_parameter = tk.Label(jendela, text="", anchor="w")
        self.hasil_parameter.grid(row=baris + 1, column=0, columnspan=2, sticky="w", padx=8)

        tk.Button(
            jendela,
            text="DISARM (darurat)",
            bg="red",
            fg="white",
            command=self.kapal.disarm,
        ).grid(row=baris + 2, column=0, columnspan=2, pady=8)

        self.perbarui()

    def baca_parameter(self):
        nama = self.isian.get().strip().upper()[:16]
        if not nama:
            return
        self.kapal.minta_parameter(nama)
        self.parameter_diminta = nama
        self.waktu_minta = time.time()
        self.hasil_parameter.config(text=f"{nama}: menunggu jawaban ...")

    def perbarui(self):
        self.kapal.perbarui()
        data = self.kapal.data

        terhubung = data["terhubung"]
        self.status.config(
            text="TERHUBUNG" if terhubung else "PUTUS",
            fg="green" if terhubung else "red",
        )

        for kunci, _nama, satuan in BARIS:
            self.nilai[kunci].config(text=tulis(kunci, data.get(kunci), satuan))

        nama = self.parameter_diminta
        if nama is not None:
            if nama in self.kapal.parameter:
                self.hasil_parameter.config(
                    text=f"{nama} = {self.kapal.parameter[nama]}"
                )
                self.parameter_diminta = None
            elif time.time() - self.waktu_minta > TUNGGU_PARAMETER:
                self.hasil_parameter.config(
                    text=f"{nama}: tidak ada jawaban. Cek ejaan nama parameter."
                )
                self.parameter_diminta = None

        self.jendela.after(REFRESH_MS, self.perbarui)


def main():
    parser = argparse.ArgumentParser(description="GUI data kapal dari Pixhawk.")
    parser.add_argument(
        "--port", required=True,
        help="port Pixhawk, contoh: COM5 atau /dev/ttyACM0",
    )
    args = parser.parse_args()

    kapal = Kapal(args.port)
    jendela = tk.Tk()
    AplikasiKapal(jendela, kapal)
    jendela.mainloop()


if __name__ == "__main__":
    main()
