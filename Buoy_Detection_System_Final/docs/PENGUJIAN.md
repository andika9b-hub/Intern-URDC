# Checklist pengujian (bertahap, jangan loncat)

Legenda status yang boleh Anda klaim: **[KODE]** diperiksa, **[SIM]** simulasi (PX4 palsu), **[KOMUNIKASI]** nyata ke Pixhawk tanpa gerak, **[FISIK]** thruster benar-benar bergerak.

| Tahap | Perintah | Lulus jika | Level |
|---|---|---|---|
| 0. Software | `python -m unittest discover -s tests -v` | semua OK | SIM |
| 1. Kamera | `python run_headless.py --dry-run --show` | video tampil | - |
| 2. YOLO | arahkan buoy hijau/merah | kotak hijau/merah + confidence | - |
| 3. Decision | `--dry-run`: hijau->MAJU, merah->MUNDUR, keduanya->STOP, kosong->STOP | sesuai | - |
| 4. MAVLink | `python test_thruster.py` | heartbeat, firmware PX4, mode terbaca | KOMUNIKASI |
| 5. Telemetri | (tahap 4 lanjutan) | roll/pitch/yaw & baterai PASS; surge/sway/heave boleh N/A | KOMUNIKASI |
| 6. ARM terbaca | GUI: CONNECT lalu ARM | chip ARM=ARMED setelah ACK + heartbeat | KOMUNIKASI |
| 7. Actuator | `python test_thruster.py --actuator-test` (baling-baling dilepas/aman) | ACK diterima; **amati motor** | FISIK |
| 8. ESC | amati beep/respons saat tahap 7 | ESC merespons | FISIK |
| 9. Manual thrust | `python test_thruster.py --motion --percent 15` | maju/netral/mundur sesuai; arah benar | FISIK |
| 10. Failsafe | `--motion --failsafe`; cabut USB saat netral->maju kecil (tertahan) | berhenti < 1 s | FISIK |
| 11. AUTO | GUI: ARM -> AUTO, hadapkan buoy | thruster mengikuti keputusan; tanpa deteksi = STOP | FISIK |
| 12. Integrasi | di area terkendali, kapal diikat | seluruh rantai stabil | FISIK |

Wajib sebelum tahap FISIK: kill switch hardware pada baterai, baling-baling aman/tertahan, tenaga awal <= 15 %.
