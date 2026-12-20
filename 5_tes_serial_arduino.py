#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
============================================================
  TES 5: SERIAL MONITOR & UJI PEMBACAAN SENSOR ARDUINO MEGA
============================================================
Fungsi : Script ringan (tanpa kamera/YOLOv5) untuk mengetes
         komunikasi serial USB antara Raspberry Pi 4 dan
         Arduino Mega, memantau semua sensor secara real-time,
         serta mengetes antrian FIFO dan aktuator servo.

Jalankan di Thonny IDE (F5) atau terminal:
  python3 5_tes_serial_arduino.py

Perintah yang bisa diketik di Shell Thonny saat berjalan:
  1 / 2 / 3   = Masukkan kode ke antrian FIFO (1=Organik, 2=Anorganik, 3=Kertas)
  t1 / t2 / t3= Tes gerakkan Servo 1 / 2 / 3 langsung (tanpa tunggu IR)
  r           = Reset / kosongkan antrian FIFO Arduino
  s           = Minta Arduino kirim status terbaru (STATUS)
  raw         = Nyalakan/matikan tampilan JSON mentah dari Arduino
  p           = Jeda/lanjutkan tampilan monitor berkala
  q           = Keluar
============================================================
"""

import argparse
import json
import os
import sys
import threading
import time
from datetime import datetime

import serial
import serial.tools.list_ports

# ============================================================
# KONFIGURASI
# ============================================================
PORT_SERIAL = None       # None = deteksi otomatis, atau isi misal "/dev/ttyACM0"
BAUD_RATE = 115200       # Sesuai arduino_mega_rpi_tanpa_tombol.ino / arduino_mega_rpi.ino
JARAK_PENGAMAN_CM = 5.0
INTERVAL_CETAK_DETIK = 1.0

NAMA_KODE = {1: "ORGANIK", 2: "ANORGANIK", 3: "KERTAS"}


class SerialMonitorTester:
    """Pembaca Serial Monitor interaktif untuk mengetes Arduino Mega di Thonny/CLI."""

    def __init__(self, port=None, baudrate=115200, tampil_raw=False):
        self.port_konfig = port
        self.baudrate = baudrate
        self.tampil_raw = tampil_raw
        self.jeda_tampil = False

        self.ser = None
        self.terhubung = False
        self.berhenti = False
        self._lock = threading.Lock()
        self._waktu_cetak_terakhir = 0.0
        self._kunci_terakhir = None

    def _daftar_port(self):
        if self.port_konfig:
            return [self.port_konfig]

        kandidat = []
        for p in serial.tools.list_ports.comports():
            desc = (p.description or "").lower()
            if any(k in desc for k in ("arduino", "mega", "ch340", "cp210", "usb", "acm")):
                kandidat.append(p.device)
        for fallback in ("/dev/ttyACM0", "/dev/ttyUSB0", "/dev/ttyACM1", "/dev/ttyUSB1"):
            if fallback not in kandidat and os.path.exists(fallback):
                kandidat.append(fallback)
        return kandidat or ["/dev/ttyACM0", "/dev/ttyUSB0"]

    def hubungkan(self):
        daftar = self._daftar_port()
        print(f"[SERIAL] Port kandidat: {daftar}", flush=True)
        for port in daftar:
            try:
                print(f"[SERIAL] Menghubungkan ke {port} ({self.baudrate} baud)...", flush=True)
                s = serial.Serial(port=port, baudrate=self.baudrate, timeout=0.5, write_timeout=1.0)
                time.sleep(2.0)  # Tunggu Arduino reset setelah port serial dibuka
                s.reset_input_buffer()
                s.reset_output_buffer()
                with self._lock:
                    self.ser = s
                    self.terhubung = True
                print(f"[SERIAL] ✓ Terhubung ke {port}!", flush=True)
                self.kirim("STATUS")
                return True
            except serial.SerialException as e:
                print(f"[SERIAL] ✗ Gagal di {port}: {e}", flush=True)
        return False

    def kirim(self, perintah):
        pesan = f"{perintah.strip()}\n"
        with self._lock:
            if not self.terhubung or self.ser is None:
                print("[KIRIM] ✗ Arduino belum terhubung.", flush=True)
                return False
            try:
                self.ser.write(pesan.encode("utf-8"))
                self.ser.flush()
                print(f"[KIRIM] -> {perintah.strip()}", flush=True)
                return True
            except serial.SerialException as e:
                print(f"[KIRIM] ✗ Gagal: {e}", flush=True)
                self.terhubung = False
                return False

    def proses_baris(self, baris):
        if self.tampil_raw:
            print(f"[RAW] {baris}", flush=True)

        if not (baris.startswith("{") and baris.endswith("}")):
            print(f"[ARDUINO TEXT] {baris}", flush=True)
            return

        try:
            data = json.loads(baris)
        except json.JSONDecodeError:
            print(f"[RAW INVALID JSON] {baris}", flush=True)
            return

        aman = int(data.get("aman", 0))
        relay = int(data.get("relay", 0))
        u = data.get("u", [-1.0, -1.0, -1.0])
        ir = data.get("ir", [0, 0, 0])
        led = data.get("led", [
            1 if (aman == 0 and isinstance(x, (int, float)) and 0 < x <= JARAK_PENGAMAN_CM) else 0
            for x in u
        ])
        st = data.get("st", ["-", "-", "-"])
        aktif = data.get("aktif", 0)
        antrian = data.get("antrian", [])
        evt = str(data.get("evt", "")).strip()

        kunci = (aman, relay, tuple(ir), tuple(led), tuple(st), aktif, tuple(antrian))
        sekarang = time.time()
        berubah = (kunci != self._kunci_terakhir) or bool(evt)
        lewat_interval = (sekarang - self._waktu_cetak_terakhir) >= INTERVAL_CETAK_DETIK

        if self.jeda_tampil or not (berubah or lewat_interval):
            return

        self._kunci_terakhir = kunci
        self._waktu_cetak_terakhir = sekarang

        waktu = datetime.now().strftime("%H:%M:%S")
        us_txt = ", ".join(
            ">50" if float(x) < 0 else (f"{float(x):.1f}!" if float(x) <= JARAK_PENGAMAN_CM else f"{float(x):.1f}")
            for x in u
        )
        aman_txt = "YA" if aman == 1 else "TIDAK"
        relay_txt = "NYALA" if relay == 1 else "MATI"
        evt_txt = f" | EVT={evt}" if evt else ""

        print(
            f"[{waktu}] AMAN={aman_txt} | RELAY={relay_txt} | "
            f"US=[{us_txt}]cm | LED={led} | IR={ir} | "
            f"Aktif={aktif} | Antri={antrian} | Servo={st}{evt_txt}",
            flush=True,
        )

    def loop_baca(self):
        while not self.berhenti:
            if not self.terhubung or self.ser is None:
                time.sleep(2.0)
                if not self.berhenti:
                    self.hubungkan()
                continue

            try:
                baris = None
                with self._lock:
                    if self.ser and self.ser.in_waiting > 0:
                        baris = self.ser.readline().decode("utf-8", errors="ignore").strip()

                if baris:
                    self.proses_baris(baris)
                else:
                    time.sleep(0.02)

            except serial.SerialException as e:
                print(f"[SERIAL] ✗ Koneksi terputus: {e}", flush=True)
                with self._lock:
                    try:
                        if self.ser:
                            self.ser.close()
                    except Exception:
                        pass
                    self.ser = None
                    self.terhubung = False
                time.sleep(1.5)
            except Exception as e:
                print(f"[SERIAL] ✗ Error baca: {e}", flush=True)
                time.sleep(0.1)

    def tutup(self):
        self.berhenti = True
        with self._lock:
            if self.ser:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
            self.terhubung = False


def parse_args():
    parser = argparse.ArgumentParser(description="Tes Serial Monitor Arduino Mega di Raspberry Pi 4")
    parser.add_argument("--port", default=PORT_SERIAL, help="Port serial (misal /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=BAUD_RATE, help="Baud rate serial (default 115200)")
    parser.add_argument("--raw", action="store_true", help="Tampilkan JSON mentah dari Arduino")
    return parser.parse_args()


def main():
    args = parse_args()

    print("=" * 68)
    print("  TES SERIAL MONITOR ARDUINO MEGA <-> RASPBERRY PI 4")
    print("=" * 68)
    print("Perintah cepat (ketik lalu Enter di Shell Thonny/Terminal):")
    print("  1 / 2 / 3    -> Tambah antrian FIFO (1=Organik, 2=Anorganik, 3=Kertas)")
    print("  t1 / t2 / t3 -> Tes gerakkan Servo 1 / 2 / 3 langsung (tanpa tunggu IR)")
    print("  r            -> Reset / kosongkan antrian FIFO")
    print("  s            -> Minta status JSON terbaru")
    print("  raw          -> Tampilkan/sembunyikan JSON mentah")
    print("  p            -> Jeda/lanjutkan tampilan sensor")
    print("  q            -> Keluar")
    print("=" * 68, flush=True)

    tester = SerialMonitorTester(port=args.port, baudrate=args.baud, tampil_raw=args.raw)
    tester.hubungkan()

    thread_baca = threading.Thread(target=tester.loop_baca, daemon=True)
    thread_baca.start()

    try:
        while True:
            cmd = input().strip().lower()
            if not cmd:
                continue
            if cmd == "q":
                break
            elif cmd in ("1", "2", "3"):
                kode = int(cmd)
                print(f"[INPUT] Masukkan Kode {kode} ({NAMA_KODE[kode]}) ke antrian FIFO...", flush=True)
                tester.kirim(cmd)
            elif cmd in ("t1", "t2", "t3"):
                tester.kirim(f"TES:{cmd[1]}")
            elif cmd == "r":
                tester.kirim("RESET")
            elif cmd == "s":
                tester.kirim("STATUS")
            elif cmd == "raw":
                tester.tampil_raw = not tester.tampil_raw
                print(f"[INFO] Tampilan JSON mentah: {'NYALA' if tester.tampil_raw else 'MATI'}", flush=True)
            elif cmd == "p":
                tester.jeda_tampil = not tester.jeda_tampil
                print(f"[INFO] Monitor: {'DIJEDA' if tester.jeda_tampil else 'AKTIF'}", flush=True)
            else:
                # Izinkan kirim perintah custom langsung ke Arduino
                tester.kirim(cmd.upper())
    except (KeyboardInterrupt, EOFError):
        print("\n[SISTEM] Berhenti...", flush=True)
    finally:
        tester.tutup()
        print("[SISTEM] Serial ditutup.", flush=True)


if __name__ == "__main__":
    main()
