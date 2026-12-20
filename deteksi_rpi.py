#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
============================================================
SISTEM DETEKSI SAMPAH & ANTRIAN FIFO ARDUINO MEGA <-> RASPBERRY PI 4
============================================================
Terintegrasi dengan: arduino_mega_rpi_tanpa_tombol.ino

Alur Kerja Sistem:
  1. Arduino Mega memeriksa 3 sensor ultrasonik HC-SR04 terlebih dahulu:
       - Jika ada sensor ultrasonik mendeteksi benda <= 5.0 cm:
         * Relay MATI (konveyor berhenti), sistem tidak dijalankan.
         * LED 1/2/3 menyala sesuai sensor ultrasonik yang mendeteksi.
       - Jika ketiga sensor ultrasonik aman (kosong):
         * Semua LED MATI, Relay NYALA (konveyor berjalan).
  2. Saat konveyor berjalan (aman == 1 dan relay == 1):
       - Webcam pada Raspberry Pi 4 menjalankan YOLOv5n custom (best.pt).
       - Hasil deteksi dikirim ke Arduino Mega melalui USB serial:
           Kode 1 = ORGANIK   (Servo 1 & IR 1)
           Kode 2 = ANORGANIK (Servo 2 & IR 2)
           Kode 3 = KERTAS    (Servo 3 & IR 3)
  3. Arduino Mega menyimpan semua kode masuk dalam antrian FIFO
     (First-In, First-Out / Pertama Masuk, Pertama Dilayani):
       - Contoh masuk 2 -> 1 -> 3:
         Sistem melayani Kode 2 terlebih dahulu (tunggu IR 2 -> Servo 2),
         lalu Kode 1 (tunggu IR 1 -> Servo 1), lalu Kode 3 (tunggu IR 3 -> Servo 3).

Tombol Keyboard (saat jendela OpenCV aktif):
  q = Keluar
  s = Simpan screenshot
  1 = Uji masukkan Kode 1 (ORGANIK) ke antrian FIFO
  2 = Uji masukkan Kode 2 (ANORGANIK) ke antrian FIFO
  3 = Uji masukkan Kode 3 (KERTAS) ke antrian FIFO
  4/5/6 = Uji gerakkan Servo 1/2/3 langsung (tanpa tunggu IR)
  r / b = Reset / kosongkan antrian FIFO Arduino
============================================================
"""

import argparse
import csv
import glob
import json
import os
import sys
import threading
import time
from collections import deque
from datetime import datetime

import cv2
import serial
import serial.tools.list_ports

# ============================================================
# PATCH PATHLIB (kompatibilitas model dari Python 3.13)
# Harus dijalankan SEBELUM import torch / yolov5
# ============================================================
import pathlib
if not hasattr(pathlib, '_local'):
    import types
    _mod = types.ModuleType('pathlib._local')
    for _attr in ('Path', 'PosixPath', 'WindowsPath',
                  'PurePath', 'PurePosixPath', 'PureWindowsPath'):
        if hasattr(pathlib, _attr):
            setattr(_mod, _attr, getattr(pathlib, _attr))
    sys.modules['pathlib._local'] = _mod
    pathlib._local = _mod


# ============================================================
# KONFIGURASI UTAMA
# ============================================================

# --- Konfigurasi Serial Arduino Mega ---
PORT_SERIAL = None               # None = deteksi otomatis, atau isi misal "/dev/ttyACM0"
BAUD_RATE = 115200               # Harus sama dengan Arduino

# --- Konfigurasi Kamera & YOLOv5 ---
LEBAR_FRAME = 640
TINGGI_FRAME = 480
CONFIDENCE_MIN = 0.45
UKURAN_INFERENSI = 320           # 320 cepat untuk Raspberry Pi 4

DIR_SEKARANG = os.path.dirname(os.path.abspath(__file__))
YOLOV5_DIR = os.path.join(DIR_SEKARANG, "yolov5")
MODEL_PATH = os.path.join(DIR_SEKARANG, "best.pt")
FILE_LOG_CSV = os.path.join(DIR_SEKARANG, "log_deteksi_pergerakan.csv")

# --- Konfigurasi Deteksi & Pengiriman ke Antrian FIFO ---
FRAME_KONFIRMASI = 3             # Jumlah frame stabil sebelum kirim kode ke antrian
FRAME_KOSONG_RESET = 3           # Jumlah frame kosong agar barang berikutnya bisa dikirim
COOLDOWN_ITEM_SAMA_DETIK = 3.0   # Jeda jika barang yang sama diam di depan kamera
JARAK_PENGAMAN_CM = 5.0          # Harus sesuai JARAK_DETEKSI di Arduino (5.0 cm)

# --- Serial Monitor di Shell Thonny ---
TAMPILKAN_SERIAL_MONITOR = True      # True = tampilkan data sensor/aktuator di Shell Thonny
INTERVAL_SERIAL_MONITOR_DETIK = 1.0  # Interval cetak berkala di Shell Thonny (detik)
TAMPILKAN_JSON_MENTAH = False        # True = ikut tampilkan baris JSON mentah dari Arduino

# --- Pemetaan Kategori Sampah ke Kode Arduino ---
#   1 = ORGANIK   -> Servo 1 & IR 1
#   2 = ANORGANIK -> Servo 2 & IR 2
#   3 = KERTAS    -> Servo 3 & IR 3
KATEGORI_KE_KODE = {
    "ORGANIK": 1,
    "ANORGANIK": 2,
    "KERTAS": 3,
}
NAMA_KODE = {1: "ORGANIK", 2: "ANORGANIK", 3: "KERTAS"}

KATEGORI_ORGANIK = [
    "Kulit Jeruk",
    "Kulit Pisang",
    "Sisa Apel",
    "Sisa Tempe",
]
KATEGORI_ANORGANIK = [
    "Botol Plastik",
    "Gelas Plastik",
    "Kaleng Minuman",
    "Kemasan Karton",
]
KATEGORI_KERTAS = [
    "Kertas Buram",
    "Kertas Coklat",
    "Kertas Putih",
]

# --- Warna BGR ---
WARNA_ANORGANIK = (0, 0, 255)      # Merah
WARNA_ORGANIK   = (0, 200, 0)      # Hijau
WARNA_KERTAS    = (255, 180, 0)    # Biru muda
WARNA_DEFAULT   = (200, 200, 200)  # Abu-abu
WARNA_KUNING    = (0, 255, 255)
WARNA_PUTIH     = (255, 255, 255)
WARNA_HITAM     = (0, 0, 0)
WARNA_ORANYE    = (0, 165, 255)
WARNA_MERAH     = (0, 0, 255)
WARNA_HIJAU     = (0, 255, 0)


def klasifikasi_sampah(nama_label):
    """Mengelompokkan label YOLOv5 ke kategori sampah dan warna bounding box."""
    if nama_label in KATEGORI_ORGANIK:
        return "ORGANIK", WARNA_ORGANIK
    if nama_label in KATEGORI_ANORGANIK:
        return "ANORGANIK", WARNA_ANORGANIK
    if nama_label in KATEGORI_KERTAS:
        return "KERTAS", WARNA_KERTAS
    return "LAINNYA", WARNA_DEFAULT


# ============================================================
# PENCATAT LOG CSV
# ============================================================
class PencatatLog:
    """Menyimpan riwayat deteksi RPi dan antrian/pergerakan Arduino ke CSV."""

    HEADER = [
        "waktu", "sumber", "kode", "kategori", "label",
        "confidence", "event_arduino", "aman", "relay",
        "aktif", "antrian", "u1_cm", "u2_cm", "u3_cm",
        "ir1", "ir2", "ir3", "st1", "st2", "st3"
    ]

    def __init__(self, path_csv):
        self.path_csv = path_csv
        self._lock = threading.Lock()
        self._pastikan_header()

    def _pastikan_header(self):
        if not os.path.exists(self.path_csv) or os.path.getsize(self.path_csv) == 0:
            with open(self.path_csv, "w", newline="", encoding="utf-8") as f:
                csv.writer(f).writerow(self.HEADER)

    def tulis(self, sumber, kode="", kategori="", label="", confidence="",
              event_arduino="", status_arduino=None):
        st = status_arduino or {}
        u = st.get("u", [-1.0, -1.0, -1.0])
        ir = st.get("ir", [0, 0, 0])
        servo_st = st.get("st", ["-", "-", "-"])
        antrian = st.get("antrian", [])

        baris = [
            datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3],
            sumber,
            kode,
            kategori,
            label,
            f"{confidence:.2f}" if isinstance(confidence, float) else confidence,
            event_arduino,
            st.get("aman", ""),
            st.get("relay", ""),
            st.get("aktif", ""),
            ",".join(str(x) for x in antrian),
            u[0] if len(u) > 0 else "",
            u[1] if len(u) > 1 else "",
            u[2] if len(u) > 2 else "",
            ir[0] if len(ir) > 0 else "",
            ir[1] if len(ir) > 1 else "",
            ir[2] if len(ir) > 2 else "",
            servo_st[0] if len(servo_st) > 0 else "",
            servo_st[1] if len(servo_st) > 1 else "",
            servo_st[2] if len(servo_st) > 2 else "",
        ]
        with self._lock:
            try:
                with open(self.path_csv, "a", newline="", encoding="utf-8") as f:
                    csv.writer(f).writerow(baris)
            except OSError:
                pass


# ============================================================
# KOMUNIKASI SERIAL ARDUINO MEGA <-> RASPBERRY PI 4
# ============================================================
class ArduinoKomunikasi:
    """Mengelola koneksi serial, pembacaan telemetri JSON, dan pengiriman kode FIFO."""

    def __init__(self, port=None, baudrate=115200, pencatat=None):
        self.port_konfig = port
        self.baudrate = baudrate
        self.pencatat = pencatat

        self._ser = None
        self._lock_serial = threading.Lock()
        self._lock_data = threading.Lock()
        self._berhenti = False
        self._thread = None

        self.terhubung = False
        self.port_aktif = "-"
        self.riwayat_event = deque(maxlen=6)
        self._pesan_shell = deque(maxlen=40)
        self.status = {
            "aman": 0,
            "relay": 0,
            "u": [-1.0, -1.0, -1.0],
            "ir": [0, 0, 0],
            "led": [0, 0, 0],
            "st": ["SIAGA", "SIAGA", "SIAGA"],
            "aktif": 0,
            "antrian": [],
            "evt": "",
            "terakhir_update": 0.0,
        }

    def _daftar_kandidat_port(self):
        if self.port_konfig:
            return [self.port_konfig]

        kandidat = []
        for p in serial.tools.list_ports.comports():
            desc = (p.description or "").lower()
            dev = p.device
            if any(k in desc for k in ("arduino", "mega", "ch340", "cp210", "usb", "acm")):
                kandidat.append(dev)
        for fallback in ("/dev/ttyACM0", "/dev/ttyUSB0", "/dev/ttyACM1", "/dev/ttyUSB1"):
            if fallback not in kandidat and os.path.exists(fallback):
                kandidat.append(fallback)
        return kandidat or ["/dev/ttyACM0", "/dev/ttyUSB0"]

    def hubungkan(self):
        """Mencoba membuka koneksi serial ke Arduino Mega."""
        for port in self._daftar_kandidat_port():
            try:
                print(f"[SERIAL] Mencoba koneksi ke {port} ({self.baudrate} baud)...")
                ser = serial.Serial(
                    port=port,
                    baudrate=self.baudrate,
                    timeout=0.5,
                    write_timeout=1.0,
                )
                time.sleep(2.0)  # Tunggu Arduino Mega selesai auto-reset saat serial dibuka
                ser.reset_input_buffer()
                ser.reset_output_buffer()

                with self._lock_serial:
                    self._ser = ser
                    self.terhubung = True
                    self.port_aktif = port

                print(f"[SERIAL] ✓ Terhubung ke Arduino Mega di {port}")
                self.kirim_perintah("STATUS")
                return True
            except serial.SerialException as e:
                print(f"[SERIAL] ✗ Gagal di {port}: {e}")

        print("[SERIAL] ✗ Arduino Mega belum terdeteksi. Sistem tetap berjalan (mode offline).")
        return False

    def mulai_thread(self):
        self._berhenti = False
        self._thread = threading.Thread(target=self._loop_baca, daemon=True)
        self._thread.start()

    def hentikan(self):
        self._berhenti = True
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        with self._lock_serial:
            if self._ser:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
            self.terhubung = False

    def ambil_pesan_shell(self):
        """Mengambil pesan serial/event terbaru untuk dicetak aman dari main thread di Thonny."""
        hasil = []
        with self._lock_data:
            while self._pesan_shell:
                hasil.append(self._pesan_shell.popleft())
        return hasil

    def _proses_baris_json(self, baris):
        try:
            data = json.loads(baris)
        except json.JSONDecodeError:
            return

        evt = str(data.get("evt", "")).strip()
        with self._lock_data:
            if TAMPILKAN_JSON_MENTAH:
                self._pesan_shell.append(f"[RAW] {baris}")
            self.status["aman"] = int(data.get("aman", 0))
            self.status["relay"] = int(data.get("relay", 0))
            if isinstance(data.get("u"), list) and len(data["u"]) == 3:
                self.status["u"] = [float(x) for x in data["u"]]
            if isinstance(data.get("ir"), list) and len(data["ir"]) == 3:
                self.status["ir"] = [int(x) for x in data["ir"]]
            if isinstance(data.get("led"), list) and len(data["led"]) == 3:
                self.status["led"] = [int(x) for x in data["led"]]
            else:
                self.status["led"] = [
                    1 if (self.status["aman"] == 0 and 0 < x <= JARAK_PENGAMAN_CM) else 0
                    for x in self.status["u"]
                ]
            if isinstance(data.get("st"), list) and len(data["st"]) == 3:
                self.status["st"] = [str(x) for x in data["st"]]
            self.status["aktif"] = int(data.get("aktif", 0))
            if isinstance(data.get("antrian"), list):
                self.status["antrian"] = [int(x) for x in data["antrian"]]
            self.status["evt"] = evt
            self.status["terakhir_update"] = time.time()
            snapshot = self._salin_status_tanpa_lock()

        if evt:
            waktu_str = datetime.now().strftime("%H:%M:%S")
            self.riwayat_event.appendleft(f"{waktu_str} {evt}")
            with self._lock_data:
                self._pesan_shell.append(f"[{waktu_str}] [EVENT ARDUINO] {evt}")
            if self.pencatat:
                self.pencatat.tulis(
                    sumber="EVENT_ARDUINO",
                    event_arduino=evt,
                    status_arduino=snapshot,
                )

    def _loop_baca(self):
        while not self._berhenti:
            if not self.terhubung or self._ser is None:
                time.sleep(2.0)
                if not self._berhenti:
                    self.hubungkan()
                continue

            try:
                baris = None
                with self._lock_serial:
                    if self._ser and self._ser.in_waiting > 0:
                        baris = self._ser.readline().decode("utf-8", errors="ignore").strip()

                if baris:
                    if baris.startswith("{") and baris.endswith("}"):
                        self._proses_baris_json(baris)
                    else:
                        with self._lock_data:
                            self._pesan_shell.append(f"[SERIAL MSG] {baris}")
                else:
                    time.sleep(0.02)

            except serial.SerialException as e:
                with self._lock_data:
                    self._pesan_shell.append(f"[SERIAL] ✗ Koneksi terputus: {e}")
                with self._lock_serial:
                    try:
                        if self._ser:
                            self._ser.close()
                    except Exception:
                        pass
                    self._ser = None
                    self.terhubung = False
                time.sleep(1.5)
            except Exception as e:
                print(f"[SERIAL] ✗ Error baca: {e}")
                time.sleep(0.1)

    def _salin_status_tanpa_lock(self):
        return {
            "aman": self.status["aman"],
            "relay": self.status["relay"],
            "u": list(self.status["u"]),
            "ir": list(self.status["ir"]),
            "led": list(self.status["led"]),
            "st": list(self.status["st"]),
            "aktif": self.status["aktif"],
            "antrian": list(self.status["antrian"]),
            "evt": self.status["evt"],
            "terakhir_update": self.status["terakhir_update"],
        }

    def ambil_status(self):
        with self._lock_data:
            return self._salin_status_tanpa_lock()

    def ambil_event_terakhir(self):
        return list(self.riwayat_event)

    def kirim_perintah(self, perintah):
        """Mengirim satu baris perintah ke Arduino Mega."""
        pesan = f"{perintah.strip()}\n"
        with self._lock_serial:
            if not self.terhubung or self._ser is None:
                return False
            try:
                self._ser.write(pesan.encode("utf-8"))
                self._ser.flush()
                return True
            except serial.SerialException as e:
                print(f"[SERIAL] ✗ Gagal kirim '{perintah}': {e}")
                self.terhubung = False
                return False

    def kirim_kode_deteksi(self, kode, label="", kategori="", confidence=0.0, sumber="DETEKSI_RPI"):
        """Mengirim kode (1=Organik, 2=Anorganik, 3=Kertas) ke antrian FIFO Arduino."""
        st = self.ambil_status()
        if not self.terhubung:
            return False, "Arduino offline"
        if st["aman"] != 1 or st["relay"] != 1:
            return False, "Sistem tidak aman (US terhalang / konveyor mati)"

        perintah = str(kode)
        ok = self.kirim_perintah(perintah)
        if ok:
            print(f"[KIRIM] -> Kode {kode} [{kategori}] ({label} {confidence:.0%})")
            if self.pencatat:
                self.pencatat.tulis(
                    sumber=sumber,
                    kode=kode,
                    kategori=kategori,
                    label=label,
                    confidence=confidence,
                    status_arduino=st,
                )
            return True, f"Kode {kode} ({kategori})"
        return False, "Gagal tulis serial"


# ============================================================
# KAMERA & MODEL YOLOv5
# ============================================================
def cari_kamera_prioritas_usb():
    """Memprioritaskan USB Webcam eksternal, fallback ke kamera internal."""
    print("[KAMERA] Memindai webcam (prioritas USB Webcam)...")
    devs = sorted(glob.glob("/sys/class/video4linux/video*"))
    kandidat_usb = []
    kandidat_internal = []

    for dev in devs:
        try:
            num = int(os.path.basename(dev).replace("video", ""))
            nama_file = os.path.join(dev, "name")
            nama_cam = f"Video {num}"
            if os.path.exists(nama_file):
                with open(nama_file, "r", encoding="utf-8", errors="ignore") as f:
                    nama_cam = f.read().strip()

            is_internal = any(k in nama_cam.lower() for k in ("integrated", "internal", "built-in"))
            if is_internal:
                kandidat_internal.append((num, nama_cam))
            else:
                kandidat_usb.append((num, nama_cam))
        except Exception:
            pass

    urutan = kandidat_usb + kandidat_internal
    if not urutan:
        urutan = [(i, f"Kamera ID {i}") for i in (0, 1, 2, 3, 4)]

    for idx, nama_cam in urutan:
        cap = cv2.VideoCapture(idx)
        if cap.isOpened():
            ret, frame = cap.read()
            if ret and frame is not None and frame.size > 0:
                tipe = "USB Webcam" if (idx, nama_cam) in kandidat_usb else "Internal"
                print(f"[KAMERA] ✓ Terhubung ke: {nama_cam} ({tipe}, ID={idx})")
                return cap, idx, nama_cam, tipe
            cap.release()

    return None, -1, "Tidak Ditemukan", ""


def muat_model_yolov5():
    """Memuat model YOLOv5 Nano lokal dari folder yolov5/ dan best.pt."""
    print("[YOLO] Memuat model YOLOv5 Nano...")
    if not os.path.isdir(YOLOV5_DIR):
        print(f"[YOLO] ✗ Folder YOLOv5 tidak ditemukan: {YOLOV5_DIR}")
        sys.exit(1)
    if not os.path.isfile(MODEL_PATH):
        print(f"[YOLO] ✗ File model tidak ditemukan: {MODEL_PATH}")
        sys.exit(1)

    import torch
    sys.path.insert(0, YOLOV5_DIR)
    model = torch.hub.load(
        YOLOV5_DIR,
        "custom",
        path=MODEL_PATH,
        source="local",
        force_reload=False,
    )
    model.conf = CONFIDENCE_MIN
    model.iou = 0.45
    model.max_det = 10
    model.cpu()
    print(f"[YOLO] ✓ Model siap! Label: {list(model.names.values())}")
    return model


# ============================================================
# PROSES DETEKSI & VISUALISASI OPENCV
# ============================================================
def proses_hasil_deteksi(frame, hasil_deteksi, gambar=True):
    """Mengekstrak objek terdeteksi, menghitung kategori, dan menggambar bbox."""
    daftar_objek = []
    jumlah_kategori = {"ORGANIK": 0, "ANORGANIK": 0, "KERTAS": 0}
    deteksi = hasil_deteksi.pandas().xyxy[0]

    for _, baris in deteksi.iterrows():
        x1, y1 = int(baris["xmin"]), int(baris["ymin"])
        x2, y2 = int(baris["xmax"]), int(baris["ymax"])
        conf = float(baris["confidence"])
        nama_label = str(baris["name"])
        kategori, warna = klasifikasi_sampah(nama_label)

        if kategori in jumlah_kategori:
            jumlah_kategori[kategori] += 1

        daftar_objek.append({
            "label": nama_label,
            "kategori": kategori,
            "confidence": conf,
            "bbox": (x1, y1, x2, y2),
        })

        if gambar:
            kode_txt = f"K{KATEGORI_KE_KODE[kategori]}" if kategori in KATEGORI_KE_KODE else "-"
            cv2.rectangle(frame, (x1, y1), (x2, y2), warna, 2)
            teks = f"{nama_label} {conf:.0%} [{kode_txt}:{kategori}]"
            (tw, th), _ = cv2.getTextSize(teks, cv2.FONT_HERSHEY_SIMPLEX, 0.46, 2)
            cv2.rectangle(frame, (x1, max(0, y1 - th - 8)), (x1 + tw + 6, y1), warna, -1)
            cv2.putText(frame, teks, (x1 + 3, max(th + 4, y1 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.46, WARNA_PUTIH, 1)

    return daftar_objek, jumlah_kategori


def pilih_objek_terbaik(daftar_objek):
    """Memilih objek valid dengan confidence tertinggi yang memiliki kode tujuan."""
    kandidat = [o for o in daftar_objek if o["kategori"] in KATEGORI_KE_KODE]
    if not kandidat:
        return None
    return max(kandidat, key=lambda o: o["confidence"])


def gambar_hud(frame, status_ard, terhubung, fps, jumlah_kat, pesan_terakhir, event_list):
    """Menampilkan status sensor ultrasonik, LED, konveyor, antrian FIFO, dan servo."""
    tinggi, lebar = frame.shape[:2]

    # --- Panel atas ---
    overlay = frame.copy()
    cv2.rectangle(overlay, (0, 0), (lebar, 152), WARNA_HITAM, -1)
    cv2.addWeighted(overlay, 0.68, frame, 0.32, 0, frame)

    status_conn = "ARDUINO: OK" if terhubung else "ARDUINO: OFFLINE"
    warna_conn = WARNA_HIJAU if terhubung else WARNA_MERAH
    cv2.putText(frame, status_conn, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, warna_conn, 2)

    aman = status_ard["aman"] == 1
    relay_on = status_ard["relay"] == 1
    teks_aman = (
        "AMAN | KONVEYOR: JALAN (RELAY ON)"
        if (aman and relay_on)
        else "TERHALANG! | KONVEYOR: BERHENTI (RELAY OFF)"
    )
    warna_aman = WARNA_HIJAU if (aman and relay_on) else WARNA_MERAH
    cv2.putText(frame, teks_aman, (165, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.48, warna_aman, 2)

    # Baris Sensor Ultrasonik + Status LED (LED menyala sesuai US yang mendeteksi)
    us_vals = status_ard["u"]
    for idx in range(3):
        jarak = us_vals[idx]
        if jarak < 0:
            txt_u = f"US{idx+1}:>50cm(LED:OFF)"
            col_u = WARNA_HIJAU
        elif jarak <= JARAK_PENGAMAN_CM:
            txt_u = f"US{idx+1}:{jarak:.1f}cm(LED{idx+1}:ON!)"
            col_u = WARNA_MERAH
        else:
            txt_u = f"US{idx+1}:{jarak:.1f}cm(LED:OFF)"
            col_u = WARNA_PUTIH
        cv2.putText(frame, txt_u, (10 + idx * 210, 44),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.43, col_u, 1)

    # Baris Status Antrian FIFO
    kode_aktif = status_ard.get("aktif", 0)
    antrian = status_ard.get("antrian", [])
    if kode_aktif in NAMA_KODE:
        teks_aktif = f"AKTIF: {kode_aktif} ({NAMA_KODE[kode_aktif]})"
        col_aktif = WARNA_KUNING
    else:
        teks_aktif = "AKTIF: IDLE"
        col_aktif = WARNA_PUTIH
    teks_antri = "ANTRIAN FIFO: " + (
        " -> ".join(f"{k}({NAMA_KODE.get(k, '?')[:3]})" for k in antrian) if antrian else "Kosong"
    )
    cv2.putText(frame, f"{teks_aktif} | {teks_antri}", (10, 68),
                cv2.FONT_HERSHEY_SIMPLEX, 0.46, col_aktif, 1)

    # Baris 3 Kanal (1=Organik, 2=Anorganik, 3=Kertas)
    for idx in range(3):
        y = 92 + idx * 20
        kode = idx + 1
        kat_nama = NAMA_KODE[kode]
        st_servo = status_ard["st"][idx]
        ir_aktif = status_ard["ir"][idx] == 1

        col_st = WARNA_PUTIH
        if st_servo == "MENUNGGU_IR":
            col_st = WARNA_KUNING
        elif st_servo in ("MAJU", "TUNGGU", "KEMBALI"):
            col_st = WARNA_HIJAU
        elif st_servo == "TERTUNDA":
            col_st = WARNA_MERAH

        teks_kanal = f"Kode {kode} ({kat_nama:<9}): Servo={st_servo:<11} | IR{kode}={'ADA' if ir_aktif else '---'}"
        cv2.putText(frame, teks_kanal, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.44, col_st, 1)

    if event_list:
        cv2.putText(frame, f"Evt: {event_list[0]}", (430, 92),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, WARNA_ORANYE, 1)

    # --- Panel bawah ---
    overlay_b = frame.copy()
    cv2.rectangle(overlay_b, (0, tinggi - 68), (lebar, tinggi), WARNA_HITAM, -1)
    cv2.addWeighted(overlay_b, 0.68, frame, 0.32, 0, frame)

    cv2.putText(frame, f"1:Org({jumlah_kat['ORGANIK']})", (10, tinggi - 46),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, WARNA_ORGANIK, 2)
    cv2.putText(frame, f"2:Anorg({jumlah_kat['ANORGANIK']})", (135, tinggi - 46),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, WARNA_ANORGANIK, 2)
    cv2.putText(frame, f"3:Kertas({jumlah_kat['KERTAS']})", (280, tinggi - 46),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, WARNA_KERTAS, 2)
    cv2.putText(frame, f"FPS:{fps:.1f}", (lebar - 95, tinggi - 46),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, WARNA_KUNING, 2)

    cv2.putText(frame, f"Status: {pesan_terakhir}", (10, tinggi - 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.44, WARNA_PUTIH, 1)
    cv2.putText(frame, "q=Keluar  s=Shot  1/2/3=AntriFIFO  4/5/6=TesServoLangsung  r=Reset",
                (10, tinggi - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.37, WARNA_KUNING, 1)


def cetak_serial_monitor_thonny(arduino, status_ard, objek_utama, state_monitor):
    """Mencetak pembacaan sensor & status aktuator dari main thread agar pasti tampil di Shell Thonny."""
    if not TAMPILKAN_SERIAL_MONITOR:
        return

    for pesan in arduino.ambil_pesan_shell():
        print(pesan, flush=True)

    sekarang = time.time()
    if not arduino.terhubung:
        if sekarang - state_monitor["waktu"] >= 3.0:
            state_monitor["waktu"] = sekarang
            print("[MONITOR] Arduino OFFLINE (cek kabel USB / port / pastikan Serial Monitor Arduino IDE ditutup)", flush=True)
        return

    if status_ard["terakhir_update"] == 0.0:
        if sekarang - state_monitor["waktu"] >= 2.0:
            state_monitor["waktu"] = sekarang
            print(f"[MONITOR] Terhubung ke {arduino.port_aktif}, menunggu data JSON dari Arduino...", flush=True)
        return

    kunci = (
        status_ard["aman"],
        status_ard["relay"],
        tuple(status_ard["ir"]),
        tuple(status_ard["led"]),
        tuple(status_ard["st"]),
        status_ard["aktif"],
        tuple(status_ard["antrian"]),
    )
    berubah = (kunci != state_monitor["kunci"])
    lewat_interval = (sekarang - state_monitor["waktu"]) >= INTERVAL_SERIAL_MONITOR_DETIK
    if not (berubah or lewat_interval):
        return

    state_monitor["kunci"] = kunci
    state_monitor["waktu"] = sekarang

    waktu_str = datetime.now().strftime("%H:%M:%S")
    us_txt = " ".join(
        f"US{i+1}=" + (">50cm" if x < 0 else (f"{x:.1f}cm!" if x <= JARAK_PENGAMAN_CM else f"{x:.1f}cm"))
        for i, x in enumerate(status_ard["u"])
    )
    aman_txt = "YA" if status_ard["aman"] == 1 else "TIDAK(HALANGAN)"
    relay_txt = "NYALA" if status_ard["relay"] == 1 else "MATI"
    aktif = status_ard["aktif"]
    aktif_txt = f"{aktif}({NAMA_KODE[aktif]})" if aktif in NAMA_KODE else "0(IDLE)"
    kam_txt = (
        f"{objek_utama['label']}({objek_utama['confidence']:.0%}, Kode {KATEGORI_KE_KODE[objek_utama['kategori']]})"
        if objek_utama is not None
        else "-"
    )

    print(
        f"[{waktu_str}] AMAN={aman_txt} | RELAY={relay_txt} | {us_txt} | LED={status_ard['led']} | IR={status_ard['ir']}\n"
        f"           Aktif={aktif_txt} | Antrian={status_ard['antrian']} | Servo={status_ard['st']} | Kamera={kam_txt}",
        flush=True,
    )


# ============================================================
# PROGRAM UTAMA
# ============================================================
def parse_args():
    parser = argparse.ArgumentParser(
        description="Deteksi YOLOv5 + Antrian FIFO Arduino Mega (1=Organik, 2=Anorganik, 3=Kertas)"
    )
    parser.add_argument("--port", default=PORT_SERIAL, help="Port serial Arduino (misal /dev/ttyACM0)")
    parser.add_argument("--headless", action="store_true", help="Jalankan tanpa jendela OpenCV (SSH/CLI)")
    return parser.parse_args()


def main():
    args = parse_args()
    headless = args.headless or (sys.platform.startswith("linux") and not os.environ.get("DISPLAY"))

    print("=" * 66)
    print("  SISTEM DETEKSI SAMPAH + ANTRIAN FIFO ARDUINO MEGA <-> RPi 4")
    print("  Kode 1: ORGANIK | Kode 2: ANORGANIK | Kode 3: KERTAS")
    print(f"  Headless: {headless}")
    print("=" * 66)

    pencatat = PencatatLog(FILE_LOG_CSV)
    arduino = ArduinoKomunikasi(port=args.port, baudrate=BAUD_RATE, pencatat=pencatat)
    arduino.hubungkan()
    arduino.mulai_thread()

    model = muat_model_yolov5()

    kamera, _, _, _ = cari_kamera_prioritas_usb()
    if kamera is None:
        print("[KAMERA] ✗ Tidak ada kamera yang bisa dibuka!")
        arduino.hentikan()
        sys.exit(1)

    kamera.set(cv2.CAP_PROP_FRAME_WIDTH, LEBAR_FRAME)
    kamera.set(cv2.CAP_PROP_FRAME_HEIGHT, TINGGI_FRAME)
    kamera.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    waktu_fps = time.time()
    hitung_frame = 0
    fps = 0.0

    kandidat_kategori = None
    jumlah_beruntun = 0
    frame_kosong = 0
    sudah_kirim_item = False
    waktu_kirim_terakhir = 0.0
    pesan_terakhir = "Memeriksa sensor ultrasonik..."
    state_monitor = {"waktu": 0.0, "kunci": None}

    print("[SISTEM] ✓ Siap berjalan! Tekan Ctrl+C atau 'q' untuk berhenti.", flush=True)

    try:
        while True:
            ret, frame = kamera.read()
            if not ret or frame is None:
                time.sleep(0.05)
                continue

            hitung_frame += 1
            sekarang = time.time()
            if sekarang - waktu_fps >= 1.0:
                fps = hitung_frame / (sekarang - waktu_fps)
                hitung_frame = 0
                waktu_fps = sekarang

            status_ard = arduino.ambil_status()
            sistem_aman = (status_ard["aman"] == 1 and status_ard["relay"] == 1)

            frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            hasil = model(frame_rgb, size=UKURAN_INFERENSI)
            daftar_objek, jumlah_kat = proses_hasil_deteksi(frame, hasil, gambar=not headless)
            objek_utama = pilih_objek_terbaik(daftar_objek)

            cetak_serial_monitor_thonny(arduino, status_ard, objek_utama, state_monitor)

            if not sistem_aman:
                # Jika ada halangan di HC-SR04, hentikan pengiriman deteksi dan reset tracker
                kandidat_kategori = None
                jumlah_beruntun = 0
                frame_kosong = 0
                sudah_kirim_item = False
                pesan_terakhir = (
                    "Konveyor BERHENTI (sensor ultrasonik mendeteksi halangan)"
                    if arduino.terhubung
                    else "Menunggu koneksi Arduino..."
                )
            else:
                if objek_utama is not None:
                    frame_kosong = 0
                    kat = objek_utama["kategori"]
                    if kat != kandidat_kategori:
                        kandidat_kategori = kat
                        jumlah_beruntun = 1
                        sudah_kirim_item = False
                    else:
                        jumlah_beruntun += 1

                    boleh_kirim_ulang = (
                        not sudah_kirim_item
                        or (sekarang - waktu_kirim_terakhir >= COOLDOWN_ITEM_SAMA_DETIK)
                    )
                    if jumlah_beruntun >= FRAME_KONFIRMASI and boleh_kirim_ulang:
                        kode_tujuan = KATEGORI_KE_KODE[kat]
                        berhasil, info = arduino.kirim_kode_deteksi(
                            kode=kode_tujuan,
                            label=objek_utama["label"],
                            kategori=kat,
                            confidence=objek_utama["confidence"],
                            sumber="DETEKSI_RPI",
                        )
                        if berhasil:
                            sudah_kirim_item = True
                            waktu_kirim_terakhir = sekarang
                            pesan_terakhir = f"Masuk antrian: {info}"
                        else:
                            pesan_terakhir = f"Gagal kirim: {info}"
                else:
                    frame_kosong += 1
                    if frame_kosong >= FRAME_KOSONG_RESET:
                        kandidat_kategori = None
                        jumlah_beruntun = 0
                        sudah_kirim_item = False

            if not headless:
                gambar_hud(
                    frame,
                    status_ard,
                    arduino.terhubung,
                    fps,
                    jumlah_kat,
                    pesan_terakhir,
                    arduino.ambil_event_terakhir(),
                )
                cv2.imshow("Deteksi Sampah FIFO & Kontrol Arduino Mega", frame)
                tombol = cv2.waitKey(1) & 0xFF

                if tombol in (ord("q"), ord("Q")):
                    break
                elif tombol in (ord("s"), ord("S")):
                    nama = f"screenshot_{int(time.time())}.jpg"
                    cv2.imwrite(os.path.join(DIR_SEKARANG, nama), frame)
                    pesan_terakhir = f"Screenshot: {nama}"
                    print(f"[SISTEM] {pesan_terakhir}")
                elif tombol in (ord("1"), ord("2"), ord("3")):
                    k = int(chr(tombol))
                    ok, info = arduino.kirim_kode_deteksi(
                        kode=k,
                        label="TES_MANUAL",
                        kategori=NAMA_KODE[k],
                        confidence=1.0,
                        sumber="MANUAL_RPI",
                    )
                    pesan_terakhir = f"Tes antri: {info}"
                elif tombol in (ord("4"), ord("5"), ord("6")):
                    k = int(chr(tombol)) - 3
                    ok = arduino.kirim_perintah(f"TES:{k}")
                    pesan_terakhir = f"Tes servo langsung: TES:{k}" if ok else "Gagal kirim TES (offline)"
                    print(f"[MANUAL] Kirim TES:{k} (gerak langsung servo {k} tanpa tunggu IR)", flush=True)
                elif tombol in (ord("r"), ord("R"), ord("b"), ord("B")):
                    arduino.kirim_perintah("RESET")
                    pesan_terakhir = "Kirim RESET antrian FIFO"

    except KeyboardInterrupt:
        print("\n[SISTEM] Dihentikan oleh pengguna (Ctrl+C).")
    finally:
        print("[CLEANUP] Menutup kamera dan koneksi serial...")
        arduino.kirim_perintah("RESET")
        arduino.hentikan()
        kamera.release()
        if not headless:
            cv2.destroyAllWindows()
        print(f"[CLEANUP] Log tersimpan di: {FILE_LOG_CSV}")
        print("[CLEANUP] Selesai.")


if __name__ == "__main__":
    main()
