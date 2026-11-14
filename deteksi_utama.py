#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
============================================================
SISTEM DETEKSI LOKAL + KLASIFIKASI SAMPAH
Arduino Mega + Raspberry Pi 4 + YOLOv5 Nano
============================================================
Deskripsi:
  - Menjalankan YOLOv5 Nano untuk deteksi objek real-time
  - Klasifikasi sampah lewat PEMROGRAMAN (bukan dari model):
      🔴 ANORGANIK : Botol Plastik, Gelas Plastik,
                     Kaleng Minuman, Kemasan Karton
      🟢 ORGANIK   : Kulit Jeruk, Kulit Pisang,
                     Sisa Apel, Sisa Tempe
      🔵 KERTAS    : Kertas Buram, Kertas Coklat,
                     Kertas Putih
  - Membaca data sensor dari Arduino Mega via Serial
  - Mengontrol servo berdasarkan hasil deteksi + klasifikasi
  - Menampilkan hasil di layar dengan OpenCV

Dijalankan melalui Thonny IDE di Raspberry Pi 4 (4GB RAM)
============================================================
"""

import cv2
import json
import time
import threading
import numpy as np
import serial
import sys
import os

# ============================================================
# PATCH PATHLIB (kompatibilitas model dari Python 3.13)
# Harus dijalankan SEBELUM import torch/yolov5
# ============================================================
import pathlib
if not hasattr(pathlib, '_local'):
    import types
    _mod = types.ModuleType('pathlib._local')
    for attr in ('Path', 'PosixPath', 'WindowsPath',
                 'PurePath', 'PurePosixPath', 'PureWindowsPath'):
        if hasattr(pathlib, attr):
            setattr(_mod, attr, getattr(pathlib, attr))
    sys.modules['pathlib._local'] = _mod
    pathlib._local = _mod

# ============================================================
# KONFIGURASI UTAMA
# ============================================================

# --- Konfigurasi Serial Arduino ---
PORT_SERIAL = "/dev/ttyUSB0"     # Port serial Arduino Mega
BAUD_RATE = 115200               # Baud rate (harus sama dengan Arduino)

# ============================================================
# FUNGSI: Deteksi Webcam (Prioritas USB Webcam Eksternal)
# ============================================================
def cari_kamera_prioritas_usb():
    """
    Mencari dan memprioritaskan USB Webcam eksternal (Logitech dll).
    Jika tidak ada USB webcam eksternal, baru menggunakan internal.
    """
    import glob
    print("[KAMERA] Memindai webcam... (Memprioritaskan USB Webcam)")
    devs = sorted(glob.glob('/sys/class/video4linux/video*'))
    kandidat_usb = []
    kandidat_internal = []
    
    for dev in devs:
        try:
            num = int(os.path.basename(dev).replace('video', ''))
            nama_file = os.path.join(dev, 'name')
            if os.path.exists(nama_file):
                with open(nama_file, 'r') as f:
                    nama_cam = f.read().strip()
            else:
                nama_cam = f"Video {num}"
                
            is_internal = any(k in nama_cam.lower() for k in ['integrated', 'internal', 'built-in'])
            if not is_internal:
                kandidat_usb.append((num, nama_cam))
            else:
                kandidat_internal.append((num, nama_cam))
        except Exception:
            pass

    urutan = kandidat_usb + kandidat_internal
    if not urutan:
        urutan = [(i, f"Kamera ID {i}") for i in [2, 1, 0, 3, 4]]

    for idx, nama_cam in urutan:
        cap = cv2.VideoCapture(idx)
        if cap.isOpened():
            ret, frame = cap.read()
            if ret and frame is not None and frame.size > 0:
                tipe = "USB Webcam Eksternal" if (idx, nama_cam) in kandidat_usb else "Kamera Internal"
                print(f"[KAMERA] ✓ Berhasil terhubung ke: {nama_cam} ({tipe}) pada ID: {idx}!")
                return cap, idx, nama_cam, tipe
            cap.release()

    return None, -1, "Tidak Ditemukan", ""



# --- Konfigurasi YOLOv5 ---
DIR_SEKARANG = os.path.dirname(os.path.abspath(__file__))
YOLOV5_DIR = os.path.join(DIR_SEKARANG, "yolov5")
MODEL_PATH = os.path.join(DIR_SEKARANG, "best.pt")

# --- Konfigurasi Deteksi ---
CONFIDENCE_MIN = 0.45            # Confidence minimum untuk deteksi
UKURAN_INFERENSI = 320           # Ukuran input YOLOv5 (320=cepat untuk RPi4)
JARAK_WARNING_CM = 30.0          # Jarak warning sensor ultrasonik (cm)
INTERVAL_SENSOR_MS = 50          # Interval baca sensor (milidetik)

# ============================================================
# KLASIFIKASI SAMPAH (dari pemrograman, bukan dari model)
# ============================================================
# Model YOLOv5 mendeteksi 11 label objek.
# Kode di bawah mengelompokkan label-label tersebut ke
# 3 kategori secara programatis.

KATEGORI_ANORGANIK = [
    "Botol Plastik",
    "Gelas Plastik",
    "Kaleng Minuman",
    "Kemasan Karton",
]

KATEGORI_ORGANIK = [
    "Kulit Jeruk",
    "Kulit Pisang",
    "Sisa Apel",
    "Sisa Tempe",
]

KATEGORI_KERTAS = [
    "Kertas Buram",
    "Kertas Coklat",
    "Kertas Putih",
]

# --- Warna per kategori (BGR) ---
WARNA_ANORGANIK = (0, 0, 255)     # Merah
WARNA_ORGANIK   = (0, 200, 0)     # Hijau
WARNA_KERTAS    = (255, 180, 0)   # Biru muda
WARNA_DEFAULT   = (200, 200, 200) # Abu-abu (tidak dikenali)

# --- Warna umum (BGR) ---
WARNA_KUNING = (0, 255, 255)
WARNA_PUTIH  = (255, 255, 255)
WARNA_HITAM  = (0, 0, 0)
WARNA_ORANYE = (0, 165, 255)
WARNA_MERAH  = (0, 0, 255)
WARNA_HIJAU  = (0, 255, 0)


def klasifikasi_sampah(nama_label):
    """
    Mengklasifikasikan label deteksi ke kategori sampah.
    Dilakukan lewat PEMROGRAMAN (bukan dari model).

    Args:
        nama_label: Nama label dari YOLOv5 (misal "Botol Plastik")

    Returns:
        tuple: (nama_kategori, warna_bgr)
    """
    if nama_label in KATEGORI_ANORGANIK:
        return "ANORGANIK", WARNA_ANORGANIK
    elif nama_label in KATEGORI_ORGANIK:
        return "ORGANIK", WARNA_ORGANIK
    elif nama_label in KATEGORI_KERTAS:
        return "KERTAS", WARNA_KERTAS
    else:
        return "LAINNYA", WARNA_DEFAULT


# ============================================================
# VARIABEL GLOBAL
# ============================================================

# Data sensor yang dibaca dari Arduino (thread-safe dengan lock)
data_sensor = {
    "s1_cm": -1.0,   # Jarak sensor ultrasonik 1 (cm)
    "s2_cm": -1.0,   # Jarak sensor ultrasonik 2 (cm)
    "s3_cm": -1.0,   # Jarak sensor ultrasonik 3 (cm)
    "e1": 0,          # Status sensor IR 1 (1=ada objek)
    "e2": 0,          # Status sensor IR 2
    "e3": 0           # Status sensor IR 3
}
lock_sensor = threading.Lock()

# Status koneksi serial
serial_terhubung = False
lock_serial = threading.Lock()

# Flag untuk menghentikan program
berhenti = False

# Objek serial global
arduino_serial = None


# ============================================================
# FUNGSI: Inisialisasi koneksi serial ke Arduino
# ============================================================
def inisialisasi_serial():
    """
    Membuka koneksi serial ke Arduino Mega.
    Mencoba beberapa port umum jika port default gagal.
    """
    global arduino_serial, serial_terhubung

    daftar_port = [PORT_SERIAL, "/dev/ttyACM0", "/dev/ttyUSB1", "/dev/ttyACM1"]

    for port in daftar_port:
        try:
            print(f"[SERIAL] Mencoba koneksi ke {port}...")
            arduino_serial = serial.Serial(
                port=port,
                baudrate=BAUD_RATE,
                timeout=1,
                write_timeout=1
            )
            time.sleep(2)  # Tunggu Arduino reset setelah koneksi serial

            # Bersihkan buffer awal
            arduino_serial.reset_input_buffer()
            arduino_serial.reset_output_buffer()

            serial_terhubung = True
            print(f"[SERIAL] ✓ Terhubung ke Arduino di {port}")
            return True

        except serial.SerialException as e:
            print(f"[SERIAL] ✗ Gagal di {port}: {e}")
            continue

    print("[SERIAL] ✗ GAGAL terhubung ke Arduino di semua port!")
    print("[SERIAL]   Pastikan kabel USB terpasang dan port benar.")
    print("[SERIAL]   Sistem akan berjalan TANPA sensor (hanya kamera).")
    return False


# ============================================================
# FUNGSI: Kirim perintah servo ke Arduino
# ============================================================
def kirim_perintah_servo(nomor_servo, sudut):
    """
    Mengirim perintah ke Arduino untuk menggerakkan servo.
    Format: "SV1:90\n"
    """
    global arduino_serial

    with lock_serial:
        if arduino_serial and serial_terhubung:
            try:
                perintah = f"SV{nomor_servo}:{sudut}\n"
                arduino_serial.write(perintah.encode('utf-8'))
                print(f"[SERVO] Kirim: SV{nomor_servo} → {sudut}°")
            except serial.SerialException as e:
                print(f"[SERVO] ✗ Gagal kirim perintah: {e}")


# ============================================================
# THREAD: Pembaca data sensor dari Arduino
# ============================================================
def thread_baca_sensor():
    """
    Thread untuk membaca data sensor dari Arduino secara kontinu.
    Data diterima dalam format JSON per baris.
    """
    global data_sensor, serial_terhubung, berhenti

    print("[SENSOR] Thread pembaca sensor dimulai...")

    while not berhenti:
        if not serial_terhubung or arduino_serial is None:
            time.sleep(1)
            continue

        try:
            # Baca satu baris dari serial
            with lock_serial:
                if arduino_serial.in_waiting > 0:
                    baris = arduino_serial.readline().decode('utf-8', errors='ignore').strip()
                else:
                    baris = None

            if baris and baris.startswith('{') and baris.endswith('}'):
                try:
                    parsed = json.loads(baris)
                    with lock_sensor:
                        if "s1_cm" in parsed:
                            data_sensor["s1_cm"] = parsed.get("s1_cm", -1.0)
                            data_sensor["s2_cm"] = parsed.get("s2_cm", -1.0)
                            data_sensor["s3_cm"] = parsed.get("s3_cm", -1.0)
                            data_sensor["e1"] = parsed.get("e1", 0)
                            data_sensor["e2"] = parsed.get("e2", 0)
                            data_sensor["e3"] = parsed.get("e3", 0)
                except json.JSONDecodeError:
                    pass

            time.sleep(INTERVAL_SENSOR_MS / 1000.0)

        except serial.SerialException as e:
            print(f"[SENSOR] ✗ Koneksi serial terputus: {e}")
            serial_terhubung = False
            time.sleep(2)

        except Exception as e:
            print(f"[SENSOR] ✗ Error: {e}")
            time.sleep(0.1)

    print("[SENSOR] Thread pembaca sensor berhenti.")


# ============================================================
# FUNGSI: Muat model YOLOv5
# ============================================================
def muat_model_yolov5():
    """
    Memuat model YOLOv5 Nano secara lokal menggunakan torch.hub.load.
    """
    print("[YOLO] Memuat model YOLOv5 Nano...")
    print(f"[YOLO] Direktori YOLOv5 : {YOLOV5_DIR}")
    print(f"[YOLO] File model       : {MODEL_PATH}")

    try:
        import torch

        if not os.path.isdir(YOLOV5_DIR):
            print(f"[YOLO] ✗ Folder YOLOv5 tidak ditemukan: {YOLOV5_DIR}")
            print(f"[YOLO]   Jalankan: git clone https://github.com/ultralytics/yolov5.git")
            sys.exit(1)

        if not os.path.isfile(MODEL_PATH):
            print(f"[YOLO] ✗ File model tidak ditemukan: {MODEL_PATH}")
            sys.exit(1)

        sys.path.insert(0, YOLOV5_DIR)

        model = torch.hub.load(
            YOLOV5_DIR,
            'custom',
            path=MODEL_PATH,
            source='local',
            force_reload=False
        )

        model.conf = CONFIDENCE_MIN
        model.iou = 0.45
        model.max_det = 10      # Batasi untuk hemat memori RPi4
        model.cpu()

        print("[YOLO] ✓ Model berhasil dimuat!")
        print(f"[YOLO]   Label model: {list(model.names.values())}")
        print()
        print("  Klasifikasi dari pemrograman:")
        print(f"    🔴 ANORGANIK : {', '.join(KATEGORI_ANORGANIK)}")
        print(f"    🟢 ORGANIK   : {', '.join(KATEGORI_ORGANIK)}")
        print(f"    🔵 KERTAS    : {', '.join(KATEGORI_KERTAS)}")
        return model

    except ImportError:
        print("[YOLO] ✗ PyTorch belum diinstal!")
        print("[YOLO]   Lihat PANDUAN_INSTALASI.md untuk cara install")
        sys.exit(1)

    except Exception as e:
        print(f"[YOLO] ✗ Gagal memuat model: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)


# ============================================================
# FUNGSI: Gambar bounding box + klasifikasi pada frame
# ============================================================
def gambar_deteksi(frame, hasil_deteksi):
    """
    Menggambar bounding box, label, confidence, dan KATEGORI
    pada frame. Warna bounding box sesuai kategori sampah.

    Returns:
        daftar_objek: List objek yang terdeteksi beserta kategorinya
        jumlah_kategori: Dict jumlah per kategori
    """
    daftar_objek = []
    jumlah_kategori = {"ANORGANIK": 0, "ORGANIK": 0, "KERTAS": 0}

    deteksi = hasil_deteksi.pandas().xyxy[0]

    for _, baris in deteksi.iterrows():
        x1 = int(baris['xmin'])
        y1 = int(baris['ymin'])
        x2 = int(baris['xmax'])
        y2 = int(baris['ymax'])
        confidence = float(baris['confidence'])
        nama_label = str(baris['name'])

        # --- Klasifikasi lewat pemrograman ---
        kategori, warna = klasifikasi_sampah(nama_label)

        if kategori in jumlah_kategori:
            jumlah_kategori[kategori] += 1

        daftar_objek.append({
            "label": nama_label,
            "kategori": kategori,
            "confidence": confidence,
            "bbox": (x1, y1, x2, y2)
        })

        # Gambar kotak bounding box (warna sesuai kategori)
        cv2.rectangle(frame, (x1, y1), (x2, y2), warna, 2)

        # Label: "Botol Plastik 87% [ANORGANIK]"
        label = f"{nama_label} {confidence:.0%} [{kategori}]"
        (tw, th), _ = cv2.getTextSize(label,
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, 2)
        cv2.rectangle(frame, (x1, y1 - th - 8),
                      (x1 + tw + 4, y1), warna, -1)
        cv2.putText(frame, label, (x1 + 2, y1 - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, WARNA_PUTIH, 2)

    return daftar_objek, jumlah_kategori


# ============================================================
# FUNGSI: Gambar overlay data sensor pada frame
# ============================================================
def gambar_overlay_sensor(frame, sensor):
    """
    Menampilkan data sensor sebagai overlay di frame kamera.
    """
    tinggi, lebar = frame.shape[:2]

    # Background semi-transparan
    overlay = frame.copy()
    cv2.rectangle(overlay, (0, 0), (lebar, 120), WARNA_HITAM, -1)
    cv2.addWeighted(overlay, 0.6, frame, 0.4, 0, frame)

    # Judul panel
    cv2.putText(frame, "DATA SENSOR ARDUINO",
                (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                WARNA_KUNING, 2)

    # Sensor Ultrasonik HC-SR04
    y_offset = 48
    for i in range(1, 4):
        jarak = sensor.get(f"s{i}_cm", -1.0)

        if jarak < 0:
            teks_jarak = "N/A"
            warna = WARNA_PUTIH
        elif jarak < JARAK_WARNING_CM:
            teks_jarak = f"{jarak:.1f} cm !! DEKAT !!"
            warna = WARNA_MERAH
        else:
            teks_jarak = f"{jarak:.1f} cm"
            warna = WARNA_HIJAU

        cv2.putText(frame, f"HC-SR04 #{i}: {teks_jarak}",
                    (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    warna, 1)
        y_offset += 22

    # Sensor Inframerah E18-D80NK
    for i in range(1, 4):
        status = sensor.get(f"e{i}", 0)
        teks = "TERDETEKSI" if status == 1 else "KOSONG"
        warna = WARNA_ORANYE if status == 1 else WARNA_PUTIH

        cv2.putText(frame, f"E18 #{i}: {teks}",
                    (330, 48 + (i - 1) * 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, warna, 1)


# ============================================================
# FUNGSI: Gambar info FPS, klasifikasi, dan status
# ============================================================
def gambar_info_status(frame, fps, jumlah_kategori, serial_ok):
    """
    Menampilkan FPS, jumlah per kategori, dan status koneksi.
    """
    tinggi, lebar = frame.shape[:2]

    # --- Bar bawah ---
    overlay = frame.copy()
    cv2.rectangle(overlay, (0, tinggi - 55), (lebar, tinggi), WARNA_HITAM, -1)
    cv2.addWeighted(overlay, 0.6, frame, 0.4, 0, frame)

    # Baris 1: Jumlah per kategori (warna masing-masing)
    cv2.putText(frame, f"Anorganik: {jumlah_kategori['ANORGANIK']}",
                (10, tinggi - 35), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                WARNA_ANORGANIK, 2)
    cv2.putText(frame, f"Organik: {jumlah_kategori['ORGANIK']}",
                (200, tinggi - 35), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                WARNA_ORGANIK, 2)
    cv2.putText(frame, f"Kertas: {jumlah_kategori['KERTAS']}",
                (380, tinggi - 35), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                WARNA_KERTAS, 2)

    # Baris 2: FPS + status Arduino
    cv2.putText(frame, f"FPS: {fps:.1f}",
                (10, tinggi - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                WARNA_KUNING, 2)

    status_txt = "Arduino: OK" if serial_ok else "Arduino: OFFLINE"
    warna_status = WARNA_HIJAU if serial_ok else WARNA_MERAH
    cv2.putText(frame, status_txt,
                (150, tinggi - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                warna_status, 2)

    cv2.putText(frame, "q=Keluar  s=Screenshot",
                (380, tinggi - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                WARNA_PUTIH, 1)

    # --- Legenda di pojok kanan atas ---
    lx = lebar - 160
    cv2.rectangle(frame, (lx-5, 4), (lebar-5, 78), WARNA_HITAM, -1)
    cv2.rectangle(frame, (lx, 10), (lx+12, 22), WARNA_ANORGANIK, -1)
    cv2.putText(frame, "Anorganik", (lx+18, 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, WARNA_PUTIH, 1)
    cv2.rectangle(frame, (lx, 30), (lx+12, 42), WARNA_ORGANIK, -1)
    cv2.putText(frame, "Organik", (lx+18, 42),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, WARNA_PUTIH, 1)
    cv2.rectangle(frame, (lx, 50), (lx+12, 62), WARNA_KERTAS, -1)
    cv2.putText(frame, "Kertas", (lx+18, 62),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, WARNA_PUTIH, 1)


# ============================================================
# FUNGSI UTAMA
# ============================================================
def main():
    """
    Fungsi utama program deteksi + klasifikasi.
    Loop kamera + YOLOv5 + sensor + servo + klasifikasi.
    """
    global berhenti

    print("=" * 60)
    print("  SISTEM DETEKSI + KLASIFIKASI SAMPAH")
    print("  Arduino Mega + Raspberry Pi 4 + YOLOv5 Nano")
    print("  Kategori: Anorganik | Organik | Kertas")
    print("=" * 60)
    print()

    # --- 1. Inisialisasi koneksi serial ---
    print("[INIT] Langkah 1: Koneksi serial ke Arduino...")
    serial_ok = inisialisasi_serial()
    print()

    # --- 2. Mulai thread pembaca sensor ---
    print("[INIT] Langkah 2: Memulai thread pembaca sensor...")
    thread_sensor = threading.Thread(target=thread_baca_sensor, daemon=True)
    thread_sensor.start()
    print()

    # --- 3. Muat model YOLOv5 ---
    print("[INIT] Langkah 3: Memuat model YOLOv5...")
    model = muat_model_yolov5()
    print()

    # --- 4. Buka USB Webcam eksternal ---
    print("[INIT] Langkah 4: Membuka USB webcam...")
    kamera, id_terpilih, nama_kamera, tipe_kamera = cari_kamera_prioritas_usb()

    if kamera is None:
        print("[KAMERA] ✗ Gagal membuka kamera pada semua ID!")
        berhenti = True
        sys.exit(1)

    kamera.set(cv2.CAP_PROP_FRAME_WIDTH, LEBAR_FRAME)
    kamera.set(cv2.CAP_PROP_FRAME_HEIGHT, TINGGI_FRAME)
    kamera.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # Buffer kecil = latensi rendah

    lebar_aktual = int(kamera.get(cv2.CAP_PROP_FRAME_WIDTH))
    tinggi_aktual = int(kamera.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"[KAMERA] ✓ Kamera terbuka ({lebar_aktual}x{tinggi_aktual})")
    print()

    # --- 5. Loop utama ---
    print("[INIT] ✓ Sistem siap! Tekan 'q' untuk keluar.")
    print("=" * 60)

    waktu_sebelum = time.time()
    fps = 0.0
    hitungan_frame = 0
    servo_terakhir = {1: -1, 2: -1, 3: -1}

    try:
        while not berhenti:
            ret, frame = kamera.read()
            if not ret:
                time.sleep(0.1)
                continue

            # --- Hitung FPS ---
            hitungan_frame += 1
            waktu_sekarang = time.time()
            selisih = waktu_sekarang - waktu_sebelum
            if selisih >= 1.0:
                fps = hitungan_frame / selisih
                hitungan_frame = 0
                waktu_sebelum = waktu_sekarang

            # --- Inferensi YOLOv5 ---
            frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            hasil = model(frame_rgb, size=UKURAN_INFERENSI)

            # --- Gambar bounding box + klasifikasi ---
            daftar_objek, jumlah_kategori = gambar_deteksi(frame, hasil)

            # --- Baca data sensor terkini ---
            with lock_sensor:
                sensor_saat_ini = data_sensor.copy()

            # --- Gambar overlay sensor ---
            gambar_overlay_sensor(frame, sensor_saat_ini)

            # --- Gambar info status + klasifikasi ---
            gambar_info_status(frame, fps, jumlah_kategori, serial_terhubung)

            # --- Logika integrasi sensor + servo ---
            if serial_terhubung:
                ada_deteksi = len(daftar_objek) > 0

                for i in range(1, 4):
                    status_ir = sensor_saat_ini.get(f"e{i}", 0)

                    if ada_deteksi and status_ir == 1:
                        sudut_baru = 90
                    else:
                        sudut_baru = 0

                    if servo_terakhir[i] != sudut_baru:
                        # Log kategori objek yang memicu servo
                        if sudut_baru == 90 and daftar_objek:
                            kat = daftar_objek[0]["kategori"]
                            lbl = daftar_objek[0]["label"]
                            print(f"[LOGIKA] Zona {i}: {lbl} [{kat}] → BUKA servo")
                        kirim_perintah_servo(i, sudut_baru)
                        servo_terakhir[i] = sudut_baru

            # --- Tampilkan frame ---
            cv2.imshow("Deteksi + Klasifikasi Sampah | YOLOv5 + Arduino", frame)

            # --- Input keyboard ---
            tombol = cv2.waitKey(1) & 0xFF

            if tombol == ord('q') or tombol == ord('Q'):
                print("\n[SISTEM] Keluar...")
                berhenti = True
                break

            elif tombol == ord('s') or tombol == ord('S'):
                nama_file = f"screenshot_{int(time.time())}.jpg"
                path_file = os.path.join(DIR_SEKARANG, nama_file)
                cv2.imwrite(path_file, frame)
                print(f"[SISTEM] Screenshot: {nama_file}")

    except KeyboardInterrupt:
        print("\n[SISTEM] Ctrl+C ditekan...")
        berhenti = True

    except Exception as e:
        print(f"\n[SISTEM] ✗ Error: {e}")
        import traceback
        traceback.print_exc()
        berhenti = True

    finally:
        print("\n[CLEANUP] Membersihkan resources...")

        # Tutup servo
        if serial_terhubung and arduino_serial:
            for i in range(1, 4):
                try:
                    kirim_perintah_servo(i, 0)
                except:
                    pass
            time.sleep(0.5)

        # Tutup serial
        if arduino_serial:
            try:
                arduino_serial.close()
                print("[CLEANUP] ✓ Koneksi serial ditutup")
            except:
                pass

        kamera.release()
        print("[CLEANUP] ✓ Kamera dilepaskan")

        cv2.destroyAllWindows()
        print("[CLEANUP] ✓ Jendela ditutup")

        print("[CLEANUP] ✓ Sistem berhasil dihentikan.")
        print("=" * 60)


# ============================================================
# ENTRY POINT
# ============================================================
if __name__ == "__main__":
    main()
