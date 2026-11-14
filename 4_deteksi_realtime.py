#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
============================================================
  DETEKSI REALTIME - PRIORITAS USB WEBCAM
============================================================
Fungsi : Deteksi objek secara real-time menggunakan YOLOv5
         Nano dan mengutamakan USB WEBCAM eksternal (Logitech, dll)
         dibanding webcam bawaan laptop.
         Objek dikelompokkan: Anorganik, Organik, Kertas.
         Dioptimalkan untuk Raspberry Pi 4 (4GB RAM) & Laptop.

Jalankan di Thonny dengan tombol ▶ Run (F5).

Tombol:
  q = Keluar
  s = Simpan screenshot
  + = Naikkan confidence
  - = Turunkan confidence
============================================================
"""

import cv2
import sys
import os
import time
import glob
import numpy as np

# ============================================================
# KONFIGURASI
# ============================================================
LEBAR_FRAME = 640      # Lebar frame kamera
TINGGI_FRAME = 480     # Tinggi frame kamera
UKURAN_INFERENSI = 320 # Input YOLOv5 (320=cepat & ringan untuk RPi4)
CONFIDENCE_MIN = 0.45  # Threshold confidence awal

# ============================================================
# FUNGSI DETEKSI USB WEBCAM (PRIORITAS EKSTERNAL)
# ============================================================
def cari_kamera_prioritas_usb():
    """
    Mencari dan memprioritaskan USB Webcam eksternal.
    Jika ada kamera USB (misal Logitech C922 dll), otomatis dipilih.
    Jika tidak ada USB webcam, baru gunakan kamera internal laptop.
    """
    print("[KAMERA] Memindai perangkat webcam (Prioritas: USB Webcam)...")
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

    # Urutkan: USB Webcam eksternal terlebih dahulu!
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

# ============================================================
# KLASIFIKASI SAMPAH (dari pemrograman)
# ============================================================
KATEGORI_ANORGANIK = [
    "Botol Plastik", "Gelas Plastik", "Kaleng Minuman", "Kemasan Karton",
]

KATEGORI_ORGANIK = [
    "Kulit Jeruk", "Kulit Pisang", "Sisa Apel", "Sisa Tempe",
]

KATEGORI_KERTAS = [
    "Kertas Buram", "Kertas Coklat", "Kertas Putih",
]

WARNA_ANORGANIK = (0, 0, 255)     # Merah
WARNA_ORGANIK   = (0, 200, 0)     # Hijau
WARNA_KERTAS    = (255, 180, 0)   # Biru muda
WARNA_DEFAULT   = (200, 200, 200) # Abu-abu
KUNING          = (0, 255, 255)
PUTIH           = (255, 255, 255)
HITAM           = (0, 0, 0)

def klasifikasi_sampah(nama_label):
    if nama_label in KATEGORI_ANORGANIK:
        return "ANORGANIK", WARNA_ANORGANIK
    elif nama_label in KATEGORI_ORGANIK:
        return "ORGANIK", WARNA_ORGANIK
    elif nama_label in KATEGORI_KERTAS:
        return "KERTAS", WARNA_KERTAS
    else:
        return "LAINNYA", WARNA_DEFAULT

# ============================================================
# SETUP AWAL
# ============================================================
DIR_SEKARANG = os.path.dirname(os.path.abspath(__file__))
YOLOV5_DIR = os.path.join(DIR_SEKARANG, "yolov5")
MODEL_PATH = os.path.join(DIR_SEKARANG, "best.pt")

print("=" * 60)
print("  DETEKSI REALTIME - PRIORITAS USB WEBCAM")
print("  Anorganik | Organik | Kertas")
print("=" * 60)
print()

if not os.path.isdir(YOLOV5_DIR):
    print("[GAGAL] Folder 'yolov5' tidak ada!")
    sys.exit(1)
if not os.path.isfile(MODEL_PATH):
    print("[GAGAL] File 'best.pt' tidak ada!")
    sys.exit(1)

# Patch pathlib
import pathlib
if not hasattr(pathlib, '_local'):
    import types
    _mod = types.ModuleType('pathlib._local')
    for attr in ('Path','PosixPath','WindowsPath',
                 'PurePath','PurePosixPath','PureWindowsPath'):
        if hasattr(pathlib, attr):
            setattr(_mod, attr, getattr(pathlib, attr))
    sys.modules['pathlib._local'] = _mod
    pathlib._local = _mod

# Import PyTorch
print("[1/3] Memuat PyTorch...")
import torch
print(f"  PyTorch {torch.__version__} (CPU)")

# Muat model
print("[2/3] Memuat model YOLOv5...")
waktu_muat = time.time()
sys.path.insert(0, YOLOV5_DIR)

model = torch.hub.load(
    YOLOV5_DIR, 'custom', path=MODEL_PATH,
    source='local', force_reload=False
)
model.conf = CONFIDENCE_MIN
model.iou = 0.45
model.max_det = 10

print(f"  Model dimuat ({time.time()-waktu_muat:.1f}s)")
print(f"  Label model: {list(model.names.values())}")

# Menghubungkan webcam (prioritas USB)
print("\n[3/3] Menghubungkan kamera...")
kamera, id_terpilih, nama_kamera, tipe_kamera = cari_kamera_prioritas_usb()
if kamera is None:
    print("[GAGAL] Kamera/webcam tidak terdeteksi pada indeks manapun!")
    sys.exit(1)

kamera.set(cv2.CAP_PROP_FRAME_WIDTH, LEBAR_FRAME)
kamera.set(cv2.CAP_PROP_FRAME_HEIGHT, TINGGI_FRAME)
kamera.set(cv2.CAP_PROP_BUFFERSIZE, 1)

w = int(kamera.get(cv2.CAP_PROP_FRAME_WIDTH))
h = int(kamera.get(cv2.CAP_PROP_FRAME_HEIGHT))
print(f"  Kamera Aktif: [{tipe_kamera}] {nama_kamera} (ID={id_terpilih}) {w}x{h}")
print()
print("✓ Sistem siap! Tekan 'q' pada jendela tampilan untuk keluar.")
print("=" * 60)

# ============================================================
# LOOP DETEKSI
# ============================================================
waktu_fps = time.time()
counter_frame = 0
fps = 0.0
confidence = CONFIDENCE_MIN

try:
    while True:
        ret, frame = kamera.read()
        if not ret:
            continue

        counter_frame += 1
        sekarang = time.time()
        if sekarang - waktu_fps >= 1.0:
            fps = counter_frame / (sekarang - waktu_fps)
            counter_frame = 0
            waktu_fps = sekarang

        frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        hasil = model(frame_rgb, size=UKURAN_INFERENSI)
        deteksi = hasil.pandas().xyxy[0]

        jumlah = {"ANORGANIK": 0, "ORGANIK": 0, "KERTAS": 0}

        for _, obj in deteksi.iterrows():
            x1 = int(obj['xmin'])
            y1 = int(obj['ymin'])
            x2 = int(obj['xmax'])
            y2 = int(obj['ymax'])
            conf = obj['confidence']
            nama_label = obj['name']

            kategori, warna = klasifikasi_sampah(nama_label)
            if kategori in jumlah:
                jumlah[kategori] += 1

            cv2.rectangle(frame, (x1, y1), (x2, y2), warna, 2)
            label = f"{nama_label} {conf:.0%} [{kategori}]"
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 2)
            cv2.rectangle(frame, (x1, y1 - th - 8), (x1 + tw + 4, y1), warna, -1)
            cv2.putText(frame, label, (x1 + 2, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, PUTIH, 2)

        # Panel info atas
        overlay = frame.copy()
        cv2.rectangle(overlay, (0, 0), (w, 82), HITAM, -1)
        cv2.addWeighted(overlay, 0.65, frame, 0.35, 0, frame)

        cv2.putText(frame, f"FPS: {fps:.1f} | {nama_kamera[:20]} (ID:{id_terpilih})",
                    (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.52, KUNING, 2)
        cv2.putText(frame, f"Total: {len(deteksi)}", (380, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.52, PUTIH, 1)
        cv2.putText(frame, f"Conf: {confidence:.0%}", (480, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.52, PUTIH, 1)

        cv2.putText(frame, f"Anorganik: {jumlah['ANORGANIK']}", (10, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, WARNA_ANORGANIK, 2)
        cv2.putText(frame, f"Organik: {jumlah['ORGANIK']}", (210, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, WARNA_ORGANIK, 2)
        cv2.putText(frame, f"Kertas: {jumlah['KERTAS']}", (390, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, WARNA_KERTAS, 2)

        if len(deteksi) > 0:
            daftar = ", ".join([f"{r['name']}({r['confidence']:.0%})" for _, r in deteksi.iterrows()])
            cv2.putText(frame, daftar[:90], (10, 72), cv2.FONT_HERSHEY_SIMPLEX, 0.4, KUNING, 1)

        # Panel bawah
        overlay2 = frame.copy()
        cv2.rectangle(overlay2, (0, h-28), (w, h), HITAM, -1)
        cv2.addWeighted(overlay2, 0.6, frame, 0.4, 0, frame)
        cv2.putText(frame, "q=Keluar  s=Screenshot  +/-=Confidence", (10, h - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, PUTIH, 1)

        # Legenda warna
        lx = w - 160
        cv2.rectangle(frame, (lx-5, 4), (w-5, 78), HITAM, -1)
        cv2.rectangle(frame, (lx, 10), (lx+12, 22), WARNA_ANORGANIK, -1)
        cv2.putText(frame, "Anorganik", (lx+18, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.4, PUTIH, 1)
        cv2.rectangle(frame, (lx, 30), (lx+12, 42), WARNA_ORGANIK, -1)
        cv2.putText(frame, "Organik", (lx+18, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.4, PUTIH, 1)
        cv2.rectangle(frame, (lx, 50), (lx+12, 62), WARNA_KERTAS, -1)
        cv2.putText(frame, "Kertas", (lx+18, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.4, PUTIH, 1)

        cv2.imshow(f"USB Webcam: {nama_kamera}", frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            print("\n[INFO] Keluar...")
            break
        elif key == ord('s'):
            nama_ss = os.path.join(DIR_SEKARANG, f"screenshot_{int(time.time())}.jpg")
            cv2.imwrite(nama_ss, frame)
            print(f"[OK] Screenshot tersimpan: {nama_ss}")
        elif key in (ord('+'), ord('=')):
            confidence = min(0.95, confidence + 0.05)
            model.conf = confidence
            print(f"[INFO] Confidence: {confidence:.0%}")
        elif key == ord('-'):
            confidence = max(0.10, confidence - 0.05)
            model.conf = confidence
            print(f"[INFO] Confidence: {confidence:.0%}")

except KeyboardInterrupt:
    print("\n[INFO] Dihentikan.")

finally:
    kamera.release()
    cv2.destroyAllWindows()
    print("[OK] Selesai.")
