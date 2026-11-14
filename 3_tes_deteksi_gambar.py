#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
============================================================
  TES 3: DETEKSI + KLASIFIKASI SATU GAMBAR (USB WEBCAM)
============================================================
Fungsi : Otomatis memprioritaskan USB WEBCAM eksternal,
         mengambil 1 gambar, dan menguji klasifikasi YOLOv5
         (Anorganik/Organik/Kertas).
Jalankan di Thonny dengan tombol ▶ Run (F5).
============================================================
"""

import cv2
import sys
import os
import time
import glob

print("=" * 55)
print("  TES DETEKSI + KLASIFIKASI (PRIORITAS USB WEBCAM)")
print("=" * 55)

DIR_SEKARANG = os.path.dirname(os.path.abspath(__file__))
YOLOV5_DIR = os.path.join(DIR_SEKARANG, "yolov5")
MODEL_PATH = os.path.join(DIR_SEKARANG, "best.pt")

def cari_kamera_prioritas_usb():
    """Mencari USB Webcam eksternal terlebih dahulu."""
    print("[INFO] Memindai webcam... (Memprioritaskan USB Webcam)")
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
                print(f"[OK] Terhubung ke: {nama_cam} ({tipe}) pada ID={idx}")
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
HITAM           = (0, 0, 0)
PUTIH           = (255, 255, 255)

def klasifikasi_sampah(nama_label):
    if nama_label in KATEGORI_ANORGANIK:
        return "ANORGANIK", WARNA_ANORGANIK
    elif nama_label in KATEGORI_ORGANIK:
        return "ORGANIK", WARNA_ORGANIK
    elif nama_label in KATEGORI_KERTAS:
        return "KERTAS", WARNA_KERTAS
    else:
        return "LAINNYA", WARNA_DEFAULT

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

import torch

print("[INFO] Memuat model YOLOv5...")
sys.path.insert(0, YOLOV5_DIR)
model = torch.hub.load(YOLOV5_DIR, 'custom', path=MODEL_PATH,
                        source='local', force_reload=False)
model.conf = 0.45
print(f"[OK] Model dimuat. Label: {list(model.names.values())}")

# Hubungkan USB Webcam
kamera, id_terpilih, nama_kamera, tipe_kamera = cari_kamera_prioritas_usb()
if kamera is None:
    print("[GAGAL] Kamera tidak terdeteksi pada indeks manapun!")
    sys.exit(1)

for _ in range(10):
    kamera.read()

ret, frame = kamera.read()
kamera.release()

if not ret:
    print("[GAGAL] Tidak bisa mengambil gambar!")
    sys.exit(1)

h_frame, w_frame = frame.shape[:2]
print(f"[OK] Foto diambil dari [{tipe_kamera}] {nama_kamera} (ID={id_terpilih}): {w_frame}x{h_frame}")

print("[INFO] Menjalankan deteksi + klasifikasi...")
waktu_mulai = time.time()
frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
hasil = model(frame_rgb, size=320)
waktu_deteksi = time.time() - waktu_mulai
print(f"[OK] Deteksi selesai dalam {waktu_deteksi:.2f} detik")

deteksi = hasil.pandas().xyxy[0]
jumlah = {"ANORGANIK": 0, "ORGANIK": 0, "KERTAS": 0}

if len(deteksi) == 0:
    print("[INFO] Tidak ada objek terdeteksi.")
else:
    print(f"[OK] {len(deteksi)} objek terdeteksi:")
    for i, baris in deteksi.iterrows():
        nama_label = baris['name']
        confidence = baris['confidence']
        kategori, warna = klasifikasi_sampah(nama_label)
        if kategori in jumlah:
            jumlah[kategori] += 1
        print(f"  {i+1}. {nama_label} ({confidence:.1%}) → [{kategori}]")

for _, baris in deteksi.iterrows():
    x1, y1 = int(baris['xmin']), int(baris['ymin'])
    x2, y2 = int(baris['xmax']), int(baris['ymax'])
    nama_label = baris['name']
    confidence = baris['confidence']
    kategori, warna = klasifikasi_sampah(nama_label)

    cv2.rectangle(frame, (x1, y1), (x2, y2), warna, 2)
    label = f"{nama_label} {confidence:.0%} [{kategori}]"
    (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 2)
    cv2.rectangle(frame, (x1, y1 - th - 8), (x1 + tw + 4, y1), warna, -1)
    cv2.putText(frame, label, (x1 + 2, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, PUTIH, 2)

nama_file = os.path.join(DIR_SEKARANG, "hasil_deteksi.jpg")
cv2.imwrite(nama_file, frame)
print(f"\n[OK] Hasil disimpan: {nama_file}")

cv2.imshow(f"Hasil Deteksi - {nama_kamera}", frame)
print("[INFO] Tekan tombol apa saja pada jendela gambar untuk menutup.")
cv2.waitKey(0)
cv2.destroyAllWindows()
print("[OK] Selesai.")
