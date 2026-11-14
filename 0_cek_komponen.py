#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
============================================================
  TES 0: CEK SEMUA KOMPONEN (PRIORITAS USB WEBCAM)
============================================================
Fungsi : Mengecek semua dependensi: Python, PyTorch, OpenCV,
         YOLOv5, best.pt, dan USB Webcam eksternal.
Jalankan di Thonny dengan tombol ▶ Run (F5).
============================================================
"""

import sys
import os
import glob

DIR_SEKARANG = os.path.dirname(os.path.abspath(__file__))

print("=" * 55)
print("  CEK SEMUA KOMPONEN (PRIORITAS USB WEBCAM)")
print("=" * 55)
print()

semua_ok = True

# --- 1. Python ---
print(f"[1] Python  : {sys.version.split()[0]}", end="")
if sys.version_info >= (3, 8):
    print("  ✓")
else:
    print("  ✗ (minimal Python 3.8)")
    semua_ok = False

# --- 2. PyTorch ---
try:
    import torch
    print(f"[2] PyTorch : {torch.__version__}  ✓")
except ImportError:
    print("[2] PyTorch : BELUM DIINSTAL  ✗")
    print("    → Pastikan interpreter Thonny diarahkan ke: .../venv/bin/python3")
    semua_ok = False

# --- 3. OpenCV ---
try:
    import cv2
    print(f"[3] OpenCV  : {cv2.__version__}  ✓")
except ImportError:
    print("[3] OpenCV  : BELUM DIINSTAL  ✗")
    semua_ok = False

# --- 4. NumPy ---
try:
    import numpy
    print(f"[4] NumPy   : {numpy.__version__}  ✓")
except ImportError:
    print("[4] NumPy   : BELUM DIINSTAL  ✗")
    semua_ok = False

# --- 5. Pandas ---
try:
    import pandas
    print(f"[5] Pandas  : {pandas.__version__}  ✓")
except ImportError:
    print("[5] Pandas  : BELUM DIINSTAL  ✗")
    semua_ok = False

# --- 6. Folder YOLOv5 ---
yolov5_dir = os.path.join(DIR_SEKARANG, "yolov5")
hubconf = os.path.join(yolov5_dir, "hubconf.py")
if os.path.isdir(yolov5_dir) and os.path.isfile(hubconf):
    print(f"[6] YOLOv5  : {yolov5_dir}  ✓")
else:
    print(f"[6] YOLOv5  : TIDAK DITEMUKAN  ✗")
    semua_ok = False

# --- 7. Model best.pt ---
model_path = os.path.join(DIR_SEKARANG, "best.pt")
if os.path.isfile(model_path):
    ukuran_mb = os.path.getsize(model_path) / (1024 * 1024)
    print(f"[7] best.pt : {ukuran_mb:.1f} MB  ✓")
else:
    print("[7] best.pt : TIDAK DITEMUKAN  ✗")
    semua_ok = False

# --- 8. Deteksi USB Webcam Eksternal ---
def deteksi_kamera_prioritas_usb():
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
        urutan = [(i, f"ID {i}") for i in [2, 1, 0, 3]]

    for idx, nama_cam in urutan:
        try:
            cap = cv2.VideoCapture(idx)
            if cap.isOpened():
                ret, frame = cap.read()
                if ret and frame is not None and frame.size > 0:
                    tipe = "USB Webcam" if (idx, nama_cam) in kandidat_usb else "Internal"
                    cap.release()
                    return idx, nama_cam, tipe, frame.shape
                cap.release()
        except Exception:
            pass
    return None, None, None, None

cam_id, cam_name, cam_type, cam_shape = deteksi_kamera_prioritas_usb()

if cam_id is not None:
    print(f"[8] Kamera  : [{cam_type}] {cam_name} pada ID={cam_id} ({cam_shape[1]}x{cam_shape[0]})  ✓")
else:
    print("[8] Kamera  : TIDAK DITEMUKAN PADA SEMUA ID  ✗")
    semua_ok = False

# --- Kesimpulan ---
print()
print("=" * 55)
if semua_ok:
    print("  ✓ SEMUA KOMPONEN SIAP!")
    print(f"  Kamera terpilih: [{cam_type}] {cam_name} (ID: {cam_id})")
    print()
    print("  Jalankan file secara berurutan:")
    print("    1_tes_kamera.py         → Tes USB Webcam")
    print("    2_tes_model.py          → Tes load model")
    print("    3_tes_deteksi_gambar.py → Tes deteksi 1 foto")
    print("    4_deteksi_realtime.py   → Deteksi real-time")
else:
    print("  ✗ Ada komponen yang belum siap!")
print("=" * 55)
