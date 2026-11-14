#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
============================================================
  TES 2: CEK MODEL YOLOV5
============================================================
Fungsi : Mengecek apakah model YOLOv5 (best.pt) bisa dimuat.
         Menampilkan info model: jumlah kelas, nama kelas, dll.
         TANPA kamera — hanya tes load model saja.
Jalankan di Thonny dengan tombol ▶ Run (F5).
============================================================
"""

import sys
import os
import time

print("=" * 50)
print("  TES MODEL YOLOV5")
print("=" * 50)

# --- Lokasi file ---
DIR_SEKARANG = os.path.dirname(os.path.abspath(__file__))
YOLOV5_DIR = os.path.join(DIR_SEKARANG, "yolov5")
MODEL_PATH = os.path.join(DIR_SEKARANG, "best.pt")

print(f"[INFO] Folder YOLOv5 : {YOLOV5_DIR}")
print(f"[INFO] File model    : {MODEL_PATH}")
print()

# --- Cek folder dan file ---
if not os.path.isdir(YOLOV5_DIR):
    print("[GAGAL] Folder 'yolov5' tidak ditemukan!")
    print("[INFO]  Jalankan: git clone https://github.com/ultralytics/yolov5.git")
    sys.exit(1)

if not os.path.isfile(MODEL_PATH):
    print("[GAGAL] File 'best.pt' tidak ditemukan!")
    sys.exit(1)

print("[OK] Folder dan file ditemukan.")
print()

# --- Cek PyTorch ---
print("[INFO] Mengecek PyTorch...")
try:
    import torch
    print(f"[OK] PyTorch versi: {torch.__version__}")
except ImportError:
    print("[GAGAL] PyTorch belum diinstal!")
    print("[INFO]  pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu")
    sys.exit(1)

# --- Patch pathlib untuk kompatibilitas ---
# Model yang di-training di Python 3.13+ butuh patch ini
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
    print("[INFO] Patch pathlib._local diterapkan (kompatibilitas).")

# --- Muat model ---
print()
print("[INFO] Memuat model YOLOv5... (tunggu beberapa detik)")
waktu_mulai = time.time()

try:
    # Tambah path yolov5 agar modul 'models' bisa diimport
    sys.path.insert(0, YOLOV5_DIR)

    model = torch.hub.load(
        YOLOV5_DIR,
        'custom',
        path=MODEL_PATH,
        source='local',
        force_reload=False
    )

    waktu_muat = time.time() - waktu_mulai

    print(f"[OK] Model berhasil dimuat dalam {waktu_muat:.1f} detik!")
    print()
    print("=" * 50)
    print("  INFO MODEL")
    print("=" * 50)
    print(f"  Jumlah kelas : {len(model.names)}")
    print(f"  Kelas        :")
    for idx, nama in model.names.items():
        print(f"    [{idx}] {nama}")
    print()
    print(f"  Confidence   : {model.conf}")
    print(f"  IoU threshold: {model.iou}")
    print("=" * 50)
    print()
    print("[OK] Model siap digunakan untuk deteksi!")

except Exception as e:
    print(f"[GAGAL] Error saat memuat model: {e}")
    import traceback
    traceback.print_exc()
    sys.exit(1)
