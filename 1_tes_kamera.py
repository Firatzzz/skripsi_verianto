#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
============================================================
  TES 1: CEK USB WEBCAM (PRIORITAS WEBCAM EKSTERNAL)
============================================================
Fungsi : Otomatis mendeteksi dan mengutamakan USB WEBCAM eksternal
         (seperti Logitech C922 dll) dibanding kamera bawaan laptop.
Jalankan di Thonny dengan tombol ▶ Run (F5).
Tekan 'q' pada jendela kamera untuk keluar.
============================================================
"""

import cv2
import sys
import os
import glob

def cari_kamera_prioritas_usb():
    """Mencari USB Webcam eksternal terlebih dahulu, baru internal."""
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
                print(f"[OK] Terhubung ke: {nama_cam} ({tipe}) pada ID={idx}!")
                return cap, idx, nama_cam, tipe
            cap.release()
            
    return None, -1, "Tidak Ditemukan", ""

print("=" * 55)
print("  TES KAMERA - PRIORITAS USB WEBCAM")
print("=" * 55)

kamera, id_terpilih, nama_kamera, tipe_kamera = cari_kamera_prioritas_usb()

if kamera is None:
    print("[GAGAL] Tidak ada kamera yang aktif atau terdeteksi!")
    sys.exit(1)

lebar = int(kamera.get(cv2.CAP_PROP_FRAME_WIDTH))
tinggi = int(kamera.get(cv2.CAP_PROP_FRAME_HEIGHT))
print(f"[OK] Menggunakan [{tipe_kamera}] ID={id_terpilih} ({lebar}x{tinggi})")
print("[INFO] Tekan 'q' pada jendela tampilan untuk keluar.")

while True:
    ret, frame = kamera.read()
    if not ret:
        print("[GAGAL] Tidak bisa membaca frame dari webcam!")
        break

    cv2.putText(frame, f"{nama_kamera} (ID: {id_terpilih})",
                (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (0, 255, 0), 2)
    cv2.putText(frame, f"Tipe: {tipe_kamera} | {lebar}x{tinggi}",
                (10, 60), cv2.FONT_HERSHEY_SIMPLEX,
                0.55, (255, 255, 255), 1)
    cv2.putText(frame, "Tekan 'q' untuk keluar",
                (10, 90), cv2.FONT_HERSHEY_SIMPLEX,
                0.55, (0, 255, 255), 1)

    cv2.imshow(f"USB Webcam: {nama_kamera}", frame)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

kamera.release()
cv2.destroyAllWindows()
print("[OK] Tes kamera selesai.")
