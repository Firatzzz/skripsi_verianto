# 📋 PANDUAN INSTALASI & PENGGUNAAN
## Sistem Deteksi Lokal: Arduino Mega + Raspberry Pi 4 + YOLOv5 Nano

---

## 📐 Diagram Arsitektur Sistem

```
┌─────────────────────────────────────────────────────────────┐
│                     RASPBERRY PI 4                           │
│                                                              │
│  ┌──────────────────┐      ┌───────────────────────────┐    │
│  │  deteksi_utama.py │◄────►│  YOLOv5 Nano (best.pt)   │    │
│  │  (Thonny IDE)     │      │  Inferensi real-time      │    │
│  └────────┬─────────┘      └────────────┬──────────────┘    │
│           │                              │                    │
│           │ Serial USB                   │ Kamera USB/CSI     │
│           │ /dev/ttyUSB0                 │ /dev/video0        │
│           │ 115200 baud                  │ 640x480            │
└───────────┼──────────────────────────────┼──────────────────┘
            │                              │
            │  USB Cable                   │  USB/CSI Cable
            │                              │
┌───────────▼──────────────────────────────┘
│
│                    ARDUINO MEGA 2560
│
│  ┌─────────────┐  ┌─────────────┐  ┌─────────────┐
│  │ HC-SR04 #1  │  │ HC-SR04 #2  │  │ HC-SR04 #3  │
│  │ TRIG=22     │  │ TRIG=24     │  │ TRIG=26     │
│  │ ECHO=23     │  │ ECHO=25     │  │ ECHO=27     │
│  └─────────────┘  └─────────────┘  └─────────────┘
│
│  ┌─────────────┐  ┌─────────────┐  ┌─────────────┐
│  │ E18-D80NK #1│  │ E18-D80NK #2│  │ E18-D80NK #3│
│  │ Signal=28   │  │ Signal=29   │  │ Signal=30   │
│  └─────────────┘  └─────────────┘  └─────────────┘
│
│  ┌─────────────┐  ┌─────────────┐  ┌─────────────┐
│  │ Servo #1    │  │ Servo #2    │  │ Servo #3    │
│  │ PWM Pin=2   │  │ PWM Pin=3   │  │ PWM Pin=4   │
│  └─────────────┘  └─────────────┘  └─────────────┘
│
└─────────────────────────────────────────────────────────────┘
```

---

## 🔌 Tabel Koneksi Pin Arduino Mega

### Sensor Ultrasonik HC-SR04

| Sensor   | Pin TRIG | Pin ECHO | VCC     | GND     |
|----------|----------|----------|---------|---------|
| HC-SR04 #1 | 22    | 23       | 5V      | GND     |
| HC-SR04 #2 | 24    | 25       | 5V      | GND     |
| HC-SR04 #3 | 26    | 27       | 5V      | GND     |

### Sensor Inframerah E18-D80NK

| Sensor       | Pin Signal | VCC (Coklat) | GND (Biru) | Keterangan        |
|--------------|------------|--------------|------------|-------------------|
| E18-D80NK #1 | 28         | 5V           | GND        | Kabel Hitam = OUT |
| E18-D80NK #2 | 29         | 5V           | GND        | INPUT_PULLUP      |
| E18-D80NK #3 | 30         | 5V           | GND        | NPN, Aktif LOW    |

### Servo MG996R

| Servo       | Pin PWM | VCC (Merah)      | GND (Coklat)     |
|-------------|---------|-------------------|-------------------|
| Servo #1    | 2       | **6V Eksternal**  | GND Bersama       |
| Servo #2    | 3       | **6V Eksternal**  | GND Bersama       |
| Servo #3    | 4       | **6V Eksternal**  | GND Bersama       |

> [!CAUTION]
> **Servo MG996R membutuhkan catu daya EKSTERNAL terpisah (5V-6V, minimal 2A per servo)!**  
> JANGAN menghubungkan VCC servo langsung ke pin 5V Arduino Mega karena arus tidak mencukupi dan dapat merusak board.  
> Pastikan GND Arduino dan GND catu daya eksternal **TERHUBUNG BERSAMA**.

### Diagram Kabel Servo (Catu Daya Eksternal)

```
  Adaptor 6V/5A
  ┌─────────┐
  │  (+) ───┼────── VCC Servo 1 (Merah)
  │         ├────── VCC Servo 2 (Merah)
  │         ├────── VCC Servo 3 (Merah)
  │         │
  │  (-) ───┼────── GND Servo 1 (Coklat)
  │         ├────── GND Servo 2 (Coklat)
  │         ├────── GND Servo 3 (Coklat)
  │         ├────── GND Arduino Mega ← WAJIB sambung!
  └─────────┘

  Arduino Mega:
    Pin 2 ──── Signal Servo 1 (Oranye/Kuning)
    Pin 3 ──── Signal Servo 2 (Oranye/Kuning)
    Pin 4 ──── Signal Servo 3 (Oranye/Kuning)
```

---

## 🔄 Alur Kerja Sistem

```
┌──────────────┐     ┌────────────────────┐     ┌────────────────┐
│  KAMERA USB  │────►│  YOLOv5 Nano       │────►│ Hasil Deteksi  │
│  640x480     │     │  Inferensi Frame   │     │ Bounding Box   │
└──────────────┘     └────────────────────┘     └───────┬────────┘
                                                         │
┌──────────────┐     ┌────────────────────┐     ┌───────▼────────┐
│ SENSOR       │     │  Arduino Mega      │     │ LOGIKA         │
│ HC-SR04 x3   │────►│  Baca + Kirim JSON │────►│ INTEGRASI      │
│ E18-D80NK x3 │     │  via Serial USB    │     │                │
└──────────────┘     └────────────────────┘     └───────┬────────┘
                                                         │
                     ┌────────────────────┐     ┌───────▼────────┐
                     │  SERVO MG996R x3   │◄────│ Perintah Servo │
                     │  Buka/Tutup        │     │ SV1:90, SV2:0  │
                     └────────────────────┘     └────────────────┘
```

**Aturan Logika:**
1. ✅ YOLOv5 mendeteksi objek **DAN** E18 mendeteksi → **BUKA** servo (90°)
2. ❌ E18 tidak mendeteksi objek → **TUTUP** servo (0°)
3. ⚠️ HC-SR04 < 30 cm → **WARNING** ditampilkan di layar

---

## 🛠️ Langkah Instalasi

### Prasyarat Perangkat Keras
- Raspberry Pi 4 (RAM 4GB atau 8GB direkomendasikan)
- MicroSD Card 32GB atau lebih (Class 10)
- Arduino Mega 2560
- Kabel USB Type-B (Arduino) ke USB-A (RPi)
- Kamera USB atau Raspberry Pi Camera Module
- 3× Sensor HC-SR04
- 3× Sensor E18-D80NK
- 3× Servo MG996R
- Adaptor daya 6V/5A (untuk servo)
- Kabel jumper secukupnya

### Langkah 1: Instalasi Raspberry Pi OS

1. Download **Raspberry Pi Imager** dari [raspberrypi.com](https://www.raspberrypi.com/software/)
2. Pilih **Raspberry Pi OS (64-bit)** — Desktop version
3. Flash ke MicroSD Card
4. Boot Raspberry Pi, selesaikan setup awal (WiFi, bahasa, dll.)
5. Update sistem:

```bash
sudo apt update && sudo apt upgrade -y
```

### Langkah 2: Instal Dependensi Sistem

```bash
# Instal paket yang dibutuhkan OpenCV dan lainnya
sudo apt install -y python3-pip python3-dev python3-venv
sudo apt install -y libatlas-base-dev libhdf5-dev libhdf5-serial-dev
sudo apt install -y libharfbuzz0b liblapack-dev libjpeg-dev
sudo apt install -y libopenblas-dev libprotobuf-dev protobuf-compiler
sudo apt install -y libilmbase-dev libopenexr-dev libgstreamer1.0-dev
sudo apt install -y libavcodec-dev libavformat-dev libswscale-dev
sudo apt install -y git cmake pkg-config

# Instal Thonny IDE (biasanya sudah ada di RPi OS Desktop)
sudo apt install -y thonny
```

### Langkah 3: Buat Virtual Environment (Opsional tapi Direkomendasikan)

```bash
cd ~/SKRIPSI_ANTO
python3 -m venv venv
source venv/bin/activate
```

> [!TIP]
> Jika menggunakan venv, pastikan Thonny dikonfigurasi untuk menggunakan interpreter  
> dari virtual environment (`~/SKRIPSI_ANTO/venv/bin/python3`).  
> Buka Thonny → **Tools → Options → Interpreter → Browse** → pilih path di atas.

### Langkah 4: Instal PyTorch untuk Raspberry Pi 4 (ARM64)

PyTorch tidak tersedia di pip untuk ARM64. Instal dari wheel resmi atau bangun sendiri:

**Opsi A — Instal dari wheel pra-bangun (direkomendasikan):**

```bash
# Cek versi Python (harus 3.9 atau 3.11 tergantung RPi OS)
python3 --version

# Instal torch dari wheel pra-bangun untuk aarch64
# URL bisa berubah — cek di: https://github.com/Qengineering/PyTorch-Raspberry-Pi-64-OS
pip3 install torch torchvision --index-url https://download.pytorch.org/whl/cpu

# ATAU gunakan wheel dari Qengineering (lebih stabil untuk RPi)
# Download sesuai versi Python Anda:
# wget https://github.com/Qengineering/PyTorch-Raspberry-Pi-64-OS/releases/download/v1.13.0/torch-1.13.0a0+git7c98e70-cp39-cp39-linux_aarch64.whl
# pip3 install torch-1.13.0a0+git7c98e70-cp39-cp39-linux_aarch64.whl
```

**Opsi B — Gunakan conda-forge (alternatif):**

```bash
# Instal miniforge untuk aarch64
wget https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-aarch64.sh
bash Miniforge3-Linux-aarch64.sh
# Restart terminal, lalu:
conda install pytorch torchvision cpuonly -c pytorch
```

**Verifikasi instalasi PyTorch:**

```bash
python3 -c "import torch; print(f'PyTorch versi: {torch.__version__}'); print(f'CUDA: {torch.cuda.is_available()}')"
```

> [!NOTE]
> Output harus menunjukkan versi PyTorch dan `CUDA: False` (karena RPi4 hanya pakai CPU).

### Langkah 5: Instal Dependensi Python Lainnya

```bash
cd ~/SKRIPSI_ANTO
pip3 install -r requirements_rpi.txt
```

### Langkah 6: Clone YOLOv5

```bash
cd ~/SKRIPSI_ANTO

# Clone repository YOLOv5
git clone https://github.com/ultralytics/yolov5.git

# Instal dependensi YOLOv5
cd yolov5
pip3 install -r requirements.txt
cd ..
```

### Langkah 7: Konfigurasi Arduino IDE & Upload Kode

1. Buka Arduino IDE di PC/Laptop
2. Pilih Board: **Arduino Mega 2560**
3. Buka file `arduino_mega_main.ino`
4. Upload ke Arduino Mega
5. Hubungkan Arduino ke Raspberry Pi via kabel USB

**Verifikasi koneksi serial:**

```bash
# Cek apakah Arduino terdeteksi
ls /dev/ttyUSB* /dev/ttyACM*

# Beri izin akses serial (jalankan sekali)
sudo usermod -a -G dialout $USER
# RESTART Raspberry Pi setelah perintah di atas
```

### Langkah 8: Tes Kamera

```bash
# Cek apakah kamera terdeteksi
ls /dev/video*

# Tes kamera dengan Python
python3 -c "
import cv2
cap = cv2.VideoCapture(0)
if cap.isOpened():
    ret, frame = cap.read()
    if ret:
        print(f'Kamera OK: {frame.shape}')
    cap.release()
else:
    print('Kamera tidak terdeteksi!')
"
```

> [!IMPORTANT]
> Jika menggunakan **Raspberry Pi Camera Module**, aktifkan dulu:
> ```bash
> sudo raspi-config
> # → Interface Options → Camera → Enable
> # Reboot
> ```

---

## 🖥️ Cara Menjalankan di Thonny

### Langkah-langkah:

1. **Buka Thonny IDE** dari menu Raspberry Pi atau terminal:
   ```bash
   thonny &
   ```

2. **Konfigurasi Interpreter** (jika pakai venv):
   - Buka **Tools → Options → Interpreter**
   - Pilih **Alternative Python 3 interpreter or virtual environment**
   - Browse ke: `~/SKRIPSI_ANTO/venv/bin/python3`
   - Klik **OK**

3. **Buka file** `deteksi_utama.py`:
   - File → Open → arahkan ke `~/SKRIPSI_ANTO/deteksi_utama.py`

4. **Jalankan program**:
   - Klik tombol **▶ Run** (hijau) atau tekan **F5**

5. **Lihat output** di panel Shell Thonny:
   - Status koneksi Arduino
   - Loading model YOLOv5
   - Data sensor real-time

6. **Hentikan program**:
   - Tekan **'q'** pada jendela kamera, ATAU
   - Klik tombol **⏹ Stop** di Thonny, ATAU
   - Tekan **Ctrl+C** di Shell

### Tampilan Saat Berjalan

```
============================================================
  SISTEM DETEKSI LOKAL
  Arduino Mega + Raspberry Pi 4 + YOLOv5 Nano
============================================================

[INIT] Langkah 1: Koneksi serial ke Arduino...
[SERIAL] Mencoba koneksi ke /dev/ttyUSB0...
[SERIAL] ✓ Terhubung ke Arduino di /dev/ttyUSB0

[INIT] Langkah 2: Memulai thread pembaca sensor...

[INIT] Langkah 3: Memuat model YOLOv5...
[YOLO] ✓ Model berhasil dimuat!

[INIT] Langkah 4: Membuka kamera...
[KAMERA] ✓ Kamera terbuka (640x480)

[INIT] ✓ Sistem siap! Tekan 'q' pada jendela kamera untuk keluar.
============================================================
```

---

## 📂 Struktur Folder Proyek

```
SKRIPSI_ANTO/
├── arduino_mega_main.ino      ← Kode Arduino Mega (upload ke board)
├── deteksi_utama.py           ← Program utama Raspberry Pi (jalankan di Thonny)
├── best.pt                    ← Model YOLOv5 Nano (hasil training)
├── requirements_rpi.txt       ← Daftar dependensi Python
├── PANDUAN_INSTALASI.md       ← File ini
├── sensor_HC-SR04.ino         ← Kode tes sensor ultrasonik (opsional)
├── sensor_E18-D80NK.ino       ← Kode tes sensor inframerah (opsional)
└── yolov5/                    ← Folder YOLOv5 (hasil git clone)
    ├── models/
    ├── utils/
    ├── detect.py
    ├── hubconf.py
    └── ...
```

---

## 🔧 Troubleshooting

### 1. Arduino tidak terdeteksi di serial

```bash
# Cek port yang tersedia
ls /dev/ttyUSB* /dev/ttyACM*

# Pastikan user punya izin akses
sudo usermod -a -G dialout $USER
sudo reboot

# Cek dengan dmesg
dmesg | grep ttyUSB
```

**Solusi:** Ganti port di `deteksi_utama.py` pada variabel `PORT_SERIAL`.

### 2. Kamera tidak terdeteksi

```bash
# Cek device kamera
ls /dev/video*

# Cek modul v4l2
v4l2-ctl --list-devices
```

**Solusi:**
- Pastikan kamera terpasang sebelum boot
- Untuk RPi Camera Module: aktifkan di `raspi-config`
- Coba ganti `KAMERA_ID` di `deteksi_utama.py`

### 3. Error "No module named 'torch'"

```bash
# Verifikasi instalasi
python3 -c "import torch; print(torch.__version__)"

# Jika gagal, instal ulang (lihat Langkah 4)
```

**Solusi:** Pastikan PyTorch terinstal untuk arsitektur aarch64.

### 4. YOLOv5 sangat lambat

```
Performa normal di RPi4 (CPU):
- YOLOv5n: ~3-5 FPS
- YOLOv5s: ~1-2 FPS
```

**Solusi untuk meningkatkan kecepatan:**
- Kurangi resolusi input: ubah `size=640` menjadi `size=320` di `deteksi_utama.py`
- Gunakan model YOLOv5n (nano) yang paling ringan
- Export ke ONNX atau TFLite untuk performa lebih baik
- Pastikan tidak ada proses berat lain yang berjalan

### 5. Servo bergetar/jitter

**Solusi:**
- Pastikan catu daya servo TERPISAH dari Arduino (gunakan adaptor 6V/5A)
- Tambahkan kapasitor 470µF di jalur VCC servo
- Pastikan kabel GND terhubung bersama

### 6. Sensor HC-SR04 baca -1 (timeout)

**Solusi:**
- Pastikan kabel TRIG dan ECHO tidak terbalik
- Jarak objek harus 2cm - 400cm
- Hindari permukaan miring atau bahan penyerap suara

### 7. Sensor E18-D80NK selalu mendeteksi / tidak mendeteksi

**Solusi:**
- Putar potensiometer di sensor untuk mengatur jarak deteksi
- Pastikan kabel terhubung benar (Coklat=VCC, Biru=GND, Hitam=OUT)
- Gunakan `INPUT_PULLUP` pada pin Arduino

### 8. Error permission denied pada serial

```bash
# Beri izin pada port serial
sudo chmod 666 /dev/ttyUSB0

# Atau tambahkan user ke group dialout (permanen)
sudo usermod -a -G dialout $USER
sudo reboot
```

---

## ⌨️ Shortcut Keyboard (Saat Program Berjalan)

| Tombol | Fungsi                          |
|--------|---------------------------------|
| `q`    | Keluar dari program             |
| `s`    | Simpan screenshot frame saat ini|

---

## 📝 Catatan Tambahan

1. **Model `best.pt`** adalah hasil training kustom Anda. Pastikan model ini
   dilatih menggunakan YOLOv5 dan kompatibel dengan versi YOLOv5 yang di-clone.

2. **Baud rate** Arduino dan Raspberry Pi HARUS SAMA (115200).

3. **Thread safety**: Program menggunakan `threading.Lock()` untuk mengamankan
   akses data sensor yang dibaca dari thread terpisah.

4. **Servo dikontrol berganda**: Servo bisa digerakkan otomatis oleh Arduino
   (berdasarkan sensor IR lokal) DAN oleh Raspberry Pi (melalui logika
   integrasi YOLOv5 + sensor). Perintah dari RPi akan menimpa gerakan otomatis.

5. **Tanpa internet**: Seluruh sistem berjalan 100% lokal (offline).
   Model, kamera, dan sensor semuanya diproses secara lokal.

---

> Dibuat untuk keperluan Skripsi — Sistem Deteksi Lokal  
> Arduino Mega + Raspberry Pi 4 + YOLOv5 Nano
