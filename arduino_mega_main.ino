/*
 * ============================================================
 * SISTEM DETEKSI LOKAL - ARDUINO MEGA UTAMA
 * ============================================================
 * Deskripsi:
 *   - Membaca 3 sensor ultrasonik HC-SR04
 *   - Membaca 3 sensor inframerah E18-D80NK
 *   - Mengontrol 3 servo MG996R
 *   - Mengirim data sensor dalam format JSON ke Raspberry Pi
 *   - Menerima perintah servo dari Raspberry Pi
 *
 * Koneksi Pin:
 *   HC-SR04 #1 : TRIG=22, ECHO=23
 *   HC-SR04 #2 : TRIG=24, ECHO=25
 *   HC-SR04 #3 : TRIG=26, ECHO=27
 *   E18-D80NK #1 : Pin 28 (INPUT_PULLUP, NPN aktif LOW)
 *   E18-D80NK #2 : Pin 29
 *   E18-D80NK #3 : Pin 30
 *   Servo MG996R #1 : PWM Pin 2
 *   Servo MG996R #2 : PWM Pin 3
 *   Servo MG996R #3 : PWM Pin 4
 *
 * Baud Rate Serial: 115200
 * Format Output   : {"s1_cm":23.5,"s2_cm":40.1,"s3_cm":15.2,"e1":0,"e2":1,"e3":0}
 * Format Perintah : "SV1:90\n", "SV2:0\n", "SV3:45\n"
 * ============================================================
 */

#include <Servo.h>

// ============================================================
// DEFINISI PIN HC-SR04
// ============================================================
const int TRIG1 = 22;  // Trigger sensor ultrasonik 1
const int ECHO1 = 23;  // Echo sensor ultrasonik 1
const int TRIG2 = 24;  // Trigger sensor ultrasonik 2
const int ECHO2 = 25;  // Echo sensor ultrasonik 2
const int TRIG3 = 26;  // Trigger sensor ultrasonik 3
const int ECHO3 = 27;  // Echo sensor ultrasonik 3

// ============================================================
// DEFINISI PIN E18-D80NK (Inframerah)
// ============================================================
const int IR1 = 28;  // Sensor inframerah 1 (NPN aktif LOW)
const int IR2 = 29;  // Sensor inframerah 2
const int IR3 = 30;  // Sensor inframerah 3

// ============================================================
// DEFINISI PIN SERVO MG996R
// ============================================================
const int SERVO1_PIN = 2;  // Servo 1 pada pin PWM 2
const int SERVO2_PIN = 3;  // Servo 2 pada pin PWM 3
const int SERVO3_PIN = 4;  // Servo 3 pada pin PWM 4

// ============================================================
// OBJEK SERVO
// ============================================================
Servo servo1;
Servo servo2;
Servo servo3;

// ============================================================
// VARIABEL POSISI SERVO (default 0°)
// ============================================================
int posServo1 = 0;
int posServo2 = 0;
int posServo3 = 0;

// ============================================================
// VARIABEL PEMBACAAN SENSOR
// ============================================================
float jarak1 = 0.0;  // Jarak sensor ultrasonik 1 dalam cm
float jarak2 = 0.0;  // Jarak sensor ultrasonik 2 dalam cm
float jarak3 = 0.0;  // Jarak sensor ultrasonik 3 dalam cm
int statusIR1 = 0;   // Status inframerah 1 (1=ada objek, 0=tidak ada)
int statusIR2 = 0;   // Status inframerah 2
int statusIR3 = 0;   // Status inframerah 3

// ============================================================
// VARIABEL BUFFER PERINTAH SERIAL
// ============================================================
String bufferSerial = "";  // Buffer untuk menyimpan perintah masuk
bool perintahLengkap = false;

// ============================================================
// INTERVAL PENGIRIMAN DATA (milidetik)
// ============================================================
const unsigned long INTERVAL_KIRIM = 100;  // Kirim data tiap 100ms
unsigned long waktuTerakhir = 0;

// ============================================================
// FUNGSI: Membaca jarak dari sensor HC-SR04
// ============================================================
float bacaJarakUltrasonik(int pinTrig, int pinEcho) {
  // Kirim pulsa trigger 10 mikro detik
  digitalWrite(pinTrig, LOW);
  delayMicroseconds(2);
  digitalWrite(pinTrig, HIGH);
  delayMicroseconds(10);
  digitalWrite(pinTrig, LOW);

  // Hitung durasi echo
  long durasi = pulseIn(pinEcho, HIGH, 30000);  // Timeout 30ms (~5m)

  // Hitung jarak dalam cm (kecepatan suara 343 m/s)
  float jarak = (durasi / 2.0) * 0.0343;

  // Jika timeout atau di luar jangkauan, kembalikan -1
  if (durasi == 0) {
    return -1.0;
  }

  return jarak;
}

// ============================================================
// FUNGSI: Membaca status sensor E18-D80NK
// ============================================================
int bacaSensorIR(int pin) {
  // Sensor NPN: OUTPUT LOW saat ada objek, HIGH saat tidak ada
  // INPUT_PULLUP menjaga sinyal HIGH saat tidak aktif
  int baca = digitalRead(pin);
  // Balik logika: LOW = ada objek (1), HIGH = tidak ada (0)
  return (baca == LOW) ? 1 : 0;
}

// ============================================================
// FUNGSI: Kirim data sensor dalam format JSON
// ============================================================
void kirimDataJSON() {
  // Format: {"s1_cm":23.5,"s2_cm":40.1,"s3_cm":15.2,"e1":0,"e2":1,"e3":0}
  Serial.print("{");
  Serial.print("\"s1_cm\":");
  Serial.print(jarak1, 1);
  Serial.print(",\"s2_cm\":");
  Serial.print(jarak2, 1);
  Serial.print(",\"s3_cm\":");
  Serial.print(jarak3, 1);
  Serial.print(",\"e1\":");
  Serial.print(statusIR1);
  Serial.print(",\"e2\":");
  Serial.print(statusIR2);
  Serial.print(",\"e3\":");
  Serial.print(statusIR3);
  Serial.println("}");
}

// ============================================================
// FUNGSI: Set posisi servo dengan validasi
// ============================================================
void setServo(int nomorServo, int sudut) {
  // Batasi sudut antara 0° hingga 180°
  sudut = constrain(sudut, 0, 180);

  if (nomorServo == 1) {
    posServo1 = sudut;
    servo1.write(sudut);
  } else if (nomorServo == 2) {
    posServo2 = sudut;
    servo2.write(sudut);
  } else if (nomorServo == 3) {
    posServo3 = sudut;
    servo3.write(sudut);
  }
}

// ============================================================
// FUNGSI: Parsing perintah servo dari Raspberry Pi
// Format: "SV1:90", "SV2:0", "SV3:45"
// ============================================================
void prosesPerintahServo(String perintah) {
  perintah.trim();  // Hapus whitespace/newline

  // Cek apakah dimulai dengan "SV"
  if (perintah.startsWith("SV")) {
    // Ambil nomor servo (karakter ke-2)
    int nomorServo = perintah.charAt(2) - '0';

    // Cari posisi titik dua
    int posKolom = perintah.indexOf(':');
    if (posKolom != -1) {
      // Ambil nilai sudut setelah titik dua
      int sudut = perintah.substring(posKolom + 1).toInt();

      // Set servo sesuai perintah
      setServo(nomorServo, sudut);
    }
  }
}

// ============================================================
// FUNGSI: Kontrol servo otomatis berdasarkan sensor IR
// ============================================================
void kontrolServoOtomatis() {
  // Servo 1 mengikuti sensor IR 1
  if (statusIR1 == 1 && posServo1 == 0) {
    setServo(1, 90);  // Buka servo 90° bila IR mendeteksi objek
  } else if (statusIR1 == 0 && posServo1 == 90) {
    setServo(1, 0);   // Tutup servo kembali bila objek menjauh
  }

  // Servo 2 mengikuti sensor IR 2
  if (statusIR2 == 1 && posServo2 == 0) {
    setServo(2, 90);
  } else if (statusIR2 == 0 && posServo2 == 90) {
    setServo(2, 0);
  }

  // Servo 3 mengikuti sensor IR 3
  if (statusIR3 == 1 && posServo3 == 0) {
    setServo(3, 90);
  } else if (statusIR3 == 0 && posServo3 == 90) {
    setServo(3, 0);
  }
}

// ============================================================
// SETUP: Inisialisasi awal
// ============================================================
void setup() {
  // Inisialisasi komunikasi serial dengan Raspberry Pi
  Serial.begin(115200);

  // --- Konfigurasi pin HC-SR04 ---
  pinMode(TRIG1, OUTPUT);
  pinMode(ECHO1, INPUT);
  pinMode(TRIG2, OUTPUT);
  pinMode(ECHO2, INPUT);
  pinMode(TRIG3, OUTPUT);
  pinMode(ECHO3, INPUT);

  // Pastikan TRIG dalam kondisi LOW di awal
  digitalWrite(TRIG1, LOW);
  digitalWrite(TRIG2, LOW);
  digitalWrite(TRIG3, LOW);

  // --- Konfigurasi pin E18-D80NK ---
  // INPUT_PULLUP: resistor pull-up internal aktif
  // Sensor NPN akan menarik pin ke LOW saat mendeteksi objek
  pinMode(IR1, INPUT_PULLUP);
  pinMode(IR2, INPUT_PULLUP);
  pinMode(IR3, INPUT_PULLUP);

  // --- Inisialisasi servo pada pin PWM ---
  servo1.attach(SERVO1_PIN);
  servo2.attach(SERVO2_PIN);
  servo3.attach(SERVO3_PIN);

  // Set semua servo ke posisi default 0°
  servo1.write(0);
  servo2.write(0);
  servo3.write(0);

  delay(500);  // Tunggu servo mencapai posisi awal

  // Kirim pesan siap ke Raspberry Pi
  Serial.println("{\"status\":\"SIAP\",\"perangkat\":\"Arduino Mega\"}");
}

// ============================================================
// LOOP UTAMA
// ============================================================
void loop() {
  unsigned long waktuSekarang = millis();

  // --- Baca perintah Serial dari Raspberry Pi ---
  while (Serial.available() > 0) {
    char karakter = (char)Serial.read();

    if (karakter == '\n') {
      // Perintah lengkap diterima
      perintahLengkap = true;
    } else {
      // Tambahkan karakter ke buffer
      bufferSerial += karakter;
    }
  }

  // Proses perintah jika ada
  if (perintahLengkap) {
    prosesPerintahServo(bufferSerial);
    bufferSerial = "";        // Reset buffer
    perintahLengkap = false;  // Reset flag
  }

  // --- Baca semua sensor dan kirim data setiap INTERVAL_KIRIM ms ---
  if (waktuSekarang - waktuTerakhir >= INTERVAL_KIRIM) {
    waktuTerakhir = waktuSekarang;

    // Baca sensor ultrasonik HC-SR04
    jarak1 = bacaJarakUltrasonik(TRIG1, ECHO1);
    jarak2 = bacaJarakUltrasonik(TRIG2, ECHO2);
    jarak3 = bacaJarakUltrasonik(TRIG3, ECHO3);

    // Baca sensor inframerah E18-D80NK
    statusIR1 = bacaSensorIR(IR1);
    statusIR2 = bacaSensorIR(IR2);
    statusIR3 = bacaSensorIR(IR3);

    // Kontrol servo otomatis berdasarkan sensor IR
    kontrolServoOtomatis();

    // Kirim data JSON ke Raspberry Pi
    kirimDataJSON();
  }
}
