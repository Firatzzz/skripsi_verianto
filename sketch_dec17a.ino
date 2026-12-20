// Arduino Mega 2560
// 3 tombol + 3 LED + 3 sensor IR E18-D80NK + 3 servo 360 derajat
// + 3 sensor HC-SR04 (pengaman) + relay 5V
//
// Tombol N ditekan -> LED N nyala, sistem menunggu IR N maksimal 5 detik
//   - IR N mendeteksi benda -> servo N bekerja, LED N mati setelah selesai
//   - 5 detik tanpa benda   -> batal, LED N mati
//   - tombol N ditekan lagi saat menunggu -> batal
// Salah satu HC-SR04 mendeteksi benda -> semua perintah batal,
// servo berhenti, tombol diabaikan, relay MATI.

#include <Servo.h>

const byte JUMLAH = 3;          // jumlah kanal tombol-LED-IR-servo
const byte JUMLAH_US = 3;       // jumlah sensor ultrasonik

// ===== PIN =====
const byte PIN_TOMBOL[JUMLAH] = {22, 23, 24};  // tombol ke GND
const byte PIN_LED[JUMLAH]    = {26, 27, 28};
const byte PIN_IR[JUMLAH]     = {30, 31, 32};  // sinyal E18-D80NK
const byte PIN_SERVO[JUMLAH]  = {9, 10, 11};
const byte TRIG_PIN[JUMLAH_US] = {2, 4, 6};
const byte ECHO_PIN[JUMLAH_US] = {3, 5, 7};
const byte RELAY_PIN = 8;

// ===== RELAY & ULTRASONIK =====
const byte RELAY_NYALA = LOW;   // modul aktif LOW. Jika terbalik, tukar LOW <-> HIGH
const byte RELAY_MATI  = HIGH;
const float JARAK_DETEKSI = 5.0;              // cm
const byte BATAS_KOSONG = 5;                  // putaran kosong sebelum sistem aktif lagi
const unsigned long JEDA_ANTAR_SENSOR = 40;   // ms, cegah gema saling mengganggu
const unsigned long TIMEOUT_ECHO = 3000UL;    // us (sekitar 50 cm)

// ===== SERVO (urutan: servo 1, 2, 3) =====
const int PWM_DIAM[JUMLAH]   = {1500, 1500, 1500};  // ubah 1480-1520 jika masih merayap
const int PWM_MAJU[JUMLAH]   = {1250, 1250, 1250};
const int PWM_MUNDUR[JUMLAH] = {1750, 1750, 1750};
const unsigned long WAKTU_DORONG_MS[JUMLAH]  = {950, 950, 950};  // ~270 derajat
const unsigned long WAKTU_KEMBALI_MS[JUMLAH] = {860, 860, 860};
const unsigned long WAKTU_TUNGGU_MS = 1000;

// ===== TOMBOL & IR =====
const unsigned long BATAS_TUNGGU_IR_MS = 5000;
const unsigned long DEBOUNCE_TOMBOL_MS = 50;
const unsigned long DEBOUNCE_IR_MS = 10;

struct Masukan {                // pembacaan digital dengan debounce
  byte pin;
  byte terakhir;
  byte stabil;
  unsigned long waktuBerubah;
};

// TERTUNDA = servo dihentikan pengaman, menunggu aman untuk pulang ke posisi awal
enum Status { SIAGA, MENUNGGU_IR, MAJU, TUNGGU, KEMBALI, TERTUNDA };

Servo servo[JUMLAH];
Status status[JUMLAH];
unsigned long waktuMulai[JUMLAH];
unsigned long durasiKembali[JUMLAH];
Masukan tombol[JUMLAH];
Masukan ir[JUMLAH];

byte sensorAktif = 0;           // ultrasonik yang dibaca berikutnya
unsigned long waktuUltrasonik = 0;
bool adaObjekPutaranIni = false;
byte hitungKosong = 0;
bool sistemAman = false;        // false sampai ultrasonik memastikan kosong

void siapkanMasukan(Masukan &m, byte pin) {
  m.pin = pin;
  pinMode(pin, INPUT_PULLUP);
  m.terakhir = digitalRead(pin);
  m.stabil = m.terakhir;
  m.waktuBerubah = millis();
}

// true hanya sekali, saat kondisi stabil berubah
bool perbarui(Masukan &m, unsigned long debounce) {
  byte bacaan = digitalRead(m.pin);
  if (bacaan != m.terakhir) {
    m.terakhir = bacaan;
    m.waktuBerubah = millis();
  }
  if (bacaan != m.stabil && millis() - m.waktuBerubah >= debounce) {
    m.stabil = bacaan;
    return true;
  }
  return false;
}

float bacaJarak(byte i) {
  digitalWrite(TRIG_PIN[i], LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN[i], HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN[i], LOW);

  unsigned long durasi = pulseIn(ECHO_PIN[i], HIGH, TIMEOUT_ECHO);
  if (durasi == 0) return -1;        // tidak ada pantulan dekat
  return durasi * 0.0343 / 2.0;
}

void gantiStatus(byte i, Status baru, int pwm) {
  status[i] = baru;
  waktuMulai[i] = millis();
  servo[i].writeMicroseconds(pwm);
}

void selesai(byte i) {
  gantiStatus(i, SIAGA, PWM_DIAM[i]);
  digitalWrite(PIN_LED[i], LOW);
}

// Dipanggil saat ultrasonik mendeteksi benda
void hentikanSemua() {
  for (byte i = 0; i < JUMLAH; i++) {
    unsigned long lama = millis() - waktuMulai[i];

    switch (status[i]) {
      case MENUNGGU_IR:
        selesai(i);
        break;

      case MAJU:       // pulang sebanding dengan jarak yang sudah ditempuh
        lama = min(lama, WAKTU_DORONG_MS[i]);
        durasiKembali[i] = lama * WAKTU_KEMBALI_MS[i] / WAKTU_DORONG_MS[i];
        gantiStatus(i, TERTUNDA, PWM_DIAM[i]);
        break;

      case TUNGGU:     // durasiKembali masih penuh
        gantiStatus(i, TERTUNDA, PWM_DIAM[i]);
        break;

      case KEMBALI:    // simpan sisa perjalanan pulang
        durasiKembali[i] -= min(lama, durasiKembali[i]);
        gantiStatus(i, TERTUNDA, PWM_DIAM[i]);
        break;

      default:
        break;
    }
    digitalWrite(PIN_LED[i], LOW);
  }
}

// Membaca satu sensor tiap giliran, tanpa delay()
void periksaUltrasonik() {
  if (millis() - waktuUltrasonik < JEDA_ANTAR_SENSOR) return;
  waktuUltrasonik = millis();

  float jarak = bacaJarak(sensorAktif);
  if (jarak > 0 && jarak <= JARAK_DETEKSI) {
    adaObjekPutaranIni = true;
    hitungKosong = 0;
    sistemAman = false;
    digitalWrite(RELAY_PIN, RELAY_MATI);   // langsung matikan
    hentikanSemua();
  }

  sensorAktif++;
  if (sensorAktif >= JUMLAH_US) {
    sensorAktif = 0;
    if (!adaObjekPutaranIni && !sistemAman) {
      hitungKosong++;
      if (hitungKosong >= BATAS_KOSONG) {
        sistemAman = true;
        digitalWrite(RELAY_PIN, RELAY_NYALA);
      }
    }
    adaObjekPutaranIni = false;
  }
}

void jalankanKanal(byte i) {
  // Tombol & IR tetap dibaca walau sistem sedang diblokir
  bool ditekan = perbarui(tombol[i], DEBOUNCE_TOMBOL_MS) && tombol[i].stabil == LOW;
  perbarui(ir[i], DEBOUNCE_IR_MS);
  bool adaBenda = (ir[i].stabil == LOW);   // E18-D80NK: LOW = ada benda

  if (!sistemAman) return;

  unsigned long lama = millis() - waktuMulai[i];

  switch (status[i]) {
    case SIAGA:
      if (ditekan) {
        gantiStatus(i, MENUNGGU_IR, PWM_DIAM[i]);
        digitalWrite(PIN_LED[i], HIGH);
      }
      break;

    case MENUNGGU_IR:
      if (ditekan || lama >= BATAS_TUNGGU_IR_MS) {
        selesai(i);
      } else if (adaBenda) {
        Serial.print("Sensor IR ");
        Serial.print(i + 1);
        Serial.println(" mendeteksi objek");
        durasiKembali[i] = WAKTU_KEMBALI_MS[i];
        gantiStatus(i, MAJU, PWM_MAJU[i]);
      }
      break;

    case MAJU:
      if (lama >= WAKTU_DORONG_MS[i]) gantiStatus(i, TUNGGU, PWM_DIAM[i]);
      break;

    case TUNGGU:
      if (lama >= WAKTU_TUNGGU_MS) gantiStatus(i, KEMBALI, PWM_MUNDUR[i]);
      break;

    case KEMBALI:
      if (lama >= durasiKembali[i]) selesai(i);
      break;

    case TERTUNDA:     // sudah aman: pulang ke posisi awal
      gantiStatus(i, KEMBALI, PWM_MUNDUR[i]);
      break;
  }
}

void setup() {
  Serial.begin(9600);

  digitalWrite(RELAY_PIN, RELAY_MATI);
  pinMode(RELAY_PIN, OUTPUT);

  for (byte i = 0; i < JUMLAH_US; i++) {
    pinMode(TRIG_PIN[i], OUTPUT);
    pinMode(ECHO_PIN[i], INPUT);
    digitalWrite(TRIG_PIN[i], LOW);
  }

  for (byte i = 0; i < JUMLAH; i++) {
    pinMode(PIN_LED[i], OUTPUT);
    digitalWrite(PIN_LED[i], LOW);
    siapkanMasukan(tombol[i], PIN_TOMBOL[i]);
    siapkanMasukan(ir[i], PIN_IR[i]);
    servo[i].writeMicroseconds(PWM_DIAM[i]);
    servo[i].attach(PIN_SERVO[i]);
    servo[i].writeMicroseconds(PWM_DIAM[i]);
    status[i] = SIAGA;
  }
}

void loop() {
  periksaUltrasonik();
  for (byte i = 0; i < JUMLAH; i++) jalankanKanal(i);
}
