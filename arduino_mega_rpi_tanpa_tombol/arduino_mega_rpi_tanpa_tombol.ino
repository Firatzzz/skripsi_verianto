// Arduino Mega 2560 - Komunikasi Serial dengan Raspberry Pi 4 (Versi Tanpa Tombol + Antrian FIFO)
// Berdasarkan sketch_dec17a.ino (tanpa PIN_TOMBOL):
//   3 LED indikator ultrasonik + 3 sensor IR E18-D80NK + 3 servo 360 derajat
//   + 3 sensor HC-SR04 (pengaman) + relay 5V (konveyor)
//
// Alur Kerja:
//   1. Pengaman Ultrasonik (HC-SR04 #1, #2, #3):
//      - Jika ADA satupun sensor ultrasonik mendeteksi benda <= 5.0 cm:
//          * Sistem TIDAK dijalankan (relay MATI -> konveyor berhenti, servo berhenti/TERTUNDA).
//          * LED menyala sesuai sensor ultrasonik yang mendeteksi benda:
//            US1 mendeteksi -> LED 1 NYALA, US2 -> LED 2 NYALA, US3 -> LED 3 NYALA.
//      - Jika TIDAK ADA benda di depan ketiga sensor ultrasonik (setelah BATAS_KOSONG putaran):
//          * Semua LED MATI.
//          * Relay NYALA untuk menjalankan konveyor.
//          * Sistem siap menerima kode deteksi dari Raspberry Pi 4.
//   2. Antrian FIFO (Pertama Masuk, Pertama Dilayani):
//      - Raspberry Pi 4 mengirim kode:
//          1 = ORGANIK   -> Servo 1 & IR 1
//          2 = ANORGANIK -> Servo 2 & IR 2
//          3 = KERTAS    -> Servo 3 & IR 3
//      - Semua kode masuk disimpan ke antrian FIFO (contoh masuk: 2, 1, 3).
//      - Sistem memprioritaskan kode paling depan lebih dulu (2 -> selesai -> 1 -> selesai -> 3).
//      - Saat kode N sedang aktif dilayani, Arduino menunggu sensor IR N mendeteksi benda,
//        lalu menggerakkan Servo N (MAJU -> TUNGGU -> KEMBALI), kemudian lanjut ke kode berikutnya.
//
// Komunikasi Serial (Baud Rate: 115200):
//   RPi4 -> Arduino (diakhiri '\n'):
//     "1", "2", "3" (atau "KODE:1" / "PILIH:1") -> Masukkan kode ke antrian FIFO
//     "RESET" / "BATAL"                         -> Kosongkan antrian & hentikan tunggu IR
//     "STATUS"                                  -> Minta kirim JSON status segera
//   Arduino -> RPi4 (JSON per baris):
//     {"aman":1,"relay":1,"u":[-1.0,-1.0,-1.0],"ir":[0,0,0],"st":["SIAGA","MENUNGGU_IR","SIAGA"],"aktif":2,"antrian":[1,3],"evt":"ANTRI_3"}

#include <Servo.h>

const byte JUMLAH = 3;          // jumlah kanal LED-IR-servo
const byte JUMLAH_US = 3;       // jumlah sensor ultrasonik

// ===== PIN (tanpa PIN_TOMBOL, sesuai sketch_dec17a.ino) =====
const byte PIN_LED[JUMLAH]     = {26, 27, 28};
const byte PIN_IR[JUMLAH]      = {30, 31, 32};  // sinyal E18-D80NK
const byte PIN_SERVO[JUMLAH]   = {9, 10, 11};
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

// ===== SERVO 360 DERAJAT (urutan: servo 1, 2, 3) =====
const int PWM_DIAM[JUMLAH]   = {1500, 1500, 1500};  // ubah 1480-1520 jika masih merayap
const int PWM_MAJU[JUMLAH]   = {1250, 1250, 1250};
const int PWM_MUNDUR[JUMLAH] = {1750, 1750, 1750};
const unsigned long WAKTU_DORONG_MS[JUMLAH]  = {950, 950, 950};  // ~270 derajat
const unsigned long WAKTU_KEMBALI_MS[JUMLAH] = {860, 860, 860};
const unsigned long WAKTU_TUNGGU_MS = 1000;

// ===== IR & ANTRIAN FIFO =====
const unsigned long DEBOUNCE_IR_MS = 10;
const byte KAPASITAS_ANTRIAN = 20;

// ===== KOMUNIKASI SERIAL =====
const unsigned long BAUD_RATE = 115200;
const unsigned long INTERVAL_TELEMETRI_MS = 150;
const byte UKURAN_BUFFER_CMD = 48;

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
Masukan ir[JUMLAH];

// Antrian FIFO kode deteksi (1=Organik, 2=Anorganik, 3=Kertas)
byte antrian[KAPASITAS_ANTRIAN];
byte antrianHead = 0;
byte antrianTail = 0;
byte antrianCount = 0;
byte kodeAktif = 0;             // 0 = tidak ada yang sedang diproses, 1..3 = kode aktif

byte sensorAktif = 0;           // ultrasonik yang dibaca berikutnya
unsigned long waktuUltrasonik = 0;
float jarakTerakhir[JUMLAH_US] = {-1.0, -1.0, -1.0};
bool usTerdeteksi[JUMLAH_US] = {false, false, false};
bool adaObjekPutaranIni = false;
byte hitungKosong = 0;
bool sistemAman = false;        // false sampai ultrasonik memastikan semua kosong
bool relayNyala = false;

unsigned long waktuTelemetri = 0;
char bufferPerintah[UKURAN_BUFFER_CMD];
byte panjangPerintah = 0;

const char* namaStatus(Status s) {
  switch (s) {
    case SIAGA:       return "SIAGA";
    case MENUNGGU_IR: return "MENUNGGU_IR";
    case MAJU:        return "MAJU";
    case TUNGGU:      return "TUNGGU";
    case KEMBALI:     return "KEMBALI";
    case TERTUNDA:    return "TERTUNDA";
    default:          return "TIDAK_DIKETAHUI";
  }
}

void kirimStatusJSON(const char* evt) {
  Serial.print(F("{\"aman\":"));
  Serial.print(sistemAman ? 1 : 0);
  Serial.print(F(",\"relay\":"));
  Serial.print(relayNyala ? 1 : 0);

  Serial.print(F(",\"u\":["));
  for (byte i = 0; i < JUMLAH_US; i++) {
    if (i > 0) Serial.print(',');
    Serial.print(jarakTerakhir[i], 1);
  }
  Serial.print(']');

  Serial.print(F(",\"ir\":["));
  for (byte i = 0; i < JUMLAH; i++) {
    if (i > 0) Serial.print(',');
    Serial.print(ir[i].stabil == LOW ? 1 : 0);
  }
  Serial.print(']');

  Serial.print(F(",\"led\":["));
  for (byte i = 0; i < JUMLAH_US; i++) {
    if (i > 0) Serial.print(',');
    Serial.print((!sistemAman && usTerdeteksi[i]) ? 1 : 0);
  }
  Serial.print(']');

  Serial.print(F(",\"st\":["));
  for (byte i = 0; i < JUMLAH; i++) {
    if (i > 0) Serial.print(',');
    Serial.print('"');
    Serial.print(namaStatus(status[i]));
    Serial.print('"');
  }
  Serial.print(']');

  Serial.print(F(",\"aktif\":"));
  Serial.print(kodeAktif);

  Serial.print(F(",\"antrian\":["));
  for (byte i = 0; i < antrianCount; i++) {
    if (i > 0) Serial.print(',');
    byte pos = (antrianHead + i) % KAPASITAS_ANTRIAN;
    Serial.print(antrian[pos]);
  }
  Serial.print(']');

  Serial.print(F(",\"evt\":\""));
  if (evt != nullptr) {
    Serial.print(evt);
  }
  Serial.println(F("\"}"));
}

void kirimEventKanal(byte i, const char* aksi) {
  char evt[32];
  snprintf(evt, sizeof(evt), "K%u_%s", (unsigned int)(i + 1), aksi);
  kirimStatusJSON(evt);
}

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
  if (durasi == 0) return -1.0;        // tidak ada pantulan dekat
  return durasi * 0.0343 / 2.0;
}

void gantiStatus(byte i, Status baru, int pwm) {
  status[i] = baru;
  waktuMulai[i] = millis();
  servo[i].writeMicroseconds(pwm);
}

void matikanSemuaLED() {
  for (byte i = 0; i < JUMLAH; i++) {
    digitalWrite(PIN_LED[i], LOW);
  }
}

void perbaruiLEDUltrasonik() {
  for (byte i = 0; i < JUMLAH_US; i++) {
    digitalWrite(PIN_LED[i], usTerdeteksi[i] ? HIGH : LOW);
  }
}

// Hentikan servo yang sedang bergerak saat ultrasonik mendeteksi benda
void hentikanSemuaServo() {
  for (byte i = 0; i < JUMLAH; i++) {
    unsigned long lama = millis() - waktuMulai[i];

    switch (status[i]) {
      case MENUNGGU_IR:
        // Tetap simpan status MENUNGGU_IR agar lanjut menunggu saat konveyor aman lagi
        servo[i].writeMicroseconds(PWM_DIAM[i]);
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
  }
}

// Membaca satu sensor ultrasonik tiap giliran, tanpa delay()
void periksaUltrasonik() {
  if (millis() - waktuUltrasonik < JEDA_ANTAR_SENSOR) return;
  waktuUltrasonik = millis();

  float jarak = bacaJarak(sensorAktif);
  jarakTerakhir[sensorAktif] = jarak;

  bool terdeteksi = (jarak > 0 && jarak <= JARAK_DETEKSI);
  bool statusBerubah = (usTerdeteksi[sensorAktif] != terdeteksi);
  usTerdeteksi[sensorAktif] = terdeteksi;

  if (terdeteksi) {
    bool sebelumnyaAman = sistemAman;
    adaObjekPutaranIni = true;
    hitungKosong = 0;
    sistemAman = false;
    relayNyala = false;
    digitalWrite(RELAY_PIN, RELAY_MATI);   // matikan konveyor
    hentikanSemuaServo();
    perbaruiLEDUltrasonik();

    if (sebelumnyaAman || statusBerubah) {
      char evt[24];
      snprintf(evt, sizeof(evt), "US%u_HALANGAN", (unsigned int)(sensorAktif + 1));
      kirimStatusJSON(evt);
    }
  } else if (!sistemAman) {
    // Jika masih dalam kondisi terblokir, perbarui LED sesuai kondisi masing-masing US
    perbaruiLEDUltrasonik();
  }

  sensorAktif++;
  if (sensorAktif >= JUMLAH_US) {
    sensorAktif = 0;
    if (!adaObjekPutaranIni && !sistemAman) {
      hitungKosong++;
      if (hitungKosong >= BATAS_KOSONG) {
        sistemAman = true;
        relayNyala = true;
        matikanSemuaLED();                 // semua LED mati saat tidak ada halangan
        digitalWrite(RELAY_PIN, RELAY_NYALA);  // relay nyala jalankan konveyor
        kirimStatusJSON("SISTEM_AMAN");
      }
    }
    adaObjekPutaranIni = false;
  }
}

bool tambahAntrian(byte kode) {
  if (kode < 1 || kode > JUMLAH) return false;
  if (antrianCount >= KAPASITAS_ANTRIAN) return false;

  antrian[antrianTail] = kode;
  antrianTail = (antrianTail + 1) % KAPASITAS_ANTRIAN;
  antrianCount++;
  return true;
}

void kosongkanAntrian() {
  antrianHead = 0;
  antrianTail = 0;
  antrianCount = 0;
  if (kodeAktif != 0) {
    byte idx = kodeAktif - 1;
    if (status[idx] == MENUNGGU_IR) {
      gantiStatus(idx, SIAGA, PWM_DIAM[idx]);
      kodeAktif = 0;
    }
  }
}

void jalankanAntrianFIFO() {
  // Semua sensor IR tetap dibaca dan didebounce kontinu
  for (byte i = 0; i < JUMLAH; i++) {
    bool berubahIR = perbarui(ir[i], DEBOUNCE_IR_MS);
    if (berubahIR && ir[i].stabil == LOW) {
      bool akanLangsungMaju = (sistemAman && kodeAktif == (i + 1) && status[i] == MENUNGGU_IR);
      if (!akanLangsungMaju) {
        kirimEventKanal(i, "IR_ADA");
      }
    }
  }

  // Jika ada halangan ultrasonik, sistem tidak dijalankan
  if (!sistemAman) return;

  // Jika tidak ada kode yang sedang diproses, ambil kode paling depan dari antrian FIFO
  if (kodeAktif == 0 && antrianCount > 0) {
    kodeAktif = antrian[antrianHead];
    antrianHead = (antrianHead + 1) % KAPASITAS_ANTRIAN;
    antrianCount--;

    byte idx = kodeAktif - 1;
    gantiStatus(idx, MENUNGGU_IR, PWM_DIAM[idx]);
    kirimEventKanal(idx, "AKTIF_TUNGGU_IR");
  }

  if (kodeAktif == 0) return;

  byte idx = kodeAktif - 1;
  bool adaBenda = (ir[idx].stabil == LOW);  // E18-D80NK: LOW = ada benda
  unsigned long lama = millis() - waktuMulai[idx];

  switch (status[idx]) {
    case MENUNGGU_IR:
      if (adaBenda) {
        durasiKembali[idx] = WAKTU_KEMBALI_MS[idx];
        gantiStatus(idx, MAJU, PWM_MAJU[idx]);
        kirimEventKanal(idx, "IR_MAJU");
      }
      break;

    case MAJU:
      if (lama >= WAKTU_DORONG_MS[idx]) {
        gantiStatus(idx, TUNGGU, PWM_DIAM[idx]);
        kirimEventKanal(idx, "TUNGGU");
      }
      break;

    case TUNGGU:
      if (lama >= WAKTU_TUNGGU_MS) {
        gantiStatus(idx, KEMBALI, PWM_MUNDUR[idx]);
        kirimEventKanal(idx, "KEMBALI");
      }
      break;

    case KEMBALI:
      if (lama >= durasiKembali[idx]) {
        gantiStatus(idx, SIAGA, PWM_DIAM[idx]);
        kodeAktif = 0;  // Selesai, siap layani kode urutan berikutnya
        kirimEventKanal(idx, "SELESAI");
      }
      break;

    case TERTUNDA:     // Sudah aman kembali: selesaikan perjalanan pulang servo
      gantiStatus(idx, KEMBALI, PWM_MUNDUR[idx]);
      kirimEventKanal(idx, "LANJUT_KEMBALI");
      break;

    default:
      break;
  }
}

void terimaKodeDeteksi(byte kode) {
  if (!sistemAman) {
    kirimEventKanal(kode - 1, "TOLAK_TIDAK_AMAN");
    return;
  }

  if (tambahAntrian(kode)) {
    char evt[24];
    snprintf(evt, sizeof(evt), "ANTRI_%u", (unsigned int)kode);
    kirimStatusJSON(evt);
  } else {
    kirimStatusJSON("ANTRIAN_PENUH");
  }
}

void prosesPerintahSerial(char* cmd) {
  while (*cmd == ' ' || *cmd == '\t' || *cmd == '\r') cmd++;
  size_t len = strlen(cmd);
  while (len > 0 && (cmd[len - 1] == ' ' || cmd[len - 1] == '\t' || cmd[len - 1] == '\r')) {
    cmd[--len] = '\0';
  }
  if (len == 0) return;

  if (strcmp(cmd, "STATUS") == 0 || strcmp(cmd, "PING") == 0) {
    kirimStatusJSON("STATUS_REQ");
    return;
  }

  if (strcmp(cmd, "RESET") == 0 || strcmp(cmd, "BATAL") == 0) {
    kosongkanAntrian();
    kirimStatusJSON("ANTRIAN_RESET");
    return;
  }

  // Format langsung: "1", "2", "3" (atau "1:label")
  if (cmd[0] >= '1' && cmd[0] <= '3' && (cmd[1] == '\0' || cmd[1] == ':')) {
    terimaKodeDeteksi((byte)(cmd[0] - '0'));
    return;
  }

  // Format berawalan: "KODE:<1-3>" atau "PILIH:<1-3>"
  if (strncmp(cmd, "KODE:", 5) == 0 && cmd[5] >= '1' && cmd[5] <= '3') {
    terimaKodeDeteksi((byte)(cmd[5] - '0'));
    return;
  }
  if (strncmp(cmd, "PILIH:", 6) == 0 && cmd[6] >= '1' && cmd[6] <= '3') {
    terimaKodeDeteksi((byte)(cmd[6] - '0'));
    return;
  }

  // Format uji langsung aktuator: "TES:<1-3>" (tanpa tunggu IR, hanya saat aman & idle)
  if (strncmp(cmd, "TES:", 4) == 0 && cmd[4] >= '1' && cmd[4] <= '3') {
    byte kode = (byte)(cmd[4] - '0');
    byte idx = kode - 1;
    if (!sistemAman) {
      kirimEventKanal(idx, "TOLAK_TIDAK_AMAN");
    } else if (kodeAktif == 0 && status[idx] == SIAGA) {
      kodeAktif = kode;
      durasiKembali[idx] = WAKTU_KEMBALI_MS[idx];
      gantiStatus(idx, MAJU, PWM_MAJU[idx]);
      kirimEventKanal(idx, "TES_MAJU");
    } else {
      kirimEventKanal(idx, "SIBUK");
    }
    return;
  }

  kirimStatusJSON("CMD_TIDAK_DIKENAL");
}

void bacaSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      bufferPerintah[panjangPerintah] = '\0';
      prosesPerintahSerial(bufferPerintah);
      panjangPerintah = 0;
    } else if (c != '\r') {
      if (panjangPerintah < UKURAN_BUFFER_CMD - 1) {
        bufferPerintah[panjangPerintah++] = c;
      } else {
        panjangPerintah = 0;
      }
    }
  }
}

void setup() {
  Serial.begin(BAUD_RATE);

  digitalWrite(RELAY_PIN, RELAY_MATI);
  pinMode(RELAY_PIN, OUTPUT);
  relayNyala = false;

  for (byte i = 0; i < JUMLAH_US; i++) {
    pinMode(TRIG_PIN[i], OUTPUT);
    pinMode(ECHO_PIN[i], INPUT);
    digitalWrite(TRIG_PIN[i], LOW);
  }

  for (byte i = 0; i < JUMLAH; i++) {
    pinMode(PIN_LED[i], OUTPUT);
    digitalWrite(PIN_LED[i], LOW);
    siapkanMasukan(ir[i], PIN_IR[i]);
    servo[i].writeMicroseconds(PWM_DIAM[i]);
    servo[i].attach(PIN_SERVO[i]);
    servo[i].writeMicroseconds(PWM_DIAM[i]);
    status[i] = SIAGA;
  }

  kirimStatusJSON("SIAP");
}

void loop() {
  bacaSerial();
  periksaUltrasonik();
  jalankanAntrianFIFO();

  if (millis() - waktuTelemetri >= INTERVAL_TELEMETRI_MS) {
    waktuTelemetri = millis();
    kirimStatusJSON("");
  }
}
