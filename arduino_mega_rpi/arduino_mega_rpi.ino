// Arduino Mega 2560 - Komunikasi Serial dengan Raspberry Pi 4
// Berdasarkan sketch_dec17a.ino:
//   3 tombol + 3 LED + 3 sensor IR E18-D80NK + 3 servo 360 derajat
//   + 3 sensor HC-SR04 (pengaman) + relay 5V
//
// Alur Kerja:
//   1. Tombol N ditekan ATAU perintah "PILIH:N" dari Raspberry Pi 4:
//      -> LED N nyala, sistem menunggu IR N maksimal 5 detik (MENUNGGU_IR)
//      - IR N mendeteksi benda -> servo N bekerja (MAJU -> TUNGGU -> KEMBALI), LED N mati
//      - 5 detik tanpa benda   -> batal, LED N mati
//      - Tombol N ditekan lagi atau perintah "BATAL:N" -> batal
//   2. Perintah "GERAK:N" dari Raspberry Pi 4:
//      -> Langsung menggerakkan servo N (MAJU -> TUNGGU -> KEMBALI) tanpa menunggu IR
//   3. Salah satu HC-SR04 mendeteksi benda <= 5.0 cm:
//      -> Semua perintah batal, servo berhenti (TERTUNDA/SIAGA), tombol & perintah RPi diabaikan, relay MATI.
//      -> Setelah 5 putaran kosong berturut-turut, sistem aman kembali & relay NYALA.
//
// Komunikasi Serial (Baud Rate: 115200):
//   Arduino -> RPi4 (JSON per baris, tiap 150 ms & saat ada event):
//     {"aman":1,"relay":1,"u":[-1.0,15.2,-1.0],"ir":[0,0,0],"btn":[0,0,0],"st":["SIAGA","SIAGA","SIAGA"],"evt":"SIAP"}
//   RPi4 -> Arduino (perintah diakhiri '\n'):
//     PILIH:1        -> Aktifkan kanal 1 menunggu IR (1=Anorganik, 2=Organik, 3=Kertas)
//     GERAK:1        -> Gerakkan servo kanal 1 langsung (MAJU->TUNGGU->KEMBALI)
//     BATAL:1        -> Batalkan status MENUNGGU_IR pada kanal 1
//     STATUS         -> Minta kirim status JSON segera

#include <Servo.h>

const byte JUMLAH = 3;          // jumlah kanal tombol-LED-IR-servo
const byte JUMLAH_US = 3;       // jumlah sensor ultrasonik

// ===== PIN (sesuai sketch_dec17a.ino) =====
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

// ===== SERVO 360 DERAJAT (urutan: servo 1, 2, 3) =====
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
Masukan tombol[JUMLAH];
Masukan ir[JUMLAH];

byte sensorAktif = 0;           // ultrasonik yang dibaca berikutnya
unsigned long waktuUltrasonik = 0;
float jarakTerakhir[JUMLAH_US] = {-1.0, -1.0, -1.0};
bool adaObjekPutaranIni = false;
byte hitungKosong = 0;
bool sistemAman = false;        // false sampai ultrasonik memastikan kosong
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

  Serial.print(F(",\"btn\":["));
  for (byte i = 0; i < JUMLAH; i++) {
    if (i > 0) Serial.print(',');
    Serial.print(tombol[i].stabil == LOW ? 1 : 0);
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

  Serial.print(F(",\"evt\":\""));
  if (evt != nullptr) {
    Serial.print(evt);
  }
  Serial.println(F("\"}"));
}

void kirimEventKanal(byte i, const char* aksi) {
  char evt[28];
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
  jarakTerakhir[sensorAktif] = jarak;

  if (jarak > 0 && jarak <= JARAK_DETEKSI) {
    bool sebelumnyaAman = sistemAman;
    adaObjekPutaranIni = true;
    hitungKosong = 0;
    sistemAman = false;
    relayNyala = false;
    digitalWrite(RELAY_PIN, RELAY_MATI);   // langsung matikan
    hentikanSemua();

    if (sebelumnyaAman) {
      char evt[24];
      snprintf(evt, sizeof(evt), "US%u_BAHAYA", (unsigned int)(sensorAktif + 1));
      kirimStatusJSON(evt);
    }
  }

  sensorAktif++;
  if (sensorAktif >= JUMLAH_US) {
    sensorAktif = 0;
    if (!adaObjekPutaranIni && !sistemAman) {
      hitungKosong++;
      if (hitungKosong >= BATAS_KOSONG) {
        sistemAman = true;
        relayNyala = true;
        digitalWrite(RELAY_PIN, RELAY_NYALA);
        kirimStatusJSON("SISTEM_AMAN");
      }
    }
    adaObjekPutaranIni = false;
  }
}

void jalankanKanal(byte i) {
  // Tombol & IR tetap dibaca walau sistem sedang diblokir
  bool berubahTombol = perbarui(tombol[i], DEBOUNCE_TOMBOL_MS);
  bool ditekan = berubahTombol && (tombol[i].stabil == LOW);
  bool berubahIR = perbarui(ir[i], DEBOUNCE_IR_MS);
  bool adaBenda = (ir[i].stabil == LOW);   // E18-D80NK: LOW = ada benda

  if (berubahIR && adaBenda && !(sistemAman && status[i] == MENUNGGU_IR)) {
    kirimEventKanal(i, "IR_TERDETEKSI");
  }

  if (!sistemAman) return;

  unsigned long lama = millis() - waktuMulai[i];

  switch (status[i]) {
    case SIAGA:
      if (ditekan) {
        gantiStatus(i, MENUNGGU_IR, PWM_DIAM[i]);
        digitalWrite(PIN_LED[i], HIGH);
        kirimEventKanal(i, "TOMBOL_MULAI");
      }
      break;

    case MENUNGGU_IR:
      if (ditekan) {
        selesai(i);
        kirimEventKanal(i, "TOMBOL_BATAL");
      } else if (lama >= BATAS_TUNGGU_IR_MS) {
        selesai(i);
        kirimEventKanal(i, "IR_TIMEOUT");
      } else if (adaBenda) {
        durasiKembali[i] = WAKTU_KEMBALI_MS[i];
        gantiStatus(i, MAJU, PWM_MAJU[i]);
        kirimEventKanal(i, "IR_MAJU");
      }
      break;

    case MAJU:
      if (lama >= WAKTU_DORONG_MS[i]) {
        gantiStatus(i, TUNGGU, PWM_DIAM[i]);
        kirimEventKanal(i, "TUNGGU");
      }
      break;

    case TUNGGU:
      if (lama >= WAKTU_TUNGGU_MS) {
        gantiStatus(i, KEMBALI, PWM_MUNDUR[i]);
        kirimEventKanal(i, "KEMBALI");
      }
      break;

    case KEMBALI:
      if (lama >= durasiKembali[i]) {
        selesai(i);
        kirimEventKanal(i, "SELESAI");
      }
      break;

    case TERTUNDA:     // sudah aman: pulang ke posisi awal
      gantiStatus(i, KEMBALI, PWM_MUNDUR[i]);
      kirimEventKanal(i, "LANJUT_KEMBALI");
      break;
  }
}

void prosesPerintahSerial(char* cmd) {
  // Trim spasi/CR di awal & akhir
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

  // Format: PILIH:<1-3>[:opsional]
  if (strncmp(cmd, "PILIH:", 6) == 0 && cmd[6] >= '1' && cmd[6] <= '3') {
    byte idx = (byte)(cmd[6] - '1');
    if (!sistemAman) {
      kirimEventKanal(idx, "TOLAK_TIDAK_AMAN");
      return;
    }
    if (status[idx] == SIAGA) {
      gantiStatus(idx, MENUNGGU_IR, PWM_DIAM[idx]);
      digitalWrite(PIN_LED[idx], HIGH);
      kirimEventKanal(idx, "RPI_PILIH");
    } else {
      kirimEventKanal(idx, "SIBUK");
    }
    return;
  }

  // Format: GERAK:<1-3>[:opsional]
  if (strncmp(cmd, "GERAK:", 6) == 0 && cmd[6] >= '1' && cmd[6] <= '3') {
    byte idx = (byte)(cmd[6] - '1');
    if (!sistemAman) {
      kirimEventKanal(idx, "TOLAK_TIDAK_AMAN");
      return;
    }
    if (status[idx] == SIAGA) {
      digitalWrite(PIN_LED[idx], HIGH);
      durasiKembali[idx] = WAKTU_KEMBALI_MS[idx];
      gantiStatus(idx, MAJU, PWM_MAJU[idx]);
      kirimEventKanal(idx, "RPI_GERAK");
    } else {
      kirimEventKanal(idx, "SIBUK");
    }
    return;
  }

  // Format: BATAL:<1-3>
  if (strncmp(cmd, "BATAL:", 6) == 0 && cmd[6] >= '1' && cmd[6] <= '3') {
    byte idx = (byte)(cmd[6] - '1');
    if (status[idx] == MENUNGGU_IR) {
      selesai(idx);
      kirimEventKanal(idx, "RPI_BATAL");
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
        // Overflow: reset buffer agar tidak memproses perintah terpotong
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
    siapkanMasukan(tombol[i], PIN_TOMBOL[i]);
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
  for (byte i = 0; i < JUMLAH; i++) {
    jalankanKanal(i);
  }

  if (millis() - waktuTelemetri >= INTERVAL_TELEMETRI_MS) {
    waktuTelemetri = millis();
    kirimStatusJSON("");
  }
}
