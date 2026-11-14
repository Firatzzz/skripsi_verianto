// Tes sensor inframerah E18-D80NK (NPN, aktif LOW)
const int PIN_SENSOR = 2;
const int PIN_LED    = LED_BUILTIN;   // LED di pin 13

int statusTerakhir = -1;
unsigned long jumlahDeteksi = 0;

void setup() {
  Serial.begin(9600);
  pinMode(PIN_SENSOR, INPUT_PULLUP);  // wajib pullup untuk output NPN
  pinMode(PIN_LED, OUTPUT);
  Serial.println(F("=== Tes E18-D80NK ==="));
  Serial.println(F("Dekatkan/jauhkan tangan di depan sensor..."));
}

void loop() {
  int status = digitalRead(PIN_SENSOR);

  if (status != statusTerakhir) {          // hanya cetak saat berubah
    statusTerakhir = status;

    if (status == LOW) {
      jumlahDeteksi++;
      digitalWrite(PIN_LED, HIGH);
      Serial.print(F("[TERDETEKSI] objek ada | total: "));
      Serial.println(jumlahDeteksi);
    } else {
      digitalWrite(PIN_LED, LOW);
      Serial.println(F("[KOSONG] tidak ada objek"));
    }
  }
  delay(20);  // debounce sederhana
}