// Tes sensor ultrasonik HC-SR04
const int PIN_TRIG = 9;
const int PIN_ECHO = 10;
const int PIN_LED  = LED_BUILTIN;

void setup() {
  Serial.begin(9600);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  Serial.println(F("=== Tes HC-SR04 ==="));
  Serial.println(F("Arahkan sensor ke dinding atau objek datar..."));
}

void loop() {
  // Kirim pulsa trigger 10 mikrodetik
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  // Ukur lama pulsa ECHO (timeout 30 ms, sekitar 5 m)
  unsigned long durasi = pulseIn(PIN_ECHO, HIGH, 30000UL);

  if (durasi == 0) {
    Serial.println(F("[GAGAL] Tidak ada echo (timeout)"));
    digitalWrite(PIN_LED, LOW);
  } else {
    float jarakCm = durasi * 0.0343 / 2.0;   // kecepatan suara 343 m/s

    Serial.print(F("Durasi: "));
    Serial.print(durasi);
    Serial.print(F(" us | Jarak: "));
    Serial.print(jarakCm, 1);
    Serial.println(F(" cm"));

    // LED menyala jika objek lebih dekat dari 20 cm
    digitalWrite(PIN_LED, jarakCm < 20.0 ? HIGH : LOW);
  }

  delay(300);
}