// PC USB CDC -> paired radio. Select Arduino Leonardo in the Arduino IDE.
#if !defined(ARDUINO_AVR_LEONARDO)
#error Select Arduino Leonardo for this USB-to-Serial1 bridge.
#endif

void setup() {
  Serial.begin(57600);
  Serial1.begin(57600);
}

void loop() {
  while (Serial.available() && Serial1.availableForWrite()) {
    Serial1.write((uint8_t)Serial.read());
  }
}
