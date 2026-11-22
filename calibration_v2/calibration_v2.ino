#include <Wire.h>

#define ATLAS_EC_ADDR 0x64
unsigned long lastReadMs = 0;

void sendAtlasCommand(String cmd, uint16_t waitMs) {
  cmd.trim();
  if (cmd.length() == 0) return;

  Wire.beginTransmission(ATLAS_EC_ADDR);
  Wire.write((const uint8_t*)cmd.c_str(), cmd.length());
  Wire.endTransmission();
  delay(waitMs);

  Wire.requestFrom(ATLAS_EC_ADDR, 32);
  if (Wire.available()) {
    byte status = Wire.read();
    if (status == 254) { // Still processing
      delay(350);
      Wire.requestFrom(ATLAS_EC_ADDR, 32);
      if (Wire.available()) status = Wire.read();
    }
    String reply = "";
    while (Wire.available()) {
      char c = Wire.read();
      if (c == 0) break;
      reply += c;
    }
    Serial.print("[Status "); Serial.print(status); Serial.print("] ");
    Serial.println(reply.length() > 0 ? reply : "OK");
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  delay(1000);
  Serial.println("Live Monitor + Calibration Ready (115200 baud).");
  Serial.println("Commands: Cal,dry | Cal,low,12880 | Cal,high,150000 | Cal,?");
}

void loop() {
  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    if (input.length() > 0) {
      Serial.print("> Sending: ");
      Serial.println(input);
      uint16_t wait = (input.startsWith("Cal") || input.startsWith("cal")) ? 950 : 350;
      sendAtlasCommand(input, wait);
      lastReadMs = millis();
    }
  }

  if (millis() - lastReadMs >= 2500) {
    lastReadMs = millis();
    Serial.print("Live EC, Salinity: ");
    sendAtlasCommand("R", 750);
  }
}
