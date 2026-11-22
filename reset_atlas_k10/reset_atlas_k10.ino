#include <Wire.h>

#define ATLAS_EC_ADDR 0x64

String queryAtlas(const char* cmd, uint16_t waitMs = 350) {
  Wire.beginTransmission(ATLAS_EC_ADDR);
  Wire.write((const uint8_t*)cmd, strlen(cmd));
  Wire.endTransmission();
  delay(waitMs);

  Wire.requestFrom(ATLAS_EC_ADDR, 32);
  if (!Wire.available()) return "NO_I2C_REPLY";

  byte status = Wire.read(); // 1 = Success, 2 = Error, 254 = Pending, 255 = No Data
  String reply = "";
  while (Wire.available()) {
    char c = Wire.read();
    if (c == 0) break;
    reply += c;
  }
  return "[Status " + String(status) + "] " + reply;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  delay(1000);

  Serial.println("--- EZO-EC Diagnostics ---");
  Serial.println("Device Info : " + queryAtlas("i"));
  Serial.println("Before Clear: " + queryAtlas("Cal,?"));
  Serial.println("Clear Cal   : " + queryAtlas("Cal,clear"));
  Serial.println("Set K=10    : " + queryAtlas("K,10"));
  Serial.println("Verify K    : " + queryAtlas("K,?"));
  queryAtlas("O,EC,1");
  queryAtlas("O,S,1");
  Serial.println("--------------------------");
}

void loop() {
  Serial.println("Raw EC, Salinity: " + queryAtlas("R", 750));
  delay(750);
}
