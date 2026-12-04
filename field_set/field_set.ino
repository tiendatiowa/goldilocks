#include <WiFiS3.h>
#include <Wire.h>
#include <RTC.h>
#include <DFRobot_RGBLCD1602.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Adafruit_NeoPixel.h>
#include <SPI.h>
#include <SD.h>
#include <EEPROM.h>

// =============================================================
// 1. CONFIGURATION & CONSTANTS
// =============================================================
const float SENSOR_OFFSET_CM = 35.56; // Fixed 14" height above water surface

// Goldilocks Target Ranges (Salinity is customizable via Settings & config.txt)
float salMin = 15.0, salMax = 30.0; // ppt (default fallback: 15.0 - 30.0)
const float TEMP_MIN  = 10.0, TEMP_MAX  = 25.0; // °C
const float DEPTH_MIN = 10.0, DEPTH_MAX = 80.0; // cm

// Data Logging & Persistence Configurations
const int MAX_HISTORY = 150;          // Rolling graph history (5 mins @ 1 sample / 2 sec)
const int SD_CS_PIN   = 2;            // Verified Chip Select pin on Expansion Shield v7.1
const char* LOG_FILENAME     = "data.csv";
const char* CONFIG_FILENAME  = "config.txt";
const char* RESTART_FILENAME = "restarts.txt";

// EEPROM Layout for Restart Counter (survives brownouts even if SD is removed)
const uint32_t EEPROM_MAGIC = 0x474C4431; // "GLD1"
const int EEPROM_MAGIC_ADDR = 0;
const int EEPROM_COUNT_ADDR = 4;

const float ZERO_VOLTAGE = 0.52; // Measured dry voltage in air

// Pin & I2C Definitions
#define RGB_PIN 3
#define ONE_WIRE_BUS 5
#define TRIG_PIN 6
#define ECHO_PIN 7
#define PRESSURE_PIN A1
#define ATLAS_EC_ADDR 0x64       // Atlas EZO-EC I2C address (solid blue LED)

// MicroSD & System State Variables
bool sdOK = false;
int sdSampleCount = 0;
uint32_t restartCount = 0;
unsigned long logIntervalSec = 2; // Default fallback: 2 seconds (overridden by config.txt)

// Hardware Instances
Adafruit_NeoPixel rgbLed(1, RGB_PIN, NEO_GRB + NEO_KHZ800);
DFRobot_RGBLCD1602 lcd(0x6B, 16, 2); 
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature tempSensor(&oneWire);
WiFiServer server(80);

// Live Sensor Readings
float tempC = 0.0;
float calculatedDepthCm = 0.0;
float estimatedSalinity = 0.0;
float atlasEC_uS = 0.0;
float lastValidDepthCm = 20.0; // Default fallback depth

// Non-blocking Atlas EZO-EC State
bool ecConversionPending = false;
unsigned long ecRequestStartMs = 0;

// Goldilocks Status
bool salinityOK = false;
bool tempOK = false;
bool depthOK = false;
bool isGoldilocks = false;
int passedCount = 0;
String statusLine2 = "";

// Rolling Time Series Memory (for live Canvas chart)
float salHistory[MAX_HISTORY];
int historyCount = 0;
bool timestampSet = false;

// Timing Controls
unsigned long lastSensorRead = 0; // 2-second sensor poll + live chart update
unsigned long lastFieldLog = 0;   // Configurable SD logger (default 2s, field 600s)
unsigned long lastPageSwitch = 0;
int lcdPage = 0;

// Function Declarations
void sendAtlasCommand(const char* cmd);
void setupAtlasEC();
void triggerAtlasReading();
void updateAtlasSalinity();
void initRestartCounter();
void writeRestartCount(uint32_t count);
void loadConfigFromSD();
void saveConfigToSD();
void resetAllLoggedData();
String formatIntervalLabel(unsigned long sec);
void readSensors();
float readSubmersibleDepthCm();
void evaluateHabitat();
void updateStatusLED();
void updateLCDScreen();
void recordDataHistory();
void recordFieldSample();
void handleWebDashboard();
void sendMainPage(WiFiClient& client);
void sendSettingsPage(WiFiClient& client);

// =============================================================
// 2. SETUP
// =============================================================
void setup() {
  Serial.begin(115200);
  Wire.begin();

  // Initialize Uno R4 Native Real-Time Clock
  RTC.begin();

  rgbLed.begin();
  rgbLed.setBrightness(120);
  rgbLed.show();

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  tempSensor.begin();
  tempSensor.setWaitForConversion(false); // Async mode to prevent Wi-Fi latency
  tempSensor.requestTemperatures();       // Initial conversion trigger

  // Configure Atlas EZO-EC output format (preserves saved K=10 & calibration)
  setupAtlasEC();
  triggerAtlasReading();

  lcd.init();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Goldilocks Pod");
  lcd.setCursor(0, 1);
  lcd.print("Starting SD & AP...");

  // Set hardware SPI SS pin (Pin 10) to OUTPUT HIGH for ARM SPI bus stability
  pinMode(10, OUTPUT);
  digitalWrite(10, HIGH);

  // Initialize MicroSD Card Module on Pin 2
  if (SD.begin(SD_CS_PIN)) {
    sdOK = true;
    Serial.println("SD Card Initialized Successfully on Pin 2!");

    // Load saved recording interval & salinity thresholds (falls back to defaults)
    loadConfigFromSD();

    // Create CSV file and header if file doesn't exist
    if (!SD.exists(LOG_FILENAME)) {
      File logFile = SD.open(LOG_FILENAME, FILE_WRITE);
      if (logFile) {
        logFile.println("Sample_ID,Unix_Timestamp,Time_Synced,Temperature_C,Salinity_ppt,Depth_cm");
        logFile.close();
      }
    } else {
      // Resume ID count after reboot by counting existing rows
      File logFile = SD.open(LOG_FILENAME, FILE_READ);
      if (logFile) {
        int lines = 0;
        while (logFile.available()) {
          if (logFile.read() == '\n') lines++;
        }
        logFile.close();
        if (lines > 0) sdSampleCount = lines - 1; // Exclude header line
      }
    }
  } else {
    Serial.println("SD Card Initialization Failed! Using default settings.");
  }

  // Track boot / power-loss restarts (EEPROM + SD backup)
  initRestartCounter();

  WiFi.beginAP("Goldilocks-Pod");
  server.begin();

  lcd.setCursor(0, 1);
  lcd.print("IP: 192.168.4.1 ");
  delay(2000);
  lcd.clear();
}

// =============================================================
// 3. MAIN LOOP
// =============================================================
void loop() {
  unsigned long currentMillis = millis();

  // 0. Poll for completed Atlas EZO-EC I2C conversion (non-blocking)
  updateAtlasSalinity();

  // 1. Read, Evaluate Sensors & Update Live Chart (Every 2 Seconds)
  if (currentMillis - lastSensorRead >= 2000) {
    lastSensorRead = currentMillis;
    readSensors();
    evaluateHabitat();
    updateStatusLED();
    recordDataHistory();
  }

  // 2. Store Long-Term Sample to MicroSD (Configurable Interval: default 2s, field 600s)
  if (currentMillis - lastFieldLog >= (logIntervalSec * 1000UL)) {
    lastFieldLog = currentMillis;
    recordFieldSample();
  }

  // 3. Rotate LCD Display Pages (Every 2 Seconds)
  if (currentMillis - lastPageSwitch >= 2000) {
    lastPageSwitch = currentMillis;
    updateLCDScreen();
  }

  // 4. Serve Wi-Fi Requests
  handleWebDashboard();
}

// =============================================================
// 4. PERSISTENCE & SETTINGS HELPERS
// =============================================================

void initRestartCounter() {
  uint32_t magic = 0;
  EEPROM.get(EEPROM_MAGIC_ADDR, magic);

  if (magic == EEPROM_MAGIC) {
    EEPROM.get(EEPROM_COUNT_ADDR, restartCount);
    restartCount++; // Increment on every boot after initial setup
  } else {
    EEPROM.put(EEPROM_MAGIC_ADDR, EEPROM_MAGIC);
    restartCount = 0;
    if (sdOK && SD.exists(RESTART_FILENAME)) {
      File f = SD.open(RESTART_FILENAME, FILE_READ);
      if (f) {
        restartCount = (uint32_t)f.parseInt() + 1;
        f.close();
      }
    }
  }

  writeRestartCount(restartCount);
  Serial.print("Boot Restart Count: ");
  Serial.println(restartCount);
}

void writeRestartCount(uint32_t count) {
  restartCount = count;
  EEPROM.put(EEPROM_MAGIC_ADDR, EEPROM_MAGIC);
  EEPROM.put(EEPROM_COUNT_ADDR, restartCount);

  if (sdOK) {
    if (SD.exists(RESTART_FILENAME)) SD.remove(RESTART_FILENAME);
    File f = SD.open(RESTART_FILENAME, FILE_WRITE);
    if (f) {
      f.println(restartCount);
      f.close();
    }
  }
}

void loadConfigFromSD() {
  logIntervalSec = 2; // Fallback default: 2 seconds
  salMin = 15.0;      // Fallback default: 15.0 ppt
  salMax = 30.0;      // Fallback default: 30.0 ppt
  if (!sdOK) return;

  if (SD.exists(CONFIG_FILENAME)) {
    File f = SD.open(CONFIG_FILENAME, FILE_READ);
    if (f) {
      long val = f.parseInt();
      if (val >= 2 && val <= 86400) {
        logIntervalSec = (unsigned long)val;
      }

      if (f.available()) {
        float parsedMin = f.parseFloat();
        float parsedMax = f.parseFloat();
        if (parsedMin >= 0.0 && parsedMax > parsedMin && parsedMax <= 50.0) {
          salMin = parsedMin;
          salMax = parsedMax;
        }
      }
      f.close();
    }
  } else {
    saveConfigToSD();
  }

  Serial.print("Loaded Config -> Interval: ");
  Serial.print(logIntervalSec);
  Serial.print("s | Sal Range: ");
  Serial.print(salMin, 1);
  Serial.print(" - ");
  Serial.print(salMax, 1);
  Serial.println(" ppt");
}

void saveConfigToSD() {
  if (logIntervalSec < 2) logIntervalSec = 2;
  if (logIntervalSec > 86400) logIntervalSec = 86400;
  lastFieldLog = millis(); // Reset timer cleanly to new interval

  if (sdOK) {
    if (SD.exists(CONFIG_FILENAME)) SD.remove(CONFIG_FILENAME);
    File f = SD.open(CONFIG_FILENAME, FILE_WRITE);
    if (f) {
      f.println(logIntervalSec);
      f.println(salMin, 2);
      f.println(salMax, 2);
      f.close();
    }
  }

  Serial.print("Saved Config -> Interval: ");
  Serial.print(logIntervalSec);
  Serial.print("s | Sal Range: ");
  Serial.print(salMin, 1);
  Serial.print(" - ");
  Serial.print(salMax, 1);
  Serial.println(" ppt");
}

void resetAllLoggedData() {
  sdSampleCount = 0;
  historyCount = 0;

  if (sdOK) {
    if (SD.exists(LOG_FILENAME)) {
      SD.remove(LOG_FILENAME);
    }
    File logFile = SD.open(LOG_FILENAME, FILE_WRITE);
    if (logFile) {
      logFile.println("Sample_ID,Unix_Timestamp,Time_Synced,Temperature_C,Salinity_ppt,Depth_cm");
      logFile.close();
    }
  }
  Serial.println("All logged CSV data cleared and reset.");
}

String formatIntervalLabel(unsigned long sec) {
  if (sec % 60 == 0 && sec >= 60) {
    unsigned long mins = sec / 60;
    return String(mins) + (mins == 1 ? " min" : " mins");
  }
  return String(sec) + "s";
}

// =============================================================
// 5. SENSOR & HARDWARE MODULES
// =============================================================

void sendAtlasCommand(const char* cmd) {
  Wire.beginTransmission((uint8_t)ATLAS_EC_ADDR);
  Wire.write((const uint8_t*)cmd, strlen(cmd));
  Wire.endTransmission();
}

void setupAtlasEC() {
  // Set output strictly to "EC,Salinity" without erasing saved K=10 or calibration
  sendAtlasCommand("O,EC,1");
  delay(300);
  sendAtlasCommand("O,TDS,0");
  delay(300);
  sendAtlasCommand("O,S,1");
  delay(300);
  sendAtlasCommand("O,SG,0");
  delay(300);
}

void triggerAtlasReading() {
  if (!ecConversionPending) {
    sendAtlasCommand("R");
    ecConversionPending = true;
    ecRequestStartMs = millis();
  }
}

void updateAtlasSalinity() {
  if (!ecConversionPending || (millis() - ecRequestStartMs < 750UL)) {
    return;
  }

  ecConversionPending = false;
  Wire.requestFrom((uint8_t)ATLAS_EC_ADDR, (uint8_t)32);

  if (!Wire.available()) return;

  byte status = Wire.read(); // 1 = Success
  if (status != 1) return;

  char buf[32];
  byte idx = 0;
  while (Wire.available() && idx < sizeof(buf) - 1) {
    char c = Wire.read();
    if (c == 0) break;
    buf[idx++] = c;
  }
  buf[idx] = '\0';

  char* ecToken  = strtok(buf, ",");
  char* salToken = strtok(NULL, ",");

  if (ecToken && salToken) {
    atlasEC_uS = atof(ecToken);
    if (atlasEC_uS < 25.0) {
      estimatedSalinity = 0.0;
    } else {
      float sal = atof(salToken);
      estimatedSalinity = (sal >= 0.0) ? sal : 0.0;
    }
  }
}

void readSensors() {
  // 1. Read Temperature (°C) - Async
  tempC = tempSensor.getTempCByIndex(0);
  tempSensor.requestTemperatures();

  // 2. Read Submersible Pressure Depth Sensor on A1
  calculatedDepthCm = readSubmersibleDepthCm();

  // 3. Trigger next Atlas EZO-EC Salinity reading (collected in updateAtlasSalinity)
  triggerAtlasReading();
}

float readSubmersibleDepthCm() {
  int rawADC = analogRead(PRESSURE_PIN);
  float voltage = rawADC * (5.0 / 1023.0); 
  float depthCm;

  if (voltage <= ZERO_VOLTAGE) {
    depthCm = 0.0;
  } else {
    depthCm = ((voltage - ZERO_VOLTAGE) / (2.40 - ZERO_VOLTAGE)) * 500.0;
  }
  return depthCm;
}

void evaluateHabitat() {
  Serial.print("Temp = ");
  Serial.print(tempC);
  Serial.print(" C; Depth = ");
  Serial.print(calculatedDepthCm);
  Serial.print(" cm; Salinity = ");
  Serial.print(estimatedSalinity);
  Serial.println(" ppt");
  salinityOK = (estimatedSalinity >= salMin && estimatedSalinity <= salMax);
  tempOK     = (tempC >= TEMP_MIN && tempC <= TEMP_MAX);
  depthOK    = (calculatedDepthCm >= DEPTH_MIN && calculatedDepthCm <= DEPTH_MAX);

  isGoldilocks = salinityOK && tempOK && depthOK;
  passedCount  = (salinityOK ? 1 : 0) + (tempOK ? 1 : 0) + (depthOK ? 1 : 0);

  if (isGoldilocks) {
    statusLine2 = "GOLDILOCKS ZONE";
  } else if (passedCount == 0) {
    statusLine2 = "CRITICAL FAIL!";
  } else {
    statusLine2 = "WARN: ";
    bool first = true;
    if (!salinityOK) { statusLine2 += "SAL"; first = false; }
    if (!tempOK)     { if (!first) statusLine2 += "/"; statusLine2 += "TEMP"; first = false; }
    if (!depthOK)    { if (!first) statusLine2 += "/"; statusLine2 += "DEPTH"; }
  }
}

void updateStatusLED() {
  if (isGoldilocks)      rgbLed.setPixelColor(0, rgbLed.Color(0, 255, 0));   // Green
  else if (passedCount) rgbLed.setPixelColor(0, rgbLed.Color(255, 180, 0)); // Yellow
  else                  rgbLed.setPixelColor(0, rgbLed.Color(255, 0, 0));   // Red
  rgbLed.show();
}

void recordDataHistory() {
  if (historyCount < MAX_HISTORY) {
    salHistory[historyCount] = estimatedSalinity;
    historyCount++;
  } else {
    for (int i = 0; i < MAX_HISTORY - 1; i++) {
      salHistory[i] = salHistory[i + 1];
    }
    salHistory[MAX_HISTORY - 1] = estimatedSalinity;
  }
}

void recordFieldSample() {
  if (!sdOK) return;

  RTCTime currentTime;
  RTC.getTime(currentTime);
  unsigned long epoch = currentTime.getUnixTime();

  File logFile = SD.open(LOG_FILENAME, FILE_WRITE);
  if (logFile) {
    sdSampleCount++;
    logFile.print(sdSampleCount);
    logFile.print(",");
    logFile.print(epoch);
    logFile.print(",");
    logFile.print(timestampSet ? "1" : "0");
    logFile.print(",");
    logFile.print(tempC, 1);
    logFile.print(",");
    logFile.print(estimatedSalinity, 1);
    logFile.print(",");
    logFile.println(calculatedDepthCm, 1);
    logFile.close();

    Serial.print("SD Logged Sample #");
    Serial.print(sdSampleCount);
    Serial.print(" | Interval: ");
    Serial.println(formatIntervalLabel(logIntervalSec));
  } else {
    Serial.println("Error writing to data.csv on SD card!");
  }
}

void updateLCDScreen() {
  lcdPage = (lcdPage + 1) % 3;

  lcd.setCursor(0, 0);
  String line1 = "";
  if (lcdPage == 0)      line1 = "Sal: " + String(estimatedSalinity, 1) + " ppt";
  else if (lcdPage == 1) line1 = "Temp: " + String(tempC, 1) + " C";
  else                   line1 = "Depth: " + String(calculatedDepthCm, 1) + " cm";

  while (line1.length() < 16) line1 += " ";
  lcd.print(line1.substring(0, 16));

  lcd.setCursor(0, 1);
  String line2Formatted = statusLine2;
  while (line2Formatted.length() < 16) line2Formatted += " ";
  lcd.print(line2Formatted.substring(0, 16));
}

// =============================================================
// 6. WEB SERVER & DASHBOARD ROUTES
// =============================================================

void handleWebDashboard() {
  WiFiClient client = server.available();
  if (!client) return;

  String request = client.readStringUntil('\r');
  client.flush();

  // 1. Phone Time Synchronization Endpoint
  if (request.indexOf("/settime?epoch=") != -1) {
    int startIdx = request.indexOf("epoch=") + 6;
    int endIdx = request.indexOf(" ", startIdx);
    String epochStr = request.substring(startIdx, endIdx);
    unsigned long epoch = strtoul(epochStr.c_str(), NULL, 10);

    if (epoch > 0) {
      RTCTime newTime(epoch);
      RTC.setTime(newTime);
      timestampSet = true;
    }

    client.println("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nOK");
  }
  // 2. API: Reset Restart Counter (/api/reset_restarts)
  else if (request.indexOf("/api/reset_restarts") != -1) {
    writeRestartCount(0);
    client.println("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nOK");
  }
  // 3. API: Delete All Logged Data (/api/reset_data)
  else if (request.indexOf("/api/reset_data") != -1) {
    resetAllLoggedData();
    client.println("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nOK");
  }
  // 4. API: Set Recording Frequency (/api/set_freq?sec=600)
  else if (request.indexOf("/api/set_freq?sec=") != -1) {
    int startIdx = request.indexOf("sec=") + 4;
    int endIdx = request.indexOf(" ", startIdx);
    String secStr = request.substring(startIdx, endIdx);
    unsigned long newSec = strtoul(secStr.c_str(), NULL, 10);

    if (newSec >= 2 && newSec <= 86400) {
      logIntervalSec = newSec;
      saveConfigToSD();
      client.println("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nOK");
    } else {
      client.println("HTTP/1.1 400 Bad Request\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nInvalid interval");
    }
  }
  // 5. API: Set Salinity Min/Max (/api/set_sal?min=15.0&max=30.0)
  else if (request.indexOf("/api/set_sal?") != -1) {
    int minIdx = request.indexOf("min=");
    int maxIdx = request.indexOf("max=");
    if (minIdx != -1 && maxIdx != -1) {
      int ampIdx = request.indexOf("&", minIdx);
      int endIdx = request.indexOf(" ", maxIdx);
      float newMin = request.substring(minIdx + 4, ampIdx).toFloat();
      float newMax = request.substring(maxIdx + 4, endIdx).toFloat();

      if (newMin >= 0.0 && newMax > newMin && newMax <= 50.0) {
        salMin = newMin;
        salMax = newMax;
        saveConfigToSD();
        evaluateHabitat();
        updateStatusLED();
        client.println("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nOK");
      } else {
        client.println("HTTP/1.1 400 Bad Request\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nInvalid salinity bounds");
      }
    } else {
      client.println("HTTP/1.1 400 Bad Request\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nMissing parameters");
    }
  }
  // 6. CSV Download Endpoint (/csv)
  else if (request.indexOf("/csv") != -1) {
    client.println("HTTP/1.1 200 OK");
    client.println("Content-Type: text/csv");
    client.println("Content-Disposition: attachment; filename=\"goldilocks_sd_data.csv\"");
    client.println("Connection: close\r\n");

    if (SD.exists(LOG_FILENAME)) {
      File logFile = SD.open(LOG_FILENAME, FILE_READ);
      if (logFile) {
        uint8_t buffer[64];
        while (logFile.available()) {
          int bytesRead = logFile.read(buffer, sizeof(buffer));
          client.write(buffer, bytesRead);
        }
        logFile.close();
      }
    }
  }
  // 7. Lightweight JSON Data Endpoint (/data)
  else if (request.indexOf("/data") != -1) {
    client.println("HTTP/1.1 200 OK");
    client.println("Content-Type: application/json");
    client.println("Connection: close\r\n");

    client.print("{\"salVal\":"); client.print(estimatedSalinity, 1);
    client.print(",\"salOK\":"); client.print(salinityOK ? "true" : "false");
    client.print(",\"salMin\":"); client.print(salMin, 1);
    client.print(",\"salMax\":"); client.print(salMax, 1);
    client.print(",\"tempVal\":"); client.print(tempC, 1);
    client.print(",\"depthVal\":"); client.print(calculatedDepthCm, 1);
    client.print(",\"status\":\""); client.print(statusLine2); client.print("\"");
    client.print(",\"goldi\":"); client.print(isGoldilocks ? "true" : "false");
    client.print(",\"samples\":"); client.print(sdSampleCount);
    client.print(",\"synced\":"); client.print(timestampSet ? "true" : "false");
    client.print(",\"restarts\":"); client.print(restartCount);
    client.print(",\"freqSec\":"); client.print(logIntervalSec);
    client.print(",\"freqLabel\":\""); client.print(formatIntervalLabel(logIntervalSec)); client.print("\"");

    client.print(",\"sal\":[");
    for (int i = 0; i < historyCount; i++) {
      client.print(salHistory[i], 1);
      if (i < historyCount - 1) client.print(",");
    }
    client.print("]}");
  }
  // 8. Settings Page (/settings)
  else if (request.indexOf("GET /settings") != -1) {
    sendSettingsPage(client);
  }
  // 9. Main Dashboard Page (/)
  else {
    sendMainPage(client);
  }

  delay(1);
  client.stop();
}

void sendMainPage(WiFiClient& client) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html; charset=utf-8");
  client.println("Connection: close\r\n");

  client.println("<!DOCTYPE html><html><head>");
  client.println("<meta charset='UTF-8'>");
  client.println("<meta name='viewport' content='width=device-width, initial-scale=1'>");
  client.println("<style>");
  client.println("body { font-family: -apple-system, BlinkMacSystemFont, Arial, sans-serif; text-align: center; background: #eef2f5; margin:0; padding:15px; }");
  client.println(".card { background: white; padding: 22px; border-radius: 14px; max-width: 400px; margin: auto; box-shadow: 0 4px 15px rgba(0,0,0,0.08); }");
  client.println(".top-bar { display: flex; justify-content: space-between; align-items: center; margin-bottom: 12px; }");
  client.println(".settings-link { background: #e9ecef; color: #343a40; text-decoration: none; padding: 6px 12px; border-radius: 8px; font-size: 13px; font-weight: 600; }");
  client.println(".badge { padding: 10px; border-radius: 8px; font-weight: bold; font-size: 16px; margin-bottom: 12px; transition: all 0.3s; }");
  client.println(".sync-box { display: flex; align-items: center; justify-content: space-between; background: #f8f9fa; border: 1px solid #e9ecef; border-radius: 8px; padding: 6px 10px; margin-bottom: 15px; font-size: 12px; }");
  client.println(".sync-btn { background: #007bff; color: white; border: none; padding: 4px 8px; border-radius: 4px; font-weight: bold; cursor: pointer; font-size: 11px; }");
  client.println(".main-metric { margin: 15px 0 5px 0; }");
  client.println(".sal-val { font-size: 42px; font-weight: 800; color: #0077b6; line-height: 1.1; }");
  client.println(".target-sub { font-size: 13px; color: #6c757d; margin-top: 4px; }");
  client.println("canvas { width: 100%; height: 180px; background: #fafafa; border: 1px solid #e0e0e0; border-radius: 8px; margin: 15px 0; }");
  client.println(".meta-row { display: flex; justify-content: space-around; background: #f8f9fa; border-radius: 8px; padding: 10px; font-size: 13px; color: #495057; margin-bottom: 10px; }");
  client.println(".freq-pill { font-size: 12px; color: #495057; background: #e7f5ff; border: 1px solid #d0ebff; border-radius: 6px; padding: 6px 10px; margin-bottom: 14px; }");
  client.println(".btn { display: block; width: 100%; box-sizing: border-box; padding: 12px; background: #6c757d; color: white; text-decoration: none; border-radius: 8px; font-weight: bold; font-size: 15px; text-align: center; }");
  client.println("</style></head><body>");

  client.println("<div class='card'>");
  client.println("<div class='top-bar'>");
  client.println("  <h2 style='margin:0; font-size:20px;'>Goldilocks Pod</h2>");
  client.println("  <a href='/settings' class='settings-link'>&#9881; Settings</a>");
  client.println("</div>");

  client.println("<div id='badge' class='badge'>Connecting...</div>");

  // Clock Sync Bar
  client.println("<div class='sync-box'>");
  client.println("<span id='syncStatus' style='color: #6c757d;'>Connecting to RTC...</span>");
  client.println("<button id='syncBtn' class='sync-btn' onclick='syncTime()' style='display: none;'>Retry Sync</button>");
  client.println("</div>");

  // Primary Focal Metric: Salinity
  client.println("<div class='main-metric'>");
  client.println("  <div class='target-sub'>ESTUARINE SALINITY</div>");
  client.println("  <div id='salVal' class='sal-val'>-- ppt</div>");
  client.print("  <div class='target-sub'>Target Range: <span id='salRangeLabel'>");
  client.print(salMin, 1); client.print(" – "); client.print(salMax, 1);
  client.println("</span> ppt</div>");
  client.println("</div>");

  // Single Full-Width Timeseries Chart
  client.println("<canvas id='salChart'></canvas>");

  // Secondary Readout Strip
  client.println("<div class='meta-row'>");
  client.println("  <div>Temp: <b id='tempVal'>--</b>&deg;C</div>");
  client.println("  <div>|</div>");
  client.println("  <div>Depth: <b id='depthVal'>--</b> cm</div>");
  client.println("</div>");

  // Recording Frequency Banner
  client.print("<div class='freq-pill'>SD Recording Frequency: Every <b id='freqLabel'>");
  client.print(formatIntervalLabel(logIntervalSec));
  client.println("</b></div>");

  // CSV Download
  client.println("<a href='/csv' class='btn'>Download SD CSV (<span id='logCount'>0</span>)</a>");

  client.println("</div>");

  // JavaScript
  client.println("<script>");
  client.println("function syncTime() {");
  client.println("  const statusEl = document.getElementById('syncStatus');");
  client.println("  const btn = document.getElementById('syncBtn');");
  client.println("  statusEl.innerText = 'Syncing...';");
  client.println("  const epoch = Math.floor(Date.now() / 1000);");
  client.println("  fetch('/settime?epoch=' + epoch)");
  client.println("    .then(r => { if(r.ok) return r.text(); else throw new Error(); })");
  client.println("    .then(() => {");
  client.println("      statusEl.innerText = '\\u2713 Time Synced with Phone';");
  client.println("      statusEl.style.color = '#28a745';");
  client.println("      btn.style.display = 'none';");
  client.println("    })");
  client.println("    .catch(() => {");
  client.println("      statusEl.innerText = '\\u26A0 Time Unsynced';");
  client.println("      statusEl.style.color = '#dc3545';");
  client.println("      btn.style.display = 'inline-block';");
  client.println("    });");
  client.println("}");
  client.println("syncTime();");

  client.println("function drawSalChart(data, targetMin, targetMax) {");
  client.println("  const c = document.getElementById('salChart'); if(!c) return;");
  client.println("  const ctx = c.getContext('2d');");
  client.println("  c.width = c.clientWidth; c.height = c.clientHeight;");
  client.println("  ctx.clearRect(0,0,c.width,c.height);");

  client.println("  const minScale = 0, maxScale = 40;");
  client.println("  let plotHeight = c.height - 20;");

  client.println("  let yMin = plotHeight - ((targetMin - minScale)/(maxScale - minScale) * (plotHeight - 10) + 5);");
  client.println("  let yMax = plotHeight - ((targetMax - minScale)/(maxScale - minScale) * (plotHeight - 10) + 5);");
  client.println("  ctx.fillStyle = 'rgba(40, 167, 69, 0.12)';");
  client.println("  ctx.fillRect(0, Math.min(yMin, yMax), c.width, Math.abs(yMin - yMax));");

  client.println("  if(data.length < 2) return;");

  client.println("  for(let i=0; i<data.length-1; i++) {");
  client.println("    let x1 = (i / (150 - 1)) * c.width;");
  client.println("    let norm1 = (data[i] - minScale) / (maxScale - minScale);");
  client.println("    let y1 = plotHeight - (Math.max(0, Math.min(1, norm1)) * (plotHeight - 10) + 5);");
  client.println("    let x2 = ((i+1) / (150 - 1)) * c.width;");
  client.println("    let norm2 = (data[i+1] - minScale) / (maxScale - minScale);");
  client.println("    let y2 = plotHeight - (Math.max(0, Math.min(1, norm2)) * (plotHeight - 10) + 5);");
  client.println("    let isOut = (data[i] < targetMin || data[i] > targetMax || data[i+1] < targetMin || data[i+1] > targetMax);");
  client.println("    ctx.strokeStyle = isOut ? '#dc3545' : '#0077b6';");
  client.println("    ctx.lineWidth = 2.5; ctx.beginPath(); ctx.moveTo(x1,y1); ctx.lineTo(x2,y2); ctx.stroke();");
  client.println("  }");

  client.println("  for(let i=0; i<data.length; i++) {");
  client.println("    if(data[i] < targetMin || data[i] > targetMax) {");
  client.println("      let x = (i / (150 - 1)) * c.width;");
  client.println("      let norm = (data[i] - minScale) / (maxScale - minScale);");
  client.println("      let y = plotHeight - (Math.max(0, Math.min(1, norm)) * (plotHeight - 10) + 5);");
  client.println("      ctx.fillStyle = '#dc3545'; ctx.beginPath(); ctx.arc(x, y, 3, 0, 2 * Math.PI); ctx.fill();");
  client.println("    }");
  client.println("  }");

  client.println("  ctx.fillStyle = '#888888'; ctx.font = '10px Arial';");
  client.println("  let now = new Date();");
  client.println("  [0, Math.floor((data.length - 1) / 2), data.length - 1].forEach((idx, tIdx) => {");
  client.println("    let t = new Date(now.getTime() - (data.length - 1 - idx) * 2000);");
  client.println("    let timeStr = t.toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' });");
  client.println("    let x = (idx / (150 - 1)) * c.width;");
  client.println("    ctx.textAlign = (tIdx === 0) ? 'left' : (tIdx === 1 ? 'center' : 'right');");
  client.println("    ctx.fillText(timeStr, x, c.height - 3);");
  client.println("  });");
  client.println("}");

  client.println("function updateDashboard() {");
  client.println("  fetch('/data').then(r => r.json()).then(d => {");
  client.println("    const b = document.getElementById('badge');");
  client.println("    b.innerText = d.status;");
  client.println("    b.style.background = d.goldi ? '#28a745' : (d.salOK ? '#ffc107' : '#dc3545');");
  client.println("    b.style.color = '#ffffff';");

  client.println("    const sEl = document.getElementById('salVal');");
  client.println("    sEl.innerText = d.salVal.toFixed(1) + ' ppt';");
  client.println("    sEl.style.color = d.salOK ? '#0077b6' : '#dc3545';");

  client.println("    document.getElementById('salRangeLabel').innerText = d.salMin.toFixed(1) + ' \\u2013 ' + d.salMax.toFixed(1);");
  client.println("    document.getElementById('tempVal').innerText = d.tempVal.toFixed(1);");
  client.println("    document.getElementById('depthVal').innerText = d.depthVal.toFixed(1);");
  client.println("    document.getElementById('logCount').innerText = d.samples;");
  client.println("    document.getElementById('freqLabel').innerText = d.freqLabel;");

  client.println("    drawSalChart(d.sal, d.salMin, d.salMax);");
  client.println("  }).catch(e => console.log(e));");
  client.println("}");

  client.println("updateDashboard(); setInterval(updateDashboard, 2000);");
  client.println("</script></body></html>");
}

void sendSettingsPage(WiFiClient& client) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html; charset=utf-8");
  client.println("Connection: close\r\n");

  client.println("<!DOCTYPE html><html><head>");
  client.println("<meta charset='UTF-8'>");
  client.println("<meta name='viewport' content='width=device-width, initial-scale=1'>");
  client.println("<style>");
  client.println("body { font-family: -apple-system, BlinkMacSystemFont, Arial, sans-serif; background: #eef2f5; margin:0; padding:15px; color:#212529; }");
  client.println(".card { background: white; padding: 22px; border-radius: 14px; max-width: 400px; margin: auto; box-shadow: 0 4px 15px rgba(0,0,0,0.08); }");
  client.println(".top-bar { display: flex; justify-content: space-between; align-items: center; margin-bottom: 18px; }");
  client.println(".back-link { background: #e9ecef; color: #343a40; text-decoration: none; padding: 6px 12px; border-radius: 8px; font-size: 13px; font-weight: 600; }");
  client.println(".section { border: 1px solid #e9ecef; border-radius: 10px; padding: 14px; margin-bottom: 16px; background: #f8f9fa; }");
  client.println(".section h3 { margin: 0 0 6px 0; font-size: 15px; }");
  client.println(".desc { font-size: 12px; color: #6c757d; margin-bottom: 12px; line-height: 1.4; }");
  client.println(".stat-big { font-size: 28px; font-weight: 800; color: #0077b6; margin: 6px 0 12px 0; }");
  client.println(".range-row { display: flex; gap: 10px; margin-bottom: 10px; }");
  client.println(".range-col { flex: 1; }");
  client.println(".range-col label { display: block; font-size: 11px; font-weight: 600; color: #495057; margin-bottom: 4px; }");
  client.println("select, input[type='number'], button { width: 100%; box-sizing: border-box; padding: 10px; border-radius: 8px; font-size: 14px; font-weight: 600; }");
  client.println("select, input[type='number'] { border: 1px solid #ced4da; background: white; }");
  client.println("select { margin-bottom: 10px; }");
  client.println(".btn-primary { background: #0077b6; color: white; border: none; cursor: pointer; }");
  client.println(".btn-warn { background: #ffc107; color: #212529; border: none; cursor: pointer; }");
  client.println(".btn-danger { background: #dc3545; color: white; border: none; cursor: pointer; }");
  client.println(".confirm-box { display: none; margin-top: 10px; padding: 10px; background: #fff3cd; border: 1px solid #ffeeba; border-radius: 8px; font-size: 13px; }");
  client.println(".confirm-row { display: flex; gap: 8px; margin-top: 8px; }");
  client.println(".btn-yes { background: #dc3545; color: white; border: none; padding: 8px; flex: 1; border-radius: 6px; cursor: pointer; }");
  client.println(".btn-no { background: #6c757d; color: white; border: none; padding: 8px; flex: 1; border-radius: 6px; cursor: pointer; }");
  client.println(".toast { font-size: 13px; font-weight: bold; color: #28a745; margin-top: 8px; min-height: 18px; text-align: center; }");
  client.println("</style></head><body>");

  client.println("<div class='card'>");
  client.println("<div class='top-bar'>");
  client.println("  <h2 style='margin:0; font-size:20px;'>Pod Settings</h2>");
  client.println("  <a href='/' class='back-link'>&larr; Dashboard</a>");
  client.println("</div>");

  // 1. Salinity Goldilocks Thresholds
  client.println("<div class='section'>");
  client.println("  <h3>1. Salinity Goldilocks Range (ppt)</h3>");
  client.println("  <div class='desc'>Sets the target MIN and MAX salinity bounds used for status alerts, LED color, and chart shading.</div>");
  client.println("  <div class='range-row'>");
  client.println("    <div class='range-col'>");
  client.println("      <label for='salMinInput'>MIN (ppt)</label>");
  client.print("      <input type='number' id='salMinInput' step='0.5' min='0' max='49.5' value='");
  client.print(salMin, 1);
  client.println("'>");
  client.println("    </div>");
  client.println("    <div class='range-col'>");
  client.println("      <label for='salMaxInput'>MAX (ppt)</label>");
  client.print("      <input type='number' id='salMaxInput' step='0.5' min='0.5' max='50' value='");
  client.print(salMax, 1);
  client.println("'>");
  client.println("    </div>");
  client.println("  </div>");
  client.println("  <button class='btn-primary' onclick='saveSalRange()'>Save Salinity Range</button>");
  client.println("  <div id='salMsg' class='toast'></div>");
  client.println("</div>");

  // 2. Recording Frequency Control
  client.println("<div class='section'>");
  client.println("  <h3>2. SD Recording Frequency</h3>");
  client.println("  <div class='desc'>Controls how often samples are written to <b>data.csv</b> on the SD card (saved across restarts).</div>");
  client.println("  <select id='freqSelect'>");
  client.print("    <option value='2'");   if (logIntervalSec == 2)   client.print(" selected"); client.println(">Every 2 seconds (Testing)</option>");
  client.print("    <option value='30'");  if (logIntervalSec == 30)  client.print(" selected"); client.println(">Every 30 seconds</option>");
  client.print("    <option value='60'");  if (logIntervalSec == 60)  client.print(" selected"); client.println(">Every 1 minute</option>");
  client.print("    <option value='300'"); if (logIntervalSec == 300) client.print(" selected"); client.println(">Every 5 minutes</option>");
  client.print("    <option value='600'"); if (logIntervalSec == 600) client.print(" selected"); client.println(">Every 10 minutes (2-Week Field Deployment)</option>");
  client.println("  </select>");
  client.println("  <button class='btn-primary' onclick='saveFreq()'>Save Recording Interval</button>");
  client.println("  <div id='freqMsg' class='toast'></div>");
  client.println("</div>");

  // 3. Restart / Power-Loss Counter
  client.println("<div class='section'>");
  client.println("  <h3>3. System Restart Counter</h3>");
  client.println("  <div class='desc'>Tracks unexpected reboots or battery brownouts during deployment (ideal = 0).</div>");
  client.print("  <div class='stat-big'><span id='restartVal'>"); client.print(restartCount); client.println("</span> restarts</div>");
  client.println("  <button class='btn-warn' onclick=\"showConfirm('confirmRestart')\">Reset Restart Count</button>");
  client.println("  <div id='confirmRestart' class='confirm-box'>");
  client.println("    Are you sure you want to reset the restart counter to 0?");
  client.println("    <div class='confirm-row'>");
  client.println("      <button class='btn-yes' onclick='doResetRestarts()'>Yes, Reset</button>");
  client.println("      <button class='btn-no' onclick=\"hideConfirm('confirmRestart')\">No</button>");
  client.println("    </div>");
  client.println("  </div>");
  client.println("  <div id='restartMsg' class='toast'></div>");
  client.println("</div>");

  // 4. Delete All Logged Data
  client.println("<div class='section'>");
  client.println("  <h3>4. Clear Recorded Data</h3>");
  client.print("  <div class='desc'>Deletes all <b id='sampleCountText'>"); client.print(sdSampleCount); client.println("</b> logged rows in <b>data.csv</b> to start fresh after testing.</div>");
  client.println("  <button class='btn-danger' onclick=\"showConfirm('confirmData')\">Delete All Existing Data</button>");
  client.println("  <div id='confirmData' class='confirm-box'>");
  client.println("    Permanently delete all CSV data on the SD card?");
  client.println("    <div class='confirm-row'>");
  client.println("      <button class='btn-yes' onclick='doResetData()'>Yes, Delete All</button>");
  client.println("      <button class='btn-no' onclick=\"hideConfirm('confirmData')\">No</button>");
  client.println("    </div>");
  client.println("  </div>");
  client.println("  <div id='dataMsg' class='toast'></div>");
  client.println("</div>");

  client.println("</div>");

  // Settings JavaScript
  client.println("<script>");
  client.println("function showConfirm(id) { document.getElementById(id).style.display = 'block'; }");
  client.println("function hideConfirm(id) { document.getElementById(id).style.display = 'none'; }");

  client.println("function saveSalRange() {");
  client.println("  const minVal = parseFloat(document.getElementById('salMinInput').value);");
  client.println("  const maxVal = parseFloat(document.getElementById('salMaxInput').value);");
  client.println("  const msgEl = document.getElementById('salMsg');");
  client.println("  if (isNaN(minVal) || isNaN(maxVal) || minVal < 0 || maxVal > 50 || minVal >= maxVal) {");
  client.println("    msgEl.style.color = '#dc3545';");
  client.println("    msgEl.innerText = '\\u26A0 Enter valid range (0 <= MIN < MAX <= 50).';");
  client.println("    return;");
  client.println("  }");
  client.println("  fetch('/api/set_sal?min=' + minVal.toFixed(2) + '&max=' + maxVal.toFixed(2)).then(r => {");
  client.println("    if(r.ok) {");
  client.println("      msgEl.style.color = '#28a745';");
  client.println("      msgEl.innerText = '\\u2713 Salinity range (' + minVal.toFixed(1) + ' - ' + maxVal.toFixed(1) + ' ppt) saved!';");
  client.println("    }");
  client.println("  });");
  client.println("}");

  client.println("function saveFreq() {");
  client.println("  const sec = document.getElementById('freqSelect').value;");
  client.println("  fetch('/api/set_freq?sec=' + sec).then(r => {");
  client.println("    if(r.ok) document.getElementById('freqMsg').innerText = '\\u2713 Interval saved to SD card!';");
  client.println("  });");
  client.println("}");

  client.println("function doResetRestarts() {");
  client.println("  fetch('/api/reset_restarts').then(r => {");
  client.println("    if(r.ok) {");
  client.println("      document.getElementById('restartVal').innerText = '0';");
  client.println("      hideConfirm('confirmRestart');");
  client.println("      document.getElementById('restartMsg').innerText = '\\u2713 Restart counter reset to 0.';");
  client.println("    }");
  client.println("  });");
  client.println("}");

  client.println("function doResetData() {");
  client.println("  fetch('/api/reset_data').then(r => {");
  client.println("    if(r.ok) {");
  client.println("      document.getElementById('sampleCountText').innerText = '0';");
  client.println("      hideConfirm('confirmData');");
  client.println("      document.getElementById('dataMsg').innerText = '\\u2713 All logged data deleted.';");
  client.println("    }");
  client.println("  });");
  client.println("}");
  client.println("</script></body></html>");
}

