#include <Wire.h>
#include <SPI.h>
#include <SdFat.h>
#include <Adafruit_MPL3115A2.h>
#include <Adafruit_MPL115A2.h>
#include <math.h>
#include <string.h>

// ==================== CONFIG ====================

const uint8_t gLed = 8;
const uint8_t rLed = 13;
const uint8_t board_sel = 11;
const uint8_t buzz = 12;
const uint8_t SD_CS_PIN = 4;

SdFat32 sd;
File32 testFile;

Adafruit_MPL3115A2 mpl3115;
Adafruit_MPL115A2 mpl115;

bool isAda = false;
bool sdOK = false;

uint8_t sensor = 0;

uint32_t lastReport = 0;
uint32_t lastWrite = 0;
uint32_t lastSync = 0;
uint32_t rows = 0;
uint32_t maxWrite = 0;
uint32_t maxSync = 0;

uint32_t conversionStart = 0;

float pressure = NAN;
float temperature = NAN;
float altitude = NAN;

char filename[13];

// ==================== LED TEST ====================

void blinkTest(uint8_t pin) {
  pinMode(pin, OUTPUT);

  for (int i = 0; i < 3; i++) {
    digitalWrite(pin, HIGH);
    delay(250);
    digitalWrite(pin, LOW);
    delay(250);
  }
}

// ==================== I2C TEST ====================

void scanI2C() {
  unsigned count = 0;

  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);

    if (Wire.endTransmission() == 0) {
      Serial.print("[FOUND] I2C 0x");
      Serial.println(a, HEX);
      count++;
    }
  }

  if (!count) {
    Serial.println("[FAIL] No I2C devices");
  }
}

// ==================== SENSOR TEST ====================

void testSensor() {
  if (mpl3115.begin(&Wire)) {
    sensor = 1;

    mpl3115.setMode(MPL3115A2_ALTIMETER);
    mpl3115.startOneShot();
    conversionStart = millis();

    Serial.println("[PASS] MPL3115A2 initialized");
  }
  else if (mpl115.begin()) {
    mpl115.getPT(&pressure, &temperature);

    if (isfinite(pressure) &&
        isfinite(temperature) &&
        pressure >= 50 &&
        pressure <= 115) {

      sensor = 2;

      Serial.println(
        "[PASS] MPL115A2 initialized and reading valid"
      );
    }
    else {
      Serial.println("[FAIL] MPL115A2 invalid reading");
    }
  }
  else {
    Serial.println("[FAIL] No supported sensor detected");
  }
}

// ==================== SENSOR SERVICE ====================

void serviceSensor() {
  if (sensor == 1) {
    if (mpl3115.conversionComplete()) {
      altitude = mpl3115.getLastConversionResults(
        MPL3115A2_ALTITUDE
      ) * 3.28084f;

      mpl3115.startOneShot();
      conversionStart = millis();
    }
    else if (millis() - conversionStart > 2000) {
      altitude = NAN;

      Serial.println(
        "[FAIL] MPL3115A2 conversion timeout"
      );

      mpl3115.startOneShot();
      conversionStart = millis();
    }
  }
}

// ==================== SD ERROR HANDLING ====================

void sdFail(const char* reason) {
  sdOK = false;

  // Capture error information before closing file.
  uint8_t code = sd.sdErrorCode();
  uint32_t data = sd.sdErrorData();

  Serial.print("[FAIL] SD: ");
  Serial.println(reason);

  Serial.print("Error code: 0x");
  Serial.println(code, HEX);

  Serial.print("Error data: 0x");
  Serial.println(data, HEX);

  Serial.print("Uptime ms: ");
  Serial.println(millis());

  Serial.print("Rows written: ");
  Serial.println(rows);

  if (testFile.isOpen()) {
    testFile.close();
  }
}

// ==================== SD INITIAL TEST ====================

void testSD() {
  if (!isAda) {
    Serial.println("[SKIP] SD (non-Adalogger)");
    return;
  }

  // Initialize SD using same configuration as flight code.
  if (!sd.begin(SdSpiConfig(
        SD_CS_PIN,
        SHARED_SPI,
        SD_SCK_MHZ(4)))) {

    sdFail("Initialization");
    return;
  }

  Serial.println("[PASS] SD initialization");

  // Find unused filename.
  bool found = false;

  for (unsigned i = 0; i < 10000; i++) {
    snprintf(filename, sizeof(filename),
             "TST%04u.CSV", i);

    if (!sd.exists(filename)) {
      found = true;
      break;
    }
  }

  // Create new file without overwriting existing data.
  if (!found ||
      !testFile.open(filename, O_RDWR | O_CREAT | O_EXCL)) {

    sdFail("File creation");
    return;
  }

  Serial.print("[PASS] Created ");
  Serial.println(filename);

  // Write known data for readback verification.
  const char expected[] =
    "time_us,pressure_kPa,temperature_C,"
    "raw_altitude_ft,filtered_altitude_ft,"
    "highest_altitude_ft\n";

  if (testFile.write(expected, sizeof(expected) - 1)
      != sizeof(expected) - 1) {

    sdFail("Initial write");
    return;
  }

  Serial.println("[PASS] Write");

  // Flush data to SD card.
  if (!testFile.sync()) {
    sdFail("Initial sync");
    return;
  }

  Serial.println("[PASS] Sync");

  // Close and reopen file.
  if (!testFile.close() ||
      !testFile.open(filename, O_RDWR)) {

    sdFail("Close/reopen");
    return;
  }

  // Read back data and compare against expected contents.
  char actual[sizeof(expected)] = {};

  if (testFile.read(actual, sizeof(expected) - 1)
        != sizeof(expected) - 1 ||
      strcmp(actual, expected) != 0) {

    sdFail("Readback mismatch");
    return;
  }

  Serial.println("[PASS] Readback verification");

  sdOK = true;
  lastWrite = lastSync = millis();
}

// ==================== CONTINUOUS SD TEST ====================

void serviceSD() {
  if (!sdOK) {
    return;
  }

  uint32_t now = millis();

  // Write synthetic flight data at approximately 100 Hz.
  if (now - lastWrite >= 10) {
    lastWrite = now;

    uint32_t start = micros();

    testFile.print(start);
    testFile.print(',');

    testFile.print(101.325f, 4);
    testFile.print(',');

    testFile.print(25.0f, 2);
    testFile.print(',');

    testFile.print(100.0f, 2);
    testFile.print(',');

    testFile.print(100.0f, 2);
    testFile.print(',');

    testFile.println(100.0f, 2);

    uint32_t elapsed = micros() - start;

    if (elapsed > maxWrite) {
      maxWrite = elapsed;
    }

    if (testFile.getWriteError()) {
      sdFail("Continuous write");
      return;
    }

    rows++;
  }

  // Sync once per second.
  if (millis() - lastSync >= 1000) {
    uint32_t start = micros();

    bool ok = testFile.sync();

    uint32_t elapsed = micros() - start;

    if (elapsed > maxSync) {
      maxSync = elapsed;
    }

    if (!ok || testFile.getWriteError()) {
      sdFail("Continuous sync");
      return;
    }

    lastSync = millis();
  }
}

// ==================== SERIAL REPORT ====================

void reportStatus() {
  Serial.println();
  Serial.println("========== BOARD STATUS ==========");

  Serial.print("Uptime s: ");
  Serial.println(millis() / 1000);

  Serial.print("Board: ");
  Serial.println(isAda ? "Adalogger" : "Non-Adalogger");

  // MPL115A2 pressure and temperature readings.
  if (sensor == 2) {
    mpl115.getPT(&pressure, &temperature);

    altitude = 44330.0f *
      (1.0f - powf(pressure / 101.325f, 0.1903f))
      * 3.28084f;

    Serial.print("Pressure kPa: ");
    Serial.println(pressure, 4);

    Serial.print("Temperature C: ");
    Serial.println(temperature, 2);

    if (!isfinite(pressure) ||
        !isfinite(temperature) ||
        pressure < 50 ||
        pressure > 115) {

      Serial.println("[FAIL] Invalid sensor reading");
    }
  }

  Serial.print("Sensor: ");
  Serial.println(
    sensor == 1 ? "MPL3115A2" :
    sensor == 2 ? "MPL115A2" :
    "NONE"
  );

  Serial.print("Altitude ft: ");
  Serial.println(altitude, 2);

  // SD diagnostics.
  if (isAda) {
    Serial.print("SD status: ");
    Serial.println(sdOK ? "OK" : "FAIL");

    Serial.print("Rows: ");
    Serial.println(rows);

    Serial.print("Max write us: ");
    Serial.println(maxWrite);

    Serial.print("Max sync us: ");
    Serial.println(maxSync);
  }
}

// ==================== SETUP ====================

void setup() {
  Serial.begin(115200);

  uint32_t start = millis();

  while (!Serial && millis() - start < 10000) {
    delay(10);
  }

  Serial.println();
  Serial.println("=== ALTIMETER BOARD VALIDATION ===");

  // MCU test.
  Serial.println("[PASS] MCU running");

  Serial.print("Reset cause: 0x");
  Serial.println(PM->RCAUSE.reg, HEX);

  // Board selection test.
  pinMode(board_sel, INPUT);
  isAda = digitalRead(board_sel);

  Serial.print("Board select: ");
  Serial.println(
    isAda ? "HIGH / Adalogger" :
            "LOW / Non-Adalogger"
  );

  // Red LED test.
  Serial.println("[CHECK] Red LED blinking");
  blinkTest(rLed);

  // Green LED test.
  if (isAda) {
    Serial.println("[CHECK] Green LED blinking");
    blinkTest(gLed);
  }

  // Buzzer test.
  Serial.println("[CHECK] Buzzer audible");

  pinMode(buzz, OUTPUT);
  tone(buzz, 2700);
  delay(500);
  noTone(buzz);

  // I2C and sensor tests.
  Wire.begin();

  scanI2C();
  testSensor();

  // SD card tests.
  testSD();

  Serial.println("=== CONTINUOUS VALIDATION ===");
}

// ==================== MAIN LOOP ====================

void loop() {
  serviceSD();
  serviceSensor();

  // Print board status once per second.
  if (millis() - lastReport >= 1000) {
    lastReport = millis();
    reportStatus();
  }

  // Red LED: MCU heartbeat.
  digitalWrite(rLed, (millis() % 1000) < 100);

  // Green LED:
  // Blinking = SD healthy
  // Solid = SD failure
  if (isAda) {
    digitalWrite(
      gLed,
      sdOK ? ((millis() % 1000) < 100) : HIGH
    );
  }
}