#include <Wire.h>
#include <Adafruit_MPL3115A2.h>
#include <Adafruit_MPL115A2.h>
#include <math.h>
#include <SPI.h>
#include <SdFat.h>


// ==================== CONFIG ====================
bool isAda;

enum MPLType {
  MPL_NONE,
  MPL_3115A2,
  MPL_115A2
};

MPLType mplType = MPL_NONE;

Adafruit_MPL3115A2 mpl3115;
Adafruit_MPL115A2 mpl115;

// ==================== SD CARD CONFIG ====================
const unsigned int SD_CS_PIN = 4;
const unsigned long SD_SYNC_INTERVAL_MS = 1000; // Trade between write performance and reducing data loss 

SdFs sd;
FsFile flightFile;

bool sd_ready = false;
bool sd_error = false;

unsigned long last_sd_sync = 0;
char flight_filename[24];

// ==================== MEASUREMENTS ====================
// All internal altitude measurements in meters
float baseline_altitude = 0;
float absolute_altitude = 0;
float relative_altitude = 0;
float highest_altitude = 0;

float pressure_kPa = NAN;
float temperature_C = NAN;

const float SEA_LEVEL_PRESSURE_KPA = 101.325;
const float METERS_TO_FEET = 3.28084;
const unsigned int BASELINE_SAMPLES = 10;

// ==================== TIMING ====================
const unsigned long MPL115_INTERVAL_MS = 10;  // current sampling rate
const unsigned long LED_PULSE_MS = 100;       // intentially make sure that it's something that we can easily see
const unsigned long LED_PERIOD_MS = 1000;
const unsigned long MPL_TIMEOUT_MS = 2000;

unsigned long last_mpl_read = 0;
unsigned long last_valid_read = 0;

bool has_valid_read = false;
bool mpl_error = false;

// ==================== BUZZER CONFIG ====================
// ==================== BUZZER CONFIG ====================

const unsigned int BUZZ_FREQ = 2700;

const unsigned long LONG_BUZZ_MS = 1000;
const unsigned long SHORT_BUZZ_MS = 200;
const unsigned long SHORT_GAP_MS = 200;
const unsigned long DIGIT_GAP_MS = 750;
const unsigned long REPEAT_GAP_MS = 1000;

enum BuzzerState {
  BUZZ_IDLE,
  BUZZ_LONG,
  BUZZ_LONG_GAP,
  BUZZ_SHORT,
  BUZZ_SHORT_GAP,
  BUZZ_DIGIT_GAP,
  BUZZ_REPEAT_GAP
};

BuzzerState buzzerState = BUZZ_IDLE;

unsigned long buzzer_state_start = 0;

char altitude_digits[12];

unsigned int digit_index = 0;
unsigned int beeps_remaining = 0;

unsigned long reported_altitude_ft = 0;


// ==================== PINS ====================
// Adalogger pins
unsigned int ada_gLed = 8;

// Shared pins
unsigned int board_sel = 11;
unsigned int buzz = 12;
unsigned int rLed = 13;


// ===================== FILTERS ========================
// Filter required for 115A chip as unfiltered values are +- 40ft.
const unsigned int FILTER_SIZE = 32;
float altitude_buffer[FILTER_SIZE] = { 0 };

unsigned int filter_index = 0;
unsigned int filter_count = 0;
float filter_sum = 0;

// ==================== SD ERROR HANDLING ====================
void handleSDError(const char* reason) {
  sd_ready = false;
  sd_error = true;

  if (flightFile.isOpen()) {
    flightFile.close();
  }

  if (isAda) {
    digitalWrite(ada_gLed, HIGH);
  }

  Serial.print("SD ERROR: ");
  Serial.println(reason);

  Serial.print("SD error code: 0x");
  Serial.println(sd.sdErrorCode(), HEX);

  Serial.print("SD error data: 0x");
  Serial.println(sd.sdErrorData(), HEX);
}

// ==================== SD INITIALIZATION ====================
bool initializeSD() {

  if (!isAda) {
    return false;
  }

  Serial.println("Initializing SD card...");

  if (!sd.begin(
        SdSpiConfig(
          SD_CS_PIN,
          SHARED_SPI,
          SD_SCK_MHZ(4)
        ))) {

    handleSDError("sd.begin() failed");
    return false;
  }

  Serial.println("SD card mounted successfully.");

  bool filename_found = false;

  for (unsigned int i = 0; i < 10000; i++) {

    snprintf(
      flight_filename,
      sizeof(flight_filename),
      "flight_%04u.csv",
      i
    );

    if (!sd.exists(flight_filename)) {
      filename_found = true;
      break;
    }
  }

  if (!filename_found) {
    handleSDError("No available filenames");
    return false;
  }

  Serial.print("Attempting to create: ");
  Serial.println(flight_filename);

  if (!flightFile.open(
        flight_filename,
        O_WRONLY | O_CREAT | O_EXCL)) {

    handleSDError("File creation failed");
    return false;
  }

  Serial.println("File created successfully.");

  flightFile.println(
    "time_us,pressure_kPa,temperature_C,"
    "raw_altitude_ft,filtered_altitude_ft,"
    "highest_altitude_ft"
  );

  if (flightFile.getWriteError()) {
    handleSDError("CSV header write failed");
    return false;
  }

  if (!flightFile.sync()) {
    handleSDError("Initial sync failed");
    return false;
  }

  sd_ready = true;
  sd_error = false;
  last_sd_sync = millis();

  Serial.print("SD Initialized: ");
  Serial.println(flight_filename);

  return true;
}
// ==================== SD WRITE ====================
void writeSD(
  unsigned long timestamp_us,
  float pressure,
  float temperature,
  float raw_altitude_ft,
  float filtered_altitude_ft,
  float highest_altitude_ft
) {

  if (!isAda || !sd_ready || sd_error) {
    return;
  }

  flightFile.print(timestamp_us);
  flightFile.print(",");

  flightFile.print(pressure, 6);
  flightFile.print(",");

  flightFile.print(temperature, 6);
  flightFile.print(",");

  flightFile.print(raw_altitude_ft, 4);
  flightFile.print(",");

  flightFile.print(filtered_altitude_ft, 4);
  flightFile.print(",");

  flightFile.println(highest_altitude_ft, 4);

  // Detect write failures, including a full card
  if (flightFile.getWriteError()) {
    handleSDError("Measurement write failed");
  }
}

// ==================== SD SERVICE ====================

void serviceSD() {
  if (!isAda || !sd_ready || sd_error) {
    return;
  }

  unsigned long now = millis();

  if (now - last_sd_sync >= SD_SYNC_INTERVAL_MS) {

    if (!flightFile.sync() ||
        flightFile.getWriteError()) {

      handleSDError("Periodic sync failed");
      return;
    }

    last_sd_sync = millis();
  }
}

// ==================== FILTER FUNCTIONS ====================
float filterAltitude(float altitude) {
  filter_sum -= altitude_buffer[filter_index];

  altitude_buffer[filter_index] = altitude;
  filter_sum += altitude;

  filter_index = (filter_index + 1) % FILTER_SIZE;

  if (filter_count < FILTER_SIZE) {
    filter_count++;
  }

  return filter_sum / filter_count;
}

// ==================== BUZZER FUNCTIONS ====================

void setBuzzerState(BuzzerState state) {
  buzzerState = state;
  buzzer_state_start = millis();
}

void startDigit() {
  unsigned int digit =
    altitude_digits[digit_index] - '0';

  // Represent zero with ten beeps
  beeps_remaining = (digit == 0) ? 10 : digit;

  // tone(buzz, BUZZ_FREQ);
  setBuzzerState(BUZZ_SHORT);
}

void startBuzzerSequence() {
  // Snapshot the current highest altitude
  reported_altitude_ft = (unsigned long)roundf(
    fmaxf(0.0f, highest_altitude * METERS_TO_FEET)
    // fmaxf(0.0f, highest_altitude)
  );

  // Convert altitude into individual digits
  snprintf(
    altitude_digits,
    sizeof(altitude_digits),
    "%lu",
    reported_altitude_ft
  );

  digit_index = 0;

  // tone(buzz, BUZZ_FREQ);
  setBuzzerState(BUZZ_LONG);
}

void serviceBuzzer() {
  unsigned long elapsed =
    millis() - buzzer_state_start;

  switch (buzzerState) {
    case BUZZ_IDLE:
      if (has_valid_read && (mplType == MPL_3115A2 || filter_count == FILTER_SIZE)){
        startBuzzerSequence();
      }
      break;

    case BUZZ_LONG:
      if (elapsed >= LONG_BUZZ_MS) {
        noTone(buzz);
        setBuzzerState(BUZZ_LONG_GAP);
      }
      break;

    case BUZZ_LONG_GAP:
      if (elapsed >= DIGIT_GAP_MS) {
        startDigit();
      }
      break;

    case BUZZ_SHORT:
      if (elapsed >= SHORT_BUZZ_MS) {
        noTone(buzz);
        beeps_remaining--;

        if (beeps_remaining > 0) {
          setBuzzerState(BUZZ_SHORT_GAP);
        } else {
          digit_index++;
          if (altitude_digits[digit_index] == '\0') {
            setBuzzerState(BUZZ_REPEAT_GAP);
          } else {
            setBuzzerState(BUZZ_DIGIT_GAP);
          }
        }
      }
      break;

    case BUZZ_SHORT_GAP:
      if (elapsed >= SHORT_GAP_MS) {
        // tone(buzz, BUZZ_FREQ);
        setBuzzerState(BUZZ_SHORT);
      }
      break;

    case BUZZ_DIGIT_GAP:
      if (elapsed >= DIGIT_GAP_MS) {
        startDigit();
      }
      break;

    case BUZZ_REPEAT_GAP:
      if (elapsed >= REPEAT_GAP_MS) {
        startBuzzerSequence();
      }

      break;
  }
}

// ==================== LED FUNCTIONS ====================
void turnOnLeds(bool isAda, bool state) {
  digitalWrite(rLed, state);

  if (isAda) {
    digitalWrite(ada_gLed, state);
  }
}

// ==================== LED SERVICE ====================
void serviceLEDs() {
  unsigned long now = millis();
  bool heartbeat =
    (now % LED_PERIOD_MS) < LED_PULSE_MS;

  // ==================== RED LED ====================
  bool altimeter_fault =
    mpl_error ||
    (has_valid_read &&
     now - last_valid_read >= MPL_TIMEOUT_MS);

  if (altimeter_fault) {
    digitalWrite(rLed, HIGH);
  } else if (!has_valid_read) {
    digitalWrite(rLed, LOW);
  } else {
    digitalWrite(rLed, heartbeat);
  }

  // ==================== GREEN LED ====================
  if (isAda) {
    if (sd_error) {
      digitalWrite(ada_gLed, HIGH);
    } else if (sd_ready) {
      digitalWrite(ada_gLed, heartbeat);
    } else {
      digitalWrite(ada_gLed, LOW);
    }
  }
}

// ==================== ALTITUDE CALCULATION ====================
float pressureToAltitude(float pressure) {
  return 44330.0f * (1.0f - pow(pressure / SEA_LEVEL_PRESSURE_KPA, 0.1902949f));
}

// ==================== MPL115 READING ====================
bool readMPL115(float &altitude) {
  mpl115.getPT(&pressure_kPa, &temperature_C);

  // Basic measurement validity checks
  if (!isfinite(pressure_kPa) || pressure_kPa < 50.0f || pressure_kPa > 115.0f) {
    return false;
  }

  altitude = pressureToAltitude(pressure_kPa);
  return isfinite(altitude);
}

// ==================== INITIALIZATION ====================
bool initializeMPL() {
  // Try MPL3115A2 first
  Serial.println("Trying MPL3115A2...");
  if (mpl3115.begin(&Wire)) {
    mplType = MPL_3115A2;
    mpl3115.setMode(MPL3115A2_ALTIMETER);
    Serial.println("MPL3115A2 detected!");
    return true;
  }

  // Fall back to MPL115A2
  Serial.println("MPL3115A2 not detected.");
  Serial.println("Trying MPL115A2...");

  if (mpl115.begin()) {
    // Verify that a plausible measurement is returned
    float test_altitude;
    if (readMPL115(test_altitude)) {
      mplType = MPL_115A2;
      Serial.println("MPL115A2 detected!");
      return true;
    }
  }

  mplType = MPL_NONE;
  Serial.println("No supported MPL sensor detected!");
  return false;
}

// ==================== BASELINE CALIBRATION ====================
bool calibrateAltitude() {
  Serial.println("Calibrating ground altitude...");
  float total_altitude = 0;

  for (unsigned int i = 0; i < BASELINE_SAMPLES; i++) {
    float altitude = 0;
    switch (mplType) {
      case MPL_3115A2:
        mpl3115.startOneShot();
        {
          unsigned long start = millis();
          while (!mpl3115.conversionComplete()) {
            if (millis() - start >= MPL_TIMEOUT_MS) {
              return false;
            }

            delay(1);
          }
        }

        altitude = mpl3115.getLastConversionResults(
          MPL3115A2_ALTITUDE);

        break;

      case MPL_115A2:
        if (!readMPL115(altitude)) {
          return false;
        }
        break;

      default:
        return false;
    }

    if (!isfinite(altitude)) {
      return false;
    }

    total_altitude += altitude;
  }

  baseline_altitude = total_altitude / BASELINE_SAMPLES;
  Serial.print("Baseline altitude: ");
  Serial.print(baseline_altitude * METERS_TO_FEET);
  Serial.println(" ft");

  return true;
}

// ==================== PROCESS ALTITUDE ====================
void processAltitude(float altitude) {
  if (!isfinite(altitude)) {
    mpl_error = true;
    return;
  }

  absolute_altitude = altitude;
  relative_altitude =
    absolute_altitude - baseline_altitude;

  float filtered_altitude = relative_altitude;

  // Only apply software filtering to the MPL115A2
  if (mplType == MPL_115A2) {
    filtered_altitude = filterAltitude(relative_altitude);
  }

  bool measurement_ready =
    (mplType == MPL_3115A2) ||
    (filter_count == FILTER_SIZE); // We don't need to filter the 3115 so ignore filter size condition. 

  if (measurement_ready &&
      filtered_altitude > highest_altitude) {

    highest_altitude = filtered_altitude;
  }

  // Capture one timestamp for both outputs
  unsigned long timestamp_us = micros();

  // ==================== SERIAL OUTPUT ====================
  Serial.print(timestamp_us);
  Serial.print(",");

  Serial.print(pressure_kPa, 6);
  Serial.print(",");

  Serial.print(temperature_C, 6);
  Serial.print(",");

  Serial.print(relative_altitude * METERS_TO_FEET, 4);
  Serial.print(",");

  Serial.print(filtered_altitude * METERS_TO_FEET, 4);
  Serial.print(",");

  Serial.println(highest_altitude * METERS_TO_FEET, 4);

  last_valid_read = millis();
  has_valid_read = true;
  mpl_error = false;

  writeSD(
    timestamp_us,
    pressure_kPa,
    temperature_C,
    relative_altitude * METERS_TO_FEET,
    filtered_altitude * METERS_TO_FEET,
    highest_altitude * METERS_TO_FEET
  );
}

// ==================== MPL SERVICE ====================
void serviceMPL() {
  unsigned long now = millis();
  switch (mplType) {
    case MPL_3115A2:

      // Asynchronous measurement
      if (mpl3115.conversionComplete()) {
        float altitude =
          mpl3115.getLastConversionResults(
            MPL3115A2_ALTITUDE);

        mpl3115.startOneShot();
        last_mpl_read = millis();
        processAltitude(altitude);

      } else if (now - last_mpl_read >= MPL_TIMEOUT_MS) {
        mpl_error = true;
      }

      break;

    case MPL_115A2:
      // Scheduled pressure measurement
      if (now - last_mpl_read >= MPL115_INTERVAL_MS) {
        last_mpl_read = now;
        float altitude;
        if (readMPL115(altitude)) {
          processAltitude(altitude);
        } else {
          mpl_error = true;
        }
      }
      break;

    default:
      mpl_error = true;
      break;
  }
}

// ==================== SETUP ====================

void setup() {
  Serial.begin(115200);
  unsigned long serial_start = millis();
  // Check to make sure that serial is ok
  while (!Serial && millis() - serial_start < 2000) {
    delay(10);
  }

  Wire.begin();

  // Pin configuration
  pinMode(rLed, OUTPUT);
  pinMode(board_sel, INPUT);
  pinMode(buzz, OUTPUT);
  // tone(buzz, 2700);  // Start tone

  isAda = digitalRead(board_sel);

  if (isAda) {
    pinMode(ada_gLed, OUTPUT);
  }

  Serial.print("Ada_Detected: ");
  Serial.println(isAda);

  turnOnLeds(isAda, true);

  // Automatically determine installed sensor
  if (!initializeMPL() || !calibrateAltitude()) {
    Serial.println("MPL Initialization/Calibration Failed!");
    mpl_error = true;

    turnOnLeds(isAda, false);
    digitalWrite(rLed, HIGH);
    while (1) {
      delay(100);
    }
  }

  // Initialize SD card if supported
  // Failure does not prevent normal operation
  if (isAda) {
    if (!initializeSD()) {
      Serial.println(
        "Continuing without SD logging."
      );
    }
  } else {
    Serial.println(
      "Non-Adalogger board: SD disabled."
    );
  }

  // Start the first asynchronous conversion || Characteristic of the 3115A2
  if (mplType == MPL_3115A2) {
    mpl3115.startOneShot();
  }

  last_mpl_read = millis();
  Serial.println("MPL Initialized Successfully!");
  serviceLEDs();
  noTone(buzz);
}

// ==================== MAIN LOOP ====================
void loop() {
  serviceMPL();
  serviceLEDs();
  serviceBuzzer();
  serviceSD();
}
