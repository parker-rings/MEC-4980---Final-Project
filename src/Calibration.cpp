/*
#include <Arduino.h>
#include <ESP32Servo.h>

// ==================================================
// TWO-INGREDIENT DISPENSER - DOOR POSITION TEST
// Adafruit Feather ESP32-S3
// PowerHobby 88MG Servo Motors
// ==================================================

// Servo pins
const int RICE_PIN = 5;
const int BEANS_PIN = 6;

// Servo objects
Servo riceServo;
Servo beansServo;

// Rice door positions
const int RICE_CLOSED = 95; // Checked and good
const int RICE_PARTIAL = 76; // checked and good
const int RICE_OPEN = 60; // checked and good

// Beans door positions
const int BEANS_CLOSED = 96; // checked and good
const int BEANS_PARTIAL = 115; // checked and good
const int BEANS_OPEN = 130; // checked and good

void setup() {

  Serial.begin(115200);
  delay(1500);

  riceServo.setPeriodHertz(50);
  beansServo.setPeriodHertz(50);

  riceServo.attach(RICE_PIN, 1000, 2000);
  beansServo.attach(BEANS_PIN, 1000, 2000);

  // Begin with both doors closed
  riceServo.write(RICE_CLOSED);
  beansServo.write(BEANS_CLOSED);

  Serial.println("Both dispensing doors closed");

  delay(3000);
}



void loop() {

  // ======================================
  // RICE DOOR TEST
  // ======================================

  Serial.println("Rice door partially open");
  riceServo.write(RICE_PARTIAL);
  delay(2000);

  Serial.println("Rice door fully open");
  riceServo.write(RICE_OPEN);
  delay(2000);

  Serial.println("Rice door closed");
  riceServo.write(RICE_CLOSED);
  delay(3000);

  // ======================================
  // BEANS DOOR TEST
  // ======================================

  Serial.println("Beans door partially open");
  beansServo.write(BEANS_PARTIAL);
  delay(2000);

  Serial.println("Beans door fully open");
  beansServo.write(BEANS_OPEN);
  delay(2000);

  Serial.println("Beans door closed");
  beansServo.write(BEANS_CLOSED);
  delay(3000);
}
*/



#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_NAU7802.h>
#include <Preferences.h>
#include <math.h>
#include <stdlib.h>
#include <errno.h>

// =====================================================
// ADVANCED MECHATRONICS
// FIVE-POINT LOAD CELL CALIBRATION
// Feather ESP32-S3 + NAU7802 + 10 kg Load Cell
// =====================================================

// bag is 12, bowl is 18, bowl+bag is 30, bowl+big is 61

// Set true to calibrate.
// Set false after saving calibration.
constexpr bool CALIBRATE_ON_BOOT = true;

constexpr size_t POINT_COUNT = 5;
constexpr int SAMPLES_PER_POINT = 20;
constexpr int DISCARD_SAMPLES = 5;

constexpr double GRAVITY = 9.80665;
constexpr uint32_t SAMPLE_TIMEOUT_MS = 3000;

Adafruit_NAU7802 nau;

// Keep this structure unchanged for the final program.
// Force (N) = slope * raw + intercept
struct Calibration {
  double slope;
  double intercept;
};

Calibration calibration = {};

// =====================================================
// CALIBRATION STORAGE
// =====================================================

bool validCalibration(const Calibration &c) {
  return isfinite(c.slope) &&
         c.slope != 0.0 &&
         isfinite(c.intercept);
}

bool saveCalibration(const Calibration &c) {

  Preferences prefs;

  if (!prefs.begin("load-cell", false)) {
    return false;
  }

  bool saved =
      prefs.putBytes("fit", &c, sizeof(c))
      == sizeof(c);

  prefs.end();
  return saved;
}

bool loadCalibration(Calibration &c) {

  Preferences prefs;

  if (!prefs.begin("load-cell", true)) {
    return false;
  }

  bool loaded =
      prefs.getBytesLength("fit") == sizeof(c) &&
      prefs.getBytes("fit", &c, sizeof(c))
      == sizeof(c);

  prefs.end();

  return loaded && validCalibration(c);
}

// =====================================================
// READ SENSOR
// =====================================================

bool readSample(int32_t &sample) {

  uint32_t start = millis();

  while (!nau.available()) {

    if (millis() - start >= SAMPLE_TIMEOUT_MS) {
      Serial.println("ERROR: Sensor timeout.");
      return false;
    }

    delay(1);
  }

  sample = nau.read();
  return true;
}

// =====================================================
// AVERAGE RAW READINGS
// =====================================================

bool readAverage(double &average) {

  int32_t value;

  // Discard initial readings
  for (int i = 0; i < DISCARD_SAMPLES; i++) {
    if (!readSample(value)) {
      return false;
    }
  }

  double sum = 0.0;

  // Average 20 samples
  for (int i = 0; i < SAMPLES_PER_POINT; i++) {

    if (!readSample(value)) {
      return false;
    }

    sum += value;
  }

  average = sum / SAMPLES_PER_POINT;
  return true;
}

// =====================================================
// READ KNOWN MASS FROM SERIAL MONITOR
// =====================================================

double readMassFromSerial(double previousMassG,
                          size_t pointIndex) {

  String line;

  while (true) {

    while (Serial.available()) {

      char ch = (char)Serial.read();

      if (ch == '\r') {
        continue;
      }

      if (ch != '\n') {
        if (line.length() < 40) {
          line += ch;
        }
        continue;
      }

      line.trim();

      errno = 0;
      char *end = nullptr;

      double value = strtod(line.c_str(), &end);

      bool valid =
          end != line.c_str() &&
          *end == '\0' &&
          errno != ERANGE &&
          isfinite(value) &&
          value >= 0.0;

      if (valid && pointIndex == 0) {
        valid = (value == 0.0);
      }

      if (valid && pointIndex > 0) {
        valid = value > previousMassG;
      }

      if (valid) {

        Serial.printf(
            "Accepted mass: %.3f g\n", value
        );

        return value;
      }

      if (pointIndex == 0) {
        Serial.println(
            "Enter 0 for the empty scale:"
        );
      } else {
        Serial.printf(
            "Enter a mass greater than %.3f g:\n",
            previousMassG
        );
      }

      line = "";
    }

    delay(5);
  }
}

// =====================================================
// FIVE-POINT CALIBRATION
// =====================================================

bool runFivePointCalibration(Calibration &result) {

  double raw[POINT_COUNT];
  double forceN[POINT_COUNT];
  double massesG[POINT_COUNT];

  Serial.println();
  Serial.println("=================================");
  Serial.println("FIVE-POINT LOAD CELL CALIBRATION");
  Serial.println("=================================");

  Serial.println("Suggested masses:");
  Serial.println("0, 50, 100, 200, 500 grams");
  Serial.println("Use actual known masses in increasing order.");

  double previousMassG = -1.0;

  // -------------------------------------------------
  // COLLECT FIVE MEASUREMENT POINTS
  // -------------------------------------------------

  for (size_t i = 0; i < POINT_COUNT; i++) {

    Serial.println();

    Serial.printf(
        "CALIBRATION POINT %u OF %u\n",
        (unsigned)(i + 1),
        (unsigned)POINT_COUNT
    );

    if (i == 0) {

      Serial.println("Leave the platform/bowl empty.");
      Serial.println("Wait for the sensor to settle.");
      Serial.println("Type 0 and press ENTER:");

    } else {

      Serial.println("Place the next known mass.");
      Serial.println("Wait for the sensor to settle.");

      Serial.printf(
          "Enter TOTAL added mass in grams (> %.3f):\n",
          previousMassG
      );
    }

    // Obtain known mass
    massesG[i] =
        readMassFromSerial(previousMassG, i);

    previousMassG = massesG[i];

    delay(1000);

    // Obtain corresponding raw measurement
    if (!readAverage(raw[i])) {
      return false;
    }

    // Convert mass in grams to force in newtons
    forceN[i] =
        (massesG[i] / 1000.0) * GRAVITY;

    Serial.printf(
        "Mass: %.3f g | Average raw: %.2f\n",
        massesG[i],
        raw[i]
    );
  }

  // -------------------------------------------------
  // LEAST-SQUARES LINEAR REGRESSION
  // Force = slope * raw + intercept
  // -------------------------------------------------

  double meanRaw = 0.0;
  double meanForce = 0.0;

  for (size_t i = 0; i < POINT_COUNT; i++) {

    meanRaw += raw[i];
    meanForce += forceN[i];
  }

  meanRaw /= POINT_COUNT;
  meanForce /= POINT_COUNT;

  double sumXX = 0.0;
  double sumXY = 0.0;

  for (size_t i = 0; i < POINT_COUNT; i++) {

    double dx = raw[i] - meanRaw;
    double dy = forceN[i] - meanForce;

    sumXX += dx * dx;
    sumXY += dx * dy;
  }

  if (sumXX < 1.0) {

    Serial.println(
        "ERROR: Raw readings did not change enough."
    );

    return false;
  }

  // Calculate best-fit slope and intercept
  result.slope = sumXY / sumXX;

  result.intercept =
      meanForce - result.slope * meanRaw;

  if (!validCalibration(result)) {

    Serial.println(
        "ERROR: Invalid calibration coefficients."
    );

    return false;
  }

  // -------------------------------------------------
  // CALIBRATION ACCURACY
  // -------------------------------------------------

  double sumSquaredErrorG = 0.0;

  Serial.println();
  Serial.println("CALIBRATION RESULTS");
  Serial.println("Known (g) | Fitted (g) | Error (g)");

  for (size_t i = 0; i < POINT_COUNT; i++) {

    double predictedForce =
        result.slope * raw[i] +
        result.intercept;

    double predictedMassG =
        predictedForce * 1000.0 / GRAVITY;

    double errorG =
        predictedMassG - massesG[i];

    sumSquaredErrorG += errorG * errorG;

    Serial.printf(
        "%9.2f | %10.2f | %+9.2f\n",
        massesG[i],
        predictedMassG,
        errorG
    );
  }

  double rmseG =
      sqrt(sumSquaredErrorG / POINT_COUNT);

  Serial.println();
  Serial.println("=================================");
  Serial.println("CALIBRATION COEFFICIENTS");
  Serial.println("=================================");

  Serial.printf(
      "Slope (N/count): %.12g\n",
      result.slope
  );

  Serial.printf(
      "Intercept (N): %.12g\n",
      result.intercept
  );

  Serial.printf(
      "Calibration RMSE: %.3f g\n",
      rmseG
  );

  if (rmseG > 5.0) {
    Serial.println(
        "WARNING: Large calibration error."
    );
  }

  // Save coefficients to flash memory
  if (!saveCalibration(result)) {

    Serial.println(
        "ERROR: Failed to save calibration."
    );

    return false;
  }

  Serial.println();
  Serial.println("CALIBRATION COMPLETE!");
  Serial.println("Coefficients saved successfully.");
  Serial.println(
      "Set CALIBRATE_ON_BOOT = false for future uploads."
  );

  return true;
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);
  delay(2000);

  Wire.begin();

  Serial.println("Starting NAU7802...");

  if (!nau.begin()) {

    Serial.println(
        "ERROR: NAU7802 not detected!"
    );

    while (true) {
      delay(1000);
    }
  }

  Serial.println("NAU7802 Connected!");

  nau.setLDO(NAU7802_3V0);
  nau.setGain(NAU7802_GAIN_128);
  nau.setRate(NAU7802_RATE_80SPS);

  delay(1000);

  bool ready;

  if (CALIBRATE_ON_BOOT) {

    ready =
        runFivePointCalibration(calibration);

  } else {

    ready =
        loadCalibration(calibration);
  }

  if (!ready) {

    Serial.println("Calibration unavailable.");

    while (true) {
      delay(1000);
    }
  }

  Serial.println();
  Serial.println("LIVE WEIGHT MEASUREMENT");
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  double averageRaw;

  if (!readAverage(averageRaw)) {
    return;
  }

  // Raw reading to calibrated force
  double forceN =
      calibration.slope * averageRaw +
      calibration.intercept;

  // Force to mass in grams
  double massG =
      forceN * 1000.0 / GRAVITY;

  if (isfinite(massG)) {

    Serial.printf(
        "Raw: %.0f | Force: %.4f N | Weight: %.2f g\n",
        averageRaw,
        forceN,
        massG
    );

  } else {

    Serial.println(
        "ERROR: Invalid weight reading."
    );
  }

  delay(300);
}
