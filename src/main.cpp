
/*
  TWO-INGREDIENT DISPENSER — Feather ESP32-S3 / PlatformIO
  Rice servo: GPIO 5 (closed 95, partial 76, open 60)
  Beans servo: GPIO 6 (closed 96, partial 115, open 130)
  NAU7802: Feather SDA/SCL, 3V3, GND

  Start, Tare, Continue and final settling do NOT require a
  perfectly stable load-cell reading. Tare and final mass
  instead average 20 raw ADC samples.

  Updated webpage function: sendAction()
  Fixes potential conflict with HTML button command property.

  Servos require an external, regulated 6 V supply with
  common Feather GND.
  Keep an accessible servo-power disconnect.

  Use 45g as max
*/

#include <Arduino.h>
#include <ArduinoJson.h>
#include <Adafruit_NAU7802.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <errno.h>

// ==================== USER CONFIGURATION ====================

constexpr bool CALIBRATE_ON_BOOT = false;

const char WIFI_SSID[] = "YOUR_WIFI_SSID";
const char WIFI_PASSWORD[] = "YOUR_WIFI_PASSWORD";

const char AP_SSID[] = "IngredientDispenser";
const char AP_PASSWORD[] = "PleaseWork";

constexpr int RICE_PIN = 5;
constexpr int BEANS_PIN = 6;

constexpr int STOP_BUTTON_PIN = 9;
constexpr bool USE_PHYSICAL_STOP_BUTTON = false;

// Final physically tested servo angles
constexpr int RICE_CLOSED = 95;
constexpr int RICE_PARTIAL = 76;
constexpr int RICE_OPEN = 60;

constexpr int BEANS_CLOSED = 96;
constexpr int BEANS_PARTIAL = 115;
constexpr int BEANS_OPEN = 130;

// Dispensing tuning values
constexpr float SLOW_ZONE_G = 20.0f;
constexpr float EARLY_STOP_G = 2.0f;
constexpr float PROGRESS_STEP_G = 1.5f;

constexpr uint32_t NO_PROGRESS_MS = 20000;
constexpr uint32_t MAX_STAGE_MS = 120000;
constexpr uint32_t SETTLE_MS = 2500;
constexpr uint32_t SENSOR_STALE_MS = 1500;

constexpr float MAX_SAFE_ADDED_G = 1100.0f;
constexpr float MAX_NEGATIVE_G = -12.0f;

// Calibration settings
constexpr double GRAVITY = 9.80665;
constexpr size_t CAL_POINTS = 5;
constexpr int ADC_DISCARD = 5;
constexpr int ADC_AVERAGE = 20;
constexpr uint32_t ADC_AVERAGE_TIMEOUT_MS = 3000;

// ==================== OBJECTS ====================

Adafruit_NAU7802 nau;

Servo riceServo;
Servo beansServo;

WebServer server(80);

// Same format as the five-point calibration program
struct Calibration {
  double slope;
  double intercept;
};

Calibration calibration = {};

bool sensorFound = false;
bool calibrationLoaded = false;
bool servosReady = false;
bool hasSample = false;
bool stationWiFi = false;

// Load cell variables
float scaleFilteredG = 0.0f;
float tareOffsetG = 0.0f;

uint32_t lastSampleMs = 0;
uint32_t lastLogMs = 0;

// Recipe variables
float riceTargetG = 100.0f;
float beansTargetG = 75.0f;

float riceFinalG = NAN;
float beansFinalG = NAN;

float lastProgressMassG = 0.0f;

uint32_t stageStartMs = 0;
uint32_t progressStartMs = 0;
uint32_t settleStartMs = 0;

String faultText;

// ==================== STATE MACHINE ====================

enum Phase {
  IDLE,
  DISPENSE_RICE,
  SETTLE_RICE,
  WAIT_BOWL_SWAP,
  DISPENSE_BEANS,
  SETTLE_BEANS,
  COMPLETE,
  FAULT
};

Phase phase = IDLE;

const char* phaseName() {
  switch (phase) {
    case IDLE: return "Ready";
    case DISPENSE_RICE: return "Dispensing rice";
    case SETTLE_RICE: return "Rice settling - doors closed";
    case WAIT_BOWL_SWAP: return "Replace bowl, then press CONTINUE";
    case DISPENSE_BEANS: return "Dispensing beans";
    case SETTLE_BEANS: return "Beans settling - doors closed";
    case COMPLETE: return "Recipe complete";
    case FAULT: return "STOPPED / ERROR";
  }
  return "Unknown";
}

bool activelyDispensing() {
  return phase == DISPENSE_RICE || phase == DISPENSE_BEANS;
}

bool activeRecipe() {
  return activelyDispensing() ||
         phase == SETTLE_RICE ||
         phase == SETTLE_BEANS;
}

// ==================== CALIBRATION STORAGE ====================

bool validCalibration(const Calibration& c) {
  return isfinite(c.slope) &&
         c.slope != 0.0 &&
         isfinite(c.intercept);
}

bool saveCalibration(const Calibration& c) {
  Preferences prefs;

  if (!prefs.begin("load-cell", false)) return false;

  bool ok = prefs.putBytes("fit", &c, sizeof(c)) == sizeof(c);

  prefs.end();
  return ok;
}

bool loadCalibration() {
  Preferences prefs;

  if (!prefs.begin("load-cell", true)) return false;

  bool ok = prefs.getBytesLength("fit") == sizeof(calibration) &&
            prefs.getBytes("fit", &calibration, sizeof(calibration))
            == sizeof(calibration);

  prefs.end();
  return ok && validCalibration(calibration);
}

// ==================== ADC AVERAGING ====================

bool readAverageRaw(double& average) {
  uint32_t started = millis();

  double total = 0.0;
  int discarded = 0;
  int accepted = 0;

  while (accepted < ADC_AVERAGE) {
    if ((uint32_t)(millis() - started) >= ADC_AVERAGE_TIMEOUT_MS) {
      Serial.println("ERROR: Timed out averaging NAU7802 readings.");
      return false;
    }

    if (!nau.available()) {
      delay(1);
      continue;
    }

    int32_t sample = nau.read();

    if (discarded < ADC_DISCARD) {
      ++discarded;
    } else {
      total += (double)sample;
      ++accepted;
    }
  }

  average = total / ADC_AVERAGE;
  return true;
}

double rawToGrams(double raw) {
  return (calibration.slope * raw + calibration.intercept)
         * 1000.0 / GRAVITY;
}

// ==================== SERIAL CALIBRATION INPUT ====================

double readMassFromSerial(double previousG, size_t index) {
  String line;

  while (true) {
    while (Serial.available()) {
      char ch = (char)Serial.read();

      if (ch == '\r') continue;

      if (ch != '\n') {
        if (line.length() < 40) line += ch;
        continue;
      }

      line.trim();

      errno = 0;
      char* end = nullptr;
      double grams = strtod(line.c_str(), &end);

      bool ok = end != line.c_str() &&
                *end == '\0' &&
                errno != ERANGE &&
                isfinite(grams) &&
                grams >= 0.0;

      if (index == 0) {
        ok = ok && grams == 0.0;
      } else {
        ok = ok && grams > previousG;
      }

      if (ok) {
        Serial.printf("Accepted: %.3f g\n", grams);
        return grams;
      }

      Serial.println(
        index == 0
          ? "Enter 0 then press Enter:"
          : "Enter a larger known TOTAL mass in grams, then Enter:"
      );

      line = "";
    }

    delay(5);
  }
}

// ==================== FIVE-POINT CALIBRATION ====================

bool calibrateFivePoints(Calibration& result) {
  double raw[CAL_POINTS];
  double forceN[CAL_POINTS];
  double massG[CAL_POINTS];

  double previousG = -1.0;

  Serial.println("\n=== FIVE-POINT LOAD CELL CALIBRATION ===");
  Serial.println("Suggested TOTAL added masses: 0, 50, 100, 200, 500 g");
  Serial.println("Keep the empty bowl/platform on the load cell.");
  Serial.println("Use accurately known masses.");

  for (size_t i = 0; i < CAL_POINTS; ++i) {
    Serial.printf(
      "\nPOINT %u / %u\n",
      (unsigned)(i + 1),
      (unsigned)CAL_POINTS
    );

    if (i == 0) {
      Serial.println("Leave bowl EMPTY. Enter 0:");
    } else {
      Serial.printf(
        "Place next TOTAL known mass (> %.3f g). Enter its mass:\n",
        previousG
      );
    }

    massG[i] = readMassFromSerial(previousG, i);
    previousG = massG[i];

    delay(1000);

    if (!readAverageRaw(raw[i])) return false;

    forceN[i] = massG[i] * GRAVITY / 1000.0;

    Serial.printf(
      "Mass %.3f g | Raw %.2f\n",
      massG[i],
      raw[i]
    );
  }

  // Least-squares linear regression
  double meanRaw = 0.0;
  double meanForce = 0.0;

  for (size_t i = 0; i < CAL_POINTS; ++i) {
    meanRaw += raw[i];
    meanForce += forceN[i];
  }

  meanRaw /= CAL_POINTS;
  meanForce /= CAL_POINTS;

  double sxx = 0.0;
  double sxy = 0.0;

  for (size_t i = 0; i < CAL_POINTS; ++i) {
    double dx = raw[i] - meanRaw;

    sxx += dx * dx;
    sxy += dx * (forceN[i] - meanForce);
  }

  if (sxx < 1.0) {
    Serial.println("ERROR: Insufficient response from sensor.");
    return false;
  }

  result.slope = sxy / sxx;
  result.intercept = meanForce - result.slope * meanRaw;

  if (!validCalibration(result)) return false;

  double errorSquared = 0.0;

  Serial.println("\nKnown(g)  Fitted(g)  Error(g)");

  for (size_t i = 0; i < CAL_POINTS; ++i) {
    double predictedG =
      (result.slope * raw[i] + result.intercept)
      * 1000.0 / GRAVITY;

    double errorG = predictedG - massG[i];

    errorSquared += errorG * errorG;

    Serial.printf(
      "%8.2f %10.2f %+9.2f\n",
      massG[i],
      predictedG,
      errorG
    );
  }

  Serial.printf("Slope (N/count): %.12g\n", result.slope);
  Serial.printf("Intercept (N): %.12g\n", result.intercept);
  Serial.printf(
    "Fit RMSE: %.3f g\n",
    sqrt(errorSquared / CAL_POINTS)
  );

  if (!saveCalibration(result)) {
    Serial.println("ERROR: Could not save calibration to ESP32 flash.");
    return false;
  }

  Serial.println(
    "CALIBRATION SAVED. Set CALIBRATE_ON_BOOT=false for next normal upload."
  );

  return true;
}

// ==================== LIVE LOAD CELL ====================

bool scaleHealthy() {
  return sensorFound &&
         calibrationLoaded &&
         hasSample &&
         isfinite(scaleFilteredG) &&
         (uint32_t)(millis() - lastSampleMs) < SENSOR_STALE_MS;
}

float bowlMassG() {
  return scaleFilteredG - tareOffsetG;
}

void serviceScale() {
  if (!sensorFound || !calibrationLoaded || !nau.available()) return;

  float grams = (float)rawToGrams((double)nau.read());

  if (!isfinite(grams)) return;

  if (!hasSample) {
    scaleFilteredG = grams;
    hasSample = true;
  } else {
    scaleFilteredG = 0.30f * grams + 0.70f * scaleFilteredG;
  }

  lastSampleMs = millis();
}

// ==================== TARE ====================

bool captureTare() {
  if (!scaleHealthy()) return false;

  double averageRaw;

  if (!readAverageRaw(averageRaw)) return false;

  float grams = (float)rawToGrams(averageRaw);

  if (!isfinite(grams)) return false;

  scaleFilteredG = grams;
  tareOffsetG = grams;
  lastSampleMs = millis();

  Serial.printf("Tare saved: %.2f g\n", tareOffsetG);

  return true;
}

// ==================== FINAL WEIGHT MEASUREMENT ====================

bool captureFinalMass(float& resultG) {
  double averageRaw;

  if (!readAverageRaw(averageRaw)) return false;

  float grams = (float)rawToGrams(averageRaw);

  if (!isfinite(grams)) return false;

  scaleFilteredG = grams;
  lastSampleMs = millis();

  resultG = grams - tareOffsetG;
  return true;
}

// ==================== SERVO CONTROL ====================

void closeBoth() {
  if (riceServo.attached()) riceServo.write(RICE_CLOSED);
  if (beansServo.attached()) beansServo.write(BEANS_CLOSED);
}

// ==================== FAULT HANDLING ====================

void enterFault(const String& why) {
  closeBoth();

  faultText = why;
  phase = FAULT;

  Serial.print("FAULT: ");
  Serial.println(why);
}

// ==================== RECIPE CONTROL ====================

void beginStage(Phase next) {
  closeBoth();

  phase = next;

  stageStartMs = millis();
  progressStartMs = stageStartMs;
  lastProgressMassG = 0.0f;

  Serial.printf(
    "Starting %s; target %.1f g\n",
    next == DISPENSE_RICE ? "RICE" : "BEANS",
    next == DISPENSE_RICE ? riceTargetG : beansTargetG
  );
}

void closeAndSettle() {
  closeBoth();

  settleStartMs = millis();

  phase = phase == DISPENSE_RICE
            ? SETTLE_RICE
            : SETTLE_BEANS;

  Serial.println(
    "Doors closed; measuring final weight after fixed settling delay."
  );
}

// ==================== AUTOMATIC DISPENSING ====================

void serviceRecipe() {
  if (!activeRecipe()) return;

  if (!scaleHealthy()) {
    enterFault("Load cell not responding or reading is stale.");
    return;
  }

  float mass = bowlMassG();

  if (!isfinite(mass) ||
      mass < MAX_NEGATIVE_G ||
      mass > MAX_SAFE_ADDED_G) {
    enterFault("Abnormal weight reading. Check scale mounting and bowl.");
    return;
  }

  // Wait after closing the dispensing door
  if (phase == SETTLE_RICE || phase == SETTLE_BEANS) {
    if ((uint32_t)(millis() - settleStartMs) < SETTLE_MS) {
      return;
    }

    float finalMass;

    if (!captureFinalMass(finalMass)) {
      enterFault("Could not average final weight.");
      return;
    }

    if (phase == SETTLE_RICE) {
      riceFinalG = finalMass;

      Serial.printf("Final rice: %.2f g\n", riceFinalG);

      if (beansTargetG > 0) {
        phase = WAIT_BOWL_SWAP;

        Serial.println(
          "Swap bowls, then press CONTINUE on the website."
        );
      } else {
        phase = COMPLETE;
      }

    } else {
      beansFinalG = finalMass;
      phase = COMPLETE;

      Serial.printf(
        "Final beans: %.2f g. RECIPE COMPLETE.\n",
        beansFinalG
      );
    }

    return;
  }

  // Determine current ingredient target
  float target = phase == DISPENSE_RICE
                   ? riceTargetG
                   : beansTargetG;

  float remaining = target - mass;

  float stopMargin = fminf(EARLY_STOP_G, 0.10f * target);

  // Close before reaching the target to allow for falling food
  if (remaining <= stopMargin) {
    closeAndSettle();
    return;
  }

  uint32_t now = millis();

  // Maximum stage duration
  if ((uint32_t)(now - stageStartMs) > MAX_STAGE_MS) {
    enterFault("Maximum dispensing time exceeded.");
    return;
  }

  // Check whether weight is increasing
  if (mass >= lastProgressMassG + PROGRESS_STEP_G) {
    lastProgressMassG = mass;
    progressStartMs = now;
  }

  if ((uint32_t)(now - progressStartMs) > NO_PROGRESS_MS) {
    enterFault("No progress: hopper may be empty or blocked.");
    return;
  }

  // Use partial opening near the target
  bool partial = remaining <= SLOW_ZONE_G;

  if (phase == DISPENSE_RICE) {
    riceServo.write(partial ? RICE_PARTIAL : RICE_OPEN);
    beansServo.write(BEANS_CLOSED);
  } else {
    riceServo.write(RICE_CLOSED);
    beansServo.write(partial ? BEANS_PARTIAL : BEANS_OPEN);
  }
}

// ==================== WEBPAGE ====================

const char PAGE[] PROGMEM = R"HTML(
<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Two-Ingredient Dispenser</title>

<style>
body {
  background: #f4f6f9;
  color: #18283b;
  font: 16px Arial, sans-serif;
  max-width: 620px;
  margin: 25px auto;
  padding: 0 16px;
}
section {
  background: white;
  border: 1px solid #dce4ed;
  border-radius: 12px;
  padding: 17px;
  margin: 15px 0;
}
label {
  display: block;
  margin: 12px 0;
}
input {
  width: 100px;
  padding: 8px;
  font-size: 16px;
}
button {
  background: #146c8a;
  color: white;
  border: 0;
  padding: 11px 13px;
  border-radius: 7px;
  margin: 4px;
  cursor: pointer;
  font-weight: bold;
}
button.stop {
  background: #b12626;
}
small {
  color: #53677b;
}
#message {
  white-space: pre-wrap;
  color: #78501a;
}
</style>
</head>

<body>

<h1>Two-Ingredient Recipe Dispenser</h1>
<small>Feather ESP32-S3 · NAU7802 · Two servo doors</small>

<section>
<h2>Enter recipe</h2>

<label>
Rice target (g):
<input id="rice" type="number" min="0" max="1000" step="1" value="100">
</label>

<label>
Beans target (g):
<input id="beans" type="number" min="0" max="1000" step="1" value="75">
</label>

<p><small>Put an EMPTY bowl on the scale before pressing Start.</small></p>

<button onclick="sendAction('start')">START RECIPE</button>
<button class="stop" onclick="sendAction('stop')">STOP / CLOSE DOORS</button>
</section>

<section>
<h2>System status</h2>

<p><b>State:</b> <span id="phase">Connecting...</span></p>
<p><b>Current bowl:</b> <span id="mass">--</span> g</p>
<p><b>Rice result:</b> <span id="riceFinal">--</span> g</p>
<p><b>Beans result:</b> <span id="beansFinal">--</span> g</p>
<p><b>Load cell:</b> <span id="health">--</span></p>

<p><small>
After rice finishes, replace its bowl with a new EMPTY bowl, then Continue.
</small></p>

<button onclick="sendAction('continue')">BOWL CHANGED - CONTINUE</button>
<button onclick="sendAction('tare')">TARE (WHEN IDLE)</button>

<p id="message" aria-live="polite"></p>
</section>

<script>

// UPDATED: Use sendAction instead of command.
async function sendAction(action) {
  const params = new URLSearchParams();

  if (action === 'start') {
    params.set('rice', document.getElementById('rice').value);
    params.set('beans', document.getElementById('beans').value);
  }

  try {
    const r = await fetch('/' + action, {
      method: 'POST',
      body: params,
      cache: 'no-store'
    });

    document.getElementById('message').textContent = await r.text();

  } catch (e) {
    document.getElementById('message').textContent =
      'Connection error: ' + e;
  }

  refresh();
}

async function refresh() {
  try {
    const r = await fetch('/status', { cache: 'no-store' });
    const s = await r.json();

    document.getElementById('phase').textContent = s.phase;

    document.getElementById('mass').textContent =
      s.mass_g === null ? '--' : s.mass_g.toFixed(1);

    document.getElementById('riceFinal').textContent =
      s.rice_final_g === null ? '--' : s.rice_final_g.toFixed(1);

    document.getElementById('beansFinal').textContent =
      s.beans_final_g === null ? '--' : s.beans_final_g.toFixed(1);

    document.getElementById('health').textContent =
      s.sensor_ok ? 'Ready' : 'NOT READY';

    if (s.error) {
      document.getElementById('message').textContent = s.error;
    }

  } catch (e) {
    document.getElementById('phase').textContent = 'Connection lost';
  }
}

setInterval(refresh, 700);
refresh();

</script>
</body>
</html>
)HTML";

// ==================== WEB RESPONSE ====================

void sendText(int code, const String& message) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "text/plain; charset=utf-8", message);
}

// ==================== TARGET VALIDATION ====================

bool parseTarget(const String& str, float& result) {
  if (str.isEmpty() || str.length() > 4) return false;

  for (size_t i = 0; i < str.length(); ++i) {
    if (str[i] < '0' || str[i] > '9') return false;
  }

  int n = str.toInt();

  if (n < 0 || n > 1000) return false;

  result = (float)n;
  return true;
}

// ==================== WEB SERVER ROUTES ====================

void setupRoutes() {

  // Main webpage
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html; charset=utf-8", PAGE);
  });

  // Live status updates
  server.on("/status", HTTP_GET, []() {
    JsonDocument doc;

    doc["phase"] = phaseName();
    doc["sensor_ok"] = scaleHealthy();

    if (scaleHealthy()) {
      doc["mass_g"] = bowlMassG();
    } else {
      doc["mass_g"] = nullptr;
    }

    if (isfinite(riceFinalG)) {
      doc["rice_final_g"] = riceFinalG;
    } else {
      doc["rice_final_g"] = nullptr;
    }

    if (isfinite(beansFinalG)) {
      doc["beans_final_g"] = beansFinalG;
    } else {
      doc["beans_final_g"] = nullptr;
    }

    doc["error"] = faultText;

    String json;
    serializeJson(doc, json);

    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", json);
  });

  // START RECIPE
  server.on("/start", HTTP_POST, []() {
    if (phase != IDLE && phase != COMPLETE && phase != FAULT) {
      sendText(409, "Recipe already active. Stop it first.");
      return;
    }

    if (USE_PHYSICAL_STOP_BUTTON &&
        digitalRead(STOP_BUTTON_PIN) == LOW) {
      sendText(409, "Release the physical STOP button before starting.");
      return;
    }

    if (!servosReady || !scaleHealthy()) {
      sendText(503, "Servos or load cell are not responding.");
      return;
    }

    float rice, beans;

    if (!parseTarget(server.arg("rice"), rice) ||
        !parseTarget(server.arg("beans"), beans) ||
        rice + beans <= 0.0f) {
      sendText(
        400,
        "Use whole-number targets 0-1000 g; at least one must be above zero."
      );
      return;
    }

    closeBoth();

    // Automatically tare the first bowl
    if (!captureTare()) {
      sendText(503, "Unable to read the load cell for initial tare.");
      return;
    }

    riceTargetG = rice;
    beansTargetG = beans;

    riceFinalG = NAN;
    beansFinalG = NAN;

    faultText = "";

    beginStage(rice > 0.0f ? DISPENSE_RICE : DISPENSE_BEANS);

    sendText(200, "Recipe started. Initial bowl automatically tared.");
  });

  // CONTINUE AFTER BOWL CHANGE
  server.on("/continue", HTTP_POST, []() {
    if (phase != WAIT_BOWL_SWAP) {
      sendText(409, "Wait for the bowl-change state after rice finishes.");
      return;
    }

    if (USE_PHYSICAL_STOP_BUTTON &&
        digitalRead(STOP_BUTTON_PIN) == LOW) {
      sendText(409, "Release physical STOP button before continuing.");
      return;
    }

    if (!scaleHealthy() || !captureTare()) {
      sendText(503, "Could not read/tare the new bowl. Check the load cell.");
      return;
    }

    beginStage(DISPENSE_BEANS);

    sendText(200, "New bowl tared. Beans dispensing started.");
  });

  // STOP
  server.on("/stop", HTTP_POST, []() {
    enterFault("STOP requested. Both servo doors commanded closed.");

    sendText(200, "STOP acknowledged; doors commanded closed.");
  });

  // TARE
  server.on("/tare", HTTP_POST, []() {
    if (phase != IDLE && phase != COMPLETE && phase != FAULT) {
      sendText(409, "Tare only allowed when not dispensing.");
      return;
    }

    if (!scaleHealthy() || !captureTare()) {
      sendText(503, "Could not tare: load cell is not responding.");
      return;
    }

    sendText(200, "Tare complete (20 ADC samples averaged). Weight zero updated.");
  });

  server.onNotFound([]() {
    sendText(404, "Not found");
  });
}

// ==================== WI-FI CONNECTION ====================

void beginWiFi() {
  WiFi.mode(WIFI_STA);

  if (strcmp(WIFI_SSID, "YOUR_WIFI_SSID") != 0) {
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    Serial.print("Connecting to Wi-Fi");

    uint32_t started = millis();

    while (WiFi.status() != WL_CONNECTED &&
           (uint32_t)(millis() - started) < 12000) {
      delay(250);
      Serial.print(".");
    }

    Serial.println();
  }

  if (WiFi.status() == WL_CONNECTED) {
    stationWiFi = true;

    Serial.print("Open webpage: http://");
    Serial.println(WiFi.localIP());

  } else {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);

    if (WiFi.softAP(AP_SSID, AP_PASSWORD)) {
      stationWiFi = false;

      Serial.print("Connect device to Wi-Fi network: ");
      Serial.println(AP_SSID);

      Serial.print("Open webpage: http://");
      Serial.println(WiFi.softAPIP());

    } else {
      Serial.println("ERROR: Could not create Wi-Fi access point.");
    }
  }
}

// ==================== SETUP ====================

void setup() {
  Serial.begin(115200);
  delay(1500);

  if (USE_PHYSICAL_STOP_BUTTON) {
    pinMode(STOP_BUTTON_PIN, INPUT_PULLUP);
  }

  // Initialize servos
  riceServo.setPeriodHertz(50);
  beansServo.setPeriodHertz(50);

  riceServo.attach(RICE_PIN, 1000, 2000);
  beansServo.attach(BEANS_PIN, 1000, 2000);

  servosReady = riceServo.attached() && beansServo.attached();

  closeBoth();

  Serial.println(
    servosReady
      ? "Both servos commanded CLOSED."
      : "ERROR: Servo attach failed."
  );

  // Initialize load cell
  Wire.begin();

  sensorFound = nau.begin();

  if (!sensorFound) {
    faultText = "NAU7802 not detected. Check I2C wiring.";
    phase = FAULT;

    Serial.println(faultText);

  } else {
    nau.setLDO(NAU7802_3V0);
    nau.setGain(NAU7802_GAIN_128);
    nau.setRate(NAU7802_RATE_80SPS);

    delay(1000);

    if (CALIBRATE_ON_BOOT) {
      Serial.println("Calibration mode: both servo doors remain closed.");
      Serial.println("Open Serial Monitor (115200) to enter five masses.");

      Calibration newFit = {};

      calibrationLoaded = calibrateFivePoints(newFit);

      if (calibrationLoaded) {
        calibration = newFit;
      }

    } else {
      calibrationLoaded = loadCalibration();
    }

    if (!calibrationLoaded) {
      faultText = "Calibration unavailable. Run five-point calibration first.";
      phase = FAULT;

      Serial.println(faultText);

    } else {
      Serial.printf(
        "Calibration loaded: slope %.12g, intercept %.12g\n",
        calibration.slope,
        calibration.intercept
      );
    }
  }

  // Initialize website
  closeBoth();

  setupRoutes();
  beginWiFi();

  server.begin();

  Serial.println("Webserver started. Put EMPTY bowl on scale.");
}

// ==================== MAIN LOOP ====================

void loop() {
  serviceScale();
  server.handleClient();

  // Close doors if normal Wi-Fi disconnects
  if (stationWiFi &&
      WiFi.status() != WL_CONNECTED &&
      activeRecipe()) {
    enterFault("Wi-Fi disconnected during dispensing.");
  }

  // Optional physical STOP button
  if (USE_PHYSICAL_STOP_BUTTON &&
      digitalRead(STOP_BUTTON_PIN) == LOW &&
      phase != FAULT) {
    enterFault("Physical STOP button pressed.");
  }

  serviceRecipe();

  // Print status once per second
  if ((uint32_t)(millis() - lastLogMs) >= 1000) {
    lastLogMs = millis();

    if (scaleHealthy()) {
      Serial.printf(
        "%s | bowl %.1f g | Rice target %.0f g | Beans target %.0f g\n",
        phaseName(),
        bowlMassG(),
        riceTargetG,
        beansTargetG
      );
    }
  }

  delay(2);
}
