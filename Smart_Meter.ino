
// ---------------- BLYNK CREDENTIALS ----------------

#define BLYNK_TEMPLATE_ID "TMPL3TPz98epC"
#define BLYNK_TEMPLATE_NAME "IoT Smart Meter Sytem"
#define BLYNK_AUTH_TOKEN "gMSj-oQs7knhda-_EZAc4bhA14FKdutf"

// ---------------- LIBRARIES ----------------

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Preferences.h>
#include <WiFiClientSecure.h>
#include <UniversalTelegramBot.h>
#include <ArduinoJson.h>
#include <math.h>
#include <time.h>

// ---------------- WIFI CREDENTIALS ----------------

char ssid[] = "OnePlus Nord 4";
char pass[] = "goragaur";

// ---------------- TELEGRAM CREDENTIALS ----------------

#define TELEGRAM_BOT_TOKEN "8751178624:AAFekxq3Xcjo-DcFFBX9mDNEjl6x4NPm3r8"
#define TELEGRAM_CHAT_ID "8974592766"

// ---------------- PIN CONFIGURATION ----------------

const int CURRENT_PIN = 34;
const int VOLTAGE_PIN = 35;
const int CAL_BUTTON_PIN = 25;

const int SDA_PIN = 21;
const int SCL_PIN = 22;

// ---------------- OBJECTS ----------------

LiquidCrystal_I2C lcd(0x27, 16, 2);

BlynkTimer timer;
Preferences preferences;

WiFiClientSecure telegramClient;

UniversalTelegramBot telegramBot(
  TELEGRAM_BOT_TOKEN,
  telegramClient
);

// ---------------- SENSOR CALIBRATION ----------------

// ACS712 20A sensor
const int ACS712_RANGE_A = 20;

// Initial estimates: calibrate using a reference meter
const float DEFAULT_I_SCALE = 124.0f;
const float DEFAULT_V_SCALE = 0.5555f;

float currentCountsPerAmp = DEFAULT_I_SCALE;
float voltageScale = DEFAULT_V_SCALE;
float currentNoiseADC = 0.0f;

const float MIN_CURRENT_A = 0.05f;

// Change to -1 only if sensor polarity is reversed
const int CURRENT_POLARITY = 1;

// ---------------- BILLING AND ALERTS ----------------

const float COST_PER_KWH = 8.0f;

const float CURRENT_ALERT_A = 6.0f;
const float CURRENT_RECOVERY_A = 1.8f;

// ---------------- MEASUREMENT VARIABLES ----------------

float voltage = 0.0f;
float current = 0.0f;
float power = 0.0f;
float apparentPower = 0.0f;
float powerFactor = 0.0f;

double energyKWh = 0.0;
double totalCost = 0.0;

float voltageRMSCounts = 0.0f;
float currentRMSCounts = 0.0f;
float correctedCurrentRMS = 0.0f;
float powerCounts = 0.0f;

float voltageADCMean = 0.0f;
float currentADCMean = 0.0f;

int voltageMin = 0;
int voltageMax = 0;
int currentMin = 0;
int currentMax = 0;

bool sensorsValid = false;
bool previousValid = false;

float previousPower = 0.0f;

double skippedSeconds = 0.0;

// ---------------- CONNECTION STATUS ----------------

bool telegramConnected = false;

bool highCurrent = false;
bool reportedHigh = false;

// ---------------- TIMING ----------------

const unsigned long MEASURE_INTERVAL = 2000UL;
const unsigned long MAX_ENERGY_INTERVAL = 5000UL;

const unsigned long TELEGRAM_TEST_INTERVAL = 30000UL;
const unsigned long TELEGRAM_POLL_INTERVAL = 5000UL;
const unsigned long ALERT_INTERVAL = 60000UL;
const unsigned long SAVE_INTERVAL = 60000UL;

unsigned long lastMeasure = 0;
unsigned long lastEnergySave = 0;
unsigned long lastTelegramTest = 0;
unsigned long lastTelegramPoll = 0;
unsigned long lastTelegramAttempt = 0;

const int SAMPLE_COUNT = 1000;
const int SAMPLE_DELAY_US = 200;

uint8_t lcdPage = 0;

// ======================================================
//                     LCD FUNCTIONS
// ======================================================

void printLCDLine(uint8_t row, const char *text) {

  char line[17];

  memset(line, ' ', 16);
  line[16] = '\0';

  memcpy(
    line,
    text,
    min(strlen(text), size_t(16))
  );

  lcd.setCursor(0, row);
  lcd.print(line);
}

void updateLCD() {

  char line[40];

  if (!sensorsValid) {

    printLCDLine(0, "Check Sensors");
    printLCDLine(1, "See Serial Log");

    return;
  }

  if (lcdPage == 0) {

    snprintf(
      line,
      sizeof(line),
      "V:%.1f I:%.2f",
      voltage,
      current
    );

    printLCDLine(0, line);

    snprintf(
      line,
      sizeof(line),
      "Power:%.1fW",
      power
    );

    printLCDLine(1, line);
  }

  else if (lcdPage == 1) {

    snprintf(
      line,
      sizeof(line),
      "E:%.4fkWh",
      energyKWh
    );

    printLCDLine(0, line);

    snprintf(
      line,
      sizeof(line),
      "Cost:Rs %.2f",
      totalCost
    );

    printLCDLine(1, line);
  }

  else {

    snprintf(
      line,
      sizeof(line),
      "PF:%.2f S:%.0fVA",
      powerFactor,
      apparentPower
    );

    printLCDLine(0, line);

    snprintf(
      line,
      sizeof(line),
      "W:%s T:%s",
      WiFi.status() == WL_CONNECTED ? "OK" : "NO",
      telegramConnected ? "OK" : "NO"
    );

    printLCDLine(1, line);
  }
}

// ======================================================
//                   RMS CALCULATION
// ======================================================

double rmsFromSums(
  double sum,
  double squares,
  int count
) {

  double mean = sum / count;

  return sqrt(
    fmax(
      0.0,
      squares / count - mean * mean
    )
  );
}

// ======================================================
//                   SENSOR SAMPLING
// ======================================================

void readSensors() {

  double sumV = 0;
  double sumI = 0;

  double sumVV = 0;
  double sumII = 0;
  double sumVI = 0;

  voltageMin = 4095;
  currentMin = 4095;

  voltageMax = 0;
  currentMax = 0;

  bool timingOK = true;

  unsigned long previousSample = micros();

  for (int n = 0; n < SAMPLE_COUNT; n++) {

    unsigned long now = micros();

    if (
      n > 0 &&
      now - previousSample > 2000UL
    ) {
      timingOK = false;
    }

    previousSample = now;

    int v = analogRead(VOLTAGE_PIN);
    int i = analogRead(CURRENT_PIN);

    sumV += v;
    sumI += i;

    sumVV += double(v) * v;
    sumII += double(i) * i;

    sumVI += double(v) * i;

    voltageMin = min(voltageMin, v);
    voltageMax = max(voltageMax, v);

    currentMin = min(currentMin, i);
    currentMax = max(currentMax, i);

    delayMicroseconds(SAMPLE_DELAY_US);
  }

  voltageADCMean = sumV / SAMPLE_COUNT;
  currentADCMean = sumI / SAMPLE_COUNT;

  voltageRMSCounts = rmsFromSums(
    sumV,
    sumVV,
    SAMPLE_COUNT
  );

  currentRMSCounts = rmsFromSums(
    sumI,
    sumII,
    SAMPLE_COUNT
  );

  // Remove DC offset from voltage and current
  powerCounts =
    sumVI / SAMPLE_COUNT -
    (sumV / SAMPLE_COUNT) *
    (sumI / SAMPLE_COUNT);

  sensorsValid =
    timingOK &&
    voltageMin > 4 &&
    voltageMax < 4091 &&
    currentMin > 4 &&
    currentMax < 4091;

  if (!timingOK) {
    Serial.println("WARNING: Sampling timing gap");
  }

  if (
    voltageMin <= 4 ||
    voltageMax >= 4091
  ) {
    Serial.println("WARNING: Voltage ADC clipping");
  }

  if (
    currentMin <= 4 ||
    currentMax >= 4091
  ) {
    Serial.println("WARNING: Current ADC clipping");
  }
}

// ======================================================
//                  VOLTAGE MEASUREMENT
// ======================================================

void measureVoltage() {

  voltage = voltageRMSCounts * voltageScale;

  if (voltage < 5.0f) {
    voltage = 0.0f;
  }
}

// ======================================================
//                  CURRENT MEASUREMENT
// ======================================================

void measureCurrent() {

  // Remove calibrated RMS noise contribution
  correctedCurrentRMS = sqrtf(
    fmaxf(
      0.0f,
      currentRMSCounts * currentRMSCounts -
      currentNoiseADC * currentNoiseADC
    )
  );

  float rawCurrent =
    correctedCurrentRMS / currentCountsPerAmp;

  // Small current deadband
  if (rawCurrent < MIN_CURRENT_A) {
    current = 0.0f;
  }

  else {
    current = rawCurrent;
  }

  Serial.println("------ CURRENT DEBUG ------");

  Serial.printf(
    "ADC Mean       : %.2f\n",
    currentADCMean
  );

  Serial.printf(
    "ADC Min        : %d\n",
    currentMin
  );

  Serial.printf(
    "ADC Max        : %d\n",
    currentMax
  );

  Serial.printf(
    "Raw RMS        : %.2f\n",
    currentRMSCounts
  );

  Serial.printf(
    "Noise RMS      : %.2f\n",
    currentNoiseADC
  );

  Serial.printf(
    "Corrected RMS  : %.2f\n",
    correctedCurrentRMS
  );

  Serial.printf(
    "Current Scale  : %.2f\n",
    currentCountsPerAmp
  );

  Serial.printf(
    "Current        : %.3f A\n",
    current
  );
}

// ======================================================
//                   POWER CALCULATION
// ======================================================

void calculatePower() {

  apparentPower = voltage * current;

  // Real power from average instantaneous V x I
  power =
    powerCounts *
    voltageScale /
    currentCountsPerAmp *
    CURRENT_POLARITY;

  if (current == 0.0f || voltage == 0.0f) {

    power = 0.0f;
    apparentPower = voltage * current;
  }

  if (voltage == 0.0f && current > 0.0f) {

    sensorsValid = false;

    Serial.println(
      "WARNING: Current detected without voltage"
    );
  }

  // Negative power is unexpected for consuming loads
  if (power < -1.0f) {

    sensorsValid = false;

    Serial.println(
      "WARNING: Negative real power"
    );

    Serial.println(
      "Check sensor polarity and phase"
    );
  }

  else if (power < 0.0f) {

    power = 0.0f;
  }

  // Reject physically inconsistent measurements
  if (power > apparentPower * 1.10f + 1.0f) {

    sensorsValid = false;

    Serial.println(
      "WARNING: Power exceeds apparent power"
    );
  }

  if (apparentPower > 0.1f) {

    powerFactor = constrain(
      power / apparentPower,
      0.0f,
      1.0f
    );
  }

  else {

    powerFactor = 0.0f;
  }
}

// ======================================================
//                  ENERGY CALCULATION
// ======================================================

void calculateEnergy(unsigned long sampleTime) {

  unsigned long elapsed =
    sampleTime - lastMeasure;

  if (lastMeasure != 0) {

    if (
      sensorsValid &&
      previousValid &&
      elapsed <= MAX_ENERGY_INTERVAL
    ) {

      double averagePower =
        (double(previousPower) + power) / 2.0;

      energyKWh +=
        averagePower *
        elapsed /
        3600000000.0;
    }

    else {

      skippedSeconds += elapsed / 1000.0;

      Serial.println(
        "Energy interval skipped"
      );
    }
  }

  lastMeasure = sampleTime;
  previousPower = power;
  previousValid = sensorsValid;

  totalCost = energyKWh * COST_PER_KWH;
}

// ======================================================
//                    SAVE READINGS
// ======================================================

void saveReadings() {

  if (
    preferences.putDouble(
      "simpleRealKWh",
      energyKWh
    ) == 0
  ) {

    Serial.println("ERROR: Energy save failed");
  }

  else {

    Serial.println("Energy saved to ESP32");
  }
}

void saveCalibration() {

  preferences.putFloat(
    "iScale",
    currentCountsPerAmp
  );

  preferences.putFloat(
    "vScale",
    voltageScale
  );

  preferences.putFloat(
    "noise",
    currentNoiseADC
  );

  previousValid = false;
}

// ======================================================
//                     BLYNK UPDATE
// ======================================================

void sendToBlynk() {

  if (
    WiFi.status() != WL_CONNECTED ||
    !Blynk.connected()
  ) {
    return;
  }

  Blynk.virtualWrite(
    V5,
    sensorsValid ? 1 : 0
  );

  if (sensorsValid) {

    Blynk.virtualWrite(V0, voltage);
    Blynk.virtualWrite(V1, current);
    Blynk.virtualWrite(V2, power);
  }

  Blynk.virtualWrite(V3, energyKWh);
  Blynk.virtualWrite(V4, totalCost);
}

// ======================================================
//                    TELEGRAM SEND
// ======================================================

bool sendTelegramMessage(const String &message) {

  if (WiFi.status() != WL_CONNECTED) {

    Serial.println(
      "TELEGRAM: WiFi disconnected"
    );

    return false;
  }

  if (time(nullptr) < 1700000000) {

    Serial.println(
      "TELEGRAM: Waiting for NTP time"
    );

    return false;
  }

  Serial.println("Sending Telegram message...");

  bool sent = telegramBot.sendMessage(
    TELEGRAM_CHAT_ID,
    message,
    ""
  );

  if (sent) {

    telegramConnected = true;

    Serial.println("TELEGRAM_OK");
  }

  else {

    telegramConnected = false;

    Serial.println("TELEGRAM_FAILED");

    Serial.println(
      "Check bot token, chat ID, internet and TLS"
    );
  }

  return sent;
}

// ======================================================
//                  TELEGRAM STATUS MESSAGE
// ======================================================

String getMeterStatus() {

  String message = "IOT SMART ENERGY METER\n";
  message += "------------------------\n";

  bool fresh =
    lastMeasure != 0 &&
    millis() - lastMeasure < 5000UL;

  if (sensorsValid && fresh) {

    message +=
      "Voltage: " +
      String(voltage, 2) + " V\n";

    message +=
      "Current: " +
      String(current, 3) + " A\n";

    message +=
      "Real Power: " +
      String(power, 2) + " W\n";

    message +=
      "Apparent Power: " +
      String(apparentPower, 2) + " VA\n";

    message +=
      "Power Factor: " +
      String(powerFactor, 2) + "\n";
  }

  else {

    message +=
      "Sensor Status: Invalid or stale reading\n";
  }

  message +=
    "Energy: " +
    String(energyKWh, 4) + " kWh\n";

  message +=
    "Total Cost: Rs. " +
    String(totalCost, 2) + "\n";

  message +=
    "Tariff: Rs. " +
    String(COST_PER_KWH, 2) + "/kWh\n";

  message +=
    "Skipped Time: " +
    String(skippedSeconds, 1) + " s\n";

  message += "------------------------\n";

  message += "WiFi: Connected\n";

  message += "Blynk: ";

  message +=
    Blynk.connected() ?
    "Connected\n" :
    "Disconnected\n";

  return message;
}

// ======================================================
//                  TELEGRAM STARTUP TEST
// ======================================================

void checkTelegramConnection() {

  if (telegramConnected) {
    return;
  }

  if (WiFi.status() != WL_CONNECTED) {
    return;
  }

  if (time(nullptr) < 1700000000) {

    Serial.println(
      "Waiting for NTP synchronization"
    );

    return;
  }

  if (
    millis() - lastTelegramTest <
    TELEGRAM_TEST_INTERVAL
  ) {
    return;
  }

  lastTelegramTest = millis();

  String message =
    "IOT SMART ENERGY METER\n\n"
    "ESP32 Connected Successfully!\n\n"
    "WiFi: Connected\n"
    "Telegram: Active\n"
    "Meter: Online\n\n"
    "Send /status for meter readings.\n"
    "Send /help for commands.";

  if (sendTelegramMessage(message)) {

    Serial.println(
      "Telegram startup test passed"
    );
  }
}

// ======================================================
//                   TELEGRAM COMMANDS
// ======================================================

void handleTelegramMessages(int count) {

  for (int i = 0; i < count; i++) {

    String chatID =
      String(telegramBot.messages[i].chat_id);

    String text =
      telegramBot.messages[i].text;

    text.trim();

    // Accept commands only from configured chat
    if (chatID != String(TELEGRAM_CHAT_ID)) {

      Serial.println(
        "Unauthorized Telegram chat ignored"
      );

      continue;
    }

    Serial.println(
      "Telegram command: " + text
    );

    if (text == "/start" || text == "/help") {

      String message =
        "Welcome to IoT Smart Energy Meter!\n\n"
        "Available Commands:\n\n"
        "/status - All meter readings\n"
        "/voltage - Voltage reading\n"
        "/current - Current reading\n"
        "/power - Power reading\n"
        "/energy - Energy consumption\n"
        "/bill - Electricity cost\n"
        "/help - Command list";

      sendTelegramMessage(message);
    }

    else if (text == "/status") {

      sendTelegramMessage(getMeterStatus());
    }

    else if (
      text == "/voltage" ||
      text == "/current" ||
      text == "/power"
    ) {

      if (
        !sensorsValid ||
        lastMeasure == 0 ||
        millis() - lastMeasure >= 5000UL
      ) {

        sendTelegramMessage(
          "Sensor reading invalid or stale."
        );

        continue;
      }

      if (text == "/voltage") {

        sendTelegramMessage(
          "Voltage: " +
          String(voltage, 2) + " V"
        );
      }

      else if (text == "/current") {

        sendTelegramMessage(
          "Current: " +
          String(current, 3) + " A"
        );
      }

      else {

        sendTelegramMessage(
          "Real Power: " +
          String(power, 2) + " W"
        );
      }
    }

    else if (text == "/energy") {

      sendTelegramMessage(
        "Energy Consumption: " +
        String(energyKWh, 4) + " kWh"
      );
    }

    else if (text == "/bill") {

      sendTelegramMessage(
        "Total Electricity Cost: Rs. " +
        String(totalCost, 2)
      );
    }

    else {

      sendTelegramMessage(
        "Unknown command. Send /help."
      );
    }
  }
}

void checkTelegramMessages() {

  if (
    WiFi.status() != WL_CONNECTED ||
    !telegramConnected
  ) {
    return;
  }

  if (time(nullptr) < 1700000000) {
    return;
  }

  if (
    millis() - lastTelegramPoll <
    TELEGRAM_POLL_INTERVAL
  ) {
    return;
  }

  lastTelegramPoll = millis();

  int newMessages = telegramBot.getUpdates(
    telegramBot.last_message_received + 1
  );

  // Process one batch per polling interval
  if (newMessages > 0) {

    handleTelegramMessages(newMessages);
  }
}

// ======================================================
//                   HIGH CURRENT ALERT
// ======================================================

void checkAlerts() {

  if (!sensorsValid) {
    return;
  }

  if (current >= CURRENT_ALERT_A) {

    highCurrent = true;
  }

  else if (current <= CURRENT_RECOVERY_A) {

    highCurrent = false;
  }

  if (highCurrent == reportedHigh) {
    return;
  }

  if (
    millis() - lastTelegramAttempt <
    ALERT_INTERVAL
  ) {
    return;
  }

  if (!telegramConnected) {
    return;
  }

  lastTelegramAttempt = millis();

  String message;

  if (highCurrent) {

    message =
      "WARNING: HIGH CURRENT ALERT!\n\n";

    message +=
      "Current Limit: " +
      String(CURRENT_ALERT_A, 2) + " A\n";
  }

  else {

    message =
      "CURRENT RETURNED TO NORMAL\n\n";
  }

  message +=
    "Voltage: " +
    String(voltage, 2) + " V\n";

  message +=
    "Current: " +
    String(current, 3) + " A\n";

  message +=
    "Power: " +
    String(power, 2) + " W\n";

  message +=
    "Energy: " +
    String(energyKWh, 4) + " kWh\n";

  message +=
    "Cost: Rs. " +
    String(totalCost, 2);

  if (sendTelegramMessage(message)) {

    reportedHigh = highCurrent;
  }
}

// ======================================================
//                  ZERO CURRENT CALIBRATION
// ======================================================

void calibrateCurrentZero() {

  Serial.println();
  Serial.println("Starting ZERO calibration");
  Serial.println("Measured load must be OFF");

  printLCDLine(0, "Zero Calibration");
  printLCDLine(1, "Keep Load OFF");

  double sum = 0;
  double squares = 0;

  int lowest = 4095;
  int highest = 0;

  bool timingOK = true;

  unsigned long previousSample = micros();

  for (int n = 0; n < SAMPLE_COUNT; n++) {

    unsigned long now = micros();

    if (
      n > 0 &&
      now - previousSample > 2000UL
    ) {

      timingOK = false;
    }

    previousSample = now;

    int value = analogRead(CURRENT_PIN);

    sum += value;

    squares += double(value) * value;

    lowest = min(lowest, value);
    highest = max(highest, value);

    delayMicroseconds(SAMPLE_DELAY_US);
  }

  float measuredNoise = rmsFromSums(
    sum,
    squares,
    SAMPLE_COUNT
  );

  Serial.printf(
    "ZERO ADC Mean: %.2f\n",
    sum / SAMPLE_COUNT
  );

  Serial.printf(
    "ZERO ADC Range: %d to %d\n",
    lowest,
    highest
  );

  Serial.printf(
    "ZERO Noise RMS: %.3f\n",
    measuredNoise
  );

  if (
    lowest <= 4 ||
    highest >= 4091 ||
    !timingOK
  ) {

    Serial.println(
      "ZERO FAILED: Clipping or timing gap"
    );

    printLCDLine(0, "ZERO FAILED");
    printLCDLine(1, "Check ADC");
  }

  else if (
    measuredNoise >
    0.15f * currentCountsPerAmp
  ) {

    Serial.println(
      "ZERO FAILED: Excessive sensor noise"
    );

    Serial.println(
      "Check load, wiring, GND and 5V supply"
    );

    printLCDLine(0, "ZERO FAILED");
    printLCDLine(1, "High Noise");
  }

  else {

    currentNoiseADC = measuredNoise;

    saveCalibration();

    Serial.println("ZERO SUCCESS");

    Serial.printf(
      "Saved Noise RMS: %.3f\n",
      currentNoiseADC
    );

    printLCDLine(0, "ZERO SUCCESS");
    printLCDLine(1, "Calibrated");
  }

  previousValid = false;
  sensorsValid = false;
}

// ======================================================
//                 CALIBRATION RESET
// ======================================================

void resetCurrentCalibration() {

  currentCountsPerAmp = DEFAULT_I_SCALE;
  currentNoiseADC = 0.0f;

  saveCalibration();

  previousValid = false;
  sensorsValid = false;

  Serial.println(
    "Current calibration reset successfully"
  );

  Serial.printf(
    "Default Scale: %.2f\n",
    currentCountsPerAmp
  );

  Serial.println(
    "Run ZERO with load OFF, then I <amps>"
  );
}

// ======================================================
//                    BUTTON CONTROL
// ======================================================

void checkCalibrationButton() {

  static bool previousRaw = HIGH;
  static bool stable = HIGH;
  static bool handled = false;

  static unsigned long changedAt = 0;
  static unsigned long pressedAt = 0;

  unsigned long now = millis();

  bool raw = digitalRead(CAL_BUTTON_PIN);

  if (raw != previousRaw) {

    previousRaw = raw;
    changedAt = now;
  }

  if (
    now - changedAt >= 40 &&
    raw != stable
  ) {

    stable = raw;

    if (stable == LOW) {

      pressedAt = now;
      handled = false;
    }

    else if (!handled) {

      lcdPage = (lcdPage + 1) % 3;

      updateLCD();
    }
  }

  if (
    stable == LOW &&
    !handled &&
    now - pressedAt >= 3000UL
  ) {

    handled = true;

    calibrateCurrentZero();
  }
}

// ======================================================
//                   SERIAL COMMANDS
// ======================================================

void printSerialHelp() {

  Serial.println();
  Serial.println("AVAILABLE SERIAL COMMANDS");

  Serial.println("ZERO      : No-load calibration");
  Serial.println("I 0.45    : Current calibration");
  Serial.println("V 230.0   : Voltage calibration");
  Serial.println("RESETCAL  : Reset current calibration");
  Serial.println("TEST      : Send Telegram test");
  Serial.println("STATUS    : Print meter readings");
  Serial.println("HELP      : Show commands");

  Serial.println(
    "Use actual reference meter values for I and V"
  );
}

void processSerialCommand(String command) {

  command.trim();
  command.toUpperCase();

  if (command.length() == 0) {
    return;
  }

  if (command == "ZERO") {

    calibrateCurrentZero();
  }

  else if (command == "RESETCAL") {

    resetCurrentCalibration();
  }

  else if (command == "TEST") {

    sendTelegramMessage(
      "Telegram Test Successful!\n\n" +
      getMeterStatus()
    );
  }

  else if (command == "STATUS") {

    Serial.println(getMeterStatus());
  }

  else if (command == "HELP") {

    printSerialHelp();
  }

  else {

    char channel;
    char extra;
    float reference;

    bool parsed =
      sscanf(
        command.c_str(),
        "%c %f %c",
        &channel,
        &reference,
        &extra
      ) == 2;

    bool fresh =
      lastMeasure != 0 &&
      millis() - lastMeasure < 4000UL;

    if (
      !parsed ||
      !isfinite(reference) ||
      reference <= 0.0f ||
      !sensorsValid ||
      !fresh
    ) {

      Serial.println(
        "Calibration rejected: need valid fresh reading"
      );

      return;
    }

    if (
      channel == 'V' &&
      voltageRMSCounts > 5.0f
    ) {

      voltageScale =
        reference / voltageRMSCounts;

      saveCalibration();

      sensorsValid = false;

      Serial.printf(
        "Voltage calibration saved: %.5f\n",
        voltageScale
      );
    }

    else if (
      channel == 'I' &&
      reference <= ACS712_RANGE_A &&
      correctedCurrentRMS >
        fmaxf(5.0f, 2.0f * currentNoiseADC)
    ) {

      currentCountsPerAmp =
        correctedCurrentRMS / reference;

      saveCalibration();

      sensorsValid = false;

      Serial.printf(
        "Current calibration saved: %.5f\n",
        currentCountsPerAmp
      );
    }

    else {

      Serial.println(
        "Calibration failed: signal too weak or invalid"
      );

      Serial.println(
        "Use a stable known load and reference meter"
      );
    }
  }
}

void checkSerialCommands() {

  static char buffer[64];
  static uint8_t used = 0;
  static bool overflow = false;

  while (Serial.available()) {

    char ch = Serial.read();

    if (ch == '\n' || ch == '\r') {

      buffer[used] = '\0';

      if (overflow) {

        Serial.println("Command too long");
      }

      else if (used > 0) {

        processSerialCommand(String(buffer));
      }

      used = 0;
      overflow = false;
    }

    else {

      if (
        used < sizeof(buffer) - 1 &&
        !overflow
      ) {

        buffer[used++] = ch;
      }

      else {

        overflow = true;
      }
    }
  }
}

// ======================================================
//                    WIFI CONNECTION
// ======================================================

void connectWiFi() {

  Serial.println("Connecting to WiFi...");

  WiFi.mode(WIFI_STA);

  WiFi.setAutoReconnect(true);

  WiFi.begin(ssid, pass);
}

void maintainConnections() {

  static unsigned long lastWiFiAttempt = 0;
  static unsigned long lastBlynkAttempt = 0;

  static bool wasWiFiConnected = false;
  static bool wasBlynkConnected = false;

  unsigned long now = millis();

  bool online =
    WiFi.status() == WL_CONNECTED;

  if (
    !online &&
    now - lastWiFiAttempt >= 20000UL
  ) {

    lastWiFiAttempt = now;

    Serial.println("Reconnecting WiFi...");

    WiFi.reconnect();
  }

  if (online && !wasWiFiConnected) {

    Serial.println("WIFI_OK");

    Serial.print("IP Address: ");
    Serial.println(WiFi.localIP());

    // Synchronize time for secure Telegram TLS
    configTime(
      0,
      0,
      "pool.ntp.org",
      "time.nist.gov"
    );

    lastTelegramTest =
      millis() - TELEGRAM_TEST_INTERVAL;
  }

  if (!online && wasWiFiConnected) {

    Serial.println("WiFi disconnected");

    telegramConnected = false;

    Serial.println(
      "Local meter continues working"
    );
  }

  wasWiFiConnected = online;

  if (
    online &&
    !Blynk.connected() &&
    now - lastBlynkAttempt >= 5000UL
  ) {

    lastBlynkAttempt = now;

    Blynk.connect(500);
  }

  bool blynkOnline =
    online && Blynk.connected();

  if (
    blynkOnline &&
    !wasBlynkConnected
  ) {

    Serial.println("BLYNK_OK");
  }

  if (
    !blynkOnline &&
    wasBlynkConnected
  ) {

    Serial.println("Blynk disconnected");
  }

  wasBlynkConnected = blynkOnline;
}

// ======================================================
//                  MAIN MEASUREMENT
// ======================================================

void updateMeasurements() {

  unsigned long started = millis();

  readSensors();

  unsigned long sampleTime =
    started + (millis() - started) / 2;

  measureVoltage();

  measureCurrent();

  calculatePower();

  calculateEnergy(sampleTime);

  Serial.println();
  Serial.println("==============================");
  Serial.println("SMART ENERGY METER READINGS");
  Serial.println("==============================");

  Serial.printf(
    "Voltage       : %.2f V\n",
    voltage
  );

  Serial.printf(
    "Current       : %.3f A\n",
    current
  );

  Serial.printf(
    "Real Power    : %.2f W\n",
    power
  );

  Serial.printf(
    "Apparent Power: %.2f VA\n",
    apparentPower
  );

  Serial.printf(
    "Power Factor  : %.3f\n",
    powerFactor
  );

  Serial.printf(
    "Energy        : %.6f kWh\n",
    energyKWh
  );

  Serial.printf(
    "Cost          : Rs. %.2f\n",
    totalCost
  );

  Serial.printf(
    "Voltage RMS   : %.2f\n",
    voltageRMSCounts
  );

  Serial.printf(
    "Skipped Time  : %.1f s\n",
    skippedSeconds
  );

  Serial.printf(
    "Sensor Status : %s\n",
    sensorsValid ? "VALID" : "INVALID"
  );

  Serial.printf(
    "WiFi Status   : %s\n",
    WiFi.status() == WL_CONNECTED ?
    "CONNECTED" : "DISCONNECTED"
  );

  Serial.printf(
    "Blynk Status  : %s\n",
    Blynk.connected() ?
    "CONNECTED" : "DISCONNECTED"
  );

  Serial.printf(
    "Telegram      : %s\n",
    telegramConnected ?
    "CONNECTED" : "NOT VERIFIED"
  );

  Serial.println("==============================");

  updateLCD();

  sendToBlynk();

  if (
    millis() - lastEnergySave >=
    SAVE_INTERVAL
  ) {

    saveReadings();

    lastEnergySave = millis();
  }

  checkAlerts();
}

// ======================================================
//                         SETUP
// ======================================================

void setup() {

  Serial.begin(115200);

  delay(500);

  Serial.println();
  Serial.println("==============================");
  Serial.println("IOT SMART ENERGY METER");
  Serial.println("ACS712 20A VERSION");
  Serial.println("==============================");

  // GPIO configuration
  pinMode(CURRENT_PIN, INPUT);
  pinMode(VOLTAGE_PIN, INPUT);
  pinMode(CAL_BUTTON_PIN, INPUT_PULLUP);

  // ADC configuration
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  // LCD configuration
  Wire.begin(SDA_PIN, SCL_PIN);

  lcd.init();
  lcd.backlight();

  printLCDLine(0, "Smart Energy");
  printLCDLine(1, "Meter Starting");

  // ESP32 permanent storage
  if (
    !preferences.begin(
      "energy-meter",
      false
    )
  ) {

    Serial.println("ERROR: Preferences failed");

    printLCDLine(1, "Storage Error");

    while (true) {

      delay(1000);
    }
  }

  // One-time removal of incorrect old calibration
  // Energy and voltage calibration are preserved

  if (
    preferences.getUInt("calVersion", 0) != 2
  ) {

    preferences.remove("iScale");
    preferences.remove("noise");

    preferences.putUInt("calVersion", 2);

    Serial.println(
      "Old current calibration cleared"
    );
  }

  // Load saved calibration
  currentCountsPerAmp =
    preferences.getFloat(
      "iScale",
      DEFAULT_I_SCALE
    );

  voltageScale =
    preferences.getFloat(
      "vScale",
      DEFAULT_V_SCALE
    );

  currentNoiseADC =
    preferences.getFloat(
      "noise",
      0.0f
    );

  // Validate saved calibration
  if (
    !isfinite(currentCountsPerAmp) ||
    currentCountsPerAmp <= 0.0f
  ) {

    currentCountsPerAmp = DEFAULT_I_SCALE;
  }

  if (
    !isfinite(voltageScale) ||
    voltageScale <= 0.0f
  ) {

    voltageScale = DEFAULT_V_SCALE;
  }

  if (
    !isfinite(currentNoiseADC) ||
    currentNoiseADC < 0.0f ||
    currentNoiseADC >
      0.15f * currentCountsPerAmp
  ) {

    currentNoiseADC = 0.0f;
  }

  // Restore accumulated energy
  energyKWh = preferences.getDouble(
    "simpleRealKWh",
    0.0
  );

  if (
    !isfinite(energyKWh) ||
    energyKWh < 0.0
  ) {

    energyKWh = 0.0;
  }

  totalCost = energyKWh * COST_PER_KWH;

  // Blynk configuration
  Blynk.config(BLYNK_AUTH_TOKEN);

  // Secure Telegram configuration
  telegramClient.setCACert(
    TELEGRAM_CERTIFICATE_ROOT
  );

  telegramClient.setTimeout(5000);
  telegramClient.setHandshakeTimeout(5);

  // Avoid long-polling delays
  telegramBot.longPoll = 0;

  // Start WiFi without waiting indefinitely
  connectWiFi();

  lastTelegramAttempt =
    millis() - ALERT_INTERVAL;

  lastTelegramTest =
    millis() - TELEGRAM_TEST_INTERVAL;

  lastEnergySave = millis();

  // Schedule meter functions
  timer.setInterval(
    MEASURE_INTERVAL,
    updateMeasurements
  );

  timer.setInterval(
    1000L,
    maintainConnections
  );

  timer.setInterval(
    5000L,
    checkTelegramConnection
  );

  timer.setInterval(
    5000L,
    checkTelegramMessages
  );

  Serial.printf(
    "ACS712 Range: %d A\n",
    ACS712_RANGE_A
  );

  Serial.printf(
    "Current Scale: %.2f\n",
    currentCountsPerAmp
  );

  Serial.printf(
    "Voltage Scale: %.5f\n",
    voltageScale
  );

  Serial.printf(
    "Noise RMS: %.2f\n",
    currentNoiseADC
  );

  printSerialHelp();

  Serial.println(
    "Short button press: Change LCD page"
  );

  Serial.println(
    "Long press 3 sec: ZERO calibration"
  );

  printLCDLine(0, "System Ready");
  printLCDLine(1, "Measuring...");
}

// ======================================================
//                          LOOP
// ======================================================

void loop() {

  if (
    WiFi.status() == WL_CONNECTED &&
    Blynk.connected()
  ) {

    Blynk.run();
  }

  checkCalibrationButton();

  checkSerialCommands();

  timer.run();

  delay(1);
}

// ======================================================
//                       END OF CODE
// ======================================================
