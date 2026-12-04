/*
  ISI CHECK — ESP32 + SELF-HOSTED WIFI DASHBOARD
*/

#include <WiFi.h>  // ESP32 wireless networking.
#include <AsyncTCP.h>  // Asynchronous TCP transport.
#include <ESPAsyncWebServer.h>  // Non-blocking HTTP server.
#include <LittleFS.h>  // Flash-backed file system for history.
#include <ArduinoJson.h>  // JSON serialization and parsing.
#include <Wire.h>  // I2C communication bus.
#include "MAX30105.h"  // MAX3010x optical sensor driver.
#include <Adafruit_GFX.h>  // Graphics primitives for OLED.
#include <Adafruit_SSD1306.h>  // SSD1306 display driver.
#include <math.h>  // Mathematical functions and finite-value checks.

// ================= WIFI ACCESS POINT =================
const char* AP_SSID = "ISI-Monitor";  // Local access-point network name.
const char* AP_PASS = "isimonitor123"; // 8+ chars required

AsyncWebServer server(80);  // HTTP server on port 80.

extern const char DASHBOARD_HTML[] PROGMEM;  // Forward declaration of embedded dashboard.

// ================= OLED =================
#define SCREEN_WIDTH 128  // OLED width in pixels.
#define SCREEN_HEIGHT 64  // OLED height in pixels.
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);  // I2C OLED; no dedicated reset pin.

// ================= MAX30102 =================
MAX30105 heartSensor;

// ================= TIMING =================
#define FS 100  // Nominal PPG sampling frequency in Hz.
#define SAMPLE_INTERVAL_MS (1000 / FS)  // Nominal sample period in milliseconds.
#define RECORD_DURATION_MS 180000UL  // Three-minute acquisition duration.
#define OLED_UPDATE_MS 500UL  // OLED refresh interval in milliseconds.

// ================= FILTER STATE =================
float alpha_dc     = (float)SAMPLE_INTERVAL_MS / 1000.0 / (1.0 / (2 * PI * 0.5) + (float)SAMPLE_INTERVAL_MS / 1000.0);  // First-order baseline tracker coefficient (0.5 Hz).
float alpha_smooth = (float)SAMPLE_INTERVAL_MS / 1000.0 / (1.0 / (2 * PI * 5.0) + (float)SAMPLE_INTERVAL_MS / 1000.0);  // First-order smoothing coefficient (5 Hz).
float ir_baseline = 0, red_baseline = 0;
float ir_ac_smooth = 0;
bool baselineInit = false;

// ================= PEAK DETECTION =================
#define MIN_DIST_MS 500  // Minimum accepted peak separation in milliseconds.
#define ADAPT_WINDOW 200  // Adaptive amplitude buffer length in samples.
float adaptBuf[ADAPT_WINDOW];
int adaptIdx = 0;
bool adaptFilled = false;
float prevVal = 0, prevPrevVal = 0;
unsigned long lastPeakTime = 0;
bool havePrevPeak = false;

// ================= RR / BEATS =================
#define MAX_BEATS 400  // Maximum stored pulse intervals.
float rrIntervals[MAX_BEATS];  // PPG-derived inter-pulse intervals in milliseconds.
unsigned long rrPeakTimeMs[MAX_BEATS];  // Corresponding peak timestamps in milliseconds.
int rrCount = 0;

// ================= SpO2 WINDOWS =================
#define SPO2_WIN_MS 2000UL  // Two-second oxygen estimation window.
#define MAX_SPO2_WIN 120
float spo2Array[MAX_SPO2_WIN];
int spo2Count = 0;
unsigned long spo2WinStart = 0;
double ir_raw_sum = 0, red_raw_sum = 0;
double ir_ac_sq_sum = 0, red_ac_sq_sum = 0;
int spo2WinSamples = 0;
const float SPO2_A = 1.5958422, SPO2_B = -34.6596622, SPO2_C = 112.6898759;  // Existing empirical SpO2 calibration coefficients.

// ================= 10s HR WINDOWS =================
#define HRWIN_MS 10000UL  // Ten-second heart-rate averaging window.
#define MAX_HRWIN 24
float hrWinAvg[MAX_HRWIN];
unsigned long hrWinMidTimeMs[MAX_HRWIN];
int hrWinCount = 0;
double hrWinBpmSum = 0;
int hrWinBeats = 0;
unsigned long hrWinStart = 0;

// ================= BASELINE CONSTANTS =================
const float HR_base = 75, HR_crit = 120;  // Prototype HR normalization anchors in bpm.
const float HRV_base = 40, HRV_crit = 15;  // Prototype SDNN normalization anchors in ms.
const float SpO2_base = 98, SpO2_crit = 90;  // Prototype oxygen normalization anchors in percent.

// ================= STATE MACHINE =================
enum SysState { ST_IDLE, ST_RECORDING, ST_DONE };  // Acquisition and result-display states.
SysState state = ST_IDLE;
unsigned long recordingStartMs = 0;
unsigned long lastSampleMs = 0;
unsigned long lastOledMs = 0;
unsigned long lastPage = 0;
int page = 0;

// -------- Finger validation --------
unsigned long fingerDetectedTime = 0;
bool fingerStable = false;

const uint32_t IR_FINGER_THRESHOLD = 60000;  // Infrared finger-detection threshold.
const uint32_t RED_FINGER_THRESHOLD = 30000;  // Red-channel finger-detection threshold.
const unsigned long FINGER_STABLE_TIME = 2000; // 2 sec

// -------- Finger removal during recording --------
unsigned long fingerLostTime = 0;
const unsigned long FINGER_LOST_TIMEOUT = 1000;   // 1 second

// ---- latest result ----
float g_hr=0, g_sdnn=0, g_rmssd=0, g_pnn50=0, g_lfhf=0, g_spo2=0;  // Latest physiological estimates; pulse variability is PPG-derived.
float g_hrr1=0, g_hrr2=0, g_recNorm=0, g_finalScore=0;
String g_risk = "";
String g_recType = "rest";
bool haveResult = false;
bool waitingForNewFinger = false;

// ---- Health Score ----
float g_healthScore = 0;  // Complement of the prototype ISI score.
String g_healthStatus = "";
// ---- Previous Result Comparison ----
float g_prevScore = -1;
float g_displayPrevScore = -1;
float g_prevHealth = -1;
String g_prevRisk = "";
float g_scoreChange = 0;
String g_scoreTrend = "FIRST TEST";
// ---- Explainable ISI ----
String reason1 = "";
String reason2 = "";
String reason3 = "";
String g_prediction = "";
String g_recommendation = "";

// ================= TIME SYNC =================
uint32_t timeOffsetEpoch = 0;  // Offset mapping uptime to Unix epoch seconds.
bool timeSynced = false;
uint32_t getEpochNow() { return timeOffsetEpoch + (uint32_t)(millis() / 1000UL); }

// ================= PERSISTENT 48H HISTORY LOG =================
#define MAX_LOG_RECORDS 200  // Maximum number of retained history records.
#define HISTORY_MS (48UL * 3600UL)  // History retention interval in seconds (despite macro name).
#define LOG_PATH "/isi_history.json"  // Persistent JSON history path.

struct LogRecord {
  uint32_t t;
  float hr, spo2, sdnn, rmssd, pnn50, lfhf, hrr1, hrr2, score;
  char risk[10];
  char type[10];
};
LogRecord logBuf[MAX_LOG_RECORDS];
int logCount = 0;

void pruneLogByAge() {  // Remove records older than the retention cutoff.
  uint32_t cutoff = (getEpochNow() > HISTORY_MS) ? (getEpochNow() - HISTORY_MS) : 0;
  int firstKeep = 0;
  while (firstKeep < logCount && logBuf[firstKeep].t < cutoff) firstKeep++;
  if (firstKeep > 0) {
    int remaining = logCount - firstKeep;
    for (int i = 0; i < remaining; i++) logBuf[i] = logBuf[firstKeep + i];
    logCount = remaining;
  }
}

void saveLogToFS();

void addLogRecord() {  // Append current result, then prune and persist.
  if (logCount == MAX_LOG_RECORDS) {
    for (int i = 1; i < logCount; i++) logBuf[i - 1] = logBuf[i];
    logCount--;
  }
  LogRecord &r = logBuf[logCount];
  r.t = getEpochNow();
  r.hr = g_hr; r.spo2 = g_spo2; r.sdnn = g_sdnn; r.rmssd = g_rmssd;
  r.pnn50 = g_pnn50; r.lfhf = g_lfhf; r.hrr1 = g_hrr1; r.hrr2 = g_hrr2;
  r.score = g_finalScore;
  strncpy(r.risk, g_risk.c_str(), sizeof(r.risk) - 1);
  strncpy(r.type, g_recType.c_str(), sizeof(r.type) - 1);
  logCount++;
  pruneLogByAge();
  saveLogToFS();
}

void saveLogToFS() {  // Serialize history to flash storage.
  DynamicJsonDocument doc(MAX_LOG_RECORDS * 200 + 512);
  JsonArray arr = doc.to<JsonArray>();
  for (int i = 0; i < logCount; i++) {
    JsonObject o = arr.createNestedObject();
    o["t"] = logBuf[i].t;
    o["hr"] = logBuf[i].hr;
    o["spo2"] = logBuf[i].spo2;
    o["sdnn"] = logBuf[i].sdnn;
    o["rmssd"] = logBuf[i].rmssd;
    o["pnn50"] = logBuf[i].pnn50;
    if (isfinite(logBuf[i].lfhf)) o["lfhf"] = logBuf[i].lfhf;  // Represent unavailable spectral ratios as JSON null.
    else o["lfhf"] = nullptr;
    o["hrr1"] = logBuf[i].hrr1;
    o["hrr2"] = logBuf[i].hrr2;
    o["score"] = logBuf[i].score;
    o["risk"] = logBuf[i].risk;
    o["type"] = logBuf[i].type;
  }
  File f = LittleFS.open(LOG_PATH, "w");
  if (f) { serializeJson(doc, f); f.close(); }
}

void loadLogFromFS() {  // Restore stored measurements at startup.
  logCount = 0;
  if (!LittleFS.exists(LOG_PATH)) return;
  File f = LittleFS.open(LOG_PATH, "r");
  if (!f) return;
  DynamicJsonDocument doc(MAX_LOG_RECORDS * 200 + 512);
  DeserializationError err = deserializeJson(doc, f);
  f.close();
  if (err) return;
  JsonArray arr = doc.as<JsonArray>();
  for (JsonObject o : arr) {
    if (logCount >= MAX_LOG_RECORDS) break;
    LogRecord &r = logBuf[logCount];
    r.t = o["t"] | 0;
    r.hr = o["hr"] | 0.0;
    r.spo2 = o["spo2"] | 0.0;
    r.sdnn = o["sdnn"] | 0.0;
    r.rmssd = o["rmssd"] | 0.0;
    r.pnn50 = o["pnn50"] | 0.0;
    r.lfhf = o["lfhf"].isNull() ? NAN : o["lfhf"].as<float>();  // Restore missing spectral ratios as NAN.
    r.hrr1 = o["hrr1"] | 0.0;
    r.hrr2 = o["hrr2"] | 0.0;
    r.score = o["score"] | 0.0;
    strncpy(r.risk, o["risk"] | "", sizeof(r.risk) - 1);
    strncpy(r.type, o["type"] | "", sizeof(r.type) - 1);
    logCount++;
  }
  Serial.print("Loaded "); Serial.print(logCount); Serial.println(" records from flash.");
}

// ================================================================
// SETUP
// ================================================================
void setup() {
  Serial.begin(115200);  // Serial diagnostic baud rate.
  delay(1000);
  Serial.println("\n=== ISI CHECK — WIFI DASHBOARD EDITION ===");

  if (!LittleFS.begin(true)) {  // Mount flash file system; format on mount failure.
    Serial.println("LittleFS mount failed!");
  } else {
    loadLogFromFS();
  }

  Wire.begin(21, 22);  // ESP32 SDA GPIO21 and SCL GPIO22.
  Wire.setClock(100000);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {  // Initialize OLED at I2C address 0x3C.
    Serial.println("OLED ERROR!");
    while (1);
  }
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(42,2); display.print("<3");
  display.setTextSize(2);
  display.setCursor(12,24); display.println("CARDIO");
  display.setCursor(24,46); display.println("TECH");
  display.display();
  delay(1800);

  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(18,12); display.println("Place your finger");
  display.setCursor(22,28); display.println("on the sensor");
  display.setCursor(30,48); display.println("Hold steady");
  display.display();
  delay(1800);

  if (!heartSensor.begin(Wire, I2C_SPEED_FAST)) {  // Initialize optical sensor; halt on failure.
    Serial.println("MAX30102 ERROR!");
    display.clearDisplay();
    display.setTextSize(2);
    display.setCursor(0, 20); display.println("MAX");
    display.setCursor(0, 45); display.println("ERROR");
    display.display();
    while (1);
  }
  heartSensor.setup(0xFF, 1, 2, 100, 411, 16384);  // LED level, averaging, mode, sample rate, pulse width, ADC range.
  heartSensor.setPulseAmplitudeRed(0xFF);
  heartSensor.setPulseAmplitudeIR(0xFF);

  WiFi.mode(WIFI_AP);   // AP only
  WiFi.softAP(AP_SSID, AP_PASS);  // Start the local Wi-Fi access point.
  IPAddress ip = WiFi.softAPIP();
  Serial.print("AP started. Connect to WiFi '"); Serial.print(AP_SSID);
  Serial.print("' and open http://"); Serial.println(ip);

  setupWebServer();  // Register dashboard and API routes.
  server.begin();  // Start accepting HTTP requests.

  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0); display.println("WiFi: ISI-Monitor");
  display.setCursor(0, 12); display.print("IP: "); display.println(ip);
  display.setCursor(0, 30); display.setTextSize(2);
  display.println("READY");
  display.display();
}

// ================================================================
// WEB SERVER
// ================================================================
void setupWebServer() {
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {  // Serve the embedded HTML dashboard.
    request->send(200, "text/html", DASHBOARD_HTML);
  });

  server.on("/api/latest", HTTP_GET, [](AsyncWebServerRequest *request) {  // Return latest result or acquisition status.
    request->send(200, "application/json", buildLatestJson());
  });

  server.on("/api/history", HTTP_GET, [](AsyncWebServerRequest *request) {  // Return historical results as JSON.
    request->send(200, "application/json", buildHistoryJson());
  });

  server.on("/api/start", HTTP_POST, [](AsyncWebServerRequest *request) {  // Request a new recording from the browser.
    if (state != ST_IDLE && state != ST_DONE) {
      request->send(200, "application/json", "{\"ok\":false,\"reason\":\"already recording\"}");
    } else if (!fingerPresent()) {
      request->send(200, "application/json", "{\"ok\":false,\"reason\":\"no finger detected\"}");
    } else {
      startRecording();
      request->send(200, "application/json", "{\"ok\":true}");
    }
  });

  server.on("/api/settime", HTTP_POST, [](AsyncWebServerRequest *request) {  // Receive browser epoch time for history timestamps.
    if (request->hasParam("epoch", true)) {
      uint32_t epoch = request->getParam("epoch", true)->value().toInt();
      timeOffsetEpoch = epoch - (uint32_t)(millis() / 1000UL);  // Convert browser time into an uptime offset.
      timeSynced = true;
      request->send(200, "application/json", "{\"ok\":true}");
    } else {
      request->send(400, "application/json", "{\"ok\":false}");
    }
  });
}

String buildLatestJson() {  // Construct current status and measurement payload.
  DynamicJsonDocument doc(512);
  if (state == ST_RECORDING) {
    doc["status"] = "recording";
    doc["elapsed"] = (millis() - recordingStartMs) / 1000;
  } else if (haveResult) {
    doc["status"] = "done";
    doc["hr"] = g_hr; doc["spo2"] = g_spo2; doc["sdnn"] = g_sdnn;
    doc["rmssd"] = g_rmssd; doc["pnn50"] = g_pnn50; if (isfinite(g_lfhf)) doc["lfhf"] = g_lfhf; else doc["lfhf"] = nullptr;  // Expose internal variability metrics; null for invalid LF/HF.
    doc["hrr1"] = g_hrr1; doc["hrr2"] = g_hrr2;
    doc["score"] = g_finalScore; doc["risk"] = g_risk; doc["type"] = g_recType;
    doc["healthScore"] = g_healthScore; doc["healthStatus"] = g_healthStatus;
    doc["timestamp"] = logCount > 0 ? logBuf[logCount - 1].t : getEpochNow();
  } else {
    doc["status"] = "idle";
  }
  doc["timeSynced"] = timeSynced;
  doc["fingerPresent"] = fingerPresent();
  String out; serializeJson(doc, out);
  return out;
}

String buildHistoryJson() {  // Construct historical chart payload.
  DynamicJsonDocument doc(MAX_LOG_RECORDS * 100 + 256);
  JsonArray arr = doc.to<JsonArray>();
  for (int i = 0; i < logCount; i++) {
    JsonObject o = arr.createNestedObject();
    o["t"] = logBuf[i].t;
    o["score"] = logBuf[i].score;
    o["risk"] = logBuf[i].risk;
    o["hr"] = logBuf[i].hr;
    o["spo2"] = logBuf[i].spo2;
    o["healthScore"] = 100.0f - logBuf[i].score;
  }
  String out; serializeJson(doc, out);
  return out;
}

// ================================================================
// MAIN LOOP
// ================================================================
void loop() {  // Dispatch execution according to current state.
  switch (state) {
    case ST_IDLE:      loopIdle();      break;
    case ST_RECORDING: loopRecording(); break;
    case ST_DONE:      loopDoneDisplay(); break;
  }
}

bool fingerPresent() {  // Check both optical channels for finger presence.
  uint32_t ir = heartSensor.getIR();
  uint32_t red = heartSensor.getRed();
  if (ir < IR_FINGER_THRESHOLD) return false;
  if (red < RED_FINGER_THRESHOLD) return false;
  return true;
}

void loopIdle() {
  static unsigned long lastPreview = 0;
  if (millis() - lastPreview >=400) {
    lastPreview = millis();
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0); display.println(WiFi.softAPIP().toString());
    display.setTextSize(2);
    if (fingerPresent()) {
      if (fingerDetectedTime == 0) fingerDetectedTime = millis();
      unsigned long t = millis() - fingerDetectedTime;
      if (t >= FINGER_STABLE_TIME) {  // Require stable detection before automatic start.
        display.setCursor(0, 25); display.println("Finger OK");
        display.setCursor(0, 45); display.println("Ready");
        fingerStable = true;
      } else {
        display.setCursor(0, 20); display.println("Hold");
        display.setCursor(0, 40); display.print((FINGER_STABLE_TIME - t) / 1000 + 1);
      }
    } else {
      fingerDetectedTime = 0;
      fingerStable = false;
      display.setCursor(0, 20); display.println("Place");
      display.setCursor(0, 40); display.println("Finger");
    }
    display.display();
  }

  if (fingerStable) {
    fingerStable = false;
    fingerDetectedTime = 0;
    startRecording();  // Begin acquisition after stable finger detection.
    return;
  }

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 's' || c == 'S') {
      if (fingerPresent()) startRecording();
      else Serial.println("No finger detected — place finger first.");
    }
  }
}

void startRecording() {  // Reset acquisition buffers and timing for a new test.
  Serial.println("\n=== RECORDING STARTED ===");
  ir_baseline = red_baseline = 0; ir_ac_smooth = 0; baselineInit = false;
  adaptIdx = 0; adaptFilled = false;
  for (int i = 0; i < ADAPT_WINDOW; i++) adaptBuf[i] = 0;
  prevVal = prevPrevVal = 0; havePrevPeak = false; lastPeakTime = 0;
  rrCount = 0; spo2Count = 0;
  ir_raw_sum = red_raw_sum = 0; ir_ac_sq_sum = red_ac_sq_sum = 0; spo2WinSamples = 0;
  hrWinCount = 0; hrWinBpmSum = 0; hrWinBeats = 0;
  spo2WinStart = 0; hrWinStart = 0;
  recordingStartMs = millis();
  lastSampleMs = recordingStartMs;
  lastOledMs = 0;
  fingerLostTime = 0;
  state = ST_RECORDING;  // Enter recording state.
}

void loopRecording() {
  unsigned long now = millis();
  unsigned long elapsed = now - recordingStartMs;

  if (!fingerPresent()) {
    if (fingerLostTime == 0) fingerLostTime = millis();
    if (millis() - fingerLostTime >= FINGER_LOST_TIMEOUT) {  // Abort after sustained finger removal.
      Serial.println("Finger Removed!");
      display.clearDisplay();
      display.setTextSize(2);
      display.setCursor(0, 15); display.println("Finger");
      display.setCursor(0, 40); display.println("Removed");
      display.display();
      delay(2000);
      state = ST_IDLE;
      return;
    }
  } else {
    fingerLostTime = 0;
  }

  if (elapsed >= RECORD_DURATION_MS)
{
    Serial.println("\n=== RECORDING COMPLETE ===");

    finalizeSpo2Window(elapsed);  // Finalize the remaining oxygen window.
    finalizeHrWindow(elapsed);  // Finalize the remaining heart-rate window.

    processResults();  // Compute physiological estimates and composite score.
    addLogRecord();  // Persist the completed measurement.

    haveResult = true;
    state = ST_DONE;
    
    lastPage = millis();
    page = 0;

// Show result immediately

    // Show result immediately
    display.clearDisplay();
    display.setTextSize(2);
    display.setCursor(0,5);
    display.print(g_finalScore,1);

    display.setTextSize(1);
    display.setCursor(0,30);
    display.print("ISI Risk: ");
    display.println(g_risk);

    display.display();

    return;
}

  if (now - lastOledMs >= OLED_UPDATE_MS) {
    lastOledMs = now;
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0); display.print("Rec "); display.print(elapsed / 1000); display.println("s");
    display.setTextSize(2);
    display.setCursor(0, 25);
    display.println(fingerPresent() ? "Finger OK" : "Finger Lost");
    display.display();
  }

  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {  // Schedule nominal sample acquisition.
    lastSampleMs = now;
    processSample(elapsed);
  }
}

void loopDoneDisplay() {

  if (!fingerPresent()) waitingForNewFinger = true;  // Require finger removal before automatic repeat.

  if (waitingForNewFinger && fingerPresent()) {
    waitingForNewFinger = false;
    fingerDetectedTime = millis();
    fingerStable = false;
    state = ST_IDLE;
    return;
  }

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') { state = ST_IDLE; return; }
  }
  if (millis() - lastPage >= 4000) {  // Advance OLED result page every four seconds.
    lastPage = millis();

    page++;

    if (page > 6)  // Wrap after the seventh page.
        page = 0;
}

  display.clearDisplay();
  display.setTextSize(1);

  if (page == 0)  // Page 1: ISI score and risk label.
  {
    display.setTextSize(2);
    display.setCursor(0,5); display.print(g_finalScore,1);
    display.setTextSize(1);
    display.setCursor(0,30); display.print("ISI Risk: "); display.println(g_risk);
    display.setCursor(0,45); display.println(WiFi.softAPIP().toString());
  }
  else if (page == 1)  // Page 2: physiological estimates and prototype flags.
  {
    display.setCursor(0, 0);  display.print("HR: "); display.print(g_hr,0);
    display.println((g_hr>=60 && g_hr<=100) ? " OK" : " !");
    display.setCursor(0, 12); display.print("SpO2: "); display.print(g_spo2,0);
    display.println((g_spo2>=94) ? " OK" : " !");
    display.setCursor(0, 24); display.print("SDNN: "); display.print(g_sdnn,0);
    display.println((g_sdnn>=25) ? " OK" : " !");
    display.setCursor(0, 36); display.print("LF/HF: "); if (isfinite(g_lfhf)) { display.print(g_lfhf,2); display.println((g_lfhf<=2) ? " OK" : " !"); }
    else display.println("N/A");
  }
  else if (page == 2)  // Page 3: derived health score.
  {
    display.setTextSize(2);
    display.setCursor(0,5); display.print(g_healthScore,1);
    display.setTextSize(1);
    display.setCursor(0,30); display.print("Health: "); display.println(g_healthStatus);
    display.setCursor(0,45); display.println(WiFi.softAPIP().toString());
  }
  else if (page == 3)  // Page 4: comparison against previous stored result.
  {
    display.setTextSize(1);
    display.setCursor(0,0);  display.println("Compare vs Last");
    display.setCursor(0,14); display.print("Prev: ");
    if (g_displayPrevScore >= 0) { display.print(g_displayPrevScore,0); display.print(" "); display.println(g_prevRisk); }
    else display.println("--");
    display.setCursor(0,28); display.print("Now : "); display.print(g_finalScore,0);
    display.print(" "); display.println(g_risk);
    display.setCursor(0,42);
    if (g_displayPrevScore >= 0) { display.print(g_scoreChange>0?"+":""); display.print(g_scoreChange,0); display.print("  "); }
    display.println(g_scoreTrend);
  }
  else if (page == 4)  // Page 5: rule-based parameter explanations.
  {
    display.setTextSize(1);
    display.setCursor(0,0);  display.println("Why?");
    display.setCursor(0,15); display.println(reason1);
    display.setCursor(0,30); display.println(reason2);
    display.setCursor(0,45); display.println(reason3);
  }
  else if (page == 5)  // Page 6: score-change trend label.
  {
    display.setTextSize(2);
    display.setCursor(0,5); display.println("Trend");
    display.setTextSize(1);
    display.setCursor(0,35); display.println(g_prediction);
  }
  else if (page == 6)  // Page 7: local dashboard connection details.
  {
    display.setTextSize(1);

    display.setCursor(0,0);
    display.println("Dashboard");

    display.setCursor(0,14);
    display.println("WiFi: ISI-Monitor");

    display.setCursor(0,28);
    display.println("Open Browser");

    display.setCursor(0,42);
    display.println(WiFi.softAPIP().toString());
    }
  display.display();
}

// ================================================================
// PER-SAMPLE PROCESSING (UNCHANGED)
// ================================================================
void processSample(unsigned long elapsed) {
  uint32_t ir = heartSensor.getIR();
  uint32_t red = heartSensor.getRed();
  if (ir <= 5000) return;  // Ignore very low infrared readings.

  if (!baselineInit) { ir_baseline = ir; red_baseline = red; ir_ac_smooth = 0; baselineInit = true; }

  ir_baseline  += alpha_dc * ((float)ir  - ir_baseline);  // Update infrared DC baseline.
  red_baseline += alpha_dc * ((float)red - red_baseline);  // Update red DC baseline.
  float ir_ac_raw  = (float)ir  - ir_baseline;  // Extract infrared pulsatile component.
  float red_ac_raw = (float)red - red_baseline;  // Extract red pulsatile component.
  ir_ac_smooth += alpha_smooth * (ir_ac_raw - ir_ac_smooth);  // Smooth infrared AC component for peak detection.

  adaptBuf[adaptIdx] = fabs(ir_ac_smooth);  // Store absolute amplitude in circular buffer.
  adaptIdx = (adaptIdx + 1) % ADAPT_WINDOW;
  if (adaptIdx == 0) adaptFilled = true;
  int adaptCount = adaptFilled ? ADAPT_WINDOW : adaptIdx;
  float localMax = 0;
  for (int i = 0; i < adaptCount; i++) if (adaptBuf[i] > localMax) localMax = adaptBuf[i];
  float minHeight = 0.15 * localMax;  // Adaptive threshold at 15 percent of local maximum.

  bool isLocalMax = (prevVal > prevPrevVal) && (prevVal >= ir_ac_smooth) && (prevVal > minHeight);  // Identify a local maximum above adaptive threshold.
  if (isLocalMax) {
    unsigned long candidateTime = elapsed - SAMPLE_INTERVAL_MS;  // Timestamp the preceding sample as the candidate peak.
    if (!havePrevPeak || (candidateTime - lastPeakTime) >= MIN_DIST_MS) {  // Enforce minimum separation between detected peaks.
      if (havePrevPeak) {
        float rr = (float)(candidateTime - lastPeakTime);  // Calculate elapsed time between candidate peaks.
        if (rr > 300 && rr < 1500 && rrCount < MAX_BEATS) {  // Accept intervals within configured bounds and buffer capacity.
          rrIntervals[rrCount] = rr;
          rrPeakTimeMs[rrCount] = candidateTime;  // Preserve interval-to-timestamp correspondence.
          rrCount++;
          float bpm = 60000.0 / rr;  // Convert interval in milliseconds to instantaneous bpm.
          hrWinBpmSum += bpm; hrWinBeats++;
        }
      }
      lastPeakTime = candidateTime;
      havePrevPeak = true;
    }
  }
  prevPrevVal = prevVal;
  prevVal = ir_ac_smooth;

  ir_raw_sum += ir; red_raw_sum += red;  // Accumulate raw optical levels for DC estimates.
  ir_ac_sq_sum += (double)ir_ac_raw * ir_ac_raw;  // Accumulate squared AC values for RMS estimates.
  red_ac_sq_sum += (double)red_ac_raw * red_ac_raw;
  spo2WinSamples++;
  if (elapsed - spo2WinStart >= SPO2_WIN_MS) finalizeSpo2Window(elapsed);
  if (elapsed - hrWinStart >= HRWIN_MS) finalizeHrWindow(elapsed);
}

void finalizeSpo2Window(unsigned long elapsed) {
  if (spo2WinSamples > 10 && spo2Count < MAX_SPO2_WIN) {
    float ir_dc = ir_raw_sum / spo2WinSamples;  // Mean infrared intensity over the window.
    float red_dc = red_raw_sum / spo2WinSamples;
    if (ir_dc >= 100 && red_dc >= 100) {
      float ir_ac_rms = sqrt(ir_ac_sq_sum / spo2WinSamples);  // RMS infrared pulsatile amplitude.
      float red_ac_rms = sqrt(red_ac_sq_sum / spo2WinSamples);
      float ir_ratio = ir_ac_rms / max(ir_dc, 1e-6f);
      float red_ratio = red_ac_rms / max(red_dc, 1e-6f);
      float R = red_ratio / max(ir_ratio, 1e-6f);  // Red-to-infrared ratio of normalized pulsatile amplitudes.
      float spo2 = SPO2_A * R * R + SPO2_B * R + SPO2_C;  // Apply existing empirical oxygen estimation polynomial.
      if (!isnan(spo2) && !isinf(spo2)) spo2Array[spo2Count++] = spo2;
    }
  }
  ir_raw_sum = red_raw_sum = 0; ir_ac_sq_sum = red_ac_sq_sum = 0;
  spo2WinSamples = 0; spo2WinStart = elapsed;
}

void finalizeHrWindow(unsigned long elapsed) {
  if (hrWinCount < MAX_HRWIN) {
    float avgHr = (hrWinBeats > 0) ? (hrWinBpmSum / hrWinBeats) : 0;  // Average instantaneous bpm values within the window.
    unsigned long midTime = hrWinStart + (elapsed - hrWinStart) / 2;  // Assign window midpoint for recovery analysis.
    hrWinAvg[hrWinCount] = avgHr;
    hrWinMidTimeMs[hrWinCount] = midTime;
    hrWinCount++;
  }
  hrWinBpmSum = 0; hrWinBeats = 0; hrWinStart = elapsed;
}

// ================================================================
// RR ARTIFACT FILTER  (NEW)
// Standard HRV cleaning step. Removes false/missed beats — any RR that
// deviates more than +/-20% from the median of all RRs. This runs BEFORE
// HRV/LF-HF are computed, so SDNN/RMSSD/pNN50/LF-HF get a clean series.
// It does NOT change the ISI scoring formula. Timestamps are kept aligned
// so LF/HF frequency analysis stays correct.
// ================================================================
void cleanRRIntervals() {  // Median-based interval rejection with non-destructive fallback.
  if (rrCount < 5) return;   // too few beats to judge — leave as-is

  // 1) median of all RR intervals
  static float tmp[MAX_BEATS];
  for (int i = 0; i < rrCount; i++) tmp[i] = rrIntervals[i];
  for (int i = 1; i < rrCount; i++) {
    float key = tmp[i]; int j = i - 1;
    while (j >= 0 && tmp[j] > key) { tmp[j+1] = tmp[j]; j--; }  // Insertion sort of copied intervals; original order retained.
    tmp[j+1] = key;
  }
  float med = (rrCount % 2 == 0)
              ? (tmp[rrCount/2 - 1] + tmp[rrCount/2]) / 2.0f
              : tmp[rrCount/2];

  // 2) keep only RRs within +/-20% of the median
  const float TOL = 0.20f;  // Global median tolerance of plus or minus 20 percent.
  float lo = med * (1.0f - TOL);
  float hi = med * (1.0f + TOL);

  int validCount = 0;  // First pass counts accepted intervals without modifying buffers.
  for (int i = 0; i < rrCount; i++) {
    if (rrIntervals[i] >= lo && rrIntervals[i] <= hi) validCount++;
  }
  // Preserve original rounded acceptance threshold and raw data on rejection.
  if (validCount < (int)(rrCount * 0.6f)) {  // Retain original data if accepted count is below truncated threshold.
    Serial.println("RR filter: too many rejected, keeping raw RRs.");
    return;
  }
  int originalCount = rrCount, kept = 0;
  for (int i = 0; i < originalCount; i++) {
    if (rrIntervals[i] >= lo && rrIntervals[i] <= hi) {
      rrIntervals[kept] = rrIntervals[i];  // Compact accepted intervals in place.
      rrPeakTimeMs[kept] = rrPeakTimeMs[i];  // Compact matching timestamps in the same order.
      kept++;
    }
  }
  rrCount = kept;  // Commit filtered interval count only after acceptance.
  Serial.print("RR filter: removed "); Serial.print(originalCount - kept);
  Serial.print(" artifacts, kept "); Serial.println(kept);
}

// ================================================================
// END-OF-RECORDING PROCESSING (scoring UNCHANGED; prev-from-flash + RR clean)
// ================================================================
void processResults() {
  // --- previous score from persistent 48h flash log (survives reboot) ---
  if (logCount > 0) {
    g_prevScore  = logBuf[logCount - 1].score;
    g_prevHealth = 100.0f - logBuf[logCount - 1].score;
    g_prevRisk   = String(logBuf[logCount - 1].risk);
  } else {
    g_prevScore  = -1;
    g_prevHealth = -1;
    g_prevRisk   = "";
  }
  g_displayPrevScore = g_prevScore;

  // --- HR from raw RRs (mean HR unaffected by filter; kept as before) ---
  if (rrCount > 0) {
    double sumRR = 0;
    for (int i = 0; i < rrCount; i++) sumRR += rrIntervals[i];
    g_hr = 60000.0 / (sumRR / rrCount);  // Calculate mean HR from unfiltered pulse intervals.
  } else g_hr = 75;  // Existing fallback HR when no intervals are available.

  float first30Hr = 0; int first30n = 0;
  for (int i = 0; i < hrWinCount; i++) {
    if (hrWinMidTimeMs[i] <= 30000UL) { first30Hr += hrWinAvg[i]; first30n++; }
  }
  if (first30n > 0) first30Hr /= first30n;
  g_recType = (first30Hr > 100) ? "recovery" : "rest";  // Select prototype recovery mode from early average HR.

  cleanRRIntervals();          // <-- NEW: remove false/missed beats before HRV/LF-HF
  computeHRV();  // Compute time-domain pulse variability metrics.
  g_lfhf = computeLFHF();  // Estimate spectral LF/HF from pulse intervals.
  g_spo2 = computeMedianSpo2();  // Aggregate oxygen windows using the median.

  g_hrr1 = g_hrr2 = g_recNorm = 0;
  if (g_recType == "recovery") computeRecoveryMetrics();

  float n_HR   = normInc(g_hr, HR_base, HR_crit);  // Normalize elevated HR to the prototype stress scale.
  float n_HRV  = normDec(g_sdnn, HRV_base, HRV_crit);  // Normalize reduced SDNN to the prototype stress scale.
  float n_SpO2 = normDec(g_spo2, SpO2_base, SpO2_crit);  // Normalize reduced oxygen estimate to the prototype stress scale.
  float n_Rec  = (g_recType == "recovery") ? g_recNorm : 0;  // Include recovery term only in recovery mode.

  float w[4];
  if (g_recType == "recovery") { w[0]=0.15; w[1]=0.20; w[2]=0.15; w[3]=0.50; }  // Recovery weights: HR, SDNN, oxygen, recovery.
  else { w[0]=0.30; w[1]=0.35; w[2]=0.35; w[3]=0.00; }  // Rest weights: HR, SDNN, oxygen, recovery.

  g_finalScore = (w[0]*n_HR + w[1]*n_HRV + w[2]*n_SpO2 + w[3]*n_Rec) * 100.0;  // Weighted composite score on a 0–100 scale; LF/HF excluded.
  g_risk = classifyRisk(g_finalScore);  // Map score to existing prototype risk categories.

  g_healthScore = computeHealthScore();
  g_healthStatus = healthStatus(g_healthScore);

  // ---------- Previous Result Comparison ----------
  if (g_prevScore >= 0) {
    g_scoreChange = g_finalScore - g_prevScore;  // Signed change relative to previous score.
    if (g_scoreChange > 5) g_scoreTrend = "INCREASED";
    else if (g_scoreChange < -5) g_scoreTrend = "IMPROVED";
    else g_scoreTrend = "STABLE";
  } else {
    g_scoreChange = 0;
    g_scoreTrend = "FIRST TEST";
  }
  // NOTE: do NOT overwrite g_prevScore here — the flash log provides prev next time.

  // ---------- Trend ----------
  if(g_scoreTrend=="INCREASED") g_prediction="Stress Rising";
  else if(g_scoreTrend=="IMPROVED") g_prediction="Recovery";
  else if(g_scoreTrend=="STABLE") g_prediction="Stable";
  else g_prediction="First Reading";

  // ---------- Recommendation ----------
  if(g_risk=="LOW") g_recommendation="Healthy";
  else if(g_risk=="MODERATE") g_recommendation="Hydrate & Rest";
  else if(g_risk=="HIGH") g_recommendation="Retest in 10 mins";
  else g_recommendation="Medical Evaluation";

  // ---------- Explain WHY ----------
  if(g_sdnn < 25) reason1 = "Low HRV"; else reason1 = "HRV Normal";  // Rule-based SDNN label, not a clinical diagnosis.
  if (!isfinite(g_lfhf)) reason2 = "LF/HF unavailable";  // Distinguish unavailable LF/HF from numeric values.
  else if (g_lfhf > 2) reason2 = "LF/HF High";
  else reason2 = "LF/HF <= 2";
  if(g_spo2 < 94) reason3 = "Low Oxygen"; else reason3 = "Normal SpO2";

  Serial.print("HR "); Serial.print(g_hr,1);
  Serial.print(" SDNN "); Serial.print(g_sdnn,1);
  Serial.print(" SpO2 "); Serial.print(g_spo2,1);
  Serial.print(" ISI Score "); Serial.print(g_finalScore,1);
  Serial.print(" Risk "); Serial.print(g_risk);
  Serial.print(" | Health Score "); Serial.print(g_healthScore,1);
  Serial.print(" "); Serial.println(g_healthStatus);
}

void computeHRV() {  // Calculate time-domain variability from retained intervals.
  g_sdnn = g_rmssd = g_pnn50 = 0;
  if (rrCount < 3) return;
  double mean = 0;
  for (int i = 0; i < rrCount; i++) mean += rrIntervals[i];
  mean /= rrCount;  // Mean pulse interval in milliseconds.
  double sqSum = 0, diffSqSum = 0; int nn50 = 0;
  for (int i = 0; i < rrCount; i++) {
    double d = rrIntervals[i] - mean; sqSum += d*d;  // Accumulate squared deviations from mean.
    if (i > 0) {
      double diff = rrIntervals[i] - rrIntervals[i-1];
      diffSqSum += diff*diff;  // Accumulate squared successive interval differences.
      if (fabs(diff) > 50) nn50++;  // Count successive differences exceeding 50 ms.
    }
  }
  g_sdnn = sqrt(sqSum / rrCount);  // Population standard deviation of retained intervals.
  g_rmssd = sqrt(diffSqSum / (rrCount - 1));  // Root mean square of successive differences.
  g_pnn50 = (float)nn50 / rrCount * 100.0;  // Existing pNN50 convention uses total interval count.
}

float goertzelPower(float *data, int N, float freq, float fs) {  // Goertzel evaluation of unnormalized spectral power at one frequency.
  float w = 2.0 * PI * freq / fs;
  float coeff = 2.0 * cos(w);  // Recurrence coefficient for target angular frequency.
  float q0=0,q1=0,q2=0;
  for (int i = 0; i < N; i++) { q0 = coeff*q1 - q2 + data[i]; q2=q1; q1=q0; }
  float real = q1 - q2*cos(w);
  float imag = q2*sin(w);
  return real*real + imag*imag;  // Squared magnitude of the frequency component.
}

float computeLFHF() {
  if (rrCount < 5) return NAN;  // Reject insufficient interval count.
  const int MAXN = 721;  // Capacity for up to 180 seconds at 4 Hz, including endpoints.
  const float fsRR = 4.0f;  // Uniform interpolation rate in Hz.
  static float tNode[MAX_BEATS], rrNode[MAX_BEATS], rrResampled[MAXN];
  int n = rrCount;
  unsigned long t0 = rrPeakTimeMs[0];
  for (int i = 0; i < n; i++) {
    if (i > 0 && rrPeakTimeMs[i] <= rrPeakTimeMs[i-1]) return NAN;  // Require strictly increasing peak timestamps.
    tNode[i] = (rrPeakTimeMs[i] - t0) / 1000.0f;  // Convert relative timestamps from milliseconds to seconds.
    rrNode[i] = rrIntervals[i];
    if (!isfinite(rrNode[i])) return NAN;
  }
  float tEnd = tNode[n-1];
  if (tEnd < 60.0f) return NAN;  // Existing minimum spectral-analysis duration of 60 seconds.
  int useSamples = min((int)(tEnd * fsRR) + 1, MAXN);  // Limit interpolation length to allocated capacity.
  float tStart = max(0.0f, tEnd - (useSamples-1)/fsRR);
  int j = 0;
  for (int k = 0; k < useSamples; k++) {
    float t = tStart + k/fsRR;
    if (t <= tNode[0]) { rrResampled[k] = rrNode[0]; continue; }
    if (t >= tNode[n-1]) { rrResampled[k] = rrNode[n-1]; continue; }
    while (j < n-2 && t > tNode[j+1]) j++;  // Advance to the interpolation segment containing this time.
    float dt = tNode[j+1] - tNode[j];
    if (dt <= 0) return NAN;
    rrResampled[k] = rrNode[j] + (t-tNode[j])/dt * (rrNode[j+1]-rrNode[j]);  // Linear interpolation of irregularly spaced pulse intervals.
  }
  double mean = 0;
  for (int i = 0; i < useSamples; i++) mean += rrResampled[i];
  mean /= useSamples;  // Mean of uniformly resampled intervals.
  for (int i = 0; i < useSamples; i++) {
    float window = 0.5f * (1.0f - cos(2.0f * PI * i / (useSamples-1)));  // Hann taper to reduce spectral leakage.
    rrResampled[i] = (rrResampled[i] - mean) * window;  // Remove DC component and apply window.
  }
  double lf = 0, hf = 0;
  float df = fsRR / useSamples;  // DFT frequency-bin spacing in Hz.
  for (int k = 1; k <= useSamples/2; k++) {
    float f = k * df;
    if (f > 0.40f) break;  // Upper HF frequency boundary.
    if (f < 0.04f) continue;  // Lower LF frequency boundary.
    float power = goertzelPower(rrResampled, useSamples, f, fsRR);  // Evaluate spectral magnitude at the current bin.
    if (f < 0.15f) lf += power * df;  // Accumulate LF bins from 0.04 Hz to below 0.15 Hz.
    else hf += power * df;  // Accumulate HF bins from 0.15 Hz through 0.40 Hz.
  }
  if (!isfinite(lf) || !isfinite(hf) || hf <= 1e-6) return NAN;  // Reject non-finite powers or near-zero HF denominator.
  float ratio = lf / hf;  // Compute dimensionless LF-to-HF power ratio.
  Serial.print("LF Power: "); Serial.println(lf, 4);
  Serial.print("HF Power: "); Serial.println(hf, 4);
  Serial.print("LF/HF Ratio: "); Serial.println(ratio, 4);
  return isfinite(ratio) ? ratio : NAN;
}

float computeMedianSpo2() {
  if (spo2Count == 0) return 95;  // Existing fallback oxygen estimate when no windows are available.
  float temp[MAX_SPO2_WIN];
  for (int i = 0; i < spo2Count; i++) temp[i] = spo2Array[i];
  for (int i = 1; i < spo2Count; i++) {
    float key = temp[i]; int j = i-1;
    while (j >= 0 && temp[j] > key) { temp[j+1]=temp[j]; j--; }
    temp[j+1] = key;
  }
  float med = (spo2Count%2==0) ? (temp[spo2Count/2-1]+temp[spo2Count/2])/2.0 : temp[spo2Count/2];  // Median of available oxygen estimates.
  if (med < 80) med = 80;  // Existing lower output clamp.
  if (med > 100) med = 100;  // Existing upper output clamp.
  return med;
}

void computeRecoveryMetrics() {
  if (hrWinCount == 0) return;
  float peakHr = 0;
  for (int i = 0; i < hrWinCount; i++) if (hrWinAvg[i] > peakHr) peakHr = hrWinAvg[i];  // Find maximum recorded window-average HR.
  int idx60=0, idx120=0; float best60=1e18, best120=1e18;
  for (int i = 0; i < hrWinCount; i++) {
    float d60 = fabs((float)hrWinMidTimeMs[i]-60000.0);
    float d120 = fabs((float)hrWinMidTimeMs[i]-120000.0);
    if (d60 < best60) { best60=d60; idx60=i; }
    if (d120 < best120) { best120=d120; idx120=i; }
  }
  g_hrr1 = peakHr - hrWinAvg[idx60];  // Difference between peak HR and window nearest 60 seconds.
  g_hrr2 = peakHr - hrWinAvg[idx120];  // Difference between peak HR and window nearest 120 seconds.
  g_recNorm = (g_hrr1 >= 12) ? 0 : min(1.0f, max(0.0f, (12.0f-g_hrr1)/12.0f));  // Normalize recovery deficit against existing 12 bpm anchor.
}

float normInc(float x, float base, float crit) {  // Normalize increasing stress contribution, bounded to 0–1.
  if (base >= crit || x <= base) return 0;
  return min(1.0f, max(0.0f, (x-base)/(crit-base)));
}
float normDec(float x, float base, float crit) {  // Normalize decreasing measurement, bounded to 0–1.
  if (base <= crit || x >= base) return 0;
  return min(1.0f, max(0.0f, (base-x)/(base-crit)));
}
String classifyRisk(float score) {  // Apply prototype score thresholds; not validated clinical risk.
  if (score < 30) return "LOW";
  if (score < 50) return "MODERATE";
  if (score < 75) return "HIGH";
  return "CRITICAL";
}

float computeHealthScore() {
  float h = 100.0 - g_finalScore;  // Compute complementary prototype health score.
  if (h < 0) h = 0;
  if (h > 100) h = 100;
  return h;
}

String healthStatus(float health) {  // Map derived score to existing descriptive categories.
  if (health >= 70) return "Excellent";
  if (health >= 50) return "Good";
  if (health >= 25) return "Fair";
  return "Poor";
}

// ================================================================
// DASHBOARD
// ================================================================
// Embedded, offline HTML/CSS/JavaScript served directly from ESP32 flash.
// Dashboard: ISI and health banners, four measurement tiles, and 48-hour chart.
// Browser syncs epoch time, posts start requests, and polls latest/history APIs.
// Latest status refreshes every 3 s; history refreshes every 15 s.
// HTML is preserved verbatim to avoid changing the tested browser interface.
const char DASHBOARD_HTML[] PROGMEM = R"HTMLPAGE(
<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>CARDIOTECH | ISI Monitor</title><style>
*{box-sizing:border-box}body{margin:0;background:#f3f6fa;color:#142b43;font:15px/1.5 system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}header{background:#102b43;color:white;padding:22px 24px} .wrap{max-width:1080px;margin:auto}.brand{display:flex;align-items:center;gap:14px}.mark{width:46px;height:46px;background:#167d80;border-radius:12px;display:grid;place-items:center}.brand strong{font-size:21px;letter-spacing:1px}.sub{font-size:12px;color:#b8cbd8;letter-spacing:.5px}main{padding:32px 24px}h1{font-size:30px;letter-spacing:-1px;margin:0}h2{font-size:19px;margin:0 0 6px}p{margin:4px 0 18px;color:#607487}.eyebrow{font-size:11px;font-weight:750;letter-spacing:1.5px;color:#167d80;text-transform:uppercase}.top{display:flex;justify-content:space-between;align-items:center;gap:20px;margin-bottom:24px;flex-wrap:wrap}button{background:#087b80;color:white;border:0;border-radius:9px;padding:13px 22px;font:inherit;font-weight:650;cursor:pointer;min-height:46px}button:hover{background:#05666a}button:focus-visible{outline:3px solid #78bfc5;outline-offset:3px}.scores{display:grid;grid-template-columns:1fr 1fr;gap:16px}.panel,.tile{background:white;border:1px solid #dce5ed;border-radius:14px;padding:22px;box-shadow:0 3px 12px #18364c08}.panel .eyebrow{margin-bottom:12px}#banner,#healthBanner{min-height:76px;border-radius:9px;display:flex;align-items:center;justify-content:center;text-align:center;padding:14px;color:white;font-size:clamp(16px,2.2vw,23px);font-weight:750;background:#334155}#healthBanner:empty{background:#edf2f6!important;color:#607487}#healthBanner:empty:after{content:'Awaiting result';font-size:15px;font-weight:500}#status{min-height:24px;font-size:13px;color:#607487;margin:12px 0 24px}.tiles{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:14px;margin:16px 0 28px}.tiles:empty:after{content:'Measurements will appear after recording.';grid-column:1/-1;color:#607487;background:white;border:1px dashed #ccd9e4;border-radius:12px;padding:24px}.tile{border-top:3px solid #16868a}.tile .label{font-size:13px;color:#607487;font-weight:600}.tile .value{font-size:clamp(19px,2.5vw,29px);font-weight:750;letter-spacing:-.7px;margin-top:10px;font-variant-numeric:tabular-nums}.chartwrap{display:flex;gap:10px;align-items:stretch}.axis{display:flex;flex-direction:column;justify-content:space-between;padding:20px 0;font-size:11px;color:#607487}canvas{display:block;width:100%;height:auto;min-width:0;flex:1;background:#f8fafc;border-radius:8px;border:1px solid #e6edf3}.legend{display:flex;gap:16px;flex-wrap:wrap;font-size:12px;color:#607487;margin-top:15px}.dot{display:inline-block;width:9px;height:9px;border-radius:50%;margin-right:5px}.foot{border-top:1px solid #dce5ed;margin-top:28px;padding-top:16px;color:#607487;font-size:12px}@media(max-width:650px){main{padding:22px 15px}header{padding:18px 15px}.scores{grid-template-columns:1fr}.tiles{grid-template-columns:repeat(2,minmax(0,1fr))}.panel,.tile{padding:16px}h1{font-size:25px}button{width:100%}.top>div{width:100%}} 
</style></head><body>
<header><div class="wrap brand"><div class="mark"><svg width="30" height="30" viewBox="0 0 30 30" fill="none" aria-hidden="true"><path d="M2 15h6l4-9 5 18 4-9h7" stroke="white" stroke-width="2.5" stroke-linecap="round" stroke-linejoin="round"/></svg></div><div><strong>CARDIOTECH</strong><div class="sub">ISI MONITOR / RESEARCH SYSTEM</div></div></div></header>
<main class="wrap"><div class="top"><div><div class="eyebrow">Monitoring dashboard</div><h1>Ischemic Stress Index</h1><p>PPG-based assessment · 180-second recording</p></div><button onclick="startRec()">Start Recording</button></div>
<section class="scores"><div class="panel"><div class="eyebrow">01 / ISI assessment</div><div id="banner" role="status">Loading...</div></div><div class="panel"><div class="eyebrow">02 / Health score</div><div id="healthBanner"></div></div></section>
<div id="status" role="status"></div><h2>Physiological measurements</h2><div class="tiles" id="tiles"></div>
<section class="panel"><div class="eyebrow">Historical analysis</div><h2>Last 48 hours</h2><p>ISI score trend · recorded assessments</p><canvas id="chart" width="600" height="160" aria-label="Historical ISI score trend"></canvas><div class="legend"><span><i class="dot" style="background:#2a6"></i>Low</span><span><i class="dot" style="background:#c93"></i>Moderate</span><span><i class="dot" style="background:#e63"></i>High</span><span><i class="dot" style="background:#c22"></i>Critical</span></div></section>
<footer class="foot">CARDIOTECH · Local ESP32 dashboard<br>Research prototype. Scores are not a clinical diagnosis.</footer></main>
<script>
function syncTime(){
  fetch('/api/settime',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},
    body:'epoch='+Math.floor(Date.now()/1000)});
}
syncTime();

function riskColor(r){
  if(r==='LOW') return '#2a6';
  if(r==='MODERATE') return '#c93';
  if(r==='HIGH') return '#e63';
  if(r==='CRITICAL') return '#c22';
  return '#555';
}
function healthColor(s){
  if(s==='Excellent') return '#2a6';
  if(s==='Good') return '#5a9';
  if(s==='Fair') return '#c93';
  if(s==='Poor') return '#c22';
  return '#555';
}

function startRec(){
  fetch('/api/start',{method:'POST'})
    .then(r=>r.json())
    .then(d=>{ if(!d.ok){ alert(d.reason==='no finger detected' ? 'Place your finger on the sensor first.' : d.reason); } });
}

async function pollLatest(){
  try{
    const r = await (await fetch('/api/latest')).json();
    const banner = document.getElementById('banner');
    const healthBanner = document.getElementById('healthBanner');
    const tiles = document.getElementById('tiles');
    const status = document.getElementById('status');
    if(r.status==='recording'){
      banner.style.background='#333';
      banner.textContent = 'Recording... '+r.elapsed+'s / 180s';
      healthBanner.textContent = '';
      tiles.innerHTML='';
    } else if(r.status==='done'){
      banner.style.background = riskColor(r.risk);
      banner.textContent = 'ISI '+r.score.toFixed(1)+' — '+r.risk+' RISK';
      healthBanner.style.background = healthColor(r.healthStatus);
      healthBanner.textContent = 'Health Score '+r.healthScore.toFixed(1)+' — '+r.healthStatus;
      tiles.innerHTML = `
        <div class="tile"><div class="label">Heart rate</div><div class="value">${r.hr.toFixed(1)} bpm</div></div>
        <div class="tile"><div class="label">SpO2</div><div class="value">${r.spo2.toFixed(1)} %</div></div>
        <div class="tile"><div class="label">SDNN</div><div class="value">${r.sdnn.toFixed(1)} ms</div></div>
        <div class="tile"><div class="label">LF/HF</div><div class="value">${Number.isFinite(r.lfhf) ? r.lfhf.toFixed(2) : 'N/A'}</div></div>
      `;
    } else {
      banner.style.background='#333';
      banner.textContent = 'Idle — press Start Recording';
      healthBanner.textContent = '';
      tiles.innerHTML='';
    }
    status.textContent = (r.timeSynced ? '' : 'Syncing time... ') + (r.fingerPresent ? '' : ' | No finger detected');
  }catch(e){}
}

async function pollHistory(){
  try{
    const data = await (await fetch('/api/history')).json();
    drawChart(data);
  }catch(e){}
}

function drawChart(data){
  const c = document.getElementById('chart');
  const ctx = c.getContext('2d');
  ctx.clearRect(0,0,c.width,c.height);
  if(data.length===0){ return; }
  const pad=20;
  const xs = data.map(d=>d.t);
  const minX = Math.min(...xs), maxX = Math.max(...xs);
  const spanX = Math.max(1, maxX-minX);
  ctx.strokeStyle='#4a90d9'; ctx.lineWidth=2; ctx.beginPath();
  data.forEach((d,i)=>{
    const x = pad + (d.t-minX)/spanX * (c.width-2*pad);
    const y = c.height - pad - (d.score/100) * (c.height-2*pad);
    if(i===0) ctx.moveTo(x,y); else ctx.lineTo(x,y);
  });
  ctx.stroke();
  data.forEach(d=>{
    const x = pad + (d.t-minX)/spanX * (c.width-2*pad);
    const y = c.height - pad - (d.score/100) * (c.height-2*pad);
    ctx.fillStyle = riskColor(d.risk);
    ctx.beginPath(); ctx.arc(x,y,3,0,7); ctx.fill();
  });
}
pollLatest(); pollHistory();
setInterval(pollLatest, 3000);
setInterval(pollHistory, 15000);
</script>
</body></html>
)HTMLPAGE";
