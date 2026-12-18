/*
 * ============================================================================
 * ESP32 ROVER MOTOR CONTROLLER
 * ============================================================================
 *
 * Receives navigation commands from ESP32-CAM via Serial
 * Controls L298N motor driver + ToF sensor
 * Includes WiFi web interface for manual control
 *
 * PlatformIO Settings:
 *   Board: ESP32 Dev Module
 *   Framework: Arduino
 *
 * Required Libraries:
 *   - VL53L0X (Pololu)
 *
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <esp_system.h>
#include <driver/gpio.h>
#if __has_include("ota_secret.h")
#include "ota_secret.h"   // defines OTA_PASSWORD (git-ignored). Without it, WiFi updates stay off.
#endif

// ============================================================================
// SECTION 1: CONFIGURATION
// ============================================================================

// ----- Name on the network -----
// The rover answers at http://<ROVER_NAME>.local/ so nobody has to look up its IP.
// With several rovers on one WiFi, give each its own name (define ROVER_NAME in
// wifi_secret.h, e.g. "rover-team3").

// ----- WiFi Credentials -----
// Put your real network in src/wifi_secret.h (git-ignored, so it never reaches GitHub).
// Without that file, edit the two lines below.
#if __has_include("wifi_secret.h")
#include "wifi_secret.h"
#else
const char* WIFI_SSID = "YourWiFiName";
const char* WIFI_PASSWORD = "YourWiFiPassword";
#endif
#ifndef ROVER_NAME
#define ROVER_NAME "rover"
#endif

// ----- Status LED (the blue LED on the ESP32 board) -----
// Solid = all good. Otherwise it blinks a number, pauses, and repeats:
//   1 = battery low   2 = no WiFi   3 = ToF sensor missing   4 = camera silent
#define STATUS_LED_PIN 2

// ----- Battery voltage sense (optional hardware) -----
// Uses the small "0-25V voltage sensor" board (no soldering): battery (+) and (-)
// go into its screw terminals, its S pin goes to the S pin of an analog-only
// header (GPIO34, 35, 36 or 39) and its "-" pin to G. The board divides by 5,
// so a full 8.4 V pack gives 1.68 V at the pin.
// Leave at -1 until the board is fitted; an unconnected pin reads noise.
#define BATTERY_SENSE_PIN   -1
#define BATTERY_R_TOP       30000.0f   // resistors on the sensor board
#define BATTERY_R_BOTTOM    7500.0f
#define BATTERY_LOW_MV      6400     // 3.2 V per cell at rest: stop driving, recharge
#define BATTERY_PRESENT_MV  3000     // below this the pack is switched off / not fitted

// ----- Serial Communication -----
#define RXD2 16
#define TXD2 17

// ----- L298N Motor Pins -----
// IN1+IN2 (GPIO13+14) → OUT1/OUT2 (MOTOA) → Right motors
// IN3+IN4 (GPIO33+32) → OUT3/OUT4 (MOTOB) → Left motors
#define LEFT_FWD   33  // IN3  (the IN3 wire is on GPIO33; using 27 here left IN3 floating and the left wheels kept spinning)
#define LEFT_BWD   32  // IN4
#define RIGHT_FWD  13  // IN1
#define RIGHT_BWD  14  // IN2

// ----- ToF distance sensor -----
// 1 = the rover has a distance sensor (normal).
// 0 = no sensor fitted. The rover still drives and still follows the camera,
//     but it does NOT stop for walls or obstacles: it stops only when the
//     camera sends GOAL, when you click PAUSE, or when the safety timer runs out.
#ifndef USE_TOF_SENSOR
#define USE_TOF_SENSOR 1
#endif

// ----- ToF Distance Thresholds (cm) -----
#define OBSTACLE_DISTANCE_CM 20
#define TARGET_DISTANCE_CM   10

// ----- Timing Constants (ms) -----
#define COMMAND_TIMEOUT      2000    // wheels stop this long after their controller goes quiet
#define WEB_COMMAND_TIMEOUT  3000    // a little longer over WiFi, where a lost packet costs a full second
#define USB_COMMAND_TIMEOUT  10000   // same, for commands typed into the serial monitor
#define CAM_ALIVE_TIMEOUT    5000    // no valid line from the camera for this long = camera silent
#define TOF_RETRY_INTERVAL   5000
#define TOF_LOG_INTERVAL     2000
#define PULSE_DURATION       100
#define STEER_PULSE_DURATION 75
#define SLOW_PULSE_DURATION  125

// ----- Logging -----
#define LOG_SIZE 10

// ============================================================================
// SECTION 2: GLOBAL VARIABLES
// ============================================================================

WebServer server(80);
VL53L0X tofSensor;

bool tofAvailable = false;
bool isTrackingTarget = false;
bool isSearching = false;
bool isPaused = true;   // boot paused: ignore camera commands until RESUME
int searchDirection = 1;
String currentStatus = "PAUSED";
String esp32CamIP = "";

unsigned long lastCommandTime = 0;
unsigned long lastTofLog = 0;

String commandLog[LOG_SIZE];
int logIndex = 0;
String tofLog[LOG_SIZE];
int tofLogIndex = 0;

// ----- Health / diagnostics (all of this is reported by /health) -----
enum Source { SRC_NONE, SRC_CAM, SRC_WEB, SRC_USB };
Preferences prefs;
uint32_t bootCount = 0;
esp_reset_reason_t resetReason = ESP_RST_UNKNOWN;

// Motor watchdog
bool motorsRunning = false;
Source motionSource = SRC_NONE;    // who started the wheels
Source commandSource = SRC_NONE;   // who sent the command being handled
unsigned long lastCamCommandMs = 0;
unsigned long lastWebContactMs = 0;
unsigned long lastUsbCommandMs = 0;
uint32_t watchdogStops = 0;

// Camera serial link
String camLine = "";
bool camLineOverflow = false;
unsigned long lastCamLineMs = 0;
bool camEverHeard = false;
uint32_t camGood = 0, camBad = 0, camLegacy = 0, camHbMissed = 0, camRestarts = 0;
long camLastSeq = -1;
long camBootCount = -1, camBrownouts = -1;   // reported by the camera each time it starts
uint32_t camBootsSeen = 0;                   // camera starts seen since this board started
String camResetReason = "";
String camLastCmd = "";

// ToF
int lastTofCm = -1;
unsigned long lastTofOkMs = 0;
unsigned long lastTofRetryMs = 0;
uint32_t tofTimeouts = 0;
int tofFailStreak = 0;

// WiFi
bool netServicesStarted = false;
volatile uint32_t wifiDisconnects = 0;
volatile uint8_t wifiLastReason = 0;   // why the router last refused or dropped us (0 = never)
unsigned long wifiDownSinceMs = 0;

// Battery
float battMv = 0;            // smoothed, right now
float battIdleMv = 0;        // last reading with the wheels stopped
float battMinMv = 0;         // lowest seen since boot (shows the sag under load)
bool battLow = false;
int battLowStreak = 0;
unsigned long lastBattSampleMs = 0;
unsigned long motorsStoppedAtMs = 0;

// ============================================================================
// SECTION 3: FUNCTION DECLARATIONS
// ============================================================================

// Setup
void setupWiFi();
void setupWebServer();
void startNetworkServices();

// Web handlers
void handleRoot();
void handleCommand();
void handleStatus();
void handleLog();
void handleTof();
void handleHealth();

// Commands
void processCommand(String cmd, Source src = SRC_USB);
void handleCamLine(String line);
void addToLog(String source, String cmd);
void addToTofLog(int distance);

// Health
String healthJson();
const char* resetReasonName(esp_reset_reason_t r);
bool cameraAlive();
bool batteryPresent();
void serviceWatchdog();
void serviceWiFi();
void serviceBattery();
void serviceStatusLed();
int readTofCm();
void setMotors(bool leftFwd, bool leftBwd, bool rightFwd, bool rightBwd);

// Motors
void forward();
void backward();
void turnLeft();
void turnRight();
void steerLeft();
void steerRight();
void stopMotors();

// Sensors
bool isObstacleAhead();

// ============================================================================
// SECTION 4: SETUP
// ============================================================================

void setup() {
    Serial.begin(115200);
    Serial2.begin(4800, SERIAL_8N1, RXD2, TXD2);
    // A serial line rests HIGH. The pull-up keeps the input quiet if the camera
    // wire falls off, instead of picking up noise that looks like data.
    // (Not pinMode(): that disconnects the pin from the serial port and the
    // rover then hears nothing at all.)
    gpio_pullup_en((gpio_num_t)RXD2);

    // Motor pins
    pinMode(LEFT_FWD, OUTPUT);
    pinMode(LEFT_BWD, OUTPUT);
    pinMode(RIGHT_FWD, OUTPUT);
    pinMode(RIGHT_BWD, OUTPUT);
    stopMotors();

    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, LOW);

    // Why did we (re)start, and how many times so far? A BROWNOUT here means the
    // 5 V supply dipped: battery low, or the motors pulled it down.
    resetReason = esp_reset_reason();
    prefs.begin("rover", false);
    bootCount = prefs.getUInt("boots", 0) + 1;
    prefs.putUInt("boots", bootCount);

    // ToF sensor
#if USE_TOF_SENSOR
    Wire.begin(21, 22);   // SDA=21, SCL=22
    tofSensor.setTimeout(200);
    if (tofSensor.init()) {
        tofAvailable = true;
        Serial.println("ToF sensor OK");
    } else {
        Serial.println("ToF sensor NOT detected");
    }
#else
    Serial.println("ToF sensor switched off in the code (USE_TOF_SENSOR 0): the rover will not stop for obstacles");
#endif

    Serial.println("\n================================");
    Serial.println("ESP32 Rover Motor Controller");
    Serial.println("================================\n");
    Serial.printf("Boot #%u, last reset: %s\n", bootCount, resetReasonName(resetReason));

    setupWiFi();
    setupWebServer();

    Serial.println("\nWiring:");
    Serial.println("  L298N: IN1=13, IN2=14, IN3=33, IN4=32");
    Serial.println("  Serial: RX=16 (from ESP32-CAM)");
    Serial.println("  ToF: SDA=21, SCL=22\n");
}

void setupWiFi() {
    Serial.print("Connecting to WiFi: ");
    Serial.println(WIFI_SSID);

    WiFi.mode(WIFI_STA);
    WiFi.setHostname(ROVER_NAME);
    WiFi.setSleep(false);   // no power-saving naps: commands arrive in milliseconds, not up to 2 s late
    WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info) {
        if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
            wifiDisconnects++;
            wifiLastReason = info.wifi_sta_disconnected.reason;
        }
    });
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 40) {
        delay(500);
        Serial.print(".");
        attempts++;
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
        Serial.print("Connected! IP: ");
        Serial.println(WiFi.localIP());
    } else {
        Serial.println("WiFi failed - will keep retrying in the background");
    }
}

void setupWebServer() {
    server.on("/", handleRoot);
    server.on("/cmd", handleCommand);
    server.on("/status", handleStatus);
    server.on("/log", handleLog);
    server.on("/tof", handleTof);
    server.on("/health", handleHealth);
    server.begin();
    Serial.println("Web server started");
}

// Name on the network (http://rover.local/) and firmware updates over WiFi.
// Called once, the first time WiFi is up.
void startNetworkServices() {
#ifdef OTA_PASSWORD
    ArduinoOTA.setHostname(ROVER_NAME);      // also registers <ROVER_NAME>.local
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.onStart([]() { stopMotors(); Serial.println("OTA: update starting"); });
    ArduinoOTA.onEnd([]() { Serial.println("OTA: done, rebooting"); });
    ArduinoOTA.onError([](ota_error_t e) { Serial.printf("OTA: error %u\n", e); });
    ArduinoOTA.begin();
    Serial.println("WiFi updates enabled (port 3232)");
#else
    MDNS.begin(ROVER_NAME);
    Serial.println("WiFi updates off: src/ota_secret.h missing");
#endif
    MDNS.addService("http", "tcp", 80);
    Serial.printf("Open http://%s.local/  (health: http://%s.local/health)\n", ROVER_NAME, ROVER_NAME);
    netServicesStarted = true;
}

// ============================================================================
// SECTION 5: MAIN LOOP
// ============================================================================

void loop() {
    server.handleClient();
    serviceWiFi();

    // Lines from ESP32-CAM. Read a character at a time so a half-received line
    // never holds up the loop (and with it the watchdog and the web page).
    while (Serial2.available()) {
        char c = Serial2.read();
        if (c == '\n') {
            if (camLineOverflow) camBad++;
            else handleCamLine(camLine);
            camLine = "";
            camLineOverflow = false;
        } else if (c != '\r') {
            if (camLine.length() < 64) camLine += c;
            else camLineOverflow = true;
        }
    }

    // Commands from USB (testing)
    if (Serial.available()) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();
        if (cmd.length() > 0) {
            Serial.print("USB: ");
            processCommand(cmd, SRC_USB);
        }
    }

    serviceWatchdog();
    serviceBattery();
    serviceStatusLed();

    // ToF: look for a missing sensor again every few seconds, so a reseated
    // plug comes back without a restart
    if (USE_TOF_SENSOR && !tofAvailable && millis() - lastTofRetryMs > TOF_RETRY_INTERVAL) {
        lastTofRetryMs = millis();
        // Quick "is anything at the sensor's address?" first. A full init() on a
        // dead bus freezes the rover for over a second.
        Wire.beginTransmission(0x29);
        if (Wire.endTransmission() == 0 && tofSensor.init()) {
            tofAvailable = true;
            tofFailStreak = 0;
            Serial.println("ToF sensor found");
        }
    }

    // ToF logging
    if (millis() - lastTofLog > TOF_LOG_INTERVAL) {
        lastTofLog = millis();
        int distCm = readTofCm();
        if (distCm >= 0) {
            addToTofLog(distCm);
            Serial.print("[ToF] ");
            Serial.print(distCm);
            Serial.println(" cm");
        }
    }
}

// One complete line from the camera. New camera firmware ends every line with
// *XX, a checksum (all characters XORed together, in hex), and sends "HB|n"
// once a second so the rover can tell a quiet camera from a dead one. Lines
// without a checksum (older camera firmware) are still accepted.
void handleCamLine(String line) {
    line.trim();
    if (line.length() == 0) return;

    bool checked = false;
    int star = line.lastIndexOf('*');
    if (star >= 0) {
        if (star != (int)line.length() - 3) { camBad++; return; }
        uint8_t sum = 0;
        for (int i = 0; i < star; i++) sum ^= (uint8_t)line[i];
        if (sum != (uint8_t)strtol(line.substring(star + 1).c_str(), NULL, 16)) { camBad++; return; }
        line = line.substring(0, star);
        checked = true;
    }
    for (unsigned int i = 0; i < line.length(); i++) {
        if (line[i] < 32 || line[i] > 126) { camBad++; return; }   // noise, not text
    }

    // Camera start-up notice: BOOT|bootCount|resetReason|brownoutCount. Sent before the
    // camera turns its WiFi on, so a camera that keeps restarting shows up here.
    if (line.startsWith("BOOT|")) {
        int a = line.indexOf('|', 5), b = (a > 0) ? line.indexOf('|', a + 1) : -1;
        if (a > 0 && b > 0) {
            camBootCount = line.substring(5, a).toInt();
            camResetReason = line.substring(a + 1, b);
            camBrownouts = line.substring(b + 1).toInt();
        }
        camBootsSeen++;
        camLastSeq = -1;            // heartbeats start again from zero
        camGood++;
        lastCamLineMs = millis();
        camEverHeard = true;
        return;
    }

    // Heartbeat: proves the camera and the wire are alive. Never moves anything.
    if (line.startsWith("HB|")) {
        long seq = line.substring(3).toInt();
        if (camLastSeq >= 0) {
            if (seq > camLastSeq + 1) camHbMissed += seq - camLastSeq - 1;
            else if (seq < camLastSeq) camRestarts++;
        }
        camLastSeq = seq;
        camGood++;
        lastCamLineMs = millis();
        camEverHeard = true;
        return;
    }

    // Parse: COMMAND|label|confidence
    String cmd = line;
    String logMsg = line;
    bool hasDetection = false;
    int sep1 = line.indexOf('|');
    if (sep1 > 0) {
        cmd = line.substring(0, sep1);
        int sep2 = line.indexOf('|', sep1 + 1);
        if (sep2 > 0) {
            String label = line.substring(sep1 + 1, sep2);
            String conf = line.substring(sep2 + 1);
            logMsg = label + " (" + conf + "%) -> " + cmd;
            hasDetection = true;
        }
    }

    static const char* const CAM_COMMANDS[] = {
        "FORWARD", "BACKWARD", "SLOW", "TURN_LEFT", "TURN_RIGHT", "STEER_LEFT", "STEER_RIGHT",
        "SEARCH", "SPIN", "SEARCH_LEFT", "SEARCH_RIGHT", "GOAL", "STOP", "RESUME" };
    bool known = false;
    for (const char* c : CAM_COMMANDS) if (cmd == c) known = true;
    if (!known) { camBad++; return; }

    if (checked) camGood++; else camLegacy++;
    lastCamLineMs = millis();
    camEverHeard = true;
    camLastCmd = cmd;

    if (isPaused) return;   // heard, counted, not obeyed

    isTrackingTarget = hasDetection;
    Serial.print("CAM: ");
    Serial.println(logMsg);
    addToLog("CAM", logMsg);
    processCommand(cmd, SRC_CAM);
}

// The wheels only keep turning while whoever started them is still there:
//   camera  -> a fresh command at least every COMMAND_TIMEOUT
//   web     -> the control page (or a script) heard from within WEB_COMMAND_TIMEOUT
//   USB     -> stops by itself after USB_COMMAND_TIMEOUT
// So a dead camera, a loose serial wire or lost WiFi can no longer leave the
// rover driving on its own.
void serviceWatchdog() {
    if (!motorsRunning) return;
    unsigned long last = lastUsbCommandMs, limit = USB_COMMAND_TIMEOUT;
    if (motionSource == SRC_CAM) { last = lastCamCommandMs; limit = COMMAND_TIMEOUT; }
    if (motionSource == SRC_WEB) { last = lastWebContactMs; limit = WEB_COMMAND_TIMEOUT; }
    if (millis() - last > limit) {
        stopMotors();
        isSearching = false;
        watchdogStops++;
        currentStatus = "TIMEOUT_STOP";
        addToLog("ROVER", "controller went quiet, wheels stopped");
        Serial.println("WATCHDOG: controller went quiet, wheels stopped");
    }
}

void serviceWiFi() {
    if (WiFi.status() == WL_CONNECTED) {
        wifiDownSinceMs = 0;
        if (!netServicesStarted) startNetworkServices();
#ifdef OTA_PASSWORD
        ArduinoOTA.handle();
#endif
        return;
    }
    if (wifiDownSinceMs == 0) wifiDownSinceMs = millis();
    if (millis() - wifiDownSinceMs > 15000) {   // still down: ask again
        wifiDownSinceMs = millis();
        Serial.println("WiFi down, reconnecting...");
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
}

bool batteryPresent() {
    return BATTERY_SENSE_PIN >= 0 && battMv >= BATTERY_PRESENT_MV;
}

void serviceBattery() {
#if BATTERY_SENSE_PIN >= 0
    if (millis() - lastBattSampleMs < 100) return;
    lastBattSampleMs = millis();
    float mv = analogReadMilliVolts(BATTERY_SENSE_PIN) * (BATTERY_R_TOP + BATTERY_R_BOTTOM) / BATTERY_R_BOTTOM;
    battMv = (battMv == 0) ? mv : battMv * 0.7f + mv * 0.3f;
    if (!batteryPresent()) { battLow = false; battLowStreak = 0; return; }
    if (battMinMv == 0 || battMv < battMinMv) battMinMv = battMv;

    // Judge "low" only at rest: under load even a good pack dips
    if (!motorsRunning && millis() - motorsStoppedAtMs > 500) {
        battIdleMv = battMv;
        if (battIdleMv < BATTERY_LOW_MV) {
            if (++battLowStreak >= 10 && !battLow) {
                battLow = true;
                currentStatus = "LOW_BATTERY";
                addToLog("ROVER", "battery low, driving disabled");
                Serial.println("BATTERY LOW: driving disabled until recharged");
            }
        } else {
            battLowStreak = 0;
            if (battIdleMv > BATTERY_LOW_MV + 300) battLow = false;
        }
    }
#endif
}

bool cameraAlive() {
    return camEverHeard && millis() - lastCamLineMs < CAM_ALIVE_TIMEOUT;
}

void serviceStatusLed() {
    int blinks = 0;
    if (battLow) blinks = 1;
    else if (WiFi.status() != WL_CONNECTED) blinks = 2;
    else if (USE_TOF_SENSOR && !tofAvailable) blinks = 3;
    else if (!cameraAlive()) blinks = 4;

    if (blinks == 0) { digitalWrite(STATUS_LED_PIN, HIGH); return; }
    unsigned long t = millis() % (blinks * 400UL + 1200UL);
    digitalWrite(STATUS_LED_PIN, (t < blinks * 400UL && (t % 400) < 200) ? HIGH : LOW);
}

const char* resetReasonName(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON:   return "POWER_ON";
        case ESP_RST_EXT:       return "RESET_PIN";
        case ESP_RST_SW:        return "SOFTWARE";
        case ESP_RST_PANIC:     return "CRASH";
        case ESP_RST_INT_WDT:   return "WATCHDOG_INT";
        case ESP_RST_TASK_WDT:  return "WATCHDOG_TASK";
        case ESP_RST_WDT:       return "WATCHDOG";
        case ESP_RST_DEEPSLEEP: return "DEEP_SLEEP";
        case ESP_RST_BROWNOUT:  return "BROWNOUT";
        case ESP_RST_SDIO:      return "SDIO";
        default:                return "UNKNOWN";
    }
}

// Everything the rover knows about its own state, as JSON. tools/doctor.py reads this.
String healthJson() {
    unsigned long now = millis();
    bool wifiUp = WiFi.status() == WL_CONNECTED;
    String j = "{\"device\":\"rover\",\"name\":\"" + String(ROVER_NAME) + "\"";
    j += ",\"firmware\":\"" __DATE__ " " __TIME__ "\"";
    j += ",\"uptime_s\":" + String(now / 1000);
    j += ",\"reset_reason\":\"" + String(resetReasonName(resetReason)) + "\"";
    j += ",\"boot_count\":" + String(bootCount);
    j += ",\"wifi\":{\"connected\":" + String(wifiUp ? "true" : "false");
    j += ",\"ip\":\"" + WiFi.localIP().toString() + "\"";
    j += ",\"rssi\":" + String(wifiUp ? WiFi.RSSI() : 0);
    j += ",\"disconnects\":" + String(wifiDisconnects);
    j += ",\"last_fail_reason\":" + String(wifiLastReason) + "}";
    j += ",\"heap\":{\"free\":" + String(ESP.getFreeHeap()) + ",\"min_free\":" + String(ESP.getMinFreeHeap()) + "}";
    j += ",\"state\":{\"status\":\"" + currentStatus + "\"";
    j += ",\"paused\":" + String(isPaused ? "true" : "false");
    j += ",\"motors_running\":" + String(motorsRunning ? "true" : "false");
    j += ",\"watchdog_stops\":" + String(watchdogStops) + "}";
    j += ",\"tof\":{\"fitted\":" + String(USE_TOF_SENSOR ? "true" : "false");
    j += ",\"ok\":" + String(tofAvailable ? "true" : "false");
    j += ",\"cm\":" + String(lastTofCm);
    j += ",\"age_ms\":" + String(lastTofOkMs ? (long)(now - lastTofOkMs) : -1);
    j += ",\"timeouts\":" + String(tofTimeouts) + "}";
    j += ",\"cam_link\":{\"alive\":" + String(cameraAlive() ? "true" : "false");
    j += ",\"age_ms\":" + String(camEverHeard ? (long)(now - lastCamLineMs) : -1);
    j += ",\"good\":" + String(camGood) + ",\"bad\":" + String(camBad);
    j += ",\"no_checksum\":" + String(camLegacy);
    j += ",\"heartbeats_missed\":" + String(camHbMissed);
    j += ",\"camera_restarts\":" + String(camRestarts);
    j += ",\"camera_starts_seen\":" + String(camBootsSeen);
    j += ",\"camera_boot_count\":" + String(camBootCount);
    j += ",\"camera_brownouts\":" + String(camBrownouts);
    j += ",\"camera_reset_reason\":\"" + camResetReason + "\"";
    j += ",\"last_seq\":" + String(camLastSeq);
    j += ",\"last_command\":\"" + camLastCmd + "\"}";
    j += ",\"battery\":{\"sense_fitted\":" + String(BATTERY_SENSE_PIN >= 0 ? "true" : "false");
    j += ",\"present\":" + String(batteryPresent() ? "true" : "false");
    j += ",\"volts\":" + String(battMv / 1000.0f, 2);
    j += ",\"volts_idle\":" + String(battIdleMv / 1000.0f, 2);
    j += ",\"volts_min\":" + String(battMinMv / 1000.0f, 2);
    j += ",\"low\":" + String(battLow ? "true" : "false") + "}";
    j += ",\"pins\":{\"IN1\":" + String(RIGHT_FWD) + ",\"IN2\":" + String(RIGHT_BWD);
    j += ",\"IN3\":" + String(LEFT_FWD) + ",\"IN4\":" + String(LEFT_BWD);
    j += ",\"cam_rx\":" + String(RXD2) + ",\"sda\":21,\"scl\":22}}";
    return j;
}

// ============================================================================
// SECTION 6: WEB SERVER HANDLERS
// ============================================================================

void handleRoot() {
    String html = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
    <title>Rover Control</title>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <style>
        body { font-family: Arial; text-align: center; margin: 20px; background: #1a1a2e; color: white; }
        h1 { color: #00d4ff; margin-bottom: 10px; }
        .btn { padding: 15px 30px; margin: 5px; font-size: 16px; border: none; border-radius: 8px; cursor: pointer; min-width: 100px; }
        .btn-move { background: #4CAF50; color: white; }
        .btn-turn { background: #2196F3; color: white; }
        .btn-stop { background: #f44336; color: white; }
        .btn-resume { background: #8bc34a; color: white; }
        .btn-other { background: #ff9800; color: white; }
        .btn-reset { background: #9c27b0; color: white; }
        .btn-stream { background: #e91e63; color: white; }
        .btn:active { transform: scale(0.95); }
        .row { margin: 5px; }
        #status { padding: 12px; margin: 10px auto; background: #16213e; border-radius: 5px; font-size: 18px; max-width: 400px; }
        .video-container { margin: 15px auto; max-width: 340px; }
        .video-container img { width: 320px; height: 240px; background: #000; border: 2px solid #333; border-radius: 5px; }
        .cam-controls { margin: 10px 0; }
        .cam-controls input { padding: 8px; width: 150px; border-radius: 5px; border: none; margin-right: 5px; }
        #log { background:#0d1117; padding:10px; border-radius:5px; font-family:monospace; font-size:11px; text-align:left; max-width:400px; margin:15px auto; height:120px; overflow-y:auto; }
        #log .tof { color: #00bcd4; }
        #log .cam { color: #8bc34a; }
        .section-label { color: #888; font-size: 12px; margin-top: 15px; }
    </style>
</head>
<body>
    <h1>Rover Control</h1>
    <div id="status">Loading...</div>

    <div class="video-container">
        <img id="camFeed" src="" alt="Camera Feed - Enter IP and Connect">
    </div>
    <div class="cam-controls">
        <input type="text" id="camIP" placeholder="CAM IP (e.g. 192.168.1.100)">
        <button class="btn btn-stream" onclick="connectStream()">Connect</button>
        <button class="btn btn-reset" onclick="resetGoal()">Reset Goal</button>
    </div>

    <div class="section-label">Movement</div>
    <div class="row"><button class="btn btn-move" onclick="send('FORWARD')">FWD</button></div>
    <div class="row">
        <button class="btn btn-turn" onclick="send('TURN_LEFT')">LEFT</button>
        <button class="btn btn-stop" onclick="send('STOP')">PAUSE</button>
        <button class="btn btn-resume" onclick="resume()">RESUME</button>
        <button class="btn btn-turn" onclick="send('TURN_RIGHT')">RIGHT</button>
    </div>
    <div class="row"><button class="btn btn-move" onclick="send('BACKWARD')">BWD</button></div>
    <div class="row">
        <button class="btn btn-other" onclick="send('SEARCH')">SEARCH</button>
    </div>

    <div class="section-label">Sensor Log</div>
    <div id="log"></div>

    <script>
        function send(a){fetch('/cmd?action='+a).then(r=>r.text()).then(t=>document.getElementById('status').innerText=t);}

        function connectStream(){
            var ip=document.getElementById('camIP').value.trim();
            if(!ip){alert('Enter CAM IP first');return;}
            localStorage.setItem('camIP',ip);
            document.getElementById('camFeed').src='http://'+ip+'/stream';
        }

        function resetGoal(){
            var ip=document.getElementById('camIP').value.trim();
            if(!ip){alert('Enter CAM IP first');return;}
            localStorage.setItem('camIP',ip);
            fetch('http://'+ip+'/reset',{mode:'no-cors'});
        }

        function resume(){
            send('RESUME');
            var ip=localStorage.getItem('camIP');
            if(ip){fetch('http://'+ip+'/reset',{mode:'no-cors'});}
        }

        document.getElementById('camIP').value=localStorage.getItem('camIP')||'';

        setInterval(()=>{
            fetch('/status').then(r=>r.text()).then(t=>document.getElementById('status').innerText=t);
            Promise.all([fetch('/log'),fetch('/tof')]).then(([logRes,tofRes])=>Promise.all([logRes.text(),tofRes.text()])).then(([logData,tofData])=>{
                var html='';
                var logs=logData.split('\n').filter(l=>l).map(l=>'<div class="cam">'+l+'</div>');
                var tofs=tofData.split('\n').filter(l=>l).map(l=>'<div class="tof">ToF: '+l+'</div>');
                for(var i=0;i<Math.max(logs.length,tofs.length);i++){
                    if(tofs[i])html+=tofs[i];
                    if(logs[i])html+=logs[i];
                }
                document.getElementById('log').innerHTML=html;
            });
        },500);
    </script>
</body>
</html>
)rawliteral";
    server.send(200, "text/html", html);
}

void handleCommand() {
    String action = server.arg("action");
    lastWebContactMs = millis();
    if (action.length() > 0) {
        processCommand(action, SRC_WEB);
        server.send(200, "text/plain", currentStatus);
    } else {
        server.send(400, "text/plain", "Missing action");
    }
}

void handleStatus() {
    lastWebContactMs = millis();   // the control page polls this: proof it is still there
    server.send(200, "text/plain", currentStatus);
}

void handleHealth() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "application/json", healthJson());
}

void handleLog() {
    String log = "";
    for (int i = 0; i < LOG_SIZE; i++) {
        int idx = (logIndex - 1 - i + LOG_SIZE) % LOG_SIZE;
        if (commandLog[idx].length() > 0) {
            log += commandLog[idx] + "\n";
        }
    }
    server.send(200, "text/plain", log);
}

void handleTof() {
    String log = "";
    for (int i = 0; i < LOG_SIZE; i++) {
        int idx = (tofLogIndex - 1 - i + LOG_SIZE) % LOG_SIZE;
        if (tofLog[idx].length() > 0) {
            log += tofLog[idx] + "\n";
        }
    }
    server.send(200, "text/plain", log);
}

// ============================================================================
// SECTION 7: COMMAND PROCESSING
// ============================================================================

void addToLog(String source, String cmd) {
    commandLog[logIndex] = source + ": " + cmd;
    logIndex = (logIndex + 1) % LOG_SIZE;
}

void addToTofLog(int distance) {
    tofLog[tofLogIndex] = String(distance) + " cm";
    tofLogIndex = (tofLogIndex + 1) % LOG_SIZE;
}

void processCommand(String cmd, Source src) {
    lastCommandTime = millis();
    if (src == SRC_CAM) lastCamCommandMs = millis();
    if (src == SRC_WEB) lastWebContactMs = millis();
    if (src == SRC_USB) lastUsbCommandMs = millis();
    commandSource = src;
    isSearching = false;
    Serial.println(cmd);

    if (cmd == "WIFISCAN") {        // list the networks this board can see
        WiFi.disconnect();          // a scan fails while a connection attempt is running
        delay(200);
        int n = WiFi.scanNetworks();
        Serial.printf("WIFISCAN %d networks, looking for \"%s\"\n", n, WIFI_SSID);
        for (int i = 0; i < n; i++) {
            Serial.printf("  %-24s ch %2d  %4d dBm  auth %d\n", WiFi.SSID(i).c_str(),
                          WiFi.channel(i), WiFi.RSSI(i), (int)WiFi.encryptionType(i));
        }
        WiFi.scanDelete();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        return;
    }
    if (cmd == "HEALTH") {          // same report as /health, for the serial monitor
        Serial.println(healthJson());
        return;
    }
    if (battLow && cmd != "STOP" && cmd != "RESUME" && cmd != "GOAL" &&
        cmd != "IP" && cmd != "STATUS" && cmd != "TOF") {
        stopMotors();
        currentStatus = "LOW_BATTERY";
        return;
    }

    if (cmd == "FORWARD") {
        forward();
        currentStatus = "FORWARD";
    }
    else if (cmd == "BACKWARD") {
        backward();
        currentStatus = "BACKWARD";
    }
    else if (cmd == "TURN_LEFT") {
        turnLeft();
        delay(PULSE_DURATION);
        stopMotors();
        currentStatus = "TURN_LEFT";
    }
    else if (cmd == "TURN_RIGHT") {
        turnRight();
        delay(PULSE_DURATION);
        stopMotors();
        currentStatus = "TURN_RIGHT";
    }
    else if (cmd == "STOP") {
        stopMotors();
        isPaused = true;
        currentStatus = "PAUSED";
    }
    else if (cmd == "RESUME") {
        isPaused = false;
        currentStatus = "RESUMED";
    }
    else if (cmd == "SLOW") {
        forward();
        delay(SLOW_PULSE_DURATION);
        stopMotors();
        currentStatus = "SLOW";
    }
    else if (cmd == "STEER_LEFT") {
        steerLeft();
        delay(STEER_PULSE_DURATION);
        stopMotors();
        currentStatus = "STEER_LEFT";
    }
    else if (cmd == "STEER_RIGHT") {
        steerRight();
        delay(STEER_PULSE_DURATION);
        stopMotors();
        currentStatus = "STEER_RIGHT";
    }
    else if (cmd == "GOAL") {
        stopMotors();
        currentStatus = "GOAL REACHED!";
        Serial.println("*** GOAL REACHED! ***");
    }
    else if (cmd == "SEARCH" || cmd == "SPIN" || cmd == "SEARCH_RIGHT") {
        if (tofAvailable) {
            int dist = readTofCm();
            if (dist > 0 && dist < OBSTACLE_DISTANCE_CM) {
                turnLeft();
                delay(PULSE_DURATION * 2);
                stopMotors();
                currentStatus = "AVOIDING_WALL";
                return;
            }
        }
        turnRight();
        delay(PULSE_DURATION);
        stopMotors();
        currentStatus = "SEARCH_RIGHT";
    }
    else if (cmd == "SEARCH_LEFT") {
        if (tofAvailable) {
            int dist = readTofCm();
            if (dist > 0 && dist < OBSTACLE_DISTANCE_CM) {
                turnRight();
                delay(PULSE_DURATION * 2);
                stopMotors();
                currentStatus = "AVOIDING_WALL";
                return;
            }
        }
        turnLeft();
        delay(PULSE_DURATION);
        stopMotors();
        currentStatus = "SEARCH_LEFT";
    }
    else if (cmd == "IP" || cmd == "STATUS") {
        Serial.print("IP: ");
        Serial.println(WiFi.localIP());
    }
    else if (cmd == "TOF") {
        if (tofAvailable) {
            int dist = readTofCm();
            Serial.print("ToF: ");
            Serial.print(dist);
            Serial.println(" cm");
        }
    }
    else if (cmd == "LEFT_ONLY") {
        setMotors(true, false, false, false);
    }
    else if (cmd == "RIGHT_ONLY") {
        setMotors(false, false, true, false);
    }
    else if (cmd == "TEST") {
        Serial.println("\n=== MOTOR TEST ===");

        Serial.printf("1. LEFT FORWARD (IN3, GPIO%d)...\n", LEFT_FWD);
        setMotors(true, false, false, false);
        delay(2000);
        stopMotors();
        delay(500);

        Serial.printf("2. LEFT BACKWARD (IN4, GPIO%d)...\n", LEFT_BWD);
        setMotors(false, true, false, false);
        delay(2000);
        stopMotors();
        delay(500);

        Serial.printf("3. RIGHT FORWARD (IN1, GPIO%d)...\n", RIGHT_FWD);
        setMotors(false, false, true, false);
        delay(2000);
        stopMotors();
        delay(500);

        Serial.printf("4. RIGHT BACKWARD (IN2, GPIO%d)...\n", RIGHT_BWD);
        setMotors(false, false, false, true);
        delay(2000);
        stopMotors();

        Serial.println("=== TEST COMPLETE ===\n");
        currentStatus = "TEST_DONE";
    }
    else {
        currentStatus = "UNKNOWN: " + cmd;
    }
}

// ============================================================================
// SECTION 8: MOTOR CONTROL
// ============================================================================

void forward() {
    if (tofAvailable) {
        int dist = readTofCm();
        if (isTrackingTarget && dist > 0 && dist < TARGET_DISTANCE_CM) {
            Serial.println("TARGET REACHED!");
            stopMotors();
            currentStatus = "TARGET_REACHED";
            return;
        }
        if (!isTrackingTarget && dist > 0 && dist < OBSTACLE_DISTANCE_CM) {
            Serial.println("WALL BLOCKED!");
            stopMotors();
            currentStatus = "WALL_BLOCKED";
            return;
        }
    }
    setMotors(true, false, true, false);
}

void backward() {
    setMotors(false, true, false, true);
}

void turnLeft() {
    setMotors(false, true, true, false);
}

void turnRight() {
    setMotors(true, false, false, true);
}

void steerLeft() {
    setMotors(false, false, true, false);
}

void steerRight() {
    setMotors(true, false, false, false);
}

void stopMotors() {
    setMotors(false, false, false, false);
}

// The one place that switches the L298N inputs, so the watchdog always knows
// whether the wheels are turning and who started them.
void setMotors(bool leftFwd, bool leftBwd, bool rightFwd, bool rightBwd) {
    bool any = leftFwd || leftBwd || rightFwd || rightBwd;
    if (any && battLow) {
        leftFwd = leftBwd = rightFwd = rightBwd = any = false;
    }
    digitalWrite(LEFT_FWD, leftFwd ? HIGH : LOW);
    digitalWrite(LEFT_BWD, leftBwd ? HIGH : LOW);
    digitalWrite(RIGHT_FWD, rightFwd ? HIGH : LOW);
    digitalWrite(RIGHT_BWD, rightBwd ? HIGH : LOW);
    if (any) {
        motionSource = commandSource;
    } else if (motorsRunning) {
        motorsStoppedAtMs = millis();
    }
    motorsRunning = any;
}

// ============================================================================
// SECTION 9: SENSOR FUNCTIONS
// ============================================================================

bool isObstacleAhead() {
    int distCm = readTofCm();
    return (distCm > 0 && distCm < OBSTACLE_DISTANCE_CM);
}

// Distance ahead in cm, or -1 if the sensor is missing or did not answer.
// Five failed readings in a row mark the sensor as missing (blink code 3);
// the main loop then keeps looking for it.
int readTofCm() {
    if (!tofAvailable) return -1;
    int mm = tofSensor.readRangeSingleMillimeters();
    if (tofSensor.timeoutOccurred()) {
        tofTimeouts++;
        if (++tofFailStreak >= 5) {
            tofAvailable = false;
            lastTofRetryMs = millis();
            Serial.println("ToF sensor stopped answering");
        }
        return -1;
    }
    tofFailStreak = 0;
    lastTofCm = mm / 10;
    lastTofOkMs = millis();
    return lastTofCm;
}
