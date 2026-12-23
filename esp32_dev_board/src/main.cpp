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
#include "mbedtls/base64.h"
#include "soc/gpio_struct.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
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
// The name of the camera that rides on this rover (its CAM_NAME). The rover page
// uses it to start a run and to show the camera view. With several rovers on one
// WiFi, give each pair its own two names in wifi_secret.h, e.g. "rover-3" and "rover-cam-3".
#ifndef CAM_NAME
#define CAM_NAME "rover-cam"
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

// ----- The numbers students may change -----
// The distance sensor switch, the two distances and the two turn steps are in
// settings.h, a short file written for students. Everything else stays here.
#include "settings.h"









// ----- Timing Constants (ms) -----
#define COMMAND_TIMEOUT      2000    // wheels stop this long after their controller goes quiet
#define HAND_STEP_MS         80      // one press of Forward or Back on the page. Kept short: 350 ms at full
                                     // power on both sides dipped the supply and restarted this board (2026-12-22)
#define WEB_COMMAND_TIMEOUT  3000    // a little longer over WiFi, where a lost packet costs a full second
#define USB_COMMAND_TIMEOUT  10000   // same, for commands typed into the serial monitor
#define CAM_ALIVE_TIMEOUT    5000    // no valid line from the camera for this long = camera silent
#define TOF_RETRY_INTERVAL   5000
#define TOF_LOG_INTERVAL     2000
// Step lengths in ms and motor power (0-255). These are variables, not #defines,
// so that they can be tuned over WiFi with /set?name=value (see handleSet). A
// restart puts every one back to the value written here.
int PULSE_DURATION        = 100;  // one turn step while lining up on the target
int SEARCH_PULSE_DURATION = 200;  // one turn step while searching
int STEER_PULSE_DURATION  = 75;   // one-side steer step
int SLOW_PULSE_DURATION   = 20;   // one slow step forward: time at full power, on top of the 200 ms ramp up and down
                                  // (was 125 with a 40 ms ramp; 20 is an estimate of the same distance, not yet measured)
int RAMP_MS    = 200;   // wheels speed up and slow down over this long, instead of a hard on/off.
                        // Measured 2026-12-21: a hard start pulls the boards' supply down far enough to
                        // restart them; at 200 ms the dip is gone on straight moves and curves.
int ARC_RAMP_MS = 40;   // the same, for moves that drive one side only (curves, steering). Measured
                        // 2026-12-21: one side alone causes no supply dip even with a hard start, so
                        // these keep the short ramp and the step sizes tuned on 2026-12-18.
bool lastStartStaggered = false, lastLeadLeft = true;   // how the wheels were last started, so they can be stopped the same way
bool startLeftFirst = true;   // Straight moves start one side, then the other, taking turns at going first.
                        // Measured 2026-12-21 on a part-used battery: both sides together with a 200 ms
                        // ramp still dipped the supply to 2.80-2.96 V and restarted this board; one side
                        // after the other, 200 ms each, kept it at 3.02-3.11 V. Taking turns cancels the
                        // small twist each start gives the rover.
int DUTY_START = 120;   // power the ramp starts from (below this the wheels do not turn)
int DUTY_TURN  = 255;   // power while turning on the spot
int DUTY_DRIVE = 255;   // power for FWD / BWD
int DUTY_SLOW  = 255;   // power for a slow step forward
int ARC_MS     = TURN_STEP_MS;   // one lining-up step when following the camera: a short forward curve
int ARC_OUTER  = 255;   // power of the outer side during that curve
int ARC_INNER  = 0;     // power of the inner side (lower = tighter curve)
int SEARCH_MODE   = 1;   // 1 = search by a forward curve then a backward curve (turns without the wheels scrubbing), 0 = turn on the spot
int SEARCH_ARC_MS = SEARCH_STEP_MS;
int OBSTACLE_CM = OBSTACLE_DISTANCE_CM;   // these two start from settings.h and can be changed on the page (Settings)
int TARGET_CM   = TARGET_DISTANCE_CM; // length of each of those two curves
int LEFT_SCALE  = 100;  // percent of power the left side gets: lower it if the rover pulls to the right
int RIGHT_SCALE = 100;  // same for the right side
// The two sides are not equally strong, and a motor at reduced power may not start
// at all. So turns always use full power, and left is balanced against right by
// giving each direction its own step length (0 = use the common length above).
int ARC_MS_L = 0, ARC_MS_R = 0;                 // lining-up step, left / right
int SEARCH_ARC_MS_L = 0, SEARCH_ARC_MS_R = 0;   // search step, left / right
int nextDuty   = -1;    // power the next setMotors() call will use (-1 = full)
#define PWM_FREQ_HZ 5000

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
String camDet = "";                // last "what I see" report from the camera (DET|...)
unsigned long camDetMs = 0;
unsigned long camDetCount = 0;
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
RTC_NOINIT_ATTR uint32_t pwrCrashMagic;     // set while recording: still set after a restart = it crashed mid-test
RTC_NOINIT_ATTR uint16_t pwrCrashMinMv;
// Set while a run is in progress. Still set after a restart = this board restarted in
// the middle of a run (a power dip), so the page can say so instead of "Ready".
RTC_NOINIT_ATTR uint32_t runMagic;
RTC_NOINIT_ATTR uint32_t runSecondsSoFar;
#define RUN_MAGIC 0x52554E21
bool stopCameraAfterRestart = false;
// Every picture the camera reported during the current or last run, for /detlog.
// The camera's WiFi is off during a run, so this board keeps the record.
#define DETLOG_SIZE 400
struct DetEntry { uint32_t ms; char line[52]; };
DetEntry detLog[DETLOG_SIZE]; int detLogCount = 0;
// SIGNALS TO THE CAMERA, on the same wire the camera talks on. This board holds
// the wire LOW for a set time (no camera line can do that) and the camera times it:
//   200 ms = START a run, 400 ms = STOP it, 600 ms = camera WiFi ON, 800 ms = WiFi OFF.
// Both boards only pull the wire low or let go (open drain + pull-up), so they
// cannot push against each other. Each signal is repeated until the camera's
// answer arrives on the wire, at most CAM_SIGNAL_TRIES times.
enum { CAMSIG_NONE = 0, CAMSIG_START, CAMSIG_STOP, CAMSIG_WIFI_ON, CAMSIG_WIFI_OFF, CAMSIG_PICTURE };
const uint16_t CAM_SIGNAL_MS[6] = { 0, 200, 400, 600, 800, 1000 };   // 1000 ms = send the arrival picture again
#define CAM_SIGNAL_TRIES 4
#define CAM_SIGNAL_RETRY_MS 3500
uint8_t camSigAfter = CAMSIG_NONE;   // a second signal to send once the current one is answered
uint8_t camSigWant = CAMSIG_NONE, camSigLast = CAMSIG_NONE, camSigTries = 0;
bool camSigFailed = false, camSigStopAnswered = false;
volatile bool camSigHolding = false;
int camSigLevelWhileHeld = -1;
unsigned long camSigNextMs = 0; uint32_t camSigSent = 0;
esp_timer_handle_t camSigTimer = NULL;
bool camNetWanted = false; String camNetIp = "-";
// THE ARRIVAL PICTURE. When a run ends at the target the camera sends one small
// picture down the wire as text lines (PIC|id|bytes|lines, then P|n|base64 of 60
// bytes, then PICEND|id). It is put together here and served at /pic, so the page
// can show what the camera sees without the camera's WiFi. A damaged or missing
// line means the whole picture is asked for again (CAMSIG_PICTURE), twice at most.
#define PIC_MAX 5400
#define PIC_LINE_BYTES 60
#define PIC_MAX_LINES (PIC_MAX / PIC_LINE_BYTES)
uint8_t picBuf[PIC_MAX]; uint8_t picGotLine[PIC_MAX_LINES];
uint32_t picId = 0; int picLen = 0, picLines = 0, picGot = 0, picAsks = 0;
enum { PIC_NONE = 0, PIC_WAITING, PIC_RECEIVING, PIC_READY, PIC_FAILED };
uint8_t picState = PIC_NONE; unsigned long picLastMs = 0; bool picHeaderSeen = false;
bool runActive = false; unsigned long runStartedMs = 0; unsigned long runLastSeconds = 0; String runResult = "none";   // a run started from the camera page
bool pwrCrashAtBoot = false; int pwrCrashAtBootMinMv = 0;   // the last /pwrlog recording ended in a restart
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
void setupCamSignals();
void requestCamSignal(uint8_t what);
void serviceCamSignal();
void handleRoot();
void loadStudentSettings();
void handleTune();
void handleCommand();
void handleStatus();
void handleLog();
void handleTof();
void handleHealth();
void handleSet();
void handleDrive();
void handlePwrLog();
void handleDetLog();
void handlePic();
void handleI2cScan();
void drivePwm(int left, int right, int ms);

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
    setupCamSignals();

    // Motor pins
    // Each motor pin gets its own PWM channel, so wheel power can be ramped.
    const int motorPins[4] = { LEFT_FWD, LEFT_BWD, RIGHT_FWD, RIGHT_BWD };
    for (int i = 0; i < 4; i++) {
        ledcSetup(i, PWM_FREQ_HZ, 8);
        ledcAttachPin(motorPins[i], i);
        ledcWrite(i, 0);
    }
    stopMotors();

    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, LOW);

    // Why did we (re)start, and how many times so far? A BROWNOUT here means the
    // 5 V supply dipped: battery low, or the motors pulled it down.
    resetReason = esp_reset_reason();
    if (resetReason != ESP_RST_POWERON && pwrCrashMagic == 0xB105F00D) { pwrCrashAtBoot = true; pwrCrashAtBootMinMv = pwrCrashMinMv; }
    pwrCrashMagic = 0;
    if (resetReason != ESP_RST_POWERON && runMagic == RUN_MAGIC) {
        runResult = "power dip"; runLastSeconds = runSecondsSoFar;
        stopCameraAfterRestart = true;         // the camera is still in its run: end it
    }
    runMagic = 0;
    prefs.begin("rover", false);
    bootCount = prefs.getUInt("boots", 0) + 1;
    prefs.putUInt("boots", bootCount);
    loadStudentSettings();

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
    server.on("/set", handleSet);
    server.on("/tune", handleTune);
    server.on("/drive", handleDrive);
    server.on("/pwrlog", handlePwrLog);
    server.on("/detlog", handleDetLog);
    server.on("/pic", handlePic);
    server.on("/i2cscan", handleI2cScan);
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
    serviceCamSignal();

    // Lines from ESP32-CAM. Read a character at a time so a half-received line
    // never holds up the loop (and with it the watchdog and the web page).
    while (Serial2.available()) {
        char c = Serial2.read();
        if (c == '\n') {
            if (camLineOverflow) camBad++;
            else handleCamLine(camLine);
            camLine = "";
            camLineOverflow = false;
        } else if (c != '\r' && c != 0) {   // a 0 is what this board's own signal on the wire reads as
            if (camLine.length() < 110) camLine += c;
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

    // The arrival picture, in pieces. Only lines with a good checksum are used.
    if (line.startsWith("PIC|") || line.startsWith("P|") || line.startsWith("PICEND|")) {
        if (!checked) { camBad++; return; }
        camGood++; lastCamLineMs = millis(); camEverHeard = true; picLastMs = millis();
        if (line.startsWith("PIC|")) {
            int a = line.indexOf('|', 4), b = a > 0 ? line.indexOf('|', a + 1) : -1;
            picHeaderSeen = true;
            if (a < 0 || b < 0) return;
            picId = line.substring(4, a).toInt(); picLen = line.substring(a + 1, b).toInt(); picLines = line.substring(b + 1).toInt();
            picGot = 0; memset(picGotLine, 0, sizeof(picGotLine));
            if (picLen <= 0 || picLen > PIC_MAX || picLines <= 0 || picLines > PIC_MAX_LINES) { picState = PIC_FAILED; picLines = 0; }
            else picState = PIC_RECEIVING;
        } else if (line.startsWith("P|")) {
            int a = line.indexOf('|', 2);
            if (picState != PIC_RECEIVING || a < 0) return;
            const int idx = line.substring(2, a).toInt();
            if (idx < 0 || idx >= picLines || picGotLine[idx]) return;
            size_t n = 0;
            if (mbedtls_base64_decode(picBuf + idx * PIC_LINE_BYTES, PIC_LINE_BYTES, &n, (const unsigned char*)line.c_str() + a + 1, line.length() - a - 1) != 0) return;
            picGotLine[idx] = 1; picGot++;
        } else if (picState == PIC_RECEIVING) {
            // All there, and it starts and ends like a JPEG picture?
            if (picGot == picLines && picLen >= 4 && picBuf[0] == 0xFF && picBuf[1] == 0xD8 && picBuf[picLen - 2] == 0xFF && picBuf[picLen - 1] == 0xD9) picState = PIC_READY;
            else if (picAsks >= 2) picState = PIC_FAILED;
            else { picAsks++; picHeaderSeen = false; requestCamSignal(CAMSIG_PICTURE); }
        }
        return;
    }

    // The camera's WiFi state: NET|wanted(0/1)|address or "-". IDLE answers a STOP
    // signal when no run was in progress. Both only obeyed with a good checksum.
    if (line.startsWith("NET|") || line == "IDLE") {
        if (!checked) { camBad++; return; }
        camGood++; lastCamLineMs = millis(); camEverHeard = true;
        if (line == "IDLE") { camSigStopAnswered = true; return; }
        int a = line.indexOf('|', 4);
        if (a > 0) { camNetWanted = line.substring(4, a) == "1"; camNetIp = line.substring(a + 1); }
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

    // What the camera saw in its last picture: DET|frame|seen|offset_x|offset_y|conf|w|h|command.
    // Kept for /health so a laptop can follow a run through this board's WiFi. Moves nothing.
    if (line.startsWith("DET|")) {
        camDet = line.substring(4);
        camDetMs = millis();
        if (runActive && detLogCount < DETLOG_SIZE) {
            detLog[detLogCount].ms = millis() - runStartedMs;
            strncpy(detLog[detLogCount].line, camDet.c_str(), sizeof(detLog[0].line) - 1);
            detLog[detLogCount].line[sizeof(detLog[0].line) - 1] = 0;
            detLogCount++;
        }
        camDetCount++;
        camGood++;
        lastCamLineMs = millis();
        camEverHeard = true;
        return;
    }

    // A run started from the camera's page. The camera switches its own WiFi off
    // for the run, so these two lines are how this board learns that a run has
    // begun and ended. Only obeyed when the checksum is right.
    if (line == "RUN_START" || line == "RUN_END" || line.startsWith("RUN_END|")) {
        if (!checked) { camBad++; return; }
        camGood++; lastCamLineMs = millis(); camEverHeard = true;
        if (line == "RUN_START") {
            isPaused = false; runActive = true; runStartedMs = millis(); runResult = "running"; detLogCount = 0;
            picState = PIC_NONE;
            runMagic = RUN_MAGIC; runSecondsSoFar = 0;
            currentStatus = "RUN";
            addToLog("CAM", "run started");
        } else {
            camSigStopAnswered = true;
            runMagic = 0;
            stopMotors();
            isPaused = true;
            if (runActive) {       // not already stopped by hand: that result and time stay
                runActive = false;
                runResult = line.length() > 8 ? line.substring(8) : "ended";
                runLastSeconds = (millis() - runStartedMs) / 1000;
                if (runResult == "target reached") { picState = PIC_WAITING; picLastMs = millis(); picAsks = 0; picGot = 0; picLines = 0; }
            }
            currentStatus = "RUN_ENDED";
            addToLog("CAM", "run ended: " + runResult);
        }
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
    static bool wasDown = false;
    if (WiFi.status() == WL_CONNECTED) {
        wifiDownSinceMs = 0;
        if (!netServicesStarted) startNetworkServices();
        else if (wasDown) {
            // Back after a drop: announce the name again, or http://<name>.local/
            // stops working until the next power cycle (seen 2026-12-22).
            MDNS.end();
            MDNS.begin(ROVER_NAME);
            MDNS.addService("http", "tcp", 80);
#ifdef OTA_PASSWORD
            MDNS.enableArduino(3232, true);
#endif
        }
        wasDown = false;
#ifdef OTA_PASSWORD
        ArduinoOTA.handle();
#endif
        return;
    }
    wasDown = true;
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

static void camSigRelease(void *) {
    gpio_set_level((gpio_num_t)RXD2, 1);      // let go of the wire
    camSigHolding = false;
}

void setupCamSignals() {
    // The camera-wire pin stays the serial input it was, and also becomes an
    // open-drain output that rests "let go". The level is set before the direction
    // so the wire is never pulled low by accident at start-up.
    // IO16 is the serial port's "home" pin, so the port takes a direct route to it
    // that ignores this board's output on the pin (measured: the pin was set to pull
    // low and the wire stayed high). Put the pin on the ordinary route and connect
    // the serial input to it again through that route.
    PIN_FUNC_SELECT(GPIO_PIN_MUX_REG[RXD2], PIN_FUNC_GPIO);
    gpio_matrix_in(RXD2, U2RXD_IN_IDX, false);
    gpio_set_level((gpio_num_t)RXD2, 1);
    gpio_set_direction((gpio_num_t)RXD2, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_pullup_en((gpio_num_t)RXD2);
    const esp_timer_create_args_t args = { .callback = &camSigRelease, .arg = NULL, .dispatch_method = ESP_TIMER_TASK, .name = "camsig" };
    esp_timer_create(&args, &camSigTimer);
}

void requestCamSignal(uint8_t what) {
    camSigAfter = CAMSIG_NONE;
    camSigWant = what; camSigLast = what; camSigTries = 0; camSigFailed = false;
    camSigStopAnswered = false; camSigNextMs = millis();
}

// Has the camera done what the last signal asked? Its answer comes back on the wire.
static bool camSignalAnswered() {
    switch (camSigWant) {
        case CAMSIG_START:    return runActive;
        case CAMSIG_STOP:     return camSigStopAnswered;
        case CAMSIG_WIFI_ON:  return camNetWanted;
        case CAMSIG_WIFI_OFF: return !camNetWanted;
        case CAMSIG_PICTURE:  return picHeaderSeen;
    }
    return true;
}

void serviceCamSignal() {
    if (runActive) runSecondsSoFar = (millis() - runStartedMs) / 1000;
    if (stopCameraAfterRestart && cameraAlive() && camSigWant == CAMSIG_NONE) { stopCameraAfterRestart = false; requestCamSignal(CAMSIG_STOP); }
    // Picture expected but the lines have stopped coming: ask for it again.
    if ((picState == PIC_WAITING || picState == PIC_RECEIVING) && millis() - picLastMs > 5000 && camSigWant == CAMSIG_NONE) {
        if (picAsks >= 2) picState = PIC_FAILED;
        else { picAsks++; picLastMs = millis(); picHeaderSeen = false; requestCamSignal(CAMSIG_PICTURE); }
    }
    if (camSigWant == CAMSIG_NONE || camSigHolding) return;
    if (camSignalAnswered()) {
        camSigWant = CAMSIG_NONE;
        if (camSigAfter) { const uint8_t next = camSigAfter; camSigAfter = CAMSIG_NONE; requestCamSignal(next); }
        return;
    }
    if ((long)(millis() - camSigNextMs) < 0) return;
    if (camSigTries >= CAM_SIGNAL_TRIES) { camSigWant = CAMSIG_NONE; camSigAfter = CAMSIG_NONE; camSigFailed = true; return; }
    camSigTries++; camSigSent++;
    camSigNextMs = millis() + CAM_SIGNAL_MS[camSigWant] + CAM_SIGNAL_RETRY_MS;
    // The length is timed by a hardware timer, not by this loop, so a motor move
    // or a web request cannot stretch one signal into another.
    camSigHolding = true;
    gpio_set_level((gpio_num_t)RXD2, 0);
    delayMicroseconds(300);
    camSigLevelWhileHeld = gpio_get_level((gpio_num_t)RXD2);   // 0 = the wire really went low
    esp_timer_start_once(camSigTimer, (uint64_t)CAM_SIGNAL_MS[camSigWant] * 1000ULL);
}

bool cameraAlive() {
    return camEverHeard && millis() - lastCamLineMs < CAM_ALIVE_TIMEOUT;
}

void serviceStatusLed() {
    int blinks = 0;
    if (battLow) blinks = 1;
    else if (WiFi.status() != WL_CONNECTED) blinks = 2;
    else if (!cameraAlive()) blinks = 4;                 // before the sensor: the rover cannot run without the camera
    else if (USE_TOF_SENSOR && !tofAvailable) blinks = 3; // the distance sensor is optional: the rover still runs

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
    String j = "{\"device\":\"rover\",\"name\":\"" + String(ROVER_NAME) + "\",\"cam_name\":\"" CAM_NAME "\"";
    j += ",\"firmware\":\"" __DATE__ " " __TIME__ "\"";
    j += ",\"run\":{\"active\":" + String(runActive ? "true" : "false") + ",\"result\":\"" + runResult + "\",\"seconds\":" + String(runActive ? (millis() - runStartedMs) / 1000 : runLastSeconds) + "}";
    static const char* const PIC_STATE[] = { "none", "waiting", "receiving", "ready", "failed" };
    j += ",\"pic\":{\"state\":\"" + String(PIC_STATE[picState]) + "\",\"id\":" + String(picId) + ",\"bytes\":" + String(picLen) + ",\"lines\":" + String(picLines) + ",\"got\":" + String(picGot) + ",\"asks\":" + String(picAsks) + "}";
    j += ",\"cam_net\":{\"wanted\":" + String(camNetWanted ? "true" : "false") + ",\"ip\":\"" + camNetIp + "\"}";
    j += ",\"signal\":{\"pending\":" + String(camSigWant) + ",\"next\":" + String(camSigAfter) + ",\"last\":" + String(camSigLast) + ",\"tries\":" + String(camSigTries) + ",\"sent\":" + String(camSigSent) + ",\"level_while_held\":" + String(camSigLevelWhileHeld) + ",\"failed\":" + String(camSigFailed ? "true" : "false") + "}";
    if (pwrCrashAtBoot) j += ",\"pwrlog_crashed_min_mv\":" + String(pwrCrashAtBootMinMv);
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
    j += ",\"det\":{\"count\":" + String(camDetCount) + ",\"age_ms\":" + String(camDetCount ? (long)(millis() - camDetMs) : -1) + ",\"line\":\"" + camDet + "\"}";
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

// The page students use: ready check, START, STOP, and what the rover is doing in
// plain words. It lives on this board because this board keeps its WiFi during a
// run (the camera switches its own off), so the page stays alive the whole time.
static const char STUDENT_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Rover</title>
<style>
*{box-sizing:border-box}
body{font-family:Arial,sans-serif;margin:0 auto;padding:16px;background:#12141c;color:#f2f2f2;max-width:460px}
h1{font-size:20px;margin:4px 0 12px;color:#c9d1e3}
.card{background:#1d2130;border-radius:10px;padding:12px 14px;margin-bottom:12px}
.card h2{font-size:13px;margin:0 0 8px;color:#9aa3b8;font-weight:normal;text-transform:uppercase;letter-spacing:.5px}
#state{display:flex;align-items:center;margin-bottom:4px}
#lamp{flex:none;width:16px;height:16px;border-radius:50%;margin-right:10px;background:#f0b429}
#lamp.ok{background:#3ecf6e}#lamp.bad{background:#ff5a52}#lamp.run{background:#4aa3ff}
#big{font-size:21px;font-weight:bold;margin:0}
#sub{font-size:14px;color:#c3cada;line-height:1.4;min-height:20px}
.btns{display:flex;gap:10px;margin-top:12px}
button{font-size:15px;padding:10px 14px;border:0;border-radius:8px;color:#fff;background:#3a4662}
.btns button{flex:1;font-size:20px;font-weight:bold;padding:18px 0;border-radius:10px}
#start{background:#2e9e4f}#start:disabled{background:#3a4152;color:#8a91a3}
#stop{background:#d93a32}
#story{font-size:14px;line-height:1.5;max-height:230px;overflow-y:auto}
#story div{padding:3px 0;border-bottom:1px solid #2a2f40}
#story .t{color:#7f879b;display:inline-block;width:74px;font-variant-numeric:tabular-nums}
#story .good{color:#7be495}
#lamp.spin{background:none;border:3px solid #4a5370;border-top-color:#8ab4ff;animation:sp 0.9s linear infinite}
@keyframes sp{to{transform:rotate(360deg)}}
details{font-size:14px;color:#c3cada}
summary{cursor:pointer;color:#9aa3b8;font-size:13px;text-transform:uppercase;letter-spacing:.5px}
.chk{display:flex;align-items:flex-start;margin:8px 0;line-height:1.35}
.dot{flex:none;width:10px;height:10px;border-radius:50%;margin:5px 10px 0 0;background:#666}
.ok .dot{background:#3ecf6e}.bad .dot{background:#ff5a52}.wait .dot{background:#f0b429}
.chk small{display:block;color:#9aa3b8;font-size:13px}
#pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:300px;margin:auto}
#pad button{font-size:22px;padding:12px 0;background:#31507f}
#pad button:disabled{background:#2a3040;color:#6f778a}
#pad small{display:block;font-size:12px;font-weight:normal}
#padnote{font-size:13px;color:#9aa3b8;text-align:center;margin-top:8px}
.teach{border-top:1px solid #2a2f40;margin-top:12px;padding-top:10px;font-size:13px;color:#9aa3b8;line-height:1.4}
#foundbox{position:relative;width:100%;aspect-ratio:4/3;background:#0d0f16;border-radius:8px;overflow:hidden}
#found{width:100%;height:100%;object-fit:cover;display:none}
#foundwait{position:absolute;inset:0;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:12px;font-size:14px;color:#9aa3b8;text-align:center;padding:0 16px}
.spinner{width:34px;height:34px;border-radius:50%;border:4px solid #2f3650;border-top-color:#8ab4ff;animation:sp 0.9s linear infinite}
textarea{width:100%;height:90px;margin-top:8px;background:#0d0f16;color:#c3cada;border:1px solid #2a2f40;border-radius:6px;font-size:11px;display:none}
a{color:#8ab4ff;font-size:13px}
.set{margin:14px 0 4px}
.set b{display:block;color:#e6e9f2;font-size:15px;font-weight:normal}
.set small{display:block;color:#9aa3b8;font-size:13px;line-height:1.35;margin:2px 0 6px}
.set .row{display:flex;align-items:center;gap:10px}
.set input{flex:1;accent-color:#8ab4ff}
.set output{min-width:64px;text-align:right;color:#e6e9f2;font-size:15px}
#setnote{font-size:13px;color:#9aa3b8;margin:10px 0}
#setmsg{font-size:14px;margin-top:10px;min-height:20px}
#setmsg.good{color:#7be495}#setmsg.warn{color:#f0b429}#setmsg.bad{color:#ff8a84}
</style>
</head>
<body>
<h1 id="title">Rover</h1>

<div class="card">
<div id="state"><span id="lamp" class="spin"></span><p id="big">Connecting to the rover&hellip;</p></div>
<div id="sub"></div>
<div class="btns">
<button id="start" disabled onclick="startRun()">START</button>
<button id="stop" onclick="stopRun()">STOP</button>
</div>
</div>

<div class="card"><h2>Drive by hand</h2>
<div id="pad">
<span></span><button onclick="step('STEP_FWD')">&#9650;<small>Forward</small></button><span></span>
<button onclick="step('TURN_LEFT')">&#9664;<small>Left</small></button><span></span><button onclick="step('TURN_RIGHT')">&#9654;<small>Right</small></button>
<span></span><button onclick="step('STEP_BACK')">&#9660;<small>Back</small></button><span></span>
</div>
<div id="padnote">Each press moves the rover one short step.</div>
</div>

<div class="card"><h2>What the rover is doing</h2>
<div id="story"><div>Nothing yet. Press START when the rover is in place.</div></div>
</div>

<div class="card" id="foundcard" style="display:none"><h2>Rocket found: the last picture with the rocket in it</h2>
<div id="foundbox"><img id="found" alt="" style="image-rendering:auto"><div id="foundwait"><span class="spinner"></span><span id="foundnote"></span></div></div>
</div>

<div class="card">
<details id="det"><summary>Checks</summary>
<div id="c_rover" class="chk wait"><span class="dot"></span><span></span></div>
<div id="c_wire" class="chk wait"><span class="dot"></span><span></span></div>
<div id="c_pwr" class="chk wait"><span class="dot"></span><span></span></div>
<div id="c_cam" class="chk wait"><span class="dot"></span><span></span></div>
<button onclick="report()">Copy report for the teacher</button>
<textarea id="rep" readonly></textarea>
</details>
</div>

<div class="card">
<details id="setdet"><summary>Settings</summary>
<div id="setnote">Move a slider, press Apply, then run the rover again to see what changes. The rover remembers your settings when it is switched off. “ms” means milliseconds: thousandths of a second.</div>
<div class="set"><b>Search step</b><small>How far the rover turns in one step while it looks for the rocket. Bigger: it looks around faster, but can turn past a rocket that is far away.</small>
<div class="row"><input type="range" id="s_search" step="10" oninput="show('search')"><output id="o_search"></output></div></div>
<div class="set"><b>Turn step</b><small>How far the rover turns to face the rocket when it sees it to one side. Bigger: larger corrections. Too big and it swings from side to side.</small>
<div class="row"><input type="range" id="s_turn" step="10" oninput="show('turn')"><output id="o_turn"></output></div></div>
<div id="tofsets" style="display:none">
<div class="set"><b>Keep away from obstacles</b><small>While it searches, the rover turns away from anything nearer than this. Needs the distance sensor.</small>
<div class="row"><input type="range" id="s_obstacle" step="1" oninput="show('obstacle')"><output id="o_obstacle"></output></div></div>
<div class="set"><b>Stop in front of the rocket</b><small>When the camera sees the rocket and the sensor measures less than this, the rover stops. Needs the distance sensor.</small>
<div class="row"><input type="range" id="s_stop" step="1" oninput="show('stop')"><output id="o_stop"></output></div></div>
</div>
<div style="display:flex;gap:10px;margin-top:14px"><button id="applybtn" onclick="applySets()" style="background:#2e9e52;font-weight:bold">Apply</button><button onclick="resetSets()">Back to normal</button></div>
<div id="setmsg"></div>
</details>
</div>

<script>
var H=null, lostSince=0, wasRunning=false, first=true, pressed=0, lastStory='';
function $(i){return document.getElementById(i);}
function chk(id,cls,text,help){var e=$(id);e.className='chk '+cls;e.lastChild.innerHTML=text+(help?'<small>'+help+'</small>':'');}
function state(cls,big,sub){$('lamp').className=cls;$('big').textContent=big;$('sub').textContent=sub||'';}
function getJ(url,ms){var c=new AbortController();var t=setTimeout(function(){c.abort();},ms);
  return fetch(url,{signal:c.signal}).then(function(r){clearTimeout(t);return r.json();});}
function cmd(a){return fetch('/cmd?action='+a).then(function(r){return r.text();});}

// One line of the rover's record -> one sentence a person can read.
function say(p){
  var seen=p[1]==='1', pc=p[4]+'%', c=p[7], x=parseInt(p[2],10);
  var where=x<-40?'on the left':x>40?'on the right':'straight ahead';
  if(c==='GOAL')return ['Arrived at the rocket. Stopping.','good'];
  if(c.indexOf('SEARCH')===0)return ['No rocket in view. Turning to look around.',''];
  if(c==='CANDIDATE')return ['Something looks like the rocket ('+pc+' sure). Looking again to be certain.',''];
  if(c==='HOLD')return [seen?'Close to the rocket. Checking before stopping.':'No rocket in this picture. Taking another picture.',''];
  if(c==='TURN_LEFT')return ['Rocket seen '+where+' ('+pc+' sure). Turning left to face it.','good'];
  if(c==='TURN_RIGHT')return ['Rocket seen '+where+' ('+pc+' sure). Turning right to face it.','good'];
  if(c==='SLOW'||c==='FORWARD')return ['Rocket seen '+where+' ('+pc+' sure). Moving closer.','good'];
  if(c==='STOP')return ['Stopping.',''];
  return [seen?'Rocket seen ('+pc+' sure).':'Looking.',''];
}
function clock(ms){var d=new Date(ms);function z(n){return (n<10?'0':'')+n;}return z(d.getHours())+':'+z(d.getMinutes())+':'+z(d.getSeconds());}
var runStartClock=0;
function showStory(text){
  lastStory=text;
  var rows=text.split('\n').slice(1).filter(function(l){return l.indexOf(',')>0;});
  if(!rows.length)return;
  var out=[],last='',n=0;
  rows.forEach(function(l){
    var k=l.indexOf(','), ms=parseInt(l.slice(0,k),10), s=Math.round(ms/1000), p=l.slice(k+1).split('|');
    var when=runStartClock?clock(runStartClock+ms):s+' s';
    if(p.length<8)return;
    var m=say(p);
    if(m[0]===last){n++;out[out.length-1]=out[out.length-1].replace(/( \(x\d+\))?<\/div>$/,' (x'+n+')</div>');}
    else{last=m[0];n=1;out.push('<div class="'+m[1]+'"><span class="t">'+when+'</span>'+m[0]+'</div>');}
  });
  var e=$('story');e.innerHTML=out.join('');e.scrollTop=e.scrollHeight;
}
function loadStory(){fetch('/detlog').then(function(x){return x.text();}).then(showStory).catch(function(){});}
function tick(){
  getJ('/health',4000).then(function(h){
    H=h; lostSince=0;
    $('tofsets').style.display=(h.tof&&h.tof.ok)?'':'none';   // the two distance settings only show when a distance sensor is working
    if(first){first=false;$('title').textContent='Rover: '+h.name;if(!h.run.active)loadStory();
      // Opened by name (rover.local)? Carry on by number. Looking the name up can take
      // 5 s every time on some laptops, which made this page think the rover was gone.
      var ip=h.wifi.ip;
      if(ip&&ip!=='0.0.0.0'&&location.hostname!==ip&&/[a-z]/i.test(location.hostname)){location.replace('http://'+ip+'/');return;}
    }
    var L=h.cam_link, r=h.run, sg=h.signal, b=h.battery;
    var pwrBad=(b.sense_fitted&&b.low)||h.reset_reason==='BROWNOUT'||L.camera_reset_reason==='BROWNOUT';
    // the checks, for when something is wrong
    chk('c_rover',h.wifi.rssi<-80?'wait':'ok','Rover board: on',h.wifi.rssi<-80?'Its WiFi signal is weak. Move the hotspot or router closer.':'');
    if(L.alive)chk('c_wire','ok','Camera: talking to the rover');
    else chk('c_wire','bad','Camera: the rover hears nothing from it','The blue light on the rover blinks 4 times. Check that the camera has power and that its wire to the rover board is pushed in.');
    var meter='Measure the battery pack with the multimeter (DC volts, red probe on +, black on \u2212). It should read 7.4 V to 8.2 V. Lower than that: charge or change the batteries.';
    if(b.sense_fitted&&b.low)chk('c_pwr','bad','Power: battery is low','The blue light blinks once. '+meter);
    else if(pwrBad)chk('c_pwr','bad','Power: it dipped and a board restarted',meter+' If the reading is good, check that the rover is not running from a USB cable only.');
    else chk('c_pwr','ok','Power: steady');
    chk('c_cam',sg.failed?'bad':'ok','Signals to the camera: '+(sg.failed?'the last one was not answered':'working'),sg.failed?'Press the button again. If it keeps failing, switch the rover off and on.':'');
    if(!L.alive||pwrBad||sg.failed)$('det').open=true;

    // the one line that matters
    if(r.active){
      wasRunning=true;pressed=0;
      if(!runStartClock||Math.abs(Date.now()-r.seconds*1000-runStartClock)>3000)runStartClock=Date.now()-r.seconds*1000;
      state('run','Running: '+r.seconds+' s','The rover is working by itself. Press STOP at any time.');
      loadStory();
    }else{
      if(wasRunning){wasRunning=false;loadStory();}
      if(pressed&&Date.now()-pressed>12000)pressed=0;
      if(sg.pending===1||sg.next===1||pressed)state('spin','Starting\u2026','Waking the camera.');
      else if(!L.alive)state('bad','The camera is not answering','Open Checks below to see what to look at.');
      else if(sg.failed&&sg.last===1)state('bad','The camera did not start','Press START again. If it keeps failing, switch the rover off and on.');
      else if(r.result==='target reached')state('ok','Rocket found! Arrived in '+r.seconds+' s','Ready for another run.');
      else if(r.result==='time limit')state('ok','Did not reach the rocket in '+r.seconds+' s','Read the list below to see what the rover saw. Ready for another run.');
      else if(r.result==='stopped by hand')state('ok','Stopped by you after '+r.seconds+' s','Ready for another run.');
      else if(r.result==='power dip')state('bad','The run stopped: the power dipped after '+r.seconds+' s','The rover board restarted because its supply dropped. '+meter);
      else if(pwrBad)state('','Ready, but the power has dipped','A board restarted by itself. '+meter);
      else state('ok','Ready','Point the rover roughly at the rocket, then press START.');
    }
    showFound(h);
    $('start').disabled=!L.alive||r.active||sg.pending===1||!!pressed;
    var busy=r.active||sg.pending===1||!!pressed;
    document.querySelectorAll('#pad button').forEach(function(x){x.disabled=busy;});
    $('padnote').textContent=busy?'Not during a run. Press STOP first.':'Each press moves the rover one short step.';

  }).catch(function(){
    // A short gap is normal on WiFi: say "reconnecting" first, and only call it lost after 10 s.
    if(!lostSince)lostSince=Date.now();
    var s=Math.round((Date.now()-lostSince)/1000);
    if(s<10){if(s>=2)state('spin',H?'Reconnecting\u2026 '+s+' s':'Connecting to the rover\u2026','');}
    else state('bad','This page has lost the rover','Is the rover switched on? Is this phone or laptop on the same WiFi as the rover? The page reconnects by itself.');
    $('start').disabled=true;
  });
}
function startRun(){
  $('start').disabled=true;pressed=Date.now();state('spin','Starting\u2026','Waking the camera.');
  $('story').innerHTML='<div>Starting\u2026</div>';runStartClock=0;
  cmd('START_RUN').catch(function(){pressed=0;});
}
// After the rover arrives, the camera sends one small picture down its wire to the
// rover board, which serves it at /pic. The camera's WiFi stays off.
var foundFor='', foundDone=false;
function showFound(h){
  var r=h.run, P=h.pic, key=r.result+r.seconds;
  if(r.active||r.result!=='target reached'){$('foundcard').style.display='none';foundFor='';foundDone=false;return;}
  if(foundFor!==key){foundFor=key;foundDone=false;$('found').style.display='none';$('foundwait').style.display='flex';$('foundwait').firstChild.style.display='block';}
  $('foundcard').style.display='block';
  if(foundDone)return;
  if(P.state==='ready'){
    foundDone=true;
    var im=$('found');
    im.onload=function(){im.style.display='block';$('foundwait').style.display='none';};
    im.onerror=function(){foundDone=false;};
    im.src='/pic?'+P.id+'-'+Date.now();
  }else if(P.state==='failed'||P.state==='none'){
    $('foundwait').firstChild.style.display='none';
    $('foundnote').textContent='The camera could not send its picture this time.';
  }else if(P.state==='receiving'&&P.lines>0){
    $('foundnote').textContent='Receiving the picture from the camera\u2026 '+Math.round(100*P.got/P.lines)+'%'+(P.asks?' (try '+(P.asks+1)+')':'');
  }else $('foundnote').textContent='Waiting for the camera\u2019s picture\u2026';
}
function step(a){cmd(a).catch(function(){});}
function stopRun(){cmd('STOP').then(tick).catch(function(){});pressed=0;}
function report(){
  var t=$('rep');t.style.display='block';
  t.value='ROVER REPORT\n'+JSON.stringify(H)+'\n\nLAST RUN\n'+lastStory;
  t.select();try{document.execCommand('copy');}catch(e){}
}
var UNIT={search:' ms',turn:' ms',obstacle:' cm',stop:' cm'}, SETS=null;
function msg(cls,t){var e=$('setmsg');e.className=cls;e.textContent=t;}
function label(k){var v=$('s_'+k).value;$('o_'+k).textContent=v+UNIT[k]+(SETS&&+v===SETS[k].normal?' (normal)':'');}
function show(k){label(k);var ch=false;for(var q in SETS)if(+$('s_'+q).value!==SETS[q].v)ch=true;
  if(ch)msg('warn','Not applied yet. Press Apply to send your settings to the rover.');else msg('','');}
function fillSets(d){SETS=d;for(var k in d){var e=$('s_'+k);e.min=d[k].lo;e.max=d[k].hi;e.value=d[k].v;label(k);}}
function loadSets(){fetch('/tune').then(function(r){return r.json();}).then(function(d){fillSets(d);msg('','');}).catch(function(){});}
function sendSets(q,done){fetch('/tune?'+q).then(function(r){
    if(r.status===409){msg('bad','The rover is running. Press STOP first, then try again.');return;}
    return r.json().then(function(d){fillSets(d);msg('good',done+' at '+clock(Date.now())+'. The rover uses these settings from the next START.');});
  }).catch(function(){msg('bad','Not applied: this page has lost the rover. Try again in a moment.');});}
function applySets(){var q=[];for(var k in SETS)q.push(k+'='+$('s_'+k).value);sendSets(q.join('&'),'Applied');}
function resetSets(){sendSets('reset=1','Back to normal');}
$('setdet').addEventListener('toggle',function(){if(this.open)loadSets();});
setInterval(tick,1000);tick();
</script>
</body>
</html>
)rawliteral";

// ----- SETTINGS ON THE STUDENT PAGE -----
// The four numbers students may change, with the same ranges as settings.h. The
// page's Settings section reads and writes them through /tune. They are kept in
// the board's memory, so they survive switching off; "Back to normal" forgets
// them and returns to the values written in settings.h.
struct StudentSetting { const char* key; int* value; int normal; int lo; int hi; };
static StudentSetting STUDENT_SETTINGS[] = {
    { "search",   &SEARCH_ARC_MS, SEARCH_STEP_MS,       120, 240 },
    { "turn",     &ARC_MS,        TURN_STEP_MS,         100, 200 },
    { "obstacle", &OBSTACLE_CM,   OBSTACLE_DISTANCE_CM,  10,  40 },
    { "stop",     &TARGET_CM,     TARGET_DISTANCE_CM,     5,  20 },
};
void loadStudentSettings() {
    for (StudentSetting &t : STUDENT_SETTINGS)
        *t.value = constrain(prefs.getInt(t.key, t.normal), t.lo, t.hi);
    if (TARGET_CM >= OBSTACLE_CM) { OBSTACLE_CM = OBSTACLE_DISTANCE_CM; TARGET_CM = TARGET_DISTANCE_CM; }
}
// /tune lists the settings; /tune?search=200 changes one and saves it;
// /tune?reset=1 puts every one back to normal. Refused while the rover is running.
void handleTune() {
    lastWebContactMs = millis();
    const bool change = server.hasArg("reset") || server.hasArg("search") || server.hasArg("turn") || server.hasArg("obstacle") || server.hasArg("stop");
    if (change && runActive) { server.send(409, "text/plain", "The rover is running. Press STOP first."); return; }
    if (server.hasArg("reset")) {
        for (StudentSetting &t : STUDENT_SETTINGS) { *t.value = t.normal; prefs.remove(t.key); }
    } else {
        for (StudentSetting &t : STUDENT_SETTINGS) {
            if (!server.hasArg(t.key)) continue;
            int v = constrain(server.arg(t.key).toInt(), t.lo, t.hi);
            // the stop distance must stay below the obstacle distance
            if (!strcmp(t.key, "stop") && v >= OBSTACLE_CM) v = OBSTACLE_CM - 1;
            if (!strcmp(t.key, "obstacle") && v <= TARGET_CM) v = TARGET_CM + 1;
            *t.value = v; prefs.putInt(t.key, v);
        }
    }
    String j = "{";
    for (StudentSetting &t : STUDENT_SETTINGS) {
        if (j.length() > 1) j += ",";
        j += "\"" + String(t.key) + "\":{\"v\":" + String(*t.value) + ",\"normal\":" + String(t.normal) + ",\"lo\":" + String(t.lo) + ",\"hi\":" + String(t.hi) + "}";
    }
    server.send(200, "application/json", j + "}");
}

void handleRoot() {
    lastWebContactMs = millis();
    server.send_P(200, "text/html", STUDENT_PAGE);
}


void handleCommand() {
    String action = server.arg("action");
    lastWebContactMs = millis();
    // Buttons on the student page that are passed on to the camera over the wire.
    if (action == "START_RUN") {
        if (!cameraAlive()) { server.send(200, "text/plain", "CAMERA NOT ANSWERING"); return; }
        if (!runActive) {
            // If the camera's WiFi is still on from the arrival picture, it goes off first.
            if (camNetWanted) { requestCamSignal(CAMSIG_WIFI_OFF); camSigAfter = CAMSIG_START; }
            else requestCamSignal(CAMSIG_START);
        }
        server.send(200, "text/plain", "STARTING"); return;
    }
    if (action == "CAM_PICTURE") {      // for testing: ask the camera for a picture now
        picState = PIC_WAITING; picLastMs = millis(); picAsks = 1; picGot = 0; picLines = 0; picHeaderSeen = false;
        requestCamSignal(CAMSIG_PICTURE);
        server.send(200, "text/plain", action); return;
    }
    if (action == "CAM_WIFI_ON" || action == "CAM_WIFI_OFF") {
        requestCamSignal(action == "CAM_WIFI_ON" ? CAMSIG_WIFI_ON : CAMSIG_WIFI_OFF);
        server.send(200, "text/plain", action); return;
    }
    if (action == "STOP") {
        if (cameraAlive()) { requestCamSignal(CAMSIG_STOP); camSigAfter = camNetWanted ? CAMSIG_WIFI_OFF : CAMSIG_NONE; }
    }
    // Drive-by-hand buttons: one short step per press, so nothing keeps moving if
    // the page or the WiFi goes away. Not during a run.
    if (action == "STEP_FWD" || action == "STEP_BACK" || action == "TURN_LEFT" || action == "TURN_RIGHT") {
        if (runActive || camSigWant == CAMSIG_START) { server.send(200, "text/plain", "RUN IN PROGRESS"); return; }
        if (action == "STEP_FWD" || action == "STEP_BACK") {
            lastWebContactMs = millis();
            const int d = action == "STEP_FWD" ? DUTY_DRIVE : -DUTY_DRIVE;
            drivePwm(d, d, HAND_STEP_MS);
            currentStatus = action;
            server.send(200, "text/plain", currentStatus); return;
        }
    }   // wheels stop below at once; this ends the camera's run too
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

struct Tunable { const char* name; int* value; int lo; int hi; };
static Tunable TUNABLES[] = {
    { "turn_ms",   &PULSE_DURATION,        20, 600 }, { "search_ms", &SEARCH_PULSE_DURATION, 20, 600 },
    { "steer_ms",  &STEER_PULSE_DURATION,  20, 600 }, { "slow_ms",   &SLOW_PULSE_DURATION,   20, 600 },
    { "ramp_ms",   &RAMP_MS,                0, 200 }, { "arc_ramp_ms", &ARC_RAMP_MS,       0, 200 }, { "duty_start",&DUTY_START,            0, 255 },
    { "duty_turn", &DUTY_TURN,             60, 255 }, { "duty_drive",&DUTY_DRIVE,           60, 255 },
    { "duty_slow", &DUTY_SLOW,             60, 255 },
    { "arc_ms",    &ARC_MS,                20, 600 }, { "arc_outer", &ARC_OUTER,             60, 255 },
    { "arc_inner", &ARC_INNER,              0, 255 },
    { "left_scale", &LEFT_SCALE,           40, 100 }, { "right_scale", &RIGHT_SCALE,       40, 100 },
    { "arc_ms_l", &ARC_MS_L,                0, 600 }, { "arc_ms_r", &ARC_MS_R,              0, 600 },
    { "search_arc_ms_l", &SEARCH_ARC_MS_L,  0, 600 }, { "search_arc_ms_r", &SEARCH_ARC_MS_R, 0, 600 },
    { "search_mode", &SEARCH_MODE,          0, 1 },   { "search_arc_ms", &SEARCH_ARC_MS,    20, 600 },
};
// /set?turn_ms=120&duty_turn=220 changes settings until the next restart;
// /set alone lists them. Values outside the allowed range are clamped.
void handleSet() {
    lastWebContactMs = millis();
    String j = "{";
    for (Tunable &t : TUNABLES) {
        if (server.hasArg(t.name)) *t.value = constrain(server.arg(t.name).toInt(), t.lo, t.hi);
        if (j.length() > 1) j += ",";
        j += "\"" + String(t.name) + "\":" + String(*t.value);
    }
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "application/json", j + "}");
}
// One timed move with separate power for each side: left and right are -255..255
// (negative = backward), ms is how long to hold it (at most 1500). The wheels ramp
// up, hold, ramp down and stop by themselves, so a lost connection cannot leave
// them running. Used for tuning: /drive?l=255&r=120&ms=200
void drivePwm(int left, int right, int ms) {
    if (battLow) return;
    left = constrain(left, -255, 255) * LEFT_SCALE / 100; right = constrain(right, -255, 255) * RIGHT_SCALE / 100;
    ms = constrain(ms, 0, 1500);
    const int ch[4] = { 0, 1, 2, 3 };                       // LF, LB, RF, RB
    const int target[4] = { left > 0 ? left : 0, left < 0 ? -left : 0, right > 0 ? right : 0, right < 0 ? -right : 0 };
    const int stepMs = 5;
    const int rampMs = (left != 0 && right != 0) ? RAMP_MS : ARC_RAMP_MS;   // both sides pull twice the current
    int steps = max(1, rampMs / stepMs);
    stopMotors();
    motorsRunning = true; motionSource = SRC_WEB; lastWebContactMs = millis();
    // Both sides wanted: bring one side up, then the other (see startLeftFirst).
    const bool both = (left != 0 && right != 0), leftFirst = startLeftFirst;
    if (both) startLeftFirst = !startLeftFirst;
    for (int pass = 0; pass < (both ? 2 : 1); pass++) {
        const bool doLeft = both ? ((pass == 0) == leftFirst) : true, doRight = both ? !doLeft : true;
        for (int k = 1; k <= steps; k++) {
            for (int i = 0; i < 4; i++) if (target[i] > 0 && (i < 2 ? doLeft : doRight)) {
                int from = min(DUTY_START, target[i]);
                ledcWrite(ch[i], from + (long)(target[i] - from) * k / steps);
            }
            if (rampMs > 0) delay(stepMs);
        }
    }
    delay(ms);
    for (int pass = 0; pass < (both ? 2 : 1); pass++) {      // stop in the same order as the start (undoes the twist)
        const bool doLeft = both ? ((pass == 0) == leftFirst) : true, doRight = both ? !doLeft : true;
        for (int k = steps - 1; k >= 0; k--) {
            for (int i = 0; i < 4; i++) if (target[i] > 0 && (i < 2 ? doLeft : doRight)) ledcWrite(ch[i], (long)target[i] * k / steps);
            if (rampMs > 0) delay(stepMs);
        }
    }
    for (int i = 0; i < 4; i++) ledcWrite(ch[i], 0);
    motorsRunning = false; motorsStoppedAtMs = millis();
}
void handleDrive() {
    lastWebContactMs = millis();
    drivePwm(server.arg("l").toInt(), server.arg("r").toInt(), server.arg("ms").toInt());
    currentStatus = "DRIVE";
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "text/plain", "ok");
}
// ----- Power logger (diagnostic) -----
// Records the board's own 3.3 V supply about 5000 times a second while the motors
// start, so a supply dip can be seen instead of guessed. Wiring: ONE jumper from a
// 3.3 V pin (the "V" pin of any header, check it reads 3.3 V first) to the "S" pin
// of GPIO34. The pin reads true volts up to about 3.1 V and flattens above that,
// so a healthy supply shows as "3.1 V or more" and any dip below it shows exactly.
//   /pwrlog?l=255&r=255&ms=300          hard start, both sides forward, 300 ms
//   /pwrlog?l=255&r=-255&ms=300&ramp=40 spin with a 40 ms ramp
//   /pwrlog?l=0&r=0&ms=300              no motors: the resting level
// The chip's brownout restart is switched off only while it records, so it can
// report the dip instead of restarting, then switched back on.
#define PWRLOG_PIN      34
#define PWRLOG_PERIOD_US 200
#define PWRLOG_MAX      6000
static uint16_t pwrSamples[PWRLOG_MAX];
void handlePwrLog() {
    lastWebContactMs = millis();
    int left  = constrain(server.arg("l").toInt(), -255, 255);
    int right = constrain(server.arg("r").toInt(), -255, 255);
    int ms    = constrain(server.arg("ms").toInt(), 0, 800);
    int ramp  = constrain(server.arg("ramp").toInt(), 0, 400);
    int stagger = constrain(server.arg("stagger").toInt(), 0, 400);   // the right side starts this much later than the left
    bool keepBod = server.arg("bod") == "1";       // bod=1 leaves the brownout restart on
    const int preMs = 60, postMs = 140;
    ms = min(ms + stagger, 900);
    const int total = min(PWRLOG_MAX, (preMs + ms + postMs) * 1000 / PWRLOG_PERIOD_US);
    const int target[4] = { left > 0 ? left : 0, left < 0 ? -left : 0, right > 0 ? right : 0, right < 0 ? -right : 0 };
    analogSetPinAttenuation(PWRLOG_PIN, ADC_11db);
    stopMotors();
    uint32_t savedBod = READ_PERI_REG(RTC_CNTL_BROWN_OUT_REG);
    if (!keepBod) WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
    pwrCrashMagic = 0xB105F00D; pwrCrashMinMv = 9999;
    motorsRunning = true; motionSource = SRC_WEB;
    uint32_t t0 = micros();
    int phase = 0;                                   // 0 before, 1 motors on, 2 after
    for (int n = 0; n < total; n++) {
        uint32_t due = t0 + (uint32_t)n * PWRLOG_PERIOD_US;
        while ((int32_t)(micros() - due) < 0) { }
        int tMs = n * PWRLOG_PERIOD_US / 1000;
        if (phase == 0 && tMs >= preMs) phase = 1;
        if (phase == 1) {
            int on = tMs - preMs;
            if (on >= ms) { for (int i = 0; i < 4; i++) ledcWrite(i, 0); phase = 2; }
            else for (int i = 0; i < 4; i++) if (target[i] > 0) {
                int t = on - (i >= 2 ? stagger : 0);       // channels 2 and 3 are the right side
                if (t < 0) continue;
                int d = (ramp > 0 && t < ramp) ? min(DUTY_START, target[i]) + (long)(target[i] - min(DUTY_START, target[i])) * t / ramp : target[i];
                ledcWrite(i, d);
            }
        }
        uint16_t mv = analogReadMilliVolts(PWRLOG_PIN);
        pwrSamples[n] = mv;
        if (mv < pwrCrashMinMv) pwrCrashMinMv = mv;
    }
    for (int i = 0; i < 4; i++) ledcWrite(i, 0);
    motorsRunning = false; motorsStoppedAtMs = millis();
    uint32_t tookUs = micros() - t0;
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, savedBod);
    pwrCrashMagic = 0;

    long restSum = 0; int restN = preMs * 1000 / PWRLOG_PERIOD_US - 10;
    for (int n = 0; n < restN; n++) restSum += pwrSamples[n];
    int minMv = 9999, minAt = 0, b30 = 0, b28 = 0, b26 = 0;
    for (int n = 0; n < total; n++) {
        int v = pwrSamples[n];
        if (v < minMv) { minMv = v; minAt = n; }
        if (v < 3000) b30++; if (v < 2800) b28++; if (v < 2600) b26++;
    }
    const float perMs = PWRLOG_PERIOD_US / 1000.0f;
    String j = "{\"pin\":" + String(PWRLOG_PIN) + ",\"l\":" + String(left) + ",\"r\":" + String(right) + ",\"ms\":" + String(ms) + ",\"ramp\":" + String(ramp);
    j += ",\"samples\":" + String(total) + ",\"took_ms\":" + String(tookUs / 1000) + ",\"motors_on_at_ms\":" + String(preMs);
    j += ",\"rest_mv\":" + String(restSum / max(1, restN)) + ",\"min_mv\":" + String(minMv) + ",\"min_at_ms\":" + String(minAt * perMs, 1);
    j += ",\"ms_below_3000\":" + String(b30 * perMs, 1) + ",\"ms_below_2800\":" + String(b28 * perMs, 1) + ",\"ms_below_2600\":" + String(b26 * perMs, 1);
    j += ",\"trace_step_ms\":2,\"trace_min_mv\":[";     // lowest reading in each 2 ms slice
    const int per = 2000 / PWRLOG_PERIOD_US;
    for (int n = 0; n + per <= total; n += per) {
        int lo = 9999; for (int k = 0; k < per; k++) lo = min(lo, (int)pwrSamples[n + k]);
        if (n) j += ","; j += String(lo);
    }
    j += "]}";
    currentStatus = "PWRLOG";
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "application/json", j);
}
// /detlog: one line per camera picture of the current or last run:
//   ms since run start, frame|seen|offset_x|offset_y|confidence|box_w|box_h|command
// /pic: the arrival picture the camera sent down the wire (a small JPEG).
void handlePic() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("Cache-Control", "no-store");
    if (picState != PIC_READY) { server.send(404, "text/plain", "no picture"); return; }
    server.send_P(200, "image/jpeg", (const char*)picBuf, picLen);
}
void handleDetLog() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/plain", "");
    String chunk = "run " + runResult + ", " + String(runActive ? (millis() - runStartedMs) / 1000 : runLastSeconds) + " s, " + String(detLogCount) + " pictures\n";
    for (int i = 0; i < detLogCount; i++) {
        chunk += String(detLog[i].ms) + "," + detLog[i].line + "\n";
        if (chunk.length() > 1000) { server.sendContent(chunk); chunk = ""; }
    }
    if (chunk.length()) server.sendContent(chunk);
    server.sendContent("");
}
// /i2cscan: is anything answering on the distance sensor's two wires?
// Reports the resting level of each wire (both should be HIGH: the sensor board
// pulls them up, so LOW or floating means no power or a wire off) and every
// address that answers (the VL53L0X answers at 0x29).
void handleI2cScan() {
    Wire.end();
    pinMode(21, INPUT_PULLDOWN); pinMode(22, INPUT_PULLDOWN); delay(5);
    const int sda = digitalRead(21), scl = digitalRead(22);
    // Same pins with the board's own weak pull-up: HIGH now but LOW above means the
    // pin is connected to nothing; LOW both times means it is held to ground.
    pinMode(21, INPUT_PULLUP); pinMode(22, INPUT_PULLUP); delay(5);
    const int sdaUp = digitalRead(21), sclUp = digitalRead(22);
    Wire.begin(21, 22);
    String found = "";
    for (uint8_t a = 1; a < 127; a++) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) { if (found.length()) found += ","; found += "\"0x" + String(a, HEX) + "\""; }
    }
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "application/json", "{\"sda_io21_high\":" + String(sda ? "true" : "false") +
                ",\"scl_io22_high\":" + String(scl ? "true" : "false") + ",\"sda_state\":\"" + String(sda ? "driven high (sensor connected)" : sdaUp ? "not connected to anything" : "held to ground") +
                "\",\"scl_state\":\"" + String(scl ? "driven high (sensor connected)" : sclUp ? "not connected to anything" : "held to ground") +
                "\",\"answering\":[" + found + "]}");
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
        if (src == SRC_CAM) {
            // The camera is lining up on the target: curve toward it while rolling
            // forward. Measured on the rover, a forward curve turns it by the same
            // amount every time, where turning on the spot often stalls.
            if (tofAvailable && isObstacleAhead()) {
                stopMotors();
                currentStatus = "TARGET_REACHED";
            } else {
                drivePwm(ARC_INNER, ARC_OUTER, ARC_MS_L ? ARC_MS_L : ARC_MS);
                currentStatus = "TURN_LEFT";
            }
        } else {
            // From the web page or USB: turn without travelling. A forward curve then
            // a backward curve, because a spin on the spot scrubs the wheels and
            // pulls the supply down even with a gentle start.
            drivePwm(ARC_INNER, ARC_OUTER, ARC_MS_L ? ARC_MS_L : ARC_MS);
            delay(60);
            drivePwm(-ARC_OUTER, -ARC_INNER, ARC_MS_L ? ARC_MS_L : ARC_MS);
            motionSource = commandSource;
            currentStatus = "TURN_LEFT";
        }
    }
    else if (cmd == "TURN_RIGHT") {
        if (src == SRC_CAM) {
            // The camera is lining up on the target: curve toward it while rolling
            // forward. Measured on the rover, a forward curve turns it by the same
            // amount every time, where turning on the spot often stalls.
            if (tofAvailable && isObstacleAhead()) {
                stopMotors();
                currentStatus = "TARGET_REACHED";
            } else {
                drivePwm(ARC_OUTER, ARC_INNER, ARC_MS_R ? ARC_MS_R : ARC_MS);
                currentStatus = "TURN_RIGHT";
            }
        } else {
            drivePwm(ARC_OUTER, ARC_INNER, ARC_MS_R ? ARC_MS_R : ARC_MS);
            delay(60);
            drivePwm(-ARC_INNER, -ARC_OUTER, ARC_MS_R ? ARC_MS_R : ARC_MS);
            motionSource = commandSource;
            currentStatus = "TURN_RIGHT";
        }
    }
    else if (cmd == "STOP") {
        stopMotors();
        isPaused = true;
        runMagic = 0;
        if (runActive) { runActive = false; runResult = "stopped by hand"; runLastSeconds = (millis() - runStartedMs) / 1000; }
        currentStatus = "PAUSED";
    }
    else if (cmd == "RESUME") {
        isPaused = false;
        currentStatus = "RESUMED";
    }
    else if (cmd == "SLOW") {
        nextDuty = DUTY_SLOW;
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
            if (dist > 0 && dist < OBSTACLE_CM) {
                turnLeft();
                delay(PULSE_DURATION * 2);
                stopMotors();
                currentStatus = "AVOIDING_WALL";
                return;
            }
        }
        if (SEARCH_MODE == 1) {
            const int ms = SEARCH_ARC_MS_R ? SEARCH_ARC_MS_R : SEARCH_ARC_MS;
            drivePwm(ARC_OUTER, ARC_INNER, ms);      // roll forward, curving right
            delay(60);
            drivePwm(-ARC_INNER, -ARC_OUTER, ms);    // roll back, still turning right
            motionSource = commandSource;
        } else {
            turnRight();
            delay(SEARCH_PULSE_DURATION);
            stopMotors();
        }
        currentStatus = "SEARCH_RIGHT";
    }
    else if (cmd == "SEARCH_LEFT") {
        if (tofAvailable) {
            int dist = readTofCm();
            if (dist > 0 && dist < OBSTACLE_CM) {
                turnRight();
                delay(PULSE_DURATION * 2);
                stopMotors();
                currentStatus = "AVOIDING_WALL";
                return;
            }
        }
        if (SEARCH_MODE == 1) {
            const int ms = SEARCH_ARC_MS_L ? SEARCH_ARC_MS_L : SEARCH_ARC_MS;
            drivePwm(ARC_INNER, ARC_OUTER, ms);      // roll forward, curving left
            delay(60);
            drivePwm(-ARC_OUTER, -ARC_INNER, ms);    // roll back, still turning left
            motionSource = commandSource;
        } else {
            turnLeft();
            delay(SEARCH_PULSE_DURATION);
            stopMotors();
        }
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
    if (nextDuty < 0) nextDuty = DUTY_DRIVE;
    if (tofAvailable) {
        int dist = readTofCm();
        if (isTrackingTarget && dist > 0 && dist < TARGET_CM) {
            Serial.println("TARGET REACHED!");
            stopMotors();
            currentStatus = "TARGET_REACHED";
            return;
        }
        if (!isTrackingTarget && dist > 0 && dist < OBSTACLE_CM) {
            Serial.println("WALL BLOCKED!");
            stopMotors();
            currentStatus = "WALL_BLOCKED";
            return;
        }
    }
    setMotors(true, false, true, false);
}

void backward() {
    nextDuty = DUTY_DRIVE;
    setMotors(false, true, false, true);
}

void turnLeft() {
    nextDuty = DUTY_TURN;
    setMotors(false, true, true, false);
}

void turnRight() {
    nextDuty = DUTY_TURN;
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
    // Ramp instead of switching hard: first ease off every pin that must stop,
    // then ease on the ones that must run. Smoother wheels, smaller current spike.
    static int cur[4] = { 0, 0, 0, 0 };          // PWM channels: LF, LB, RF, RB
    const bool want[4] = { leftFwd, leftBwd, rightFwd, rightBwd };
    int duty = nextDuty < 0 ? 255 : constrain(nextDuty, 0, 255);
    nextDuty = -1;
    const int stepMs = 5;
    const bool bothSides = (leftFwd || leftBwd) && (rightFwd || rightBwd);
    static int lastRampMs = 0;                     // ease off as gently as the move was started
    const int rampMs = any ? (bothSides ? RAMP_MS : ARC_RAMP_MS) : lastRampMs;
    if (any) lastRampMs = rampMs;
    int steps = max(1, rampMs / stepMs);
    bool mustDrop = false, mustRise = false;
    for (int i = 0; i < 4; i++) {
        if (!want[i] && cur[i] > 0) mustDrop = true;
        if (want[i] && cur[i] != duty) mustRise = true;
    }
    if (mustDrop) {
        // A straight move that started one side first also stops that side first:
        // the side that led by 200 ms at the start now trails by 200 ms, so the small
        // twist of the start is undone and the rover ends up pointing where it began.
        const bool leftOn = cur[0] > 0 || cur[1] > 0, rightOn = cur[2] > 0 || cur[3] > 0;
        const bool stagStop = leftOn && rightOn && !any && lastStartStaggered;
        for (int pass = 0; pass < (stagStop ? 2 : 1); pass++) {
            const bool doLeft = stagStop ? ((pass == 0) == lastLeadLeft) : true, doRight = stagStop ? !doLeft : true;
            int from[4]; for (int i = 0; i < 4; i++) from[i] = cur[i];
            for (int k = 1; k <= steps; k++) {
                for (int i = 0; i < 4; i++) if (!want[i] && from[i] > 0 && (i < 2 ? doLeft : doRight)) {
                    cur[i] = from[i] - (long)from[i] * k / steps;
                    ledcWrite(i, cur[i]);
                }
                if (rampMs > 0) delay(stepMs);
            }
        }
    }
    if (mustRise) {
        // Both sides wanted: bring one side up, then the other (see startLeftFirst).
        const int passes = bothSides ? 2 : 1;
        const bool leftFirst = startLeftFirst;
        if (bothSides) startLeftFirst = !startLeftFirst;
        lastStartStaggered = bothSides; lastLeadLeft = leftFirst;
        for (int pass = 0; pass < passes; pass++) {
            const bool doLeft = bothSides ? ((pass == 0) == leftFirst) : true, doRight = bothSides ? !doLeft : true;
            int from[4];
            for (int i = 0; i < 4; i++) from[i] = (want[i] && cur[i] < DUTY_START) ? min(DUTY_START, duty) : cur[i];
            for (int k = 1; k <= steps; k++) {
                for (int i = 0; i < 4; i++) if (want[i] && (i < 2 ? doLeft : doRight)) {
                    int target = duty * (i < 2 ? LEFT_SCALE : RIGHT_SCALE) / 100;
                    cur[i] = from[i] + (long)(target - from[i]) * k / steps;
                    ledcWrite(i, cur[i]);
                }
                if (rampMs > 0) delay(stepMs);
            }
        }
    }
    for (int i = 0; i < 4; i++) if (!want[i]) { cur[i] = 0; ledcWrite(i, 0); }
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
    return (distCm > 0 && distCm < OBSTACLE_CM);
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
