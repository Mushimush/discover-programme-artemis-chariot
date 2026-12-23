/* Edge Impulse Object Detection on ESP32-CAM (AI-Thinker)
 * With Autonomous Centering, Motor Control, and WiFi Streaming
 *
 * Features:
 * - Edge Impulse object detection (on-device)
 * - Automatic centering and navigation
 * - Motor control for autonomous tracking
 * - WiFi MJPEG streaming for visualization
 *
 * ============================================================
 * PLATFORMIO SETUP:
 * Board: AI Thinker ESP32-CAM
 * ============================================================
 */

#include "mbedtls/base64.h"
#include <Arduino.h>
#include "soc/gpio_struct.h"
#include <rover-rocket-detector_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"
#include "esp_camera.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_http_server.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <esp_system.h>
#include "target_verifier.h"
#if __has_include("ota_secret.h")
#include "ota_secret.h"
#endif

// AI-Thinker ESP32-CAM Pin Definition
#define CAMERA_MODEL_AI_THINKER

/* WiFi Configuration ------------------------------------------------------ */
// Put your real network in src/wifi_secret.h (git-ignored, so it never reaches GitHub).
// Without that file, edit the two lines below.
#if __has_include("wifi_secret.h")
#include "wifi_secret.h"
#else
const char* WIFI_SSID = "YourWiFiName";
const char* WIFI_PASSWORD = "YourWiFiPassword";
#endif
// The camera answers at http://<CAM_NAME>.local/ so nobody has to look up its IP.
// With several rovers on one WiFi, give each camera its own name in wifi_secret.h.
#ifndef CAM_NAME
#define CAM_NAME "rover-cam"
#endif

#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

/* Camera frame dimensions and centering constants -------------------------- */
#define FRAME_WIDTH                    320
#define FRAME_HEIGHT                   240
#define FRAME_CENTER_X                 160    // Center of 320px width
#define FRAME_CENTER_Y                 120    // Center of 240px height
// How long the camera waits after sending a move before it takes the next photo.
// These must be longer than the rover's moves (a search step is two curves of about
// 280 ms each; a turn or forward step is about 250 ms), or the photo is blurred.
#define SETTLE_AFTER_SEARCH_MS 800
#define SETTLE_AFTER_STEP_MS   350
#define SETTLE_AFTER_SLOW_MS   1000  // a straight step: the rover starts one side then the other (200 ms each) and stops the same way
#include "settings.h"                          // the numbers students may change: MIN_CONFIDENCE_PERCENT and CENTER_ZONE_PX
#define CENTER_THRESHOLD_PX            CENTER_ZONE_PX  // centre zone: within 40 px of the middle (one turn step moves the target about 30 px)

/* Distance estimation via bounding box size -------------------------------- */
#define STOP_SIZE_PERCENT              40     // Stop when bbox > 40% of frame (close)
#define SLOW_SIZE_PERCENT              25     // Slow down when bbox > 25% of frame

/* Detection confidence threshold ------------------------------------------- */
#define MIN_CONFIDENCE                 (MIN_CONFIDENCE_PERCENT / 100.0f)   // set in settings.h
/* Model view -> camera frame mapping ----------------------------------------
 * The model does NOT see the whole 320x240 frame. The image is centre-cropped
 * to a 240x240 square and shrunk to 96x96, so a model pixel is 2.5 frame pixels
 * and the model's x=0 is frame x=40. The 40px strips at the left and right
 * edges of the stream are invisible to the model. */
#define MODEL_CROP_PX                  240                              // min(FRAME_WIDTH, FRAME_HEIGHT)
#define MODEL_CROP_OFFSET_X            ((FRAME_WIDTH - MODEL_CROP_PX) / 2)   // 40
#define MODEL_CROP_OFFSET_Y            ((FRAME_HEIGHT - MODEL_CROP_PX) / 2)  // 0
#define MODEL_TO_FRAME_SCALE           ((float)MODEL_CROP_PX / EI_CLASSIFIER_INPUT_WIDTH)  // 2.5

/* Verification and confirmation ---------------------------------------------
 * A detection only counts when (1) the model reports "matcha" AND (2) the
 * full-resolution verifier (tin_verifier.h) finds a dark-green tin-shaped blob
 * at that spot. The rover only acts once that has happened on consecutive
 * frames in roughly the same place ("locked"). */
#define VERIFY_SLACK_PX                10     // model centroid may sit this far outside the blob
#if USE_COLOUR_CHECK
#define LOCK_FRAMES                    2      // consecutive verified frames needed to lock on
#else
#define LOCK_FRAMES                    3      // no colour check: the model must agree with itself 3 frames in a row
#endif
#define LOCK_GATE_PX                   60     // ...and they must be within this distance of each other
#define MAX_VERIFIER_ONLY_FRAMES       2      // while locked, frames the verifier may carry alone

/* Motor control pins (configure based on your motor driver) ---------------- */
// Note: GPIO 1, 3, 12, 13, 14, 15, 16 are available for motor control
// Avoid using camera pins!
#define MOTOR_LEFT_FORWARD_PIN         12
#define MOTOR_LEFT_BACKWARD_PIN        13
#define MOTOR_RIGHT_FORWARD_PIN        14
#define MOTOR_RIGHT_BACKWARD_PIN       15

// PWM Configuration for motor speed control
#define PWM_FREQ                       5000
#define PWM_RESOLUTION                 8      // 8-bit resolution (0-255)
#define PWM_CHANNEL_LF                 0
#define PWM_CHANNEL_LB                 1
#define PWM_CHANNEL_RF                 2
#define PWM_CHANNEL_RB                 3

// Motor speeds
#define MOTOR_SPEED_FORWARD            200    // 0-255 (adjust as needed)
#define MOTOR_SPEED_TURN               150    // Slower speed for turning
#define MOTOR_SPEED_SLOW               100    // Slow approach speed

/* Camera buffer constants -------------------------------------------------- */
#define EI_CAMERA_RAW_FRAME_BUFFER_COLS           320
#define EI_CAMERA_RAW_FRAME_BUFFER_ROWS           240
#define EI_CAMERA_FRAME_BYTE_SIZE                 3

/* Private variables ------------------------------------------------------- */
static bool debug_nn = false;
static bool is_initialised = false;
// /pause?on=1 : stop detection and all rover commands (data capture). Kept in
// flash, so a restart or OTA update never silently restarts driving. Default ON.
static volatile bool inferencePaused = true;
static Preferences prefs;
uint8_t *snapshot_buf;                 // full 320x240 frame (BGR byte order), kept intact for the verifier
static uint8_t *model_buf = nullptr;   // centre-cropped + resized copy the model reads
static uint8_t *tin_excess = nullptr;  // verifier scratch
static uint32_t *tin_queue = nullptr;  // verifier scratch
static TargetVerifier tinVerifier;
#define MAX_TIN_BLOBS 12
static TargetBlob tinBlobs[MAX_TIN_BLOBS];

// Lock-on state
static int  verifiedStreak = 0;        // consecutive verified frames
static bool lockedOn = false;          // true once LOCK_FRAMES agreed
static int  lastTinX = -1, lastTinY = -1;
static int  verifierOnlyStreak = 0;

// Running totals since boot (shown at /detection) so field performance can be measured
static uint32_t statFrames = 0, statModelHits = 0, statVerified = 0, statRejected = 0, statTooDark = 0;

// Health / diagnostics (reported by /health)
static uint32_t bootCount = 0;
static uint32_t brownoutCount = 0;   // restarts caused by the 5 V supply dipping (kept across power cycles)
static esp_reset_reason_t resetReason = ESP_RST_UNKNOWN;
static uint32_t statCaptureFail = 0;       // frames the camera sensor failed to deliver
static uint32_t linkSeq = 0;               // heartbeat number sent to the rover
static uint32_t linkCommandsSent = 0;
static unsigned long linkLastCommandMs = 0;
static unsigned long linkLastHeartbeatMs = 0;
static char linkLastCommand[40] = "";
static unsigned long wifiDownSinceMs = 0;
static bool netServicesStarted = false;

// Timing for detection
unsigned long last_inference_time = 0;
const unsigned long inference_interval = 500; // Run every 500ms for responsive control

// Goal reached state - stops autonomous navigation until reset
bool goalReached = false;

// Hybrid distance detection counters
int centeredCount = 0;   // Consecutive CENTER detections
int slowCount = 0;       // Total SLOW/approach commands sent while detecting
int noDetectionCount = 0; // Consecutive frames with no detection
String lastKnownDirection = "RIGHT"; // Last known direction of object (for smart search)
#define CENTERED_THRESHOLD 3   // Need 3 consecutive centered detections
#define SLOW_THRESHOLD 10      // Need 10 slow movements toward object
#define NO_DETECTION_THRESHOLD 3  // Need 3 consecutive misses before SEARCH
// "Close enough" from how big the target looks. The model's box is always one or
// two 20 px squares, so the camera measures the target itself: starting at the
// model's point it collects the joined-up bright area (the rocket's white body)
// and takes its height. Pictures from real runs, 2026-12-22: 20 px high at about
// 1 m, 120 px high at about 10 cm.
#define ARRIVE_BODY_H       80    // bright body this tall (px of 240): arrived
#define ARRIVE_LOST_BODY_H  45    // last seen this tall, then lost: it has left the picture because it is so near
#define BODY_MIN_CELLS      120   // 4x4 px cells: a real close-up body is hundreds of cells...
#define BODY_MAX_CELLS      1400  // ...but not a large part of the picture (that is sky, a wall or a pot, not the target)
#define BODY_MIN_FILL_PERCENT 65  // the body fills its outline (about 80 %); a straggly bright area does not
bool bodyTouchesTop = false, bodyTouchesBothSides = false;   // a bright area reaching the top or both sides is background
int missesSinceSeen = 0;          // pictures in a row without the target
// The rocket's body is about as wide as it is tall (132 x 124 px in a close-up). A
// bright area much wider than tall is the body run together with something bright
// beside it (floor glare, a white pot): run of 2026-12-22 ended early on 248 x 124.
#define BODY_MAX_W_PERCENT  150   // width may be at most 150 % of the height
// When the rover has arrived (about 10 cm away) it takes one last short step
// forward, so that it ends about 5 cm from the target, and then stops for good.
#define FINAL_NUDGE 1
bool pendingGoal = false;         // the last step has been sent: the next picture ends the run
// The better distance measure: the rocket's lime-green feet. The camera counts the
// lime pixels just below the model's point. Unlike the bright body, this does not
// depend on what is behind the rocket (a white pot behind it defeats the body
// measure). Counts from real runs, 2026-12-22: 5-70 at 1.5 m to 0.5 m, 160-520
// one or two steps out, 1350-2140 at about 10 cm. Things mistaken for the rocket
// (pots, chair, floor) count 0.
#define ARRIVE_LIME        1000   // lime pixels: arrived (about 10 cm)
// Lost after it had been this near: arrived. In shade the feet count far less than
// in sun (about 170 at 5 cm in one run), and from about 20 cm the rocket often
// slides to the edge of the picture where the model cannot see it. So what counts
// is the highest count reached on this approach, not the last one.
#define ARRIVE_LOST_LIME    120
int maxLime = 0;                  // highest lime count since the rover locked on
// The third sign of arriving. At 5-10 cm the rocket's feet drop below the picture
// and the model no longer recognises the huge body, so everything above goes
// quiet. In every recorded run, a rocket that vanished straight after a forward
// step, following a steady approach, was 5-10 cm away. The lime count (the feet
// were seen at some point) keeps this from firing on a pot or a chair.
#define ARRIVE_LOST_STEPS    3    // forward steps made on this approach
#define ARRIVE_LOST_MIN_LIME 30   // highest lime count reached on this approach
bool lastMoveForward = false;     // the last move sent was a forward step, not a turn
int limeCount = 0, lastLime = 0, lastSeenX = 160, lastSeenY = 120;
int arriveStreak = 0;             // pictures in a row that say "arrived"; two are needed
int lastBodyH = 0;                // body height in the last picture that showed the target
int bodyW = 0, bodyH = 0, bodyCells = 0;

// WiFi streaming
httpd_handle_t stream_httpd = NULL;   // port 81
httpd_handle_t camera_httpd = NULL;   // port 80

// Latest detection results for JSON endpoint
struct DetectionResult {
    bool has_detection;
    char label[32];
    float confidence;
    uint32_t x, y, width, height;           // Original model-space coords
    int scaled_x, scaled_y, scaled_w, scaled_h;  // Frame-space coords
    int center_x, center_y;
    int offset_x, offset_y;
    int turn_percent;
    char direction[16];
    char command[16];
    bool locked;             // confirmed over consecutive frames
    int green_excess;        // verifier: how much greener than surroundings (per-mille)
    char note[24];           // why the last frame was or was not accepted
};
DetectionResult latest_detection = {};

// Viewer HTML served from ESP32
const char VIEWER_HTML[] = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ESP32-CAM Detection Viewer</title>
<style>
body{background:#1a1a1a;margin:20px;font-family:sans-serif;color:#fff}
h3{margin:0 0 10px;color:#888;font-weight:normal}
#container{position:relative;display:inline-block}
#stream{display:block;background:#000}
#overlay{position:absolute;top:0;left:0;pointer-events:none}
#info{margin-top:10px;font-family:monospace;font-size:14px;color:#0f0}
</style>
</head>
<body>
<h3>ESP32-CAM Detection Viewer</h3>
<div id="container">
<img id="stream" width="320" height="240">
<canvas id="overlay" width="320" height="240"></canvas>
</div>
<div id="info">Waiting for detection...</div>
<p><button id="runbtn" onclick="startRun()" style="font-size:16px;padding:10px 18px">Start run</button>
<button id="stopbtn" onclick="stopRover()" style="font-size:16px;padding:10px 18px;margin-left:10px;background:#d32f2f;color:#fff;border:0">STOP rover</button></p>
<div id="runinfo" style="max-width:340px;color:#ccc;font-size:14px;line-height:1.4"></div>
<script>
document.getElementById('stream').src=location.protocol+'//'+location.hostname+':81/stream';
const canvas=document.getElementById('overlay');
const ctx=canvas.getContext('2d');
const info=document.getElementById('info');
let det=null,fc=0;

async function fetchDet(){
  try{
    const r=await fetch('/detection');
    det=await r.json();
    fc++;
  }catch(e){}
}

function draw(){
  const w=320,h=240,cx=160,cy=120;
  ctx.clearRect(0,0,w,h);
  ctx.strokeStyle='#0f0';ctx.lineWidth=2;
  ctx.beginPath();ctx.moveTo(cx-30,cy);ctx.lineTo(cx+30,cy);
  ctx.moveTo(cx,cy-30);ctx.lineTo(cx,cy+30);ctx.stroke();
  ctx.fillStyle='#0f0';ctx.beginPath();ctx.arc(cx,cy,5,0,Math.PI*2);ctx.fill();

  if(det&&det.detected){
    const b=det.bbox,c=det.center;
    ctx.strokeStyle='#f00';ctx.strokeRect(b.x,b.y,b.w,b.h);
    ctx.fillStyle='#000';ctx.beginPath();ctx.arc(c.x,c.y,8,0,Math.PI*2);ctx.fill();
    ctx.fillStyle='#ff0';ctx.beginPath();ctx.arc(c.x,c.y,6,0,Math.PI*2);ctx.fill();
    ctx.strokeStyle='#f0f';ctx.beginPath();ctx.moveTo(cx,cy);ctx.lineTo(c.x,c.y);ctx.stroke();
    ctx.font='bold 14px monospace';ctx.fillStyle='#fff';
    ctx.fillText(det.label+' '+Math.round(det.confidence*100)+'%',10,20);
    ctx.font='12px monospace';ctx.fillStyle='#0ff';
    ctx.fillText('Offset:'+det.offset.x+'px Turn:'+det.turn_percent+'%',10,38);
    ctx.fillText(det.direction,10,54);
    info.innerHTML='<b>'+det.label+'</b> '+Math.round(det.confidence*100)+'% | Offset:'+det.offset.x+'px | Turn:'+det.turn_percent+'% | '+det.direction;
  }else{info.textContent='No detection';}
  ctx.font='10px monospace';ctx.fillStyle='#666';ctx.fillText('F:'+fc,280,15);
  requestAnimationFrame(draw);
}
setInterval(fetchDet,200);
draw();
// Run mode: the camera switches its WiFi off while the rover drives, so this page
// goes quiet for the length of the run and picks up again when the camera is back.
const runinfo=document.getElementById('runinfo');let wasAway=false;
async function startRun(){
  try{await fetch('/run?start=1');}catch(e){}
  wasAway=true;
  document.getElementById('runbtn').disabled=true;document.getElementById('runbtn').textContent='Run in progress';
  runinfo.textContent='Run started. The camera switches its WiFi off while the rover drives, so this picture stops. It comes back when the rover reaches the target, or after 3 minutes. Press STOP rover to stop the wheels at any time.';
}
// STOP goes straight to the rover board, which keeps its WiFi on during a run.
// (The camera cannot be reached while its own WiFi is off.)
function stopRover(){
  fetch('http://rover.local/cmd?action=STOP',{mode:'no-cors'}).catch(function(){});
  runinfo.textContent='STOP sent to the rover. The wheels stop now; the camera picture comes back when the 3 minutes are up, or sooner if you switch the rover off and on.';
}
async function pollRun(){
  try{
    const r=await fetch('/run');const j=await r.json();
    if(j.running||j.starting)return;
    document.getElementById('runbtn').disabled=false;document.getElementById('runbtn').textContent='Start run';
    if(wasAway){wasAway=false;document.getElementById('stream').src=location.protocol+'//'+location.hostname+':81/stream?'+Date.now();}
    const words={goal:'the rover reached the target',time_limit:'the time limit ran out',none:''};
    runinfo.textContent=j.last_result==='none'?'Press Start run when the rover is in place.':'Last run: '+(words[j.last_result]||j.last_result)+' ('+j.last_seconds+' s).';
  }catch(e){}
}
setInterval(pollRun,4000);pollRun();
</script>
</body>
</html>
)rawliteral";

/* Object position structure ----------------------------------------------- */
struct ObjectPosition {
    int center_x;           // Object center X coordinate
    int center_y;           // Object center Y coordinate
    int offset_x;           // Horizontal offset from frame center
    int offset_y;           // Vertical offset from frame center
    String direction;       // "LEFT", "CENTER", "RIGHT"
};

/* Camera configuration ---------------------------------------------------- */
static camera_config_t camera_config = {
    .pin_pwdn = PWDN_GPIO_NUM,
    .pin_reset = RESET_GPIO_NUM,
    .pin_xclk = XCLK_GPIO_NUM,
    .pin_sscb_sda = SIOD_GPIO_NUM,
    .pin_sscb_scl = SIOC_GPIO_NUM,

    .pin_d7 = Y9_GPIO_NUM,
    .pin_d6 = Y8_GPIO_NUM,
    .pin_d5 = Y7_GPIO_NUM,
    .pin_d4 = Y6_GPIO_NUM,
    .pin_d3 = Y5_GPIO_NUM,
    .pin_d2 = Y4_GPIO_NUM,
    .pin_d1 = Y3_GPIO_NUM,
    .pin_d0 = Y2_GPIO_NUM,
    .pin_vsync = VSYNC_GPIO_NUM,
    .pin_href = HREF_GPIO_NUM,
    .pin_pclk = PCLK_GPIO_NUM,

    .xclk_freq_hz = 10000000,  // Reduced from 20MHz to 10MHz for stability
    .ledc_timer = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,

    .pixel_format = PIXFORMAT_JPEG,
    .frame_size = FRAMESIZE_QVGA,    // 320x240

    .jpeg_quality = 12,
    .fb_count = 2,                        // Double buffering for streaming + detection
    .fb_location = CAMERA_FB_IN_PSRAM,
    .grab_mode = CAMERA_GRAB_LATEST,      // Always get latest frame for streaming
};

/* Function declarations --------------------------------------------------- */
bool ei_camera_init(void);
void ei_camera_deinit(void);
bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf);
static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr);

// New functions for centering and motor control
void setupMotors(void);
ObjectPosition calculateObjectPosition(ei_impulse_result_bounding_box_t bb);
uint32_t detFrame = 0;            // number of the picture being judged (the first field of every DET line)
// The pictures of the last run, kept in memory so that they can be looked at after
// the run (/runframe). The newest RUNPIC_SLOTS pictures are kept.
#define RUNPIC_SLOTS 70
#define RUNPIC_MAX   14000
struct RunPic { uint32_t frame; uint32_t ms; uint16_t len; };
RunPic runPics[RUNPIC_SLOTS];
uint8_t *runPicData = NULL;       // RUNPIC_SLOTS * RUNPIC_MAX bytes of PSRAM
uint32_t runPicCount = 0;         // pictures stored in this run (may exceed the slots)
// The picture shown on the rover's page after an arrival is the last one in which the
// rocket was recognised (the very last pictures are too close to show anything).
int32_t curPicIdx = -1;           // number of the stored picture being judged now, -1 if it was not stored
int32_t lastSeenPicIdx = -1;      // number of the last stored picture with the rocket in it, -1 if none
extern uint32_t runStartMs;
extern bool runMode, wifiIsOff;
#ifndef CAM_WIFI_AT_START
#define CAM_WIFI_AT_START 0       // 0: WiFi off until the rover board asks (see "THE WIRE TO THE ROVER IS TWO-WAY")
#endif
extern bool radioOn, wifiWanted, wifiEverStarted;
bool runKeepAll = false;          // /run?...&keepall=1: keep every picture (for collecting training photos)
ObjectPosition positionFromFramePoint(int cx, int cy);
int countLime(int cx, int cy);
String generateNavigationCommand(ObjectPosition pos, int scaled_w, int scaled_h);
void executeMotorCommand(String command);
void stopAllMotors(void);

// WiFi and streaming functions
bool connectWiFi(void);
esp_err_t stream_handler(httpd_req_t *req);
esp_err_t detection_handler(httpd_req_t *req);
esp_err_t viewer_handler(httpd_req_t *req);
esp_err_t reset_handler(httpd_req_t *req);
bool startStreamServer(void);
void setupOTA(void);
esp_err_t capture_handler(httpd_req_t *req);
esp_err_t pause_handler(httpd_req_t *req);
esp_err_t health_handler(httpd_req_t *req);
void sendToRover(const String &payload, bool isCommand = true);
void setupRoverSignals(void);
void startRadio(void);
void stopRadio(void);
void serviceLink(void);
const char* resetReasonName(esp_reset_reason_t r);

/**
* @brief      Arduino setup function
*/
void setup()
{
    Serial.begin(115200);
    Serial2.begin(4800, SERIAL_8N1, -1, 14);  // RX=disabled, TX=GPIO14 (to ESP32 Rover)
    setupRoverSignals();
    delay(3000);  // Longer delay to let power stabilize

    Serial.println("\n========================================");
    Serial.println("Starting up... please wait");
    Serial.println("========================================");
    Serial.println("ESP32-CAM Autonomous Object Following");
    Serial.println("Edge Impulse + Centering + Motor Control + WiFi Streaming");
    Serial.println("========================================\n");

    // Motor control disabled - ESP32 Rover handles motors via serial
    // setupMotors();
    Serial.println("Motor control disabled (ESP32 Rover handles motors)");

    // Working buffers, allocated once (PSRAM). The verifier needs the untouched
    // full frame, so the model gets its own buffer.
    const size_t frame_bytes = EI_CAMERA_RAW_FRAME_BUFFER_COLS * EI_CAMERA_RAW_FRAME_BUFFER_ROWS * EI_CAMERA_FRAME_BYTE_SIZE;
    snapshot_buf = (uint8_t*)ps_malloc(frame_bytes);
    model_buf    = (uint8_t*)ps_malloc(frame_bytes);
    tin_excess   = (uint8_t*)ps_malloc(TargetVerifier::excessBytes(FRAME_WIDTH, FRAME_HEIGHT));
    tin_queue    = (uint32_t*)ps_malloc(TargetVerifier::queueBytes(FRAME_WIDTH, FRAME_HEIGHT));
    runPicData   = (uint8_t*)ps_malloc((size_t)RUNPIC_SLOTS * RUNPIC_MAX);
    if (!snapshot_buf || !model_buf || !tin_excess || !tin_queue) {
        Serial.println("ERR: Failed to allocate image buffers (is PSRAM enabled?)");
    }

    // Initialize camera
    if (ei_camera_init() == false) {
        ei_printf("Failed to initialize Camera!\r\n");
    }
    else {
        ei_printf("Camera initialized\r\n");
    }

    prefs.begin("rovercam", false);
    // Why did we (re)start, and how many times so far? BROWNOUT = the 5 V supply dipped.
    resetReason = esp_reset_reason();
    bootCount = prefs.getUInt("boots", 0) + 1;
    prefs.putUInt("boots", bootCount);
    brownoutCount = prefs.getUInt("brownouts", 0);
    if (resetReason == ESP_RST_BROWNOUT) prefs.putUInt("brownouts", ++brownoutCount);
    Serial.printf("Boot #%u, last reset: %s, brownouts so far: %u\n", bootCount,
                  resetReasonName(resetReason), brownoutCount);
    // Tell the rover board we have just started, BEFORE WiFi comes on. WiFi start is
    // the moment a weak supply fails, so without this a restart loop is silent.
    sendToRover("BOOT|" + String(bootCount) + "|" + resetReasonName(resetReason) +
                "|" + String(brownoutCount), false);
    Serial2.flush();
    inferencePaused = prefs.getBool("paused", true);
    Serial.printf("Detection is %s (change with /pause?on=0|1)\n", inferencePaused ? "PAUSED" : "ON");

    // Connect to WiFi (only in the old photo-first setup; see CAM_WIFI_AT_START)
    wifiWanted = CAM_WIFI_AT_START;
    if (!CAM_WIFI_AT_START) {
        Serial.println("WiFi stays OFF until the rover board asks for it (Show camera view on the rover page)");
    } else if ((radioOn = wifiEverStarted = true), connectWiFi()) {
        setupOTA();
        netServicesStarted = true;
        // Start stream server
        if (startStreamServer()) {
            Serial.println("\n=== WiFi Streaming Ready ===");
            Serial.print("Viewer: http://");
            Serial.print(WiFi.localIP());
            Serial.println("/\n");
        } else {
            Serial.println("WARNING: Stream server failed (continuing with detection only)");
        }
    } else {
        Serial.println("WARNING: WiFi connection failed (continuing without streaming)");
    }

    ei_printf("\nStarting autonomous object detection and tracking...\n");
    delay(2000);
}

/**
 * @brief   Over-the-air firmware updates on port 3232, password protected.
 *          Without src/ota_secret.h (git-ignored) OTA stays off.
 */
void setupOTA(void) {
#ifdef OTA_PASSWORD
    ArduinoOTA.setHostname(CAM_NAME);        // also registers <CAM_NAME>.local
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.onStart([]() { Serial.println("OTA: update starting"); });
    ArduinoOTA.onEnd([]() { Serial.println("OTA: done, rebooting"); });
    ArduinoOTA.onError([](ota_error_t e) { Serial.printf("OTA: error %u\n", e); });
    ArduinoOTA.begin();
    Serial.println("OTA updates enabled (port 3232)");
#else
    MDNS.begin(CAM_NAME);
    Serial.println("OTA disabled: src/ota_secret.h missing");
#endif
    MDNS.addService("http", "tcp", 80);
    Serial.printf("Open http://%s.local/  (health: http://%s.local/health)\n", CAM_NAME, CAM_NAME);
}

/**
 * @brief   Every line to the rover ends with *XX, a checksum (all characters
 *          XORed together, in hex), so the rover can drop a line damaged by a
 *          loose wire or motor noise instead of acting on it.
 */
void sendToRover(const String &payload, bool isCommand) {
    uint8_t sum = 0;
    for (unsigned int i = 0; i < payload.length(); i++) sum ^= (uint8_t)payload[i];
    char tail[4];
    snprintf(tail, sizeof(tail), "*%02X", sum);
    Serial2.print(payload);
    Serial2.println(tail);
    if (isCommand) {
        linkCommandsSent++;
        linkLastCommandMs = millis();
        strncpy(linkLastCommand, payload.c_str(), sizeof(linkLastCommand) - 1);
    }
}

/**
 * @brief   Runs on every pass of loop(), paused or not.
 *          - Heartbeat "HB|n" to the rover once a second: proof that the camera
 *            and the serial wire are alive even when there is nothing to say.
 *          - If WiFi was down at power-up or drops later, keep asking for it and
 *            start the web pages as soon as it is there.
 */
// Timed "radio off" window, started by /wifi?off=SECONDS (add &run=1 to also run
// detection for that time). Used to find out whether the camera's WiFi is what
// pulls its supply down while the rover drives. Nothing is saved: a restart
// always comes back with WiFi on.
uint32_t wifiOffAtMs = 0, wifiOffUntilMs = 0, wifiOffSeconds = 0;
bool wifiIsOff = false, wifiOffRun = false, pausedBeforeWifiOff = true;
uint32_t wifiOffWindows = 0;

// RUN MODE. The camera has two ways of working and they are never mixed:
//   photo mode (always after power-on): WiFi on, for the picture page and photos
//   run mode: WiFi OFF, detection on, the rover drives itself
// Measured 2026-12-21: on one battery the camera restarts when its radio is on
// while the motors run, and never did with the radio off. A run starts from the
// button on the camera's page (/run?start=1) and ends when the target is reached
// or after RUN_LIMIT_S; then WiFi comes back and detection pauses. Nothing is
// saved, so switching the rover off and on always returns to photo mode.
#define RUN_LIMIT_S 180

// THE WIRE TO THE ROVER IS TWO-WAY. The camera sends its lines on it as before.
// The rover board answers by holding the same wire LOW for a set time, which no
// camera line can do (the longest LOW in a line is 2 ms):
//   about 200 ms = START a run      about 400 ms = STOP the run
//   about 600 ms = camera WiFi ON   about 800 ms = camera WiFi OFF
//   about 1000 ms = send the arrival picture again
// Both boards only ever pull the wire low or let go of it (open drain, with a
// pull-up), so they can never push against each other.
// With this the camera does not need WiFi to be told to start, so in class its
// radio stays off: nothing to wait for after switching on, and no WiFi start-up
// surge on a tired battery. CAM_WIFI_AT_START 1 gives the old behaviour.
#define ROVER_WIRE_PIN 14
enum { SIG_NONE = 0, SIG_START, SIG_STOP, SIG_WIFI_ON, SIG_WIFI_OFF, SIG_PICTURE };
volatile uint8_t roverSignal = SIG_NONE;
volatile uint32_t roverSignalsSeen = 0, roverSignalsOdd = 0;
bool radioOn = false, wifiWanted = false, wifiEverStarted = false, runStoppedByHand = false;
uint32_t netLastSentMs = 0;

static void roverWireTask(void *) {
    uint32_t lowSince = 0;
    for (;;) {
        const bool low = gpio_get_level((gpio_num_t)ROVER_WIRE_PIN) == 0;
        const uint32_t now = millis();
        if (low) { if (!lowSince) lowSince = now ? now : 1; }
        else if (lowSince) {
            const uint32_t held = now - lowSince; lowSince = 0;
            if (held >= 120) {
                uint8_t sig = held < 300 ? SIG_START : held < 500 ? SIG_STOP : held < 700 ? SIG_WIFI_ON : held < 900 ? SIG_WIFI_OFF : held < 1150 ? SIG_PICTURE : SIG_NONE;
                if (sig) { roverSignal = sig; roverSignalsSeen++; } else roverSignalsOdd++;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// THE ARRIVAL PICTURE, SENT DOWN THE WIRE. When a run ends at the target the camera
// takes one picture, shrinks it to 160x120, and sends it to the rover board as text
// lines on the same wire as everything else, so the rover's page can show what the
// camera sees without the camera's WiFi ever switching on:
//   PIC|id|bytes|lines      then  P|line number|60 bytes as base64  ...  then  PICEND|id
// Every line carries the usual checksum. If one is damaged the rover board asks for
// the whole picture again (the 1000 ms signal). At 4800 baud it takes about 5-8 s.
#define ARRIVAL_PIC_MAX 5400
#define ARRIVAL_PIC_TARGET 2600          // bytes: about 6 s on the wire
#define ARRIVAL_PIC_LINE_BYTES 60
uint8_t *arrivalRgb = NULL;            // 160x120 RGB565 work buffer (PSRAM)
uint8_t *arrivalJpg = NULL; size_t arrivalJpgLen = 0; uint32_t arrivalPicId = 0;
bool arrivalPicPending = false, arrivalPicResend = false, arrivalPicFresh = true;

bool takeArrivalPicture(void) {
    if (!arrivalRgb) arrivalRgb = (uint8_t*)ps_malloc(160 * 120 * 2);
    if (!arrivalRgb) return false;
    bool ok = false;
    // After a run: the last stored picture with the rocket in it, if it is still in memory.
    if (runPicData && lastSeenPicIdx >= 0 && (uint32_t)lastSeenPicIdx < runPicCount && runPicCount - (uint32_t)lastSeenPicIdx <= RUNPIC_SLOTS) {
        const uint32_t slot = (uint32_t)lastSeenPicIdx % RUNPIC_SLOTS;
        ok = jpg2rgb565(runPicData + (size_t)slot * RUNPIC_MAX, runPics[slot].len, arrivalRgb, JPG_SCALE_2X);
    }
    if (!ok) {                                      // otherwise what the camera sees now
        camera_fb_t *fb = esp_camera_fb_get();      // the first one may be a picture taken earlier
        if (fb) esp_camera_fb_return(fb);
        fb = esp_camera_fb_get();
        if (!fb) return false;
        ok = jpg2rgb565(fb->buf, fb->len, arrivalRgb, JPG_SCALE_2X);
        esp_camera_fb_return(fb);
    }
    if (!ok) return false;
    // The shrinker writes each pixel's two bytes in the opposite order to the one the
    // JPEG maker reads (seen 2026-12-22: scrambled colours), so swap them.
    for (int i = 0; i < 160 * 120 * 2; i += 2) { const uint8_t t = arrivalRgb[i]; arrivalRgb[i] = arrivalRgb[i + 1]; arrivalRgb[i + 1] = t; }
    for (int quality = 45; quality >= 5; quality -= 10) {   // smaller until it fits
        if (arrivalJpg) { free(arrivalJpg); arrivalJpg = NULL; }
        arrivalJpgLen = 0;
        if (!fmt2jpg(arrivalRgb, 160 * 120 * 2, 160, 120, PIXFORMAT_RGB565, quality, &arrivalJpg, &arrivalJpgLen)) return false;
        if (arrivalJpgLen <= ARRIVAL_PIC_TARGET || quality <= 5) { if (arrivalJpgLen > ARRIVAL_PIC_MAX) return false; arrivalPicId++; return true; }
    }
    return false;
}

void sendArrivalPicture(void) {
    if (!arrivalJpg || !arrivalJpgLen) { sendToRover("PIC|0|0|0", false); return; }   // no picture: say so
    const int lines = (arrivalJpgLen + ARRIVAL_PIC_LINE_BYTES - 1) / ARRIVAL_PIC_LINE_BYTES;
    sendToRover("PIC|" + String(arrivalPicId) + "|" + String((unsigned)arrivalJpgLen) + "|" + String(lines), false);
    Serial2.flush();
    unsigned char b64[ARRIVAL_PIC_LINE_BYTES * 4 / 3 + 8];
    for (int i = 0; i < lines; i++) {
        const size_t off = (size_t)i * ARRIVAL_PIC_LINE_BYTES;
        const size_t n = min((size_t)ARRIVAL_PIC_LINE_BYTES, arrivalJpgLen - off);
        size_t outLen = 0;
        mbedtls_base64_encode(b64, sizeof(b64), &outLen, arrivalJpg + off, n);
        b64[outLen] = 0;
        sendToRover("P|" + String(i) + "|" + String((const char*)b64), false);
        Serial2.flush();
        if (roverSignal == SIG_START || roverSignal == SIG_STOP) return;   // a new run matters more than the picture
    }
    sendToRover("PICEND|" + String(arrivalPicId), false);
    Serial2.flush();
    Serial.printf("Arrival picture sent: %u bytes in %d lines\n", (unsigned)arrivalJpgLen, lines);
}

void setupRoverSignals(void) {
    // Open drain + pull-up, input left on so the level can be read back. Setting the
    // direction disconnects the pin from the serial port, so it is connected again.
    gpio_set_direction((gpio_num_t)ROVER_WIRE_PIN, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_pullup_en((gpio_num_t)ROVER_WIRE_PIN);
    gpio_matrix_out(ROVER_WIRE_PIN, U2TXD_OUT_IDX, false, false);
    xTaskCreatePinnedToCore(roverWireTask, "roverwire", 2048, NULL, 3, NULL, 0);
}

void startRadio(void) {
    if (radioOn) return;
    radioOn = true;
    Serial.println("WiFi ON");
    if (!wifiEverStarted) { wifiEverStarted = true; WiFi.setHostname(CAM_NAME); WiFi.mode(WIFI_STA); }
    esp_wifi_start();
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B);
    WiFi.setSleep(false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void stopRadio(void) {
    if (!radioOn) return;
    radioOn = false;
    Serial.println("WiFi OFF");
    esp_wifi_stop();
}

bool runMode = false;
uint32_t runStartMs = 0, runGoalSeenMs = 0, runLastSeconds = 0;
char runLastResult[16] = "none";
void resetGoalState(void);

void serviceLink(void) {
    if (millis() - linkLastHeartbeatMs >= 1000) {
        linkLastHeartbeatMs = millis();
        sendToRover("HB|" + String(linkSeq++), false);
    }

    // What the rover board asked for by holding the wire low.
    const uint8_t sig = roverSignal;
    if (sig) {
        roverSignal = SIG_NONE;
        if (sig == SIG_START) {
            if (runMode) sendToRover("RUN_START", false);          // already running: say so again
            else if (!wifiIsOff && !wifiOffAtMs) {
                wifiOffSeconds = RUN_LIMIT_S; runKeepAll = false;
                runMode = true; wifiOffRun = true; wifiOffAtMs = millis() ? millis() : 1;
            }
        } else if (sig == SIG_STOP) {
            if (runMode && wifiIsOff) { runStoppedByHand = true; wifiOffUntilMs = millis(); }
            else sendToRover("IDLE", false);                       // nothing to stop: say so
        } else if (sig == SIG_PICTURE) {
            if (!runMode) arrivalPicResend = true;
        } else if (sig == SIG_WIFI_ON) {
            wifiWanted = true; netLastSentMs = 0;
            if (!wifiIsOff && !wifiOffAtMs) startRadio();
        } else if (sig == SIG_WIFI_OFF) {
            wifiWanted = false; netLastSentMs = 0;
            if (!wifiIsOff && !wifiOffAtMs) stopRadio();
        }
    }
    // The picture of the target, down the wire (see THE ARRIVAL PICTURE).
    if ((arrivalPicPending || arrivalPicResend) && !runMode && !wifiOffAtMs) {
        if (arrivalPicPending || !arrivalJpgLen || arrivalPicFresh) { arrivalPicFresh = false; arrivalPicPending = false; if (!takeArrivalPicture()) arrivalJpgLen = 0; }
        arrivalPicResend = false;
        sendArrivalPicture();
        linkLastHeartbeatMs = millis();
    }
    // Tell the rover board whether the camera's WiFi is on and at which address,
    // so its page can show the camera view without anyone typing an address.
    if (millis() - netLastSentMs >= 3000 || netLastSentMs == 0) {
        netLastSentMs = millis() ? millis() : 1;
        const bool up = radioOn && !wifiIsOff && WiFi.status() == WL_CONNECTED;
        sendToRover(String("NET|") + (wifiWanted ? "1" : "0") + "|" + (up ? WiFi.localIP().toString() : String("-")), false);
    }

    if (wifiOffAtMs && !wifiIsOff && (int32_t)(millis() - wifiOffAtMs) >= 0) {
        wifiOffAtMs = 0; wifiIsOff = true; wifiOffWindows++; runStoppedByHand = false;
        wifiOffUntilMs = millis() + wifiOffSeconds * 1000UL;
        if (wifiOffRun) { pausedBeforeWifiOff = inferencePaused; inferencePaused = false; }
        if (runMode) {
            resetGoalState();
            runPicCount = 0; curPicIdx = -1; lastSeenPicIdx = -1;
            runGoalSeenMs = 0; runStartMs = millis();
            strcpy(runLastResult, "running");
            sendToRover("RUN_START", false);      // the rover board un-pauses itself on this
        }
        Serial.printf("WiFi OFF for %u s%s\n", wifiOffSeconds, wifiOffRun ? ", detection running" : "");
        stopRadio();
    }
    if (wifiIsOff) {
        if (runMode && goalReached) {                              // target reached: end the run 2 s later
            if (!runGoalSeenMs) runGoalSeenMs = millis();
            else if (millis() - runGoalSeenMs > 2000) wifiOffUntilMs = millis();
        }
        if ((int32_t)(millis() - wifiOffUntilMs) < 0) return;      // radio stays off: nothing to keep alive
        wifiIsOff = false;
        if (runMode) {
            runMode = false;
            inferencePaused = true;
            runLastSeconds = (millis() - runStartMs) / 1000;
            const bool byHand = runStoppedByHand && !goalReached;
            strcpy(runLastResult, goalReached ? "goal" : byHand ? "stopped" : "time_limit");
            sendToRover(String("RUN_END|") + (goalReached ? "target reached" : byHand ? "stopped by hand" : "time limit"), false);
            arrivalPicPending = goalReached;
        } else if (wifiOffRun) inferencePaused = pausedBeforeWifiOff;
        if (wifiWanted) startRadio();          // only when someone asked for the camera view
        wifiDownSinceMs = 0; netLastSentMs = 0;
    }
    if (!radioOn) return;                      // radio off on purpose: nothing to keep alive

    if (WiFi.status() == WL_CONNECTED) {
        wifiDownSinceMs = 0;
        if (!netServicesStarted) {
            netServicesStarted = true;
            setupOTA();
            startStreamServer();
        }
    } else {
        if (wifiDownSinceMs == 0) wifiDownSinceMs = millis();
        if (millis() - wifiDownSinceMs > 15000) {
            wifiDownSinceMs = millis();
            Serial.println("WiFi down, reconnecting...");
            WiFi.disconnect();
            WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        }
    }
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

/**
* @brief      Get data and run inferencing with autonomous navigation
*/
void loop()
{
    if (netServicesStarted) ArduinoOTA.handle();   // over-the-air updates (esp32cam/auto/deploy.py)
    serviceLink();         // heartbeat to the rover + WiFi keep-alive

    if (inferencePaused) {  // data capture: leave the camera to /capture and the stream
        delay(20);
        return;
    }

    // Run detection at specified interval
    unsigned long current_time = millis();
    if (current_time - last_inference_time < inference_interval) {
        delay(100);
        return;
    }

    last_inference_time = current_time;

    if (!snapshot_buf || !model_buf || !tin_excess || !tin_queue) {
        ei_printf("ERR: image buffers not allocated\n");
        delay(1000);
        return;
    }

    ei::signal_t signal;
    signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
    signal.get_data = &ei_camera_get_data;

    if (ei_camera_capture((size_t)EI_CLASSIFIER_INPUT_WIDTH, (size_t)EI_CLASSIFIER_INPUT_HEIGHT, snapshot_buf) == false) {
        ei_printf("Failed to capture image\r\n");
        stopAllMotors();
        return;
    }

    // Run the classifier
    ei_impulse_result_t result = { 0 };

    EI_IMPULSE_ERROR err = run_classifier(&signal, &result, debug_nn);
    if (err != EI_IMPULSE_OK) {
        ei_printf("ERR: Failed to run classifier (%d)\n", err);
        stopAllMotors();
        return;
    }

    // print the predictions
    ei_printf("\n--- Inference Results ---\n");
    ei_printf("Timing: DSP %d ms, Classification %d ms, Anomaly %d ms\n",
                result.timing.dsp, result.timing.classification, result.timing.anomaly);

#if EI_CLASSIFIER_OBJECT_DETECTION == 1
    ei_printf("\nObject detection bounding boxes:\n");
    bool found_objects = false;
    bool processed_detection = false;
    ObjectPosition best_object_pos;
    String navigation_command = "STOP";

    if (pendingGoal) {            // the last short step is done: this is the goal
        pendingGoal = false;
        goalReached = true;
        Serial.println("*** GOAL REACHED - after the last short step ***");
    }
    // If goal already reached, keep sending GOAL until reset
    if (goalReached) {
        ei_printf("  GOAL REACHED - waiting for reset\n");
        Serial.println("*** GOAL REACHED - WAITING FOR RESET ***");
        navigation_command = "GOAL";
        sendToRover(navigation_command);
        return;
    }

    statFrames++;

    // ---- Stage 1: the model proposes. Keep the most confident "matcha" box.
    int best_ix = -1;
    for (uint32_t i = 0; i < result.bounding_boxes_count; i++) {
        ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];
        if (bb.value == 0 || bb.value < MIN_CONFIDENCE) continue;
        if (strcmp(bb.label, TARGET_LABEL) != 0) continue;   // only tracking the target
        if (best_ix < 0 || bb.value > result.bounding_boxes[best_ix].value) best_ix = (int)i;
    }
    if (best_ix >= 0) statModelHits++;

    // ---- Stage 2: the verifier looks at the full-resolution frame.
    // snapshot_buf is BGR (see ei_camera_get_data), so red is byte 2 and blue is byte 0.
#if USE_COLOUR_CHECK
    int blob_count = tinVerifier.analyse(snapshot_buf, FRAME_WIDTH, FRAME_HEIGHT, 2, 0,
                                         tin_excess, tin_queue, tinBlobs, MAX_TIN_BLOBS);
    const bool too_dark = (tinVerifier.status == TARGET_SCENE_TOO_DARK);
#else
    // Colour check off (target_config.h): the model's own box is used as the
    // target, and Stage 3 below demands LOCK_FRAMES agreeing frames in a row.
    int blob_count = 0;
    const bool too_dark = false;
#endif
    if (too_dark) statTooDark++;

    int tin_ix = -1;            // index into tinBlobs of the accepted tin, or -1
    float model_conf = 0;
    const char *note = "nothing";

    if (too_dark) {
        note = "too dark";
        ei_printf("  Scene too dark to judge colour (brightness %d) - ignoring this frame\n", tinVerifier.scene_p75);
    } else if (best_ix >= 0) {
        // Model fired: is there a real tin-shaped green blob where it points?
        ei_impulse_result_bounding_box_t bb = result.bounding_boxes[best_ix];
        model_conf = bb.value;
        int mx = MODEL_CROP_OFFSET_X + (int)((bb.x + bb.width / 2.0f) * MODEL_TO_FRAME_SCALE);
        int my = MODEL_CROP_OFFSET_Y + (int)((bb.y + bb.height / 2.0f) * MODEL_TO_FRAME_SCALE);
#if USE_COLOUR_CHECK
        tin_ix = TargetVerifier::matchPoint(tinBlobs, blob_count, mx, my, VERIFY_SLACK_PX);
#else
        TargetBlob &mb = tinBlobs[0];
        mb = TargetBlob();
        mb.x0 = MODEL_CROP_OFFSET_X + (int)(bb.x * MODEL_TO_FRAME_SCALE);
        mb.y0 = MODEL_CROP_OFFSET_Y + (int)(bb.y * MODEL_TO_FRAME_SCALE);
        mb.x1 = mb.x0 + (int)(bb.width * MODEL_TO_FRAME_SCALE) - 1;
        mb.y1 = mb.y0 + (int)(bb.height * MODEL_TO_FRAME_SCALE) - 1;
        mb.cx = mx;
        mb.cy = my;
        mb.area = mb.width() * mb.height();
        mb.mean_excess = 0;
        mb.is_tin = true;
        blob_count = 1;
        tin_ix = 0;
#endif
        if (tin_ix >= 0) {
            note = USE_COLOUR_CHECK ? "model+verifier" : "model";
            verifierOnlyStreak = 0;
        } else {
            statRejected++;
            note = "rejected";
            ei_printf("  Model said matcha (%.0f%%) at (%d,%d) but verifier found no tin there - REJECTED\n",
                      bb.value * 100, mx, my);
        }
    }

    // While locked on, the verifier alone may carry a couple of frames (the model
    // misses sometimes and cannot see the outer 40px strips), but only right next
    // to where the tin was last confirmed.
    if (tin_ix < 0 && !too_dark && lockedOn && verifierOnlyStreak < MAX_VERIFIER_ONLY_FRAMES) {
        int best_d = LOCK_GATE_PX * LOCK_GATE_PX + 1;
        for (int i = 0; i < blob_count; i++) {
            if (!tinBlobs[i].is_tin) continue;
            int dx = tinBlobs[i].cx - lastTinX, dy = tinBlobs[i].cy - lastTinY;
            int d = dx * dx + dy * dy;
            if (d < best_d) { best_d = d; tin_ix = i; }
        }
        if (tin_ix >= 0) {
            verifierOnlyStreak++;
            note = "verifier only";
        }
    }

    // ---- Stage 3: confirmation over time.
    if (tin_ix >= 0) {
        const TargetBlob &tin = tinBlobs[tin_ix];
        statVerified++;
        int dx = tin.cx - lastTinX, dy = tin.cy - lastTinY;
        bool near_last = (lastTinX >= 0) && (dx * dx + dy * dy <= LOCK_GATE_PX * LOCK_GATE_PX);
        verifiedStreak = (near_last || lockedOn) ? verifiedStreak + 1 : 1;
        lastTinX = tin.cx; lastTinY = tin.cy;
        if (!lockedOn && verifiedStreak >= LOCK_FRAMES) {
            lockedOn = true;
            Serial.println("*** LOCKED ON TIN ***");
        }

        ObjectPosition pos = positionFromFramePoint(tin.cx, tin.cy);
        int turn_percent = (abs(pos.offset_x) * 100) / FRAME_CENTER_X;
        if (turn_percent > 100) turn_percent = 100;

        Serial.printf("*** TIN VERIFIED (%s, model %.0f%%, green +%d) box x=%d y=%d w=%d h=%d  %s ***\n",
                      note, model_conf * 100, tin.mean_excess, tin.x0, tin.y0, tin.width(), tin.height(),
                      lockedOn ? "LOCKED" : "candidate");

        latest_detection.has_detection = true;
        strncpy(latest_detection.label, TARGET_LABEL, sizeof(latest_detection.label) - 1);
        latest_detection.confidence = model_conf;
        latest_detection.scaled_x = tin.x0;
        latest_detection.scaled_y = tin.y0;
        latest_detection.scaled_w = tin.width();
        latest_detection.scaled_h = tin.height();
        latest_detection.center_x = pos.center_x;
        latest_detection.center_y = pos.center_y;
        latest_detection.offset_x = pos.offset_x;
        latest_detection.offset_y = pos.offset_y;
        latest_detection.turn_percent = turn_percent;
        latest_detection.green_excess = tin.mean_excess;
        strncpy(latest_detection.direction, pos.direction.c_str(), sizeof(latest_detection.direction) - 1);

        if (lockedOn) {
            found_objects = true;
            processed_detection = true;
            best_object_pos = pos;
            navigation_command = generateNavigationCommand(pos, tin.width(), tin.height());
            ei_printf("    Navigation Command: %s\n", navigation_command.c_str());
        } else {
            // First sighting: hold still and look again before moving.
            navigation_command = "HOLD";
            ei_printf("  Candidate %d/%d - holding still to confirm\n", verifiedStreak, LOCK_FRAMES);
        }
        strncpy(latest_detection.command, navigation_command.c_str(), sizeof(latest_detection.command) - 1);
        missesSinceSeen = 0;
    } else {
        // The model misses the target in roughly every second picture even when it is
        // in plain view (recorded run, 2026-12-21), so one miss does not undo a sighting.
        if (++missesSinceSeen >= 2) verifiedStreak = 0;
    }
    latest_detection.locked = lockedOn;
    strncpy(latest_detection.note, note, sizeof(latest_detection.note) - 1);

    if (tin_ix >= 0 && !lockedOn) {
        // Candidate frame: send nothing (the rover only moves on commands) and look
        // again. The miss counter starts over, so the search does not resume (and turn
        // the rover away from what it has just seen) until three pictures in a row
        // show nothing.
        noDetectionCount = 0;
        if (curPicIdx >= 0) lastSeenPicIdx = curPicIdx;
        sendToRover("DET|" + String(detFrame++) + "|1|" + String(latest_detection.offset_x) + "|" + String(latest_detection.offset_y) + "|" +
                    String((int)(latest_detection.confidence * 100)) + "|" + String(latest_detection.scaled_w) + "|" +
                    String(latest_detection.scaled_h) + "|CANDIDATE", false);
        ei_printf("-------------------------\n");
        return;
    }

    if (!found_objects && lockedOn && maxLime >= ARRIVE_LOST_LIME && !goalReached) {
        // The model often misses the rocket when it is very near. Its feet are still
        // there to count: if they say "arrived", that is the goal.
        limeCount = countLime(lastSeenX, lastSeenY);
        if (limeCount >= ARRIVE_LIME) {
            Serial.printf("*** GOAL REACHED - model missed it, but lime feet count %d ***\n", limeCount);
            goalReached = true;
            sendToRover("GOAL");
            sendToRover("DET|" + String(detFrame++) + "|0|0|0|0|" + String(limeCount) + "|0|GOAL", false);
            return;
        }
    }
    if (!found_objects) {
        noDetectionCount++;
        ei_printf("  No objects detected (miss %d/%d)\n", noDetectionCount, NO_DETECTION_THRESHOLD);

        // Only send SEARCH after multiple consecutive misses
        if (noDetectionCount >= NO_DETECTION_THRESHOLD && lockedOn && (maxLime >= ARRIVE_LOST_LIME || lastBodyH >= ARRIVE_LOST_BODY_H ||
                   (lastMoveForward && slowCount >= ARRIVE_LOST_STEPS && maxLime >= ARRIVE_LOST_MIN_LIME))) {
            // Lost it while it looked big: the rover has driven right up to it and it
            // no longer fits the picture. That is arriving, not losing.
            Serial.printf("*** GOAL REACHED - lost the target while close (lime feet reached %d, body was %d px tall, %d forward steps) ***\n", maxLime, lastBodyH, slowCount);
            goalReached = true;
            navigation_command = "GOAL";
            sendToRover(navigation_command);
        } else if (noDetectionCount >= NO_DETECTION_THRESHOLD) {
            // Smart search: turn toward last known direction
            if (lastKnownDirection == "LEFT") {
                navigation_command = "SEARCH_LEFT";
            } else {
                navigation_command = "SEARCH_RIGHT";
            }
            ei_printf("  Navigation Command: %s (last seen %s)\n",
                     navigation_command.c_str(), lastKnownDirection.c_str());
            Serial.printf("  Smart search: turning %s\n", lastKnownDirection.c_str());

            // Reset hybrid distance counters when object truly lost
            centeredCount = 0;
            slowCount = 0;
            lockedOn = false;
            verifiedStreak = 0;
            verifierOnlyStreak = 0;
            lastTinX = lastTinY = -1;
            maxLime = 0; lastLime = 0; lastBodyH = 0;
            Serial.println("  Counters reset (object lost)");

            // Send SEARCH command
            sendToRover(navigation_command);
            delay(SETTLE_AFTER_SEARCH_MS);  // the rover is still moving: a photo taken now would be blurred
        } else if (lockedOn) {
            // Brief miss while locked on: stand still and look again. Driving on
            // blind only moves the target further out of view.
            navigation_command = "HOLD";
            ei_printf("  Brief miss while locked on - holding still\n");
        } else {
            // Never confirmed anything: do not drive blind, just wait for the next frame
            navigation_command = "HOLD";
            ei_printf("  Nothing confirmed yet - holding\n");
        }

        // Clear detection data
        latest_detection.has_detection = false;
        strcpy(latest_detection.command, navigation_command.c_str());
    } else {
        // Object found - reset miss counter
        noDetectionCount = 0;

        // Send command with detection info: COMMAND|label|confidence
        String fullCommand = navigation_command + "|" +
                            String(latest_detection.label) + "|" +
                            String((int)(latest_detection.confidence * 100));
        sendToRover(fullCommand);
        if (navigation_command == "SLOW") lastMoveForward = true;
        else if (navigation_command.startsWith("TURN")) lastMoveForward = false;
        // Let the rover finish this step before the next photo is taken.
        if (navigation_command != "GOAL" && navigation_command != "HOLD")
            delay(navigation_command == "SLOW" ? SETTLE_AFTER_SLOW_MS : SETTLE_AFTER_STEP_MS);
    }

    // Tell the rover board what this picture showed (it does not act on it). The
    // rover's WiFi is the steadier of the two, so tools follow a run through it.
    {
        const bool seen = latest_detection.has_detection;
        if (seen && curPicIdx >= 0) lastSeenPicIdx = curPicIdx;
        sendToRover("DET|" + String(detFrame++) + "|" + String(seen ? 1 : 0) + "|" +
                    String(seen ? latest_detection.offset_x : 0) + "|" + String(seen ? latest_detection.offset_y : 0) + "|" +
                    String(seen ? (int)(latest_detection.confidence * 100) : 0) + "|" +
                    String(seen ? limeCount : 0) + "|" + String(seen ? bodyH : 0) + "|" +   // lime-feet pixel count, then bright-body height
                    navigation_command, false);
    }

#else
    ei_printf("\nClassification results:\n");
    for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
        ei_printf("  %s: %.5f\n",
                ei_classifier_inferencing_categories[i],
                result.classification[i].value);
    }
    stopAllMotors(); // No object detection, stop motors
#endif

#if EI_CLASSIFIER_HAS_ANOMALY
    ei_printf("\nAnomaly score: %.3f\n", result.anomaly);
#endif

    ei_printf("-------------------------\n");


    // WiFi keep-alive now lives in serviceLink(), which also runs while paused
    // and never blocks the detection loop.
}

/**
 * @brief   Setup motor control pins and PWM
 */
void setupMotors(void) {
    // Configure PWM for motor control
    ledcSetup(PWM_CHANNEL_LF, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(PWM_CHANNEL_LB, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(PWM_CHANNEL_RF, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(PWM_CHANNEL_RB, PWM_FREQ, PWM_RESOLUTION);

    // Attach pins to PWM channels
    ledcAttachPin(MOTOR_LEFT_FORWARD_PIN, PWM_CHANNEL_LF);
    ledcAttachPin(MOTOR_LEFT_BACKWARD_PIN, PWM_CHANNEL_LB);
    ledcAttachPin(MOTOR_RIGHT_FORWARD_PIN, PWM_CHANNEL_RF);
    ledcAttachPin(MOTOR_RIGHT_BACKWARD_PIN, PWM_CHANNEL_RB);

    // Start with motors stopped
    stopAllMotors();
}

/**
 * @brief   Calculate object position and centering information
 *
 * @param   bb  Bounding box from Edge Impulse detection (in model input space)
 * @return  ObjectPosition structure with centering data (in frame space)
 */
ObjectPosition calculateObjectPosition(ei_impulse_result_bounding_box_t bb) {
    ObjectPosition pos;

    // Model input (96x96) is the centre 240x240 of the 320x240 frame: see MODEL_CROP_* above
    int scaled_x = MODEL_CROP_OFFSET_X + (int)(bb.x * MODEL_TO_FRAME_SCALE);
    int scaled_y = MODEL_CROP_OFFSET_Y + (int)(bb.y * MODEL_TO_FRAME_SCALE);
    int scaled_w = (int)(bb.width * MODEL_TO_FRAME_SCALE);
    int scaled_h = (int)(bb.height * MODEL_TO_FRAME_SCALE);

    // Calculate object center in frame space
    pos.center_x = scaled_x + (scaled_w / 2);
    pos.center_y = scaled_y + (scaled_h / 2);

    // Calculate offset from frame center
    pos.offset_x = pos.center_x - FRAME_CENTER_X;
    pos.offset_y = pos.center_y - FRAME_CENTER_Y;

    // Determine direction based on horizontal offset
    if (abs(pos.offset_x) <= CENTER_THRESHOLD_PX) {
        pos.direction = "CENTER";
    } else if (pos.offset_x < 0) {
        pos.direction = "LEFT";
    } else {
        pos.direction = "RIGHT";
    }

    return pos;
}

/**
 * @brief   Same as calculateObjectPosition, but from a point already in frame pixels
 *          (used with the verifier's true outline of the tin).
 */
ObjectPosition positionFromFramePoint(int cx, int cy) {
    ObjectPosition pos;
    pos.center_x = cx;
    pos.center_y = cy;
    pos.offset_x = cx - FRAME_CENTER_X;
    pos.offset_y = cy - FRAME_CENTER_Y;
    if (abs(pos.offset_x) <= CENTER_THRESHOLD_PX) {
        pos.direction = "CENTER";
    } else if (pos.offset_x < 0) {
        pos.direction = "LEFT";
    } else {
        pos.direction = "RIGHT";
    }
    return pos;
}

/**
 * @brief   Generate navigation command based on object position and size
 *
 * @param   pos       ObjectPosition structure
 * @param   scaled_w  Bounding box width in frame space
 * @param   scaled_h  Bounding box height in frame space
 * @return  Navigation command string
 *
 * HYBRID DISTANCE DETECTION:
 * Since bounding box size doesn't reliably indicate distance, we use counters:
 * - centeredCount: Consecutive CENTER detections (object stable in view)
 * - slowCount: Total approach movements toward object
 * - GOAL triggers when: centeredCount >= 3 AND slowCount >= 10
 *
 * STEERING LOGIC:
 * - Object not centered → STEER_LEFT/RIGHT (one wheel only, gentle curve)
 * - Object centered → SLOW (both wheels, slow approach)
 */
// Counts the lime-green pixels in the area around and below the point (cx, cy) of
// the full picture in snapshot_buf (3 bytes a pixel, blue first).
int countLime(int cx, int cy) {
    const int x0 = max(0, cx - 110), x1 = min(FRAME_WIDTH, cx + 110), y0 = max(0, cy - 10), y1 = min(FRAME_HEIGHT, cy + 110);
    int n = 0;
    for (int y = y0; y < y1; y++) {
        const uint8_t *px = snapshot_buf + (y * FRAME_WIDTH + x0) * 3;
        for (int x = x0; x < x1; x++, px += 3) {
            const int b = px[0], g = px[1], r = px[2];
            if (g > 110 && g * 10 > r * 11 && g * 10 > b * 17 && r * 10 > b * 11) n++;
        }
    }
    return n;
}

// Measures the bright area joined to the point (cx, cy) of the full picture in
// snapshot_buf (320x240, 3 bytes a pixel). Works on 4x4 px cells. Sets bodyW,
// bodyH (px) and bodyCells.
void measureBody(int cx, int cy) {
    static uint8_t grid[80 * 60];
    static uint16_t queue[80 * 60];
    static uint8_t mark[80 * 60];
    for (int gy = 0; gy < 60; gy++) for (int gx = 0; gx < 80; gx++) {
        uint32_t sum = 0;
        for (int y = 0; y < 4; y++) {
            const uint8_t *px = snapshot_buf + ((gy * 4 + y) * FRAME_WIDTH + gx * 4) * 3;
            for (int x = 0; x < 4; x++, px += 3) sum += (px[2] * 3 + px[1] * 6 + px[0]) / 10;   // B,G,R order
        }
        grid[gy * 80 + gx] = sum / 16;
    }
    memset(mark, 0, sizeof(mark));
    int gx0 = constrain(cx / 4, 0, 79), gy0 = constrain(cy / 4, 0, 59), best = gy0 * 80 + gx0;
    for (int y = max(0, gy0 - 3); y <= min(59, gy0 + 3); y++)
        for (int x = max(0, gx0 - 3); x <= min(79, gx0 + 3); x++)
            if (grid[y * 80 + x] > grid[best]) best = y * 80 + x;
    const int th = grid[best] * 72 / 100;
    int head = 0, tail = 0, x0 = 79, x1 = 0, y0 = 59, y1 = 0;
    queue[tail++] = best; mark[best] = 1;
    while (head < tail) {
        const int c = queue[head++], x = c % 80, y = c / 80;
        if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y;
        const int nb[4] = { x > 0 ? c - 1 : -1, x < 79 ? c + 1 : -1, y > 0 ? c - 80 : -1, y < 59 ? c + 80 : -1 };
        for (int k = 0; k < 4; k++) if (nb[k] >= 0 && !mark[nb[k]] && grid[nb[k]] >= th) { mark[nb[k]] = 1; queue[tail++] = nb[k]; }
    }
    bodyW = (x1 - x0 + 1) * 4; bodyH = (y1 - y0 + 1) * 4; bodyCells = tail;
    bodyTouchesTop = (y0 == 0); bodyTouchesBothSides = (x0 == 0 && x1 == 79);
}

String generateNavigationCommand(ObjectPosition pos, int scaled_w, int scaled_h) {
    // Calculate object size as percentage of frame (for logging only)
    int bbox_area = scaled_w * scaled_h;
    int frame_area = FRAME_WIDTH * FRAME_HEIGHT;  // 320 * 240 = 76800
    int size_percent = (bbox_area * 100) / frame_area;

    ei_printf("    Object Size: %d%% of frame\n", size_percent);
    Serial.printf("    Size: %d%% | Direction: %s\n", size_percent, pos.direction.c_str());

    // Update centeredCount: increment if centered, reset if not
    if (pos.direction == "CENTER") {
        centeredCount++;
    } else {
        centeredCount = 0;  // Reset if not centered
    }

    ei_printf("    Counters: centered=%d/%d, slow=%d/%d\n",
              centeredCount, CENTERED_THRESHOLD, slowCount, SLOW_THRESHOLD);
    Serial.printf("    Counters: centered=%d/%d, slow=%d/%d\n",
                  centeredCount, CENTERED_THRESHOLD, slowCount, SLOW_THRESHOLD);

    // Close enough: the target's bright body is tall in the picture.
    measureBody(pos.center_x, pos.center_y);
    const bool shapeOk = bodyW * 100 <= bodyH * BODY_MAX_W_PERCENT && !bodyTouchesTop && !bodyTouchesBothSides &&
                         bodyCells <= BODY_MAX_CELLS && bodyCells * 1600 >= bodyW * bodyH * BODY_MIN_FILL_PERCENT;
    const bool bodyValid = shapeOk && bodyCells >= BODY_MIN_CELLS;
    lastBodyH = shapeOk ? bodyH : 0;
    limeCount = countLime(pos.center_x, pos.center_y);
    lastLime = limeCount; lastSeenX = pos.center_x; lastSeenY = pos.center_y;
    if (limeCount > maxLime) maxLime = limeCount;
    Serial.printf("    Body: %d x %d px, %d cells; lime feet: %d px\n", bodyW, bodyH, bodyCells, limeCount);
    if (!(limeCount >= ARRIVE_LIME || (bodyValid && bodyH >= ARRIVE_BODY_H))) arriveStreak = 0;
    else if (++arriveStreak < 2) {
        // Looks close enough: stand still and look once more before deciding.
        return "HOLD";
    } else {
        Serial.printf("*** GOAL REACHED - lime feet %d px, body %d px tall ***\n", limeCount, bodyH);
        if (FINAL_NUDGE && pos.direction == "CENTER") {
            pendingGoal = true;      // one last short step straight ahead, then stop
            return "SLOW";
        }
        goalReached = true;
        centeredCount = 0;
        slowCount = 0;
        return "GOAL";
    }

    // HYBRID GOAL CHECK: Stable + approached enough times = GOAL!
    if (centeredCount >= CENTERED_THRESHOLD && slowCount >= SLOW_THRESHOLD) {
        Serial.println("*** GOAL REACHED - STABLE & APPROACHED! ***");
        ei_printf("    -> GOAL! Centered %d times, approached %d times\n",
                 centeredCount, slowCount);
        goalReached = true;
        centeredCount = 0;  // Reset counters
        slowCount = 0;
        return "GOAL";
    }

    // Remember which side of the middle the target is on, even inside the centre
    // zone, so that a search starts by turning the short way round.
    if (pos.offset_x != 0) {
        lastKnownDirection = (pos.offset_x < 0) ? "LEFT" : "RIGHT";
    }

    // Target off to one side: turn on the spot toward it, one short step, so that
    // it does not slide out of view while the rover approaches. (Driving one side
    // only, STEER_LEFT/RIGHT, was tried on the rover and barely turns it.)
    if (pos.direction == "LEFT") {
        Serial.println("*** TARGET LEFT - TURN LEFT ***");
        ei_printf("    -> Target on the left, turning left\n");
        return "TURN_LEFT";
    }
    if (pos.direction == "RIGHT") {
        Serial.println("*** TARGET RIGHT - TURN RIGHT ***");
        ei_printf("    -> Target on the right, turning right\n");
        return "TURN_RIGHT";
    }

    // Target in the centre zone: step straight toward it.
    Serial.println("*** TARGET CENTRED - SLOW FORWARD ***");
    ei_printf("    -> Target centred, moving slowly forward\n");
    slowCount++;  // Count as approach movement
    return "SLOW";
}

/**
 * @brief   Execute motor command
 *
 * @param   command  Navigation command string (FORWARD, TURN_LEFT, TURN_RIGHT, STOP)
 */
void executeMotorCommand(String command) {
    if (command == "FORWARD") {
        // Both motors forward at same speed
        ledcWrite(PWM_CHANNEL_LF, MOTOR_SPEED_FORWARD);
        ledcWrite(PWM_CHANNEL_LB, 0);
        ledcWrite(PWM_CHANNEL_RF, MOTOR_SPEED_FORWARD);
        ledcWrite(PWM_CHANNEL_RB, 0);

    } else if (command == "TURN_LEFT") {
        // Left motor slow/backward, right motor forward
        ledcWrite(PWM_CHANNEL_LF, 0);
        ledcWrite(PWM_CHANNEL_LB, MOTOR_SPEED_TURN);
        ledcWrite(PWM_CHANNEL_RF, MOTOR_SPEED_TURN);
        ledcWrite(PWM_CHANNEL_RB, 0);

    } else if (command == "TURN_RIGHT") {
        // Left motor forward, right motor slow/backward
        ledcWrite(PWM_CHANNEL_LF, MOTOR_SPEED_TURN);
        ledcWrite(PWM_CHANNEL_LB, 0);
        ledcWrite(PWM_CHANNEL_RF, 0);
        ledcWrite(PWM_CHANNEL_RB, MOTOR_SPEED_TURN);

    } else if (command == "SLOW") {
        // Both motors forward at slow speed
        ledcWrite(PWM_CHANNEL_LF, MOTOR_SPEED_SLOW);
        ledcWrite(PWM_CHANNEL_LB, 0);
        ledcWrite(PWM_CHANNEL_RF, MOTOR_SPEED_SLOW);
        ledcWrite(PWM_CHANNEL_RB, 0);

    } else if (command == "STOP") {
        stopAllMotors();
    }
}

/**
 * @brief   Stop all motors
 */
void stopAllMotors(void) {
    ledcWrite(PWM_CHANNEL_LF, 0);
    ledcWrite(PWM_CHANNEL_LB, 0);
    ledcWrite(PWM_CHANNEL_RF, 0);
    ledcWrite(PWM_CHANNEL_RB, 0);
}

/**
 * @brief   Connect to WiFi network
 *
 * @retval  true if connected successfully
 */
bool connectWiFi(void) {
    Serial.printf("Connecting to WiFi: %s\n", WIFI_SSID);

    WiFi.mode(WIFI_STA);
    WiFi.setHostname(CAM_NAME);
    WiFi.setSleep(false);   // no power-saving naps: with them the camera answers seconds late and drops requests
    // Use the oldest WiFi standard (802.11b). It is slow but far more forgiving of a
    // weak link, and this board's antenna is small. Measured on the rover: 0-25% of
    // packets lost with it, 65-78% lost with the default (b/g/n).
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B);
    // Transmit power stays at full: measured on the rover, lowering it made the link
    // worse (uploads failed at 13 dBm, worked first time at full power). The camera
    // must be on a supply that can take the burst, such as a power bank.
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 40) {
        delay(500);
        Serial.print(".");
        attempts++;
    }
    Serial.println();

    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("WiFi connection failed!");
        return false;
    }

    Serial.println("WiFi connected!");
    Serial.print("IP Address: ");
    Serial.println(WiFi.localIP());
    Serial.print("Stream URL (port 81): http://");
    Serial.print(WiFi.localIP());
    Serial.println(":81/stream");

    return true;
}

/**
 * @brief   MJPEG stream handler
 *
 * @param   req  HTTP request
 * @retval  ESP_OK if successful
 */
#define PART_BOUNDARY "123456789000000000000987654321"
static const char* _STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* _STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char* _STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

esp_err_t stream_handler(httpd_req_t *req) {
    camera_fb_t * fb = NULL;
    esp_err_t res = ESP_OK;
    size_t _jpg_buf_len = 0;
    uint8_t * _jpg_buf = NULL;
    char * part_buf[64];

    res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
    if (res != ESP_OK) {
        return res;
    }
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    Serial.println("Stream client connected");

    while (true) {
        fb = esp_camera_fb_get();
        if (!fb) {
            Serial.println("Camera capture failed");
            res = ESP_FAIL;
            break;
        }

        _jpg_buf_len = fb->len;
        _jpg_buf = fb->buf;

        // Send MJPEG frame
        size_t hlen = snprintf((char *)part_buf, 64, _STREAM_PART, _jpg_buf_len);
        res = httpd_resp_send_chunk(req, (const char *)part_buf, hlen);

        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, (const char *)_jpg_buf, _jpg_buf_len);
        }

        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
        }

        esp_camera_fb_return(fb);

        if (res != ESP_OK) {
            break;
        }

        // Small delay to allow inference to grab frames
        vTaskDelay(pdMS_TO_TICKS(30));
    }

    Serial.println("Stream client disconnected");
    return res;
}

/**
 * @brief   Detection data JSON endpoint
 *
 * @param   req  HTTP request
 * @retval  ESP_OK if successful
 */
esp_err_t detection_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    char json[768];
    if (latest_detection.has_detection) {
        snprintf(json, sizeof(json),
            "{\"detected\":true,\"label\":\"%s\",\"confidence\":%.2f,"
            "\"bbox\":{\"x\":%d,\"y\":%d,\"w\":%d,\"h\":%d},"
            "\"frame\":{\"w\":%d,\"h\":%d,\"cx\":%d,\"cy\":%d},"
            "\"center\":{\"x\":%d,\"y\":%d},"
            "\"offset\":{\"x\":%d,\"y\":%d},"
            "\"turn_percent\":%d,"
            "\"direction\":\"%s\",\"command\":\"%s\","
            "\"locked\":%s,\"green_excess\":%d,\"note\":\"%s\","
            "\"stats\":{\"frames\":%u,\"model_hits\":%u,\"verified\":%u,\"rejected\":%u,\"too_dark\":%u}}",
            latest_detection.label, latest_detection.confidence,
            latest_detection.scaled_x, latest_detection.scaled_y,
            latest_detection.scaled_w, latest_detection.scaled_h,
            FRAME_WIDTH, FRAME_HEIGHT, FRAME_CENTER_X, FRAME_CENTER_Y,
            latest_detection.center_x, latest_detection.center_y,
            latest_detection.offset_x, latest_detection.offset_y,
            latest_detection.turn_percent,
            latest_detection.direction, latest_detection.command,
            latest_detection.locked ? "true" : "false", latest_detection.green_excess, latest_detection.note,
            statFrames, statModelHits, statVerified, statRejected, statTooDark);
    } else {
        snprintf(json, sizeof(json),
            "{\"detected\":false,\"frame\":{\"w\":%d,\"h\":%d,\"cx\":%d,\"cy\":%d},\"command\":\"%s\","
            "\"locked\":false,\"note\":\"%s\","
            "\"stats\":{\"frames\":%u,\"model_hits\":%u,\"verified\":%u,\"rejected\":%u,\"too_dark\":%u}}",
            FRAME_WIDTH, FRAME_HEIGHT, FRAME_CENTER_X, FRAME_CENTER_Y,
            latest_detection.command, latest_detection.note,
            statFrames, statModelHits, statVerified, statRejected, statTooDark);
    }

    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

/**
 * @brief   Serve viewer HTML page
 *
 * @param   req  HTTP request
 * @retval  ESP_OK if successful
 */
esp_err_t viewer_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, VIEWER_HTML, strlen(VIEWER_HTML));
}

/**
 * @brief   Reset goal state endpoint
 *
 * @param   req  HTTP request
 * @retval  ESP_OK if successful
 */
void resetGoalState(void) {
    goalReached = false;
    lastBodyH = 0; arriveStreak = 0; pendingGoal = false; lastLime = 0; maxLime = 0;
    centeredCount = 0;
    slowCount = 0;
    lockedOn = false;
    verifiedStreak = 0;
    verifierOnlyStreak = 0;
    lastTinX = lastTinY = -1;
}

// /run?start=1 starts a run (see RUN MODE above); &limit=SECONDS changes the time
// limit for that run (10..900). /run alone reports the state and the last result.
// /runframe lists the pictures kept from the last run; /runframe?i=N sends picture N
// (0 = oldest kept). "frame" matches the first field of the rover's /detlog lines.
esp_err_t runframe_handler(httpd_req_t *req) {
    char q[24] = {0}, v[8] = {0};
    const uint32_t kept = runPicCount < RUNPIC_SLOTS ? runPicCount : RUNPIC_SLOTS;
    const uint32_t first = runPicCount - kept;
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK && httpd_query_key_value(q, "i", v, sizeof(v)) == ESP_OK) {
        const uint32_t i = (uint32_t)atoi(v);
        if (i >= kept || !runPicData || runMode) return httpd_resp_send_404(req);
        const uint32_t slot = (first + i) % RUNPIC_SLOTS;
        char h[16]; snprintf(h, sizeof(h), "%u", (unsigned)runPics[slot].frame);
        httpd_resp_set_type(req, "image/jpeg");
        httpd_resp_set_hdr(req, "X-Frame", h);
        return httpd_resp_send(req, (const char *)runPicData + (size_t)slot * RUNPIC_MAX, runPics[slot].len);
    }
    String out = "{\"kept\":" + String(kept) + ",\"frames\":[";
    for (uint32_t i = 0; i < kept; i++) {
        const uint32_t slot = (first + i) % RUNPIC_SLOTS;
        out += String(i ? "," : "") + "[" + String(runPics[slot].frame) + "," + String(runPics[slot].ms) + "]";
    }
    out += "]}";
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, out.c_str(), out.length());
}
esp_err_t run_handler(httpd_req_t *req) {
    char q[48] = {0}, v[8] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
        httpd_query_key_value(q, "start", v, sizeof(v)) == ESP_OK && v[0] == '1' && !wifiIsOff && !wifiOffAtMs) {
        wifiOffSeconds = RUN_LIMIT_S;
        if (httpd_query_key_value(q, "limit", v, sizeof(v)) == ESP_OK) wifiOffSeconds = constrain(atoi(v), 10, 900);
        runKeepAll = httpd_query_key_value(q, "keepall", v, sizeof(v)) == ESP_OK && v[0] == '1';
        runMode = true; wifiOffRun = true;
        wifiOffAtMs = millis() + 700;              // after this answer has gone out
    }
    char out[160];
    snprintf(out, sizeof(out), "{\"running\":%s,\"starting\":%s,\"limit_s\":%u,\"last_result\":\"%s\",\"last_seconds\":%u}",
             runMode && wifiIsOff ? "true" : "false", runMode && !wifiIsOff ? "true" : "false",
             runMode ? wifiOffSeconds : RUN_LIMIT_S, runLastResult, runLastSeconds);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, out, strlen(out));
}

esp_err_t reset_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    resetGoalState();
    Serial.println("*** GOAL RESET - RESUMING SEARCH ***");

    const char* response = "{\"status\":\"ok\",\"message\":\"Goal reset, resuming search\"}";
    return httpd_resp_send(req, response, HTTPD_RESP_USE_STRLEN);
}

/**
 * @brief   Start HTTP stream server
 *
 * @retval  true if server started successfully
 */
// /wifi?tx=N sets the radio's transmit power (N in 0.25 dBm steps, 8..78) and
// /wifi?proto=b|bg|bgn picks the WiFi standard; /wifi alone reports both. For
// finding out why the camera's link drops; a restart puts the defaults back.
static esp_err_t wifi_handler(httpd_req_t *req) {
    char q[64], v[12];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        if (httpd_query_key_value(q, "tx", v, sizeof(v)) == ESP_OK) esp_wifi_set_max_tx_power(constrain(atoi(v), 8, 78));
        if (httpd_query_key_value(q, "proto", v, sizeof(v)) == ESP_OK) {
            uint8_t m = WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N;
            if (!strcmp(v, "b")) m = WIFI_PROTOCOL_11B;
            if (!strcmp(v, "bg")) m = WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G;
            esp_wifi_set_protocol(WIFI_IF_STA, m);
        }
        if (httpd_query_key_value(q, "off", v, sizeof(v)) == ESP_OK) {   // /wifi?off=120&run=1
            wifiOffSeconds = constrain(atoi(v), 5, 600);
            char rv[4] = {0};
            wifiOffRun = httpd_query_key_value(q, "run", rv, sizeof(rv)) == ESP_OK && rv[0] == '1';
            wifiOffAtMs = millis() + 700;                                  // after this answer has gone out
        }
    }
    int8_t tx = 0; uint8_t proto = 0;
    esp_wifi_get_max_tx_power(&tx); esp_wifi_get_protocol(WIFI_IF_STA, &proto);
    char out[96];
    snprintf(out, sizeof(out), "{\"tx\":%d,\"proto\":%d,\"rssi\":%d,\"channel\":%d}", tx, proto, WiFi.RSSI(), WiFi.channel());
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, out, strlen(out));
}

bool startStreamServer(void) {
    // Port 80: viewer, JSON and single photos. Port 81: the MJPEG stream only.
    // Each esp_http_server instance serves one request at a time, so an open
    // stream on the same port would block /detection and /capture.
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.ctrl_port = 32768;
    config.max_uri_handlers = 12;
    config.stack_size = 8192;

    httpd_uri_t detection_uri = { .uri = "/detection", .method = HTTP_GET, .handler = detection_handler, .user_ctx = NULL };
    httpd_uri_t viewer_uri    = { .uri = "/",          .method = HTTP_GET, .handler = viewer_handler,    .user_ctx = NULL };
    httpd_uri_t reset_uri     = { .uri = "/reset",     .method = HTTP_GET, .handler = reset_handler,     .user_ctx = NULL };
    httpd_uri_t pause_uri     = { .uri = "/pause",     .method = HTTP_GET, .handler = pause_handler,     .user_ctx = NULL };
    httpd_uri_t capture_uri   = { .uri = "/capture",   .method = HTTP_GET, .handler = capture_handler,   .user_ctx = NULL };
    httpd_uri_t run_uri       = { .uri = "/run",       .method = HTTP_GET, .handler = run_handler,       .user_ctx = NULL };
    httpd_uri_t wifi_uri      = { .uri = "/wifi",      .method = HTTP_GET, .handler = wifi_handler,      .user_ctx = NULL };
    httpd_uri_t health_uri    = { .uri = "/health",    .method = HTTP_GET, .handler = health_handler,    .user_ctx = NULL };
    httpd_uri_t stream_uri    = { .uri = "/stream",    .method = HTTP_GET, .handler = stream_handler,    .user_ctx = NULL };

    Serial.println("Starting web server on port 80, stream on port 81");
    if (httpd_start(&camera_httpd, &config) != ESP_OK) {
        Serial.println("Failed to start web server");
        return false;
    }
    httpd_register_uri_handler(camera_httpd, &detection_uri);
    httpd_register_uri_handler(camera_httpd, &viewer_uri);
    httpd_register_uri_handler(camera_httpd, &reset_uri);
    httpd_register_uri_handler(camera_httpd, &capture_uri);
    httpd_register_uri_handler(camera_httpd, &pause_uri);
    httpd_register_uri_handler(camera_httpd, &health_uri);
    httpd_register_uri_handler(camera_httpd, &wifi_uri);
    httpd_register_uri_handler(camera_httpd, &run_uri);
    httpd_uri_t runframe_uri  = { .uri = "/runframe",  .method = HTTP_GET, .handler = runframe_handler,  .user_ctx = NULL };
    httpd_register_uri_handler(camera_httpd, &runframe_uri);

    config.server_port = 81;
    config.ctrl_port = 32769;
    if (httpd_start(&stream_httpd, &config) != ESP_OK) {
        Serial.println("Failed to start stream server");
        return false;
    }
    httpd_register_uri_handler(stream_httpd, &stream_uri);
    Serial.println("Endpoints: / (viewer), /detection, /capture, /pause, /reset  |  :81/stream");
    return true;
}

/**
 * @brief   /pause?on=1 stops detection (and so all commands to the rover);
 *          /pause?on=0 resumes. Plain /pause just reports the state.
 */
esp_err_t pause_handler(httpd_req_t *req) {
    char q[16] = {0}, v[4] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
        httpd_query_key_value(q, "on", v, sizeof(v)) == ESP_OK) {
        inferencePaused = (v[0] == '1');
        prefs.putBool("paused", inferencePaused);
        Serial.printf("Detection %s\n", inferencePaused ? "PAUSED (capture mode)" : "RESUMED");
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    const char *r = inferencePaused ? "{\"paused\":true}" : "{\"paused\":false}";
    return httpd_resp_send(req, r, HTTPD_RESP_USE_STRLEN);
}

/**
 * @brief   Everything the camera board knows about its own state, as JSON.
 *          tools/doctor.py reads this.
 */
esp_err_t health_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    unsigned long now = millis();
    char json[800];
    snprintf(json, sizeof(json),
        "{\"device\":\"camera\",\"name\":\"%s\",\"firmware\":\"" __DATE__ " " __TIME__ "\","
        "\"uptime_s\":%lu,\"reset_reason\":\"%s\",\"boot_count\":%u,\"brownout_count\":%u,"
        "\"wifi\":{\"connected\":true,\"ip\":\"%s\",\"rssi\":%d},"
        "\"heap\":{\"free\":%u,\"min_free\":%u,\"psram_free\":%u},"
        "\"camera\":{\"ok\":%s,\"capture_failures\":%u},"
        "\"state\":{\"paused\":%s,\"target\":\"%s\",\"frames\":%u},"
        "\"rover_link\":{\"tx_pin\":14,\"heartbeats_sent\":%u,\"commands_sent\":%u,"
        "\"last_command\":\"%s\",\"last_command_age_ms\":%ld}}",
        CAM_NAME, now / 1000, resetReasonName(resetReason), bootCount, brownoutCount,
        WiFi.localIP().toString().c_str(), WiFi.RSSI(),
        ESP.getFreeHeap(), ESP.getMinFreeHeap(), ESP.getFreePsram(),
        is_initialised ? "true" : "false", statCaptureFail,
        inferencePaused ? "true" : "false", TARGET_LABEL, statFrames,
        linkSeq, linkCommandsSent,
        linkLastCommand, linkLastCommandMs ? (long)(now - linkLastCommandMs) : -1L);
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

/**
 * @brief   One full-resolution JPEG, straight from the camera (for training data).
 *          X-Detection header carries the current target lock state.
 */
esp_err_t capture_handler(httpd_req_t *req) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    char ts[24];
    snprintf(ts, sizeof(ts), "%lu", (unsigned long)millis());
    httpd_resp_set_hdr(req, "X-Uptime-Ms", ts);
    esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    return res;
}

/**
 * @brief   Setup image sensor & start streaming
 *
 * @retval  false if initialisation failed
 */
bool ei_camera_init(void) {

    if (is_initialised) return true;

    //initialize the camera
    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
      Serial.printf("Camera init failed with error 0x%x\n", err);
      return false;
    }

    sensor_t * s = esp_camera_sensor_get();
    // initial sensors are flipped vertically and colors are a bit saturated
    if (s->id.PID == OV3660_PID) {
      s->set_vflip(s, 1); // flip it back
      s->set_brightness(s, 1); // up the brightness just a bit
      s->set_saturation(s, 0); // lower the saturation
    }
#if CAM_ROTATE_180
    // camera is mounted upside down on this rover: rotate the image 180 degrees.
    // This OV2640 driver starts with vflip already on, so 0 here flips it back.
    s->set_vflip(s, 0);
    s->set_hmirror(s, 1);
#endif

    is_initialised = true;
    return true;
}

/**
 * @brief      Stop streaming of sensor data
 */
void ei_camera_deinit(void) {

    //deinitialize the camera
    esp_err_t err = esp_camera_deinit();

    if (err != ESP_OK)
    {
        ei_printf("Camera deinit failed\n");
        return;
    }

    is_initialised = false;
    return;
}


/**
 * @brief      Capture, rescale and crop image
 *
 * @param[in]  img_width     width of output image
 * @param[in]  img_height    height of output image
 * @param[in]  out_buf       pointer to store output image, NULL may be used
 *                           if ei_camera_frame_buffer is to be used for capture and resize/cropping.
 *
 * @retval     false if not initialised, image captured, rescaled or cropped failed
 *
 */
bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf) {
    bool do_resize = false;

    if (!is_initialised) {
        ei_printf("ERR: Camera is not initialized\r\n");
        return false;
    }

    camera_fb_t *fb = esp_camera_fb_get();

    if (!fb) {
        ei_printf("Camera capture failed\n");
        statCaptureFail++;
        return false;
    }

   // Pictures taken while the rover has seen nothing for a long time are not kept
   // (a long search, or standing still after STOP, would push out the useful ones).
   if (runMode && wifiIsOff && runPicData && fb->len <= RUNPIC_MAX && (runKeepAll || noDetectionCount <= 6)) {
       const uint32_t slot = runPicCount % RUNPIC_SLOTS;
       memcpy(runPicData + (size_t)slot * RUNPIC_MAX, fb->buf, fb->len);
       runPics[slot].frame = detFrame; runPics[slot].ms = millis() - runStartMs; runPics[slot].len = fb->len;
       curPicIdx = (int32_t)runPicCount;
       runPicCount++;
   } else curPicIdx = -1;
   bool converted = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, snapshot_buf);

   esp_camera_fb_return(fb);

   if(!converted){
       ei_printf("Conversion failed\n");
       return false;
   }

    if ((img_width != EI_CAMERA_RAW_FRAME_BUFFER_COLS)
        || (img_height != EI_CAMERA_RAW_FRAME_BUFFER_ROWS)) {
        do_resize = true;
    }

    if (do_resize) {
        // out_buf (snapshot_buf) stays untouched; the shrunken copy goes to model_buf
        ei::image::processing::crop_and_interpolate_rgb888(
        out_buf,
        EI_CAMERA_RAW_FRAME_BUFFER_COLS,
        EI_CAMERA_RAW_FRAME_BUFFER_ROWS,
        model_buf,
        img_width,
        img_height);
    } else {
        memcpy(model_buf, out_buf, img_width * img_height * 3);
    }

    return true;
}

static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr)
{
    // we already have a RGB888 buffer, so recalculate offset into pixel index
    size_t pixel_ix = offset * 3;
    size_t pixels_left = length;
    size_t out_ptr_ix = 0;

    while (pixels_left != 0) {
        // Swap BGR to RGB here
        // due to https://github.com/espressif/esp32-camera/issues/379
        out_ptr[out_ptr_ix] = (model_buf[pixel_ix + 2] << 16) + (model_buf[pixel_ix + 1] << 8) + model_buf[pixel_ix];

        // go to the next pixel
        out_ptr_ix++;
        pixel_ix+=3;
        pixels_left--;
    }
    // and done!
    return 0;
}

#if !defined(EI_CLASSIFIER_SENSOR) || EI_CLASSIFIER_SENSOR != EI_CLASSIFIER_SENSOR_CAMERA
#error "Invalid model for current sensor"
#endif
