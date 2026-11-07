/*
ESP32-S3 UWB AUTONOMOUS ROVER - standalone web build
The tag is now mounted on a 2-wheel rover. Open the website, type a destination
(or click the map to fill it in) and press SET DESTINATION & START (or Enter) -
the rover starts moving at once and drives to it in a straight line.
Built for a 4-wheel skid-steer rover: the two LEFT motors share one driver
channel and the two RIGHT motors share the other.
Adds to the previous tag sketch: motor driver code, a navigation state machine,
destination/STOP/test-drive controls on the web page, and rover settings saved
in flash. UWB, anchors and the position solver are unchanged.
The tag board's OLED shows rover state, IP address and X/Y (cm).
Motor pins are defined at the top of the ROVER section (M_L_IN1 ... M_R_PWM):
GPIO 5, 6, 7, 8, 9, 10 - all on the same header side of the board.

ORIGINAL NOTES:
For ESP32S3 UWB AT Demo - STANDALONE WEB BUILD
Tag hosts its own website + does its own position math. No laptop/server.py
needed at runtime - any device on the same WiFi can browse straight to this
board.

WHAT THIS REPLACES AND WHY:
Previously the tag sent raw distances over UDP to server.py running on a
laptop, which did the filtering/calibration/solve and served the webpage +
pushed live updates via Socket.IO. That meant the website was only reachable
at whatever private IP the laptop happened to have, and the laptop had to
stay running.

Here the SAME logic (median filter -> calibration offset -> slant
correction -> closed-form least-squares solve -> bounding clamp) runs on
the ESP32 itself the instant it parses an AT+RANGE line, and the result is
pushed straight to any connected browser over a native WebSocket. The page
itself is embedded in flash (PROGMEM) so there's no filesystem-upload step.
Anchor coordinates/calibration are saved to the ESP32's own flash
(Preferences/NVS) so they survive a reboot.

ANCHOR ROLE-SWITCH RELIABILITY (v2, see esp32s3_anchor_survey.ino for the anchor-side fix)
  Anchors were intermittently "going to sleep" (silently stuck, not ranging)
  after a survey, any anchor, at any time a survey ran - including the
  automatic one this file triggers the first time all 4 anchors are seen
  (see autoSurveyTried below). Root cause was on the ANCHOR side: it trusted
  a fixed 500 ms delay after AT+RESTART instead of confirming the module
  actually came back, so a slow reboot or a corrupted AT command left that
  anchor wedged in whatever role it last had. Fixed there; SVY_TIMEOUT_MS
  here raised to 35 s to match the anchor's now slower-but-verified handshake.

AUTO-DETECT ANCHOR POSITIONS (added on top of the above):
Anchor X/Y no longer has to be typed in. Instead, on demand (button on the
web page, or automatically the first time all 4 anchors are seen and the
rover has never been configured), the tag asks each anchor in turn, over
WiFi, to briefly become a SECOND "tag" on the UWB network and range against
the other 3 anchors (see esp32s3_anchor_survey.ino - the anchors DO need new
firmware for this, unlike before). That gives a full anchor-to-anchor
distance matrix, which seeds an initial layout using the exact same
trilateration math already used for the tag's own position
(solvePositionLinear), then refines it with a small joint least-squares
pass over all 6 pairwise distances at once (refineAnchorsLeastSquares) -
see bootstrapAnchorsFromSurvey() for the full explanation of why the
refinement step matters. Anchor HEIGHT (z)
and the tag height still have to be typed in - no ranging data can recover
those, since they only ever appear via the slant-range correction, not the
2D anchor-to-anchor distance. Movement is handled the same way: the rover
watches its own position-solve residual, and if it stays elevated for a
while, flags "anchors may have moved" and offers a one-click re-survey
(see checkAnchorHealth()) rather than resurveying on a fixed timer - see
the top-of-file note in esp32s3_anchor_survey.ino about why frequent,
unconditional re-surveys are avoided (flash-write wear + ~15-20s of network
disruption per anchor).

The four ANCHOR boards DO need new firmware now (esp32s3_anchor_survey.ino) -
they join WiFi so the tag can ask them to briefly range each other. Outside
of a survey they behave exactly as before (UWB_TAG_COUNT is now 2, not 1 -
see that file's header for why).

MPU6050 HEADING SENSOR (optional but recommended - lets the rover turn
until it is really facing the destination instead of turning for a
guessed time):
  MPU6050 VCC -> 3V3,  GND -> GND,  SDA -> GPIO 41,  SCL -> GPIO 42
  AD0 -> GPIO 40 (this pin is driven LOW in code to act as AD0's ground,
  since no spare GND pad was free - see AD0_PIN below). This sets the
  I2C address to 0x68.
  Mount it FLAT (chip face up), firmly fixed to the chassis, away from
  the motors and motor wires. Keep the rover still for the first second
  after power-up (the gyro zero point is measured then).
  If the MPU6050 is not found, the sketch falls back to the old timed turn.

BATTERY LEVEL (v3-14) - the web page shows the pack charge next to the title.
  Pack: 4 x Li-ion 3.7 V cells in series (shown as 0 % at about 13.2 V and 100 % at 16.8 V).
  The ADC pin must NEVER see more than 3.3 V, so a 100 k / 20 k divider is used
  (pack voltage / 6  ->  max 2.8 V at the pin), plus a 100 nF capacitor to steady the reading:

      Pack (+) ----[ R1 = 100 k ]----+----[ R2 = 20 k ]---- GND
                                     |
                                     +---- BATT_ADC_PIN (GPIO 4, see below)
                                     |
                                   [ C = 100 nF ]
                                     |
                                    GND

  Pack (-), the buck converter GND and the ESP32-S3 GND must all be joined (common ground).
  Connect R1 to the pack (+) BEFORE the buck converter, not to the 5 V side.
  GPIO 21 has NO analog input on the ESP32-S3, so the sketch uses GPIO 4 (ADC1, free,
  does not clash with WiFi). Change BATT_ADC_PIN below only to another ADC1 pin (GPIO 1-4;
  GPIO 5-10 are the motors, and ADC2 pins 11-20 do not work reliably while WiFi is on).
  The reading is held while the motors run (the pack voltage sags under load).

LIBRARIES YOU NEED (Library Manager, exact names):
  - "ESP Async WebServer" (ESP32Async)
  - "Async TCP"           (ESP32Async)
  - "ArduinoJson"          v7.x (v7.4.3 tested) - uses v7 syntax (JsonDocument, .to<T>())
  - Preferences, ESPmDNS and HTTPClient ship with the ESP32 core, no install needed

-----------------------------------------------------------------
BEFORE UPLOADING, EDIT THESE:
  1. ssid / password  -> your WiFi
-----------------------------------------------------------------
*/

#define UWB_INDEX 0
#define TAG
#define UWB_TAG_COUNT 2      // was 1 - slot 1 is reserved for whichever anchor is surveying
#define SURVEY_TAG_INDEX 1   // must match esp32s3_anchor_survey.ino's SURVEY_TAG_INDEX
#define DEBUG_SERIAL 0       // 1 only while a serial monitor is attached

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <HTTPClient.h>

// ---- EDIT THESE ----
const char *ssid = "YOUR_WIFI_SSID";
const char *password = "YOUR_WIFI_PASSWORD";
// ---------------------

#define SERIAL_LOG Serial
#define SERIAL_AT mySerial2
HardwareSerial SERIAL_AT(2);

#define RESET 16
#define IO_RXD2 18
#define IO_TXD2 17
#define I2C_SDA 39      // OLED bus (Wire) - confirmed by I2C scan: OLED answers at 0x3C on SDA=39 / SCL=38
#define I2C_SCL 38
#define IMU_SDA 41      // MPU6050 has its OWN I2C bus (Wire1) on these pins
#define IMU_SCL 42
#define AD0_PIN 40      // driven LOW at boot to act as MPU6050 AD0's ground pin (address 0x68)

Adafruit_SSD1306 display(128, 64, &Wire, -1);

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
Preferences prefs;
String pendingBody;

/* ================== Anchor model + persistence ================== */

// v3-6: FIXED HEIGHTS in cm above the floor. The auto survey only finds X/Y, so these are applied to every
// anchor (and the tag) automatically when a survey completes. EDIT THESE TWO NUMBERS TO YOUR REAL SETUP.
const float ANCHOR_Z_CM     = 135.0f;   // <-- height of the anchors above the ground (all 4 are at the same height)
const float TAG_HEIGHT_CM   = 10.0f;    // <-- height of the tag (on the rover) above the ground

struct AnchorCfg { String name; float x, y, z, cal; };
AnchorCfg anchors[4] = {
  {"A0", 0,   0,   ANCHOR_Z_CM, 0},
  {"A1", 0, 0,   ANCHOR_Z_CM, 0},
  {"A2", 0, 0, ANCHOR_Z_CM, 0},
  {"A3", 0,   0, ANCHOR_Z_CM, 0},
};
float tagHeightCm = TAG_HEIGHT_CM;
bool anchorsConfigured = false;   // false until the user presses Apply on the web page (saved in flash)

void loadPrefsOrDefaults() {
  prefs.begin("uwbcfg", true);
  if (prefs.isKey("ord0_name")) {
    for (int i = 0; i < 4; i++) {
      String base = "ord" + String(i) + "_";
      anchors[i].name = prefs.getString((base + "name").c_str(), anchors[i].name);
      anchors[i].x    = prefs.getFloat((base + "x").c_str(), anchors[i].x);
      anchors[i].y    = prefs.getFloat((base + "y").c_str(), anchors[i].y);
      anchors[i].z    = prefs.getFloat((base + "z").c_str(), anchors[i].z);
      anchors[i].cal  = prefs.getFloat((base + "cal").c_str(), anchors[i].cal);
    }
    tagHeightCm = prefs.getFloat("tagHeight", tagHeightCm);
    anchorsConfigured = prefs.getBool("cfgd", true);   // older saves without the flag count as configured
  }
  prefs.end();
}

void savePrefs() {
  prefs.begin("uwbcfg", false);
  for (int i = 0; i < 4; i++) {
    String base = "ord" + String(i) + "_";
    prefs.putString((base + "name").c_str(), anchors[i].name);
    prefs.putFloat((base + "x").c_str(), anchors[i].x);
    prefs.putFloat((base + "y").c_str(), anchors[i].y);
    prefs.putFloat((base + "z").c_str(), anchors[i].z);
    prefs.putFloat((base + "cal").c_str(), anchors[i].cal);
  }
  prefs.putFloat("tagHeight", tagHeightCm);
  prefs.putBool("cfgd", anchorsConfigured);
  prefs.end();
}

AnchorCfg* findAnchorByUwbId(int uwbId) {
  String target = "A" + String(uwbId);
  for (int i = 0; i < 4; i++) if (anchors[i].name == target) return &anchors[i];
  return nullptr;
}

#if DEBUG_SERIAL
  #define RLOG(...) SERIAL_LOG.printf(__VA_ARGS__)
#else
  #define RLOG(...)
#endif

/* ================== AUTO-SURVEY: anchor-to-anchor distance matrix + solve ================== */
/* HOW THIS WORKS (see the header comment for the full picture):
   1. For each anchor k = 0..3 in turn: GET http://uwbanchorK.local/survey.
      That anchor becomes a second tag for ~5s, ranges the other 3 anchors,
      then POSTs its 3 distances back to /anchor_survey_result on this board.
   2. Once all 4 have reported (or timed out), average each pair's two
      measurements (A0->A1 measured both when A0 surveyed and when A1 did)
      into a clean 4x4 distance matrix - all 6 unique pairwise distances.
   3. Solve positions with a fixed convention so the numbers are repeatable:
        A0 = (0,0)                          <- origin
        A1 = (dist(A0,A1), 0)                <- fixes the +X direction
      A2/A3 get an initial guess from the direct geometric solve (A2 by
      triangulating from A0+A1; A3 by trilaterating from A0+A1+A2, reusing
      solvePositionLinear() - the exact same trilateration used for the
      tag's own position), THEN that whole layout is refined by a joint
      least-squares pass (refineAnchorsLeastSquares) that uses ALL 6
      pairwise distances at once, not just the 3 each anchor happened to
      be placed from. This matters because the direct solve only ever uses
      3 of the 6 distances per anchor and lets ranging noise in the early
      placements (A0-A1, A0-A2, A1-A2) compound forward into A3 with no way
      to correct itself; the least-squares pass instead finds the layout
      that best satisfies every measured distance simultaneously, which is
      noticeably more accurate whenever the raw ranging has real noise in
      it (it always does) - the direct solve is kept only as the starting
      guess the refinement needs.
   Existing anchor Z (height) and cal offset are left exactly as the user
   set them (or their defaults) - only X/Y are overwritten by a survey. */

// Set an entry to that anchor's fixed IP (e.g. "192.168.1.51") to skip mDNS entirely for
// that anchor. RECOMMENDED: an mDNS ("...local") lookup that silently fails is the most
// likely reason a "GET /survey" or its "POST /anchor_survey_result" never arrives, which
// is what "Survey failed - not enough anchors reported in" actually means - not that the
// anchor itself failed. A DHCP reservation per board + filling these in removes that
// failure mode outright. Leave "" to keep using uwbanchorK.local.
const char* ANCHOR_IP_FALLBACK[4] = { "", "", "", "" };

// v3.1: FIX for anchor-to-anchor distances reading a fixed amount too long.
// Tag<->anchor ranging already corrects for the module's systematic UWB
// ranging bias (see "calibrated = filtered - a->cal" below) before using a
// distance for anything. The anchor-to-anchor survey path never did that -
// svyReceiveResult() was feeding the raw "range:(...)" number straight into
// svyMatrix, so the same bias that "cal" exists to remove flowed straight
// through into the solved anchor X/Y positions, and from there into the
// grid distances shown on the website (fillAnchorsDoc() just does hypot()
// on those positions) - a fixed amount too long, every survey, every pair.
// This is a single global offset rather than a per-anchor one because the
// bias here comes from TWO radios (whichever anchor is surveying + the
// anchor it's ranging against), not one - so it doesn't map cleanly onto
// the existing per-anchor tag-ranging "cal" values.
// HOW TO TUNE: tape two anchors down at a known, measured distance apart,
// run a survey, and check the grid distance the website reports for that
// pair against the tape measurement. Adjust this constant by the
// difference (reported - actual) and re-survey to confirm it lands close
// to 0. Repeat with another pair if you want to sanity-check it holds
// across the board - if pairs disagree by more than a few cm from each
// other, the bias isn't perfectly uniform across your 4 modules and you
// may want a per-pair table instead (ask if you want that version).
#define ANCHOR_SURVEY_OFFSET_CM 25.0f

enum SurveyState { SVY_IDLE, SVY_REQUEST_SENT, SVY_WAIT_RESULT, SVY_SOLVE, SVY_DONE, SVY_FAILED };
SurveyState svyState = SVY_IDLE;
int svyCurrent = -1;                 // which anchor (0..3) is currently being surveyed
bool svyGotResult[4] = {false,false,false,false};
float svyMatrix[4][4];               // svyMatrix[i][j] = distance A_i <-> A_j, -1 if unknown
unsigned long svyRequestMs = 0;
const unsigned long SVY_TIMEOUT_MS = 35000;   // give up on ONE ATTEMPT at one anchor after this long
// v2: raised from 20000. A role switch on the anchor side now verifies the module
// actually came back (instead of trusting a fixed delay - see esp32s3_anchor_survey.ino's
// "ROLE-SWITCH RELIABILITY FIX"), which is slower but far more reliable; ~17 s per anchor
// is now typical, and this leaves headroom for one retry before this tag gives up on it.
int svyAttempts[4] = {0, 0, 0, 0};
const int SVY_MAX_ATTEMPTS_PER_ANCHOR = 3;   // v3: retry ONE anchor this many times before skipping it for this pass
int svyFullRetries = 0;
const int SVY_MAX_FULL_RETRIES = 2;          // v3: if the matrix still ends up incomplete, redo the WHOLE survey this many times
String svyMsg = "Not started";
String svyRetryReason = "";   // v3-9: why the previous full pass was thrown away; shown on the page as "Reattempting ..."

void svyResetMatrix() {
  for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) svyMatrix[i][j] = (i == j) ? 0 : -1;
}

// v3-9: plain-words reason why a pass ended with an incomplete distance table. Must be called
// BEFORE beginSurveyPass() (which clears svyGotResult[] and svyMatrix[]).
String svyBuildFailReason() {
  String r = "";
  for (int i = 0; i < 4; i++) if (!svyGotResult[i]) {
    if (r.length()) r += "; ";
    r += "A" + String(i) + " did not respond after " + String(SVY_MAX_ATTEMPTS_PER_ANCHOR) + " tries";
  }
  for (int i = 0; i < 4; i++) for (int j = i + 1; j < 4; j++) if (svyMatrix[i][j] <= 0) {
    if (r.length()) r += "; ";
    r += "no distance measured between A" + String(i) + " and A" + String(j);
  }
  if (r.length() == 0) r = "the anchor layout could not be solved from the measured distances";
  return r;
}

// One pass over all 4 anchors. Called by startAnchorSurvey() (fresh survey) and again by
// surveyTick() itself (v3) if a pass finishes with gaps in the matrix - so a single lost
// request no longer fails the whole survey, it costs time instead (see the header note).
void beginSurveyPass() {
  svyResetMatrix();
  for (int i = 0; i < 4; i++) { svyGotResult[i] = false; svyAttempts[i] = 0; }
  svyCurrent = -1;
  svyState = SVY_REQUEST_SENT;   // surveyTick() below advances svyCurrent to 0 immediately
  svyMsg = svyFullRetries > 0 ? ("Starting survey (retry " + String(svyFullRetries) + "/" + String(SVY_MAX_FULL_RETRIES) + ")") : "Starting survey";
}

void startAnchorSurvey() {
  if (svyState != SVY_IDLE && svyState != SVY_DONE && svyState != SVY_FAILED) return;
  if (roverActive()) { svyMsg = "Rover is mid-mission - survey postponed until it stops/arrives"; return; }
  svyFullRetries = 0;
  svyRetryReason = "";
  beginSurveyPass();
}

// Fires the "become a tag" request at one anchor. Short, one-shot HTTP GET -
// the real work happens on the anchor and reports back asynchronously via POST.
void svyRequestAnchor(int k) {
  HTTPClient http;
  String fb = ANCHOR_IP_FALLBACK[k];
  String url = fb.length() > 0 ? ("http://" + fb + "/survey") : ("http://uwbanchor" + String(k) + ".local/survey");
  http.setConnectTimeout(3000);
  http.begin(url);
  int code = http.GET();
  http.end();
  RLOG("[survey] requested A%d (attempt %d), http=%d\n", k, svyAttempts[k] + 1, code);
  svyRequestMs = millis();
  svyMsg = "Waiting on A" + String(k) + (svyAttempts[k] > 0 ? (" (attempt " + String(svyAttempts[k] + 1) + "/" + String(SVY_MAX_ATTEMPTS_PER_ANCHOR) + ")") : "") + "...";
}

// Called from POST /anchor_survey_result once an anchor reports in. Each
// pair gets measured from both sides (once when each anchor surveys) -
// average them together for a steadier final distance.
void svyReceiveResult(int fromIdx, float d[4]) {
  for (int j = 0; j < 4; j++) {
    if (j == fromIdx || d[j] <= 0) continue;
    // Correct the same systematic ranging bias tag<->anchor ranging already
    // removes via "cal" - see ANCHOR_SURVEY_OFFSET_CM above. Clamp at 0 so a
    // short, noisy raw reading can't go negative after subtraction.
    float dc = d[j] - ANCHOR_SURVEY_OFFSET_CM;
    if (dc < 0) dc = 0;
    if (svyMatrix[fromIdx][j] > 0) {
      float avg = (svyMatrix[fromIdx][j] + dc) / 2.0f;
      svyMatrix[fromIdx][j] = avg; svyMatrix[j][fromIdx] = avg;
    } else {
      svyMatrix[fromIdx][j] = dc; svyMatrix[j][fromIdx] = dc;
    }
  }
  svyGotResult[fromIdx] = true;
}

// Places a point from two known reference points + 2 distances (law of
// cosines). Two mirror solutions exist; +side is picked as the fixed
// convention (see the header comment above). Used only to build the
// INITIAL guess the least-squares refinement below starts from.
bool triangulateFromTwo(float x0, float y0, float x1, float y1, float d0, float d1, float &outX, float &outY) {
  float dx = x1 - x0, dy = y1 - y0;
  float d = hypot(dx, dy);
  if (d < 1e-3) return false;
  float a = (d0*d0 - d1*d1 + d*d) / (2*d);
  float h2 = d0*d0 - a*a;
  if (h2 < 0) h2 = 0;             // slightly inconsistent distances - clamp instead of failing
  float h = sqrt(h2);
  float mx = x0 + a*dx/d, my = y0 + a*dy/d;
  outX = mx - h*dy/d;             // "+" side of the perpendicular - fixes the +Y convention
  outY = my + h*dx/d;
  return true;
}

/* ---- Joint least-squares refinement over all 6 pairwise distances ----
   Unknowns: th[5] = {x1, x2, y2, x3, y3} - A0 is fixed at the origin and
   A1 is fixed on the +X axis (y=0) by convention, so those aren't free
   parameters; that leaves 5 unknowns for 3 more (x,y) positions minus the
   1 constraint already baked into A1. 6 measured distances go in, so the
   problem is over-determined by 1 - exactly the redundancy that lets
   least-squares average out noise instead of just satisfying 5 distances
   exactly and ignoring the 6th (which is what the direct geometric solve
   effectively does for the A0-A1/A0-A2/A1-A2 triangle).
   Solved with a small Gauss-Newton loop: linearize the 6 distance
   equations around the current guess (numeric derivatives - simplest to
   get right, and cheap since this runs a handful of times, once, right
   after a survey), solve the resulting 5x5 normal-equations system each
   iteration, and repeat until the update gets tiny. */

void svyResiduals(float th[5], float meas[6], float r[6]) {
  float x1 = th[0], x2 = th[1], y2 = th[2], x3 = th[3], y3 = th[4];
  r[0] = x1 - meas[0];                                              // A0-A1 (A1 constrained to y=0, x1>0)
  r[1] = sqrtf(x2*x2 + y2*y2) - meas[1];                             // A0-A2
  r[2] = sqrtf(x3*x3 + y3*y3) - meas[2];                             // A0-A3
  r[3] = sqrtf((x2-x1)*(x2-x1) + y2*y2) - meas[3];                   // A1-A2
  r[4] = sqrtf((x3-x1)*(x3-x1) + y3*y3) - meas[4];                   // A1-A3
  r[5] = sqrtf((x3-x2)*(x3-x2) + (y3-y2)*(y3-y2)) - meas[5];         // A2-A3
}

// Generic NxN Gaussian elimination with partial pivoting - solves A*x = b.
bool svySolveNxN(float A[5][5], float b[5], int n, float x[5]) {
  float M[5][6];
  for (int i = 0; i < n; i++) { for (int j = 0; j < n; j++) M[i][j] = A[i][j]; M[i][n] = b[i]; }
  for (int col = 0; col < n; col++) {
    int piv = col; float best = fabsf(M[col][col]);
    for (int r = col+1; r < n; r++) if (fabsf(M[r][col]) > best) { best = fabsf(M[r][col]); piv = r; }
    if (best < 1e-9f) return false;   // singular - degenerate anchor geometry (e.g. near-collinear)
    if (piv != col) for (int c = 0; c <= n; c++) { float t = M[col][c]; M[col][c] = M[piv][c]; M[piv][c] = t; }
    for (int r = 0; r < n; r++) {
      if (r == col) continue;
      float factor = M[r][col] / M[col][col];
      for (int c = col; c <= n; c++) M[r][c] -= factor * M[col][c];
    }
  }
  for (int i = 0; i < n; i++) x[i] = M[i][n] / M[i][i];
  return true;
}

bool refineAnchorsLeastSquares(float meas[6], float th[5]) {
  const float MATH_EPS = 0.01f;      // 0.1mm finite-difference step - plenty fine at cm/m scale
  const int MAX_ITERS = 20;
  for (int it = 0; it < MAX_ITERS; it++) {
    float r0[6]; svyResiduals(th, meas, r0);
    float J[6][5];
    for (int j = 0; j < 5; j++) {
      float thp[5]; for (int k = 0; k < 5; k++) thp[k] = th[k];
      thp[j] += MATH_EPS;
      float rp[6]; svyResiduals(thp, meas, rp);
      for (int k = 0; k < 6; k++) J[k][j] = (rp[k] - r0[k]) / MATH_EPS;
    }
    float JtJ[5][5], Jtr[5];
    for (int a = 0; a < 5; a++) {
      for (int b = 0; b < 5; b++) { float s = 0; for (int k = 0; k < 6; k++) s += J[k][a]*J[k][b]; JtJ[a][b] = s; }
      float s = 0; for (int k = 0; k < 6; k++) s += J[k][a]*r0[k]; Jtr[a] = -s;
    }
    float delta[5];
    if (!svySolveNxN(JtJ, Jtr, 5, delta)) return false;
    float maxDelta = 0;
    for (int k = 0; k < 5; k++) { th[k] += delta[k]; if (fabsf(delta[k]) > maxDelta) maxDelta = fabsf(delta[k]); }
    if (maxDelta < 0.001f) break;   // converged to sub-hundredth-of-a-mm - stop early
  }
  return true;
}

// Runs the whole bootstrap once every anchor has reported (or timed out).
// Returns true and fills out[0..3] on success.
bool bootstrapAnchorsFromSurvey(float outX[4], float outY[4]) {
  float d01 = svyMatrix[0][1], d02 = svyMatrix[0][2], d03 = svyMatrix[0][3];
  float d12 = svyMatrix[1][2], d13 = svyMatrix[1][3], d23 = svyMatrix[2][3];
  if (d01 <= 0 || d02 <= 0 || d03 <= 0 || d12 <= 0 || d13 <= 0 || d23 <= 0) return false;

  outX[0] = 0; outY[0] = 0;                 // A0 = origin
  outX[1] = d01; outY[1] = 0;               // A1 on +X axis

  if (!triangulateFromTwo(outX[0], outY[0], outX[1], outY[1], d02, d12, outX[2], outY[2])) return false;

  AnchorCfg refA = {"A0", outX[0], outY[0], 0, 0};
  AnchorCfg refB = {"A1", outX[1], outY[1], 0, 0};
  AnchorCfg refC = {"A2", outX[2], outY[2], 0, 0};
  AnchorCfg* refs[3] = {&refA, &refB, &refC};
  float dists[3] = {d03, d13, d23};
  float residual;
  if (!solvePositionLinear(refs, dists, 3, outX[3], outY[3], residual)) return false;

  // The above is the INITIAL GUESS only. Refine it with all 6 distances at once.
  float meas[6] = {d01, d02, d03, d12, d13, d23};
  float th[5] = {outX[1], outX[2], outY[2], outX[3], outY[3]};
  if (refineAnchorsLeastSquares(meas, th)) {
    outX[1] = th[0]; outX[2] = th[1]; outY[2] = th[2]; outX[3] = th[3]; outY[3] = th[4];
  }
  // If refinement fails (e.g. singular Jacobian from degenerate geometry),
  // outX/outY are left at the direct-solve guess computed above - never a
  // total failure just because the refinement step didn't converge.
  return true;
}


int distHistCount[4] = {0, 0, 0, 0};
int distHistIdx[4] = {0, 0, 0, 0};

// Drives the survey forward - call once per loop() pass.
// (distHistCount/distHistIdx are declared just above because this function
// resets them and needs them in scope at this point in the file.)
void surveyTick() {
  if (svyState == SVY_REQUEST_SENT) {
    svyCurrent++;
    if (svyCurrent > 3) { svyState = SVY_SOLVE; return; }
    svyRequestAnchor(svyCurrent);   // re-requesting an already-answered slot is harmless, just wasted time
    svyState = SVY_WAIT_RESULT;
  } else if (svyState == SVY_WAIT_RESULT) {
    if (svyGotResult[svyCurrent]) {
      svyState = SVY_REQUEST_SENT;   // move on to the next anchor
    } else if (millis() - svyRequestMs > SVY_TIMEOUT_MS) {
      svyAttempts[svyCurrent]++;
      if (svyAttempts[svyCurrent] < SVY_MAX_ATTEMPTS_PER_ANCHOR) {
        RLOG("[survey] A%d timed out, retrying (%d/%d)\n", svyCurrent, svyAttempts[svyCurrent] + 1, SVY_MAX_ATTEMPTS_PER_ANCHOR);
        svyRequestAnchor(svyCurrent);   // same anchor again - stay in SVY_WAIT_RESULT
      } else {
        RLOG("[survey] A%d did not respond after %d attempts - moving on\n", svyCurrent, SVY_MAX_ATTEMPTS_PER_ANCHOR);
        svyMsg = "A" + String(svyCurrent) + " did not respond after " + String(SVY_MAX_ATTEMPTS_PER_ANCHOR) + " tries - check it is powered and on WiFi";
        svyState = SVY_REQUEST_SENT;   // give up on this ONE anchor for this pass, keep going with the rest
      }
    }
  } else if (svyState == SVY_SOLVE) {
    float sx[4], sy[4];
    if (bootstrapAnchorsFromSurvey(sx, sy)) {
      for (int i = 0; i < 4; i++) { anchors[i].name = "A" + String(i); anchors[i].x = sx[i]; anchors[i].y = sy[i]; anchors[i].z = ANCHOR_Z_CM; }
      tagHeightCm = TAG_HEIGHT_CM;   // v3-6: survey gives only X/Y, so heights are the fixed values above
      anchorsConfigured = true;
      savePrefs();
      for (int k = 0; k < 4; k++) { distHistCount[k] = 0; distHistIdx[k] = 0; }
      svyMsg = "Survey complete - anchor positions updated";
      svyState = SVY_DONE;
      broadcastAnchorsUpdated();
    } else if (svyFullRetries < SVY_MAX_FULL_RETRIES) {
      String why = svyBuildFailReason();   // v3-9: remember WHY before the pass data is cleared
      svyFullRetries++;
      RLOG("[survey] matrix incomplete (%s), redoing whole survey (pass %d/%d)\n", why.c_str(), svyFullRetries + 1, SVY_MAX_FULL_RETRIES + 1);
      beginSurveyPass();
      svyRetryReason = why;
    } else {
      svyMsg = "Survey failed after " + String(SVY_MAX_FULL_RETRIES + 1) + " full attempts (" + svyBuildFailReason() + "). Check they're all powered and reachable, then try again.";
      svyState = SVY_FAILED;
    }
  }
}
/* ---- Movement / drift watch: flags a likely-moved anchor without guessing
   which one or auto-correcting blind - only a fresh survey can actually fix
   coordinates, so this just recommends one instead of silently resurveying
   on a timer (see esp32s3_anchor_survey.ino's header for why that's avoided). ---- */
float healthResidualSum = 0; int healthResidualCount = 0;
unsigned long healthBadSinceMs = 0;
bool anchorsSuspect = false;
const float HEALTH_RESIDUAL_CM = 35.0f;          // average residual above this looks like drift, not noise
const unsigned long HEALTH_SUSTAIN_MS = 45000;   // ...for at least this long before flagging it

void checkAnchorHealth(float residual) {
  healthResidualSum += residual; healthResidualCount++;
  if (healthResidualCount < 10) return;          // wait for a few samples before judging
  float avg = healthResidualSum / healthResidualCount;
  healthResidualSum = 0; healthResidualCount = 0;
  if (avg > HEALTH_RESIDUAL_CM) {
    if (healthBadSinceMs == 0) healthBadSinceMs = millis();
    if (!anchorsSuspect && millis() - healthBadSinceMs > HEALTH_SUSTAIN_MS) anchorsSuspect = true;
  } else {
    healthBadSinceMs = 0;
    anchorsSuspect = false;
  }
}

/* ================== ROVER: motor driver + navigation ================== */
/* HOW THE ROVER FINDS ITS WAY (UWB gives position only, not direction):
   1. PROBE : drives straight ahead ~50 cm; direction of travel = its heading.
   2. TURN  : spins in place (timed, using the calibrated turn rate) to face
              the destination.
   3. DRIVE : drives toward the destination in a STRAIGHT LINE (shortest
              path). While driving it keeps re-measuring its heading from its
              own recent track and steers gently to stay on the line. If it
              drifts too far off, it stops and re-turns.
   4. ARRIVED when within the tolerance radius of the destination.
   Safety: motors stop if no UWB position for 1 s, on STOP, or after 3 min. */

// ROVER_CORE_BEGIN
// ---- MOTOR DRIVER PINS (L298N or TB6612FNG) - EDIT TO MATCH YOUR WIRING ----
#define M_L_IN1 5      // L298N: IN1   | TB6612: AIN1
#define M_L_IN2 6      // L298N: IN2   | TB6612: AIN2
#define M_L_PWM 7      // L298N: ENA   | TB6612: PWMA
#define M_R_IN1 8      // L298N: IN3   | TB6612: BIN1
#define M_R_IN2 9      // L298N: IN4   | TB6612: BIN2
#define M_R_PWM 10     // L298N: ENB   | TB6612: PWMB
#define PWM_FREQ 5000

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  #define PWM_ATTACH(pin, ch) ledcAttach((pin), PWM_FREQ, 8)
  #define PWM_WRITE(pin, ch, duty) ledcWrite((pin), (duty))
#else
  #define PWM_ATTACH(pin, ch) do { ledcSetup((ch), PWM_FREQ, 8); ledcAttachPin((pin), (ch)); } while (0)
  #define PWM_WRITE(pin, ch, duty) ledcWrite((ch), (duty))
#endif

// Tunables that live in code (the ones you will actually touch are on the web page)
const float POS_ALPHA = 0.4f;            // position smoothing (0..1, lower = smoother)
const float PROBE_CM = 50.0f;            // distance driven to measure initial heading
const float COURSE_WINDOW_CM = 40.0f;    // track length used to re-measure heading
const float TURN_OK_DEG = 12.0f;         // aligned enough to start driving
const float RETURN_DEG = 30.0f;          // drifted this far off -> stop and re-turn
const float SLOW_ZONE_CM = 100.0f;       // start slowing down this close to the target
const float MIN_CREEP_FRAC = 0.30f;      // never drop below this fraction of driveSpeed (avoids stalling)
const int   MIN_MOVE_PWM = 110;          // v3-4: LOWEST PWM (0-255) at which the rover really starts moving on your floor. Below this the motors only hum.
                                         // Tune: raise it if the rover still stalls near the target, lower it if it overshoots.
const float NEAR_FIELD_MULT = 3.0f;      // overshoot-recovery zone = max(tolCm * this, NEAR_FIELD_MIN_CM)
const float NEAR_FIELD_MIN_CM = 40.0f;
const unsigned long PROBE_TIMEOUT_MS = 6000;
const unsigned long MISSION_TIMEOUT_MS = 180000;
const unsigned long POS_STALE_MS = 1000;
const unsigned long SETTLE_MS = 400;
const float VERIFY_CM = 20.0f;                    // NEW: distance driven to re-measure heading after a turn
const unsigned long VERIFY_TIMEOUT_MS = 4000;     // NEW: fail if it hasn't moved this far in this long
const unsigned long HEADING_FRESH_MS = 20000;

// ---- MPU6050 (gyro) turning ----
const float IMU_TURN_STOP_DEG = 3.0f;              // stop spinning when this close to the target heading
const float TURN_OK_IMU_DEG = 6.0f;                // aligned enough to drive (driving corrects the rest)
const float IMU_SLOW_FACTOR = 0.8f;                // spin at this fraction of turnSpeed in the last 30 deg
const unsigned long IMU_TURN_TIMEOUT_MS = 10000;   // give up if the turn takes longer than this
const unsigned long IMU_HEADING_FRESH_MS = 120000; // gyro heading is trusted this long after the last UWB correction
// Jog turn: the motors are cut this many seconds' worth of rotation BEFORE the target angle (lead = seconds x current deg/s),
// so a fast turn stops earlier than a slow one. Tune left and right separately (see notes).
const float JOG_COAST_SEC_L = 0.08f;               // left (counter-clockwise) turns
const float JOG_COAST_SEC_R = 0.08f;               // right (clockwise) turns

#define R_IDLE 0
#define R_PROBE 1
#define R_TURN 2
#define R_SETTLE 3
#define R_VERIFY 4     // NEW: short forward move after a turn to measure the actual new heading
#define R_DRIVE 5      // was 4
#define R_ARRIVED 6    // was 5
#define R_FAIL 7       // was 6

struct RoverCfg { int driveSpeed; int turnSpeed; float turnRate; float tolCm; bool invertL; bool invertR; bool swapLR; };
RoverCfg rcfg = {180, 200, 90.0f, 25.0f, true, true, false};   // 4-wheel skid steer needs a higher turn speed; default motor setting: Invert LEFT = checked, Invert RIGHT = checked, Swap LEFT/RIGHT = unchecked

// v3-5: speed used while travelling between two points (probe, verify and drive) = Drive speed x this factor.
// 0.75 = 3/4 of the old speed. Jog buttons in Setup & Test Drive still use the full Drive speed.
const float DRIVE_SPEED_SCALE = 0.75f;
inline int missionSpeed() { return (int)(rcfg.driveSpeed * DRIVE_SPEED_SCALE); }

// v3-7: mixes forward speed and steering into two wheel speeds (magnitudes, 0..255). f > 0 -> right wheel faster.
// The old mix (base*(1-f), base*(1+f)) let the inner wheel fall far below MIN_MOVE_PWM once the base speed was
// reduced to 3/4, so it only hummed and the rover stalled in the turn. Now the speed DIFFERENCE between the wheels is
// kept (so it still steers), but the slow wheel never drops below minPwm - the fast wheel is raised by the same
// amount instead, up to maxPwm.
void steerMix(float base, float f, int minPwm, int maxPwm, int &l, int &r) {
  float diff = fabsf(base * f);
  float lo = base - diff, hi = base + diff;
  if (lo < minPwm) { hi += (minPwm - lo); lo = (float)minPwm; }
  if (hi > maxPwm) hi = (float)maxPwm;
  if (hi < lo) hi = lo;
  if (f >= 0) { l = (int)lo; r = (int)hi; } else { l = (int)hi; r = (int)lo; }
}

volatile bool reqGo = false, reqStop = false, reqJog = false;
volatile bool reqRestart = false;     // v3-11: set by POST /restart, acted on in loop()
volatile bool reqRestartAnchors = false;   // v3-13: set by POST /restart_anchors, acted on in loop()
int anchorRestartState = 0;                // 0 idle, 1 running, 2 finished
String anchorRestartMsg = "";
unsigned long restartAtMs = 0;
volatile float reqX = 0, reqY = 0;
volatile char reqJogDir = 'f';
volatile int reqJogMs = 1000;

int rstate = R_IDLE;
char rmsg[64] = "Idle";
bool hasDest = false;
float destX = 0, destY = 0;
float fx = 0, fy = 0;                    // smoothed rover position (cm)
bool havePos = false;
unsigned long lastPosMs = 0;
float headingDeg = 0;                    // 0 = +X axis, counter-clockwise positive (same as the map)
bool headingValid = false;
unsigned long headingMs = 0;
unsigned long stateStartMs = 0, missionStartMs = 0;
float probeX0 = 0, probeY0 = 0;
float verifyX0 = 0, verifyY0 = 0;   // NEW: start point of the post-turn verification move
float turnDeltaDeg = 0;
unsigned long turnDurMs = 0;
float turnTargetDeg = 0;             // heading we are spinning towards (gyro turn)
float turnStartHeading = 0;
int turnDirSign = 1;
int lastTurnCmd = 0;
bool jogging = false;
bool  jogTurnActive = false;     // gyro-controlled jog turn in progress
float jogTurnTarget = 0;         // degrees to turn
float jogTurned = 0;             // degrees turned so far (in the requested direction)
float jogLastHd = 0;
int   jogTurnSign = 1;           // +1 left, -1 right
unsigned long jogTurnStartMs = 0;
unsigned long jogEndMs = 0;

#define HIST_N 64
float histX[HIST_N], histY[HIST_N];
int histHead = 0, histCount = 0;

void setMsg(const char *m) { strncpy(rmsg, m, sizeof(rmsg) - 1); rmsg[sizeof(rmsg) - 1] = 0; }

float wrap180(float a) { while (a > 180.0f) a -= 360.0f; while (a <= -180.0f) a += 360.0f; return a; }

/* ---- MPU6050: gyro Z only (rotation speed about the vertical axis) ---- */
uint8_t mpuAddr = 0x68;       // 0x68 when AD0 is low, 0x69 when AD0 is high (auto-detected at boot)
#define MPU_ADDR mpuAddr
#define IMU_YAW_SIGN 1   // +1: turning LEFT (counter-clockwise) makes the Heading on the web page INCREASE.
                         // If Heading goes DOWN when the rover spins left, change this to -1.
bool imuOk = false;
bool motorsOn = false;         // true while any wheel is being driven
float imuYaw = 0;              // integrated gyro angle (deg)
float imuOffset = 0;           // turns gyro angle into map heading (set from the UWB track)
float imuBias = 0;             // gyro Z reading when standing still (deg/s)
float imuPrevRate = 0;
float imuRate = 0;             // latest yaw rate (deg/s, + = turning left)
unsigned long imuLastUs = 0;

bool imuWriteReg(uint8_t reg, uint8_t val) {
  Wire1.beginTransmission(MPU_ADDR); Wire1.write(reg); Wire1.write(val);
  return Wire1.endTransmission() == 0;
}

uint8_t imuGyroReg = 0x47;   // GYRO_ZOUT_H by default; 0x43 = X, 0x45 = Y (set automatically in imuDetectUpAxis)
int imuAxisSign = 1;         // +1 or -1, set automatically at boot

bool imuReadRawZ(int16_t &z) {
  Wire1.beginTransmission(MPU_ADDR); Wire1.write(imuGyroReg);    // yaw gyro axis (Z unless the board is mounted on its side)
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom((uint8_t)MPU_ADDR, (uint8_t)2) != 2) return false;
  uint8_t hi = Wire1.read(), lo = Wire1.read();
  z = (int16_t)((hi << 8) | lo);
  return true;
}

bool imuReadAccel(float a[3]) {
  Wire1.beginTransmission(MPU_ADDR); Wire1.write(0x3B);          // ACCEL_XOUT_H
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;
  for (int i = 0; i < 3; i++) {
    uint8_t hi = Wire1.read(), lo = Wire1.read();
    a[i] = (int16_t)((hi << 8) | lo) / 16384.0f;               // +/-2 g default range
  }
  return true;
}

// Finds which sensor axis points up/down (gravity) and uses that gyro axis for yaw.
void imuDetectUpAxis() {
  float s[3] = {0, 0, 0}; int n = 0;
  for (int i = 0; i < 100; i++) {
    float a[3];
    if (imuReadAccel(a)) { for (int k = 0; k < 3; k++) s[k] += a[k]; n++; }
    delay(3);
  }
  if (n < 50) return;                                          // keep default Z
  int ax = 0;
  for (int k = 1; k < 3; k++) if (fabsf(s[k]) > fabsf(s[ax])) ax = k;
  imuGyroReg  = 0x43 + 2 * ax;                                 // X=0x43, Y=0x45, Z=0x47
  imuAxisSign = (s[ax] >= 0) ? 1 : -1;                         // upside down -> flip
  SERIAL_LOG.printf("IMU up-axis: %c (%+d)\n", "XYZ"[ax], imuAxisSign);
}

// Call once from setup() AFTER Wire1.begin(); rover must be standing still.
void imuInit() {
  if (!imuWriteReg(0x6B, 0x01)) { SERIAL_LOG.println(F("MPU6050 not found - using timed turns")); return; }  // wake up, gyro clock
  delay(50);
  imuWriteReg(0x1A, 0x03);   // digital low-pass filter ~44 Hz
  imuWriteReg(0x1B, 0x08);   // gyro range +/-500 deg/s (65.5 LSB per deg/s)
  delay(20);
  imuDetectUpAxis();      // pick the gyro axis that points up/down
  double sum = 0; int n = 0;
  for (int i = 0; i < 400; i++) { int16_t z; if (imuReadRawZ(z)) { sum += z; n++; } delay(2); }
  if (n < 200) { SERIAL_LOG.println(F("MPU6050 read failed - using timed turns")); return; }
  imuBias = (float)(sum / n) / 65.5f;
  imuLastUs = micros();
  imuOk = true;
  SERIAL_LOG.printf("MPU6050 ready, gyro zero offset %.2f deg/s\n", imuBias);
}

// Call every loop(): integrates the gyro into headingDeg.
void imuUpdate() {
  if (!imuOk) return;
  unsigned long nowUs = micros();
  if (nowUs - imuLastUs < 2000) return;              // ~500 Hz is plenty
  int16_t z;
  if (!imuReadRawZ(z)) return;
  float raw = z / 65.5f;
  float dt = (nowUs - imuLastUs) * 1e-6f;
  imuLastUs = nowUs;
  // wheels off and (almost) not rotating -> slowly re-learn the zero offset (cancels drift)
  if (!motorsOn && fabsf(raw - imuBias) < 1.5f) imuBias += 0.002f * (raw - imuBias);
  float rate = IMU_YAW_SIGN * imuAxisSign * (raw - imuBias);
  if (dt < 0.25f) imuYaw = wrap180(imuYaw + 0.5f * (rate + imuPrevRate) * dt);   // skip if loop stalled
  imuPrevRate = rate;
  imuRate = rate;
  headingDeg = wrap180(imuYaw + imuOffset);
}

// Correct the heading with a direction measured from the UWB track (blend 0..1; 1 = replace).
void headingFromTrack(float measuredDeg, float blend) {
  if (imuOk) {
    imuOffset = wrap180(imuOffset + blend * wrap180(measuredDeg - headingDeg));
    headingDeg = wrap180(imuYaw + imuOffset);
  } else {
    headingDeg = wrap180(headingDeg + blend * wrap180(measuredDeg - headingDeg));
  }
  headingValid = true; headingMs = millis();
}

const char *roverStateName() {
  switch (rstate) {
    case R_IDLE: return "IDLE";
    case R_PROBE: return "PROBING";
    case R_TURN: return "TURNING";
    case R_SETTLE: return "SETTLING";
    case R_DRIVE: return "DRIVING";
    case R_VERIFY: return "VERIFYING TURN";
    case R_ARRIVED: return "ARRIVED";
    default: return "FAILED";
  }
}

bool roverActive() { return rstate >= R_PROBE && rstate <= R_DRIVE; }

void driveMotor(int in1, int in2, int pwmPin, int ch, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else if (speed < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else                { digitalWrite(in1, LOW);  digitalWrite(in2, LOW); }
  PWM_WRITE(pwmPin, ch, abs(speed));
}

// l, r: -255..255 (positive = forward)
void setMotors(int l, int r) {
  motorsOn = (l != 0 || r != 0);
  if (rcfg.swapLR) { int t = l; l = r; r = t; }   // left/right channels wired to opposite sides
  if (rcfg.invertL) l = -l;
  if (rcfg.invertR) r = -r;
  driveMotor(M_L_IN1, M_L_IN2, M_L_PWM, 0, l);
  driveMotor(M_R_IN1, M_R_IN2, M_R_PWM, 1, r);
}
void stopMotors() { setMotors(0, 0); }

void roverInit() {
  pinMode(M_L_IN1, OUTPUT); pinMode(M_L_IN2, OUTPUT);
  pinMode(M_R_IN1, OUTPUT); pinMode(M_R_IN2, OUTPUT);
  digitalWrite(M_L_IN1, LOW); digitalWrite(M_L_IN2, LOW);
  digitalWrite(M_R_IN1, LOW); digitalWrite(M_R_IN2, LOW);
  PWM_ATTACH(M_L_PWM, 0);
  PWM_ATTACH(M_R_PWM, 1);
  stopMotors();
}

void enterState(int s) {
  rstate = s;
  stateStartMs = millis();
  if (s == R_DRIVE) { histCount = 0; histHead = 0; }
}

void finishMission(int s, const char *msg) {
  stopMotors();
  rstate = s;
  stateStartMs = millis();
  setMsg(msg);
  RLOG("[rover] %s: %s\n", roverStateName(), msg);
}

// Store a track point only when the rover has moved >= 4 cm since the last one.
void histPush(float x, float y) {
  if (histCount > 0) {
    int last = (histHead - 1 + HIST_N) % HIST_N;
    if (hypotf(x - histX[last], y - histY[last]) < 4.0f) return;
  }
  histX[histHead] = x; histY[histHead] = y;
  histHead = (histHead + 1) % HIST_N;
  if (histCount < HIST_N) histCount++;
}

// Direction of travel from the newest stored point that is >= minDist behind (curX,curY).
bool courseFromHistory(float curX, float curY, float minDist, float &course) {
  for (int k = 0; k < histCount; k++) {
    int i = (histHead - 1 - k + 2 * HIST_N) % HIST_N;
    float dx = curX - histX[i], dy = curY - histY[i];
    if (hypotf(dx, dy) >= minDist) { course = atan2f(dy, dx) * RAD_TO_DEG; return true; }
  }
  return false;
}

// Decide: already facing the destination -> drive; otherwise spin toward it.
void planTurn() {
  float bearing = atan2f(destY - fy, destX - fx) * RAD_TO_DEG;
  float err = wrap180(bearing - headingDeg);
  if (fabsf(err) <= (imuOk ? TURN_OK_IMU_DEG : TURN_OK_DEG)) {
    setMsg("Driving to destination");
    enterState(R_DRIVE);
    return;
  }
  if (imuOk) {
    // Closed-loop turn: roverTick() keeps spinning until the gyro heading == bearing.
    turnTargetDeg = bearing;
    turnStartHeading = headingDeg;
    turnDirSign = (err > 0) ? 1 : -1;
    lastTurnCmd = 0x7fff;                  // force the first motor command
    snprintf(rmsg, sizeof(rmsg), "Turning to face destination (%.0f deg)", err);
    enterState(R_TURN);
    return;
  }
  turnDeltaDeg = err;
  float ms = fabsf(err) / rcfg.turnRate * 1000.0f;
  turnDurMs = (unsigned long)constrain(ms, 60.0f, 4000.0f);
  int ts = rcfg.turnSpeed;
  if (err > 0) setMotors(-ts, ts);     // destination is to the left -> spin counter-clockwise
  else         setMotors(ts, -ts);
  snprintf(rmsg, sizeof(rmsg), "Turning %.0f deg", err);
  enterState(R_TURN);
}

void startMission(float x, float y) {
  unsigned long now = millis();
  if (!havePos || now - lastPosMs > POS_STALE_MS) { finishMission(R_FAIL, "No UWB position yet"); return; }
  destX = x; destY = y; hasDest = true;
  missionStartMs = now;
  if (hypotf(destX - fx, destY - fy) <= rcfg.tolCm) { finishMission(R_ARRIVED, "Already at destination"); return; }
  if (headingValid && (now - headingMs) < (imuOk ? IMU_HEADING_FRESH_MS : HEADING_FRESH_MS)) {
    planTurn();
  } else {
    probeX0 = fx; probeY0 = fy;
    setMsg("Driving forward to find heading");
    setMotors(missionSpeed(), missionSpeed());
    enterState(R_PROBE);
  }
}

void startJog() {
  if (roverActive()) return;
  int ds = rcfg.driveSpeed, ts = rcfg.turnSpeed;
  jogTurnActive = false;
  switch (reqJogDir) {
    case 'f': setMotors(ds, ds); break;
    case 'b': setMotors(-ds, -ds); break;
    case 'l':
    case 'r':
      if (imuOk) {                                  // gyro-controlled: 1000 ms = turnRate degrees
        jogTurnSign    = (reqJogDir == 'l') ? 1 : -1;
        jogTurnTarget  = reqJogMs / 1000.0f * rcfg.turnRate;
        jogTurned      = 0;
        jogLastHd      = headingDeg;
        jogTurnStartMs = millis();
        jogTurnActive  = true;
        lastTurnCmd    = 0x7fff;                    // force first motor command
      } else if (reqJogDir == 'l') setMotors(-ts, ts);
      else                         setMotors(ts, -ts);
      break;
    default: return;
  }
  jogging = true;
  // for gyro turns this is only a safety timeout
  jogEndMs = millis() + (jogTurnActive ? 2 * reqJogMs + 1500 : reqJogMs);
  if (!imuOk) headingValid = false;      // the gyro keeps tracking the heading through jogs
}

// Called every time a fresh UWB position is solved.
void roverOnPosition(float x, float y) {
  if (reqStop) return;
  unsigned long now = millis();
  lastPosMs = now;
  if (!havePos) { fx = x; fy = y; havePos = true; }
  else { fx += POS_ALPHA * (x - fx); fy += POS_ALPHA * (y - fy); }

  if (rstate == R_PROBE) {
    if (hypotf(fx - probeX0, fy - probeY0) >= PROBE_CM) {
      stopMotors();
      headingFromTrack(atan2f(fy - probeY0, fx - probeX0) * RAD_TO_DEG, 1.0f);
      setMsg("Heading found");
      enterState(R_SETTLE);
    }
  } else if (rstate == R_VERIFY) {
    if (hypotf(fx - verifyX0, fy - verifyY0) >= VERIFY_CM) {
      stopMotors();
      headingFromTrack(atan2f(fy - verifyY0, fx - verifyX0) * RAD_TO_DEG, 1.0f);  // measured, not assumed
      planTurn();   // re-checks bearing: turns again if still off, drives if now aligned
    }
  } else if (rstate == R_DRIVE) {
    histPush(fx, fy);
    float dx = destX - fx, dy = destY - fy;
    float dist = hypotf(dx, dy);
    if (dist <= rcfg.tolCm) { finishMission(R_ARRIVED, "Arrived at destination"); return; }

    float course;
    if (courseFromHistory(fx, fy, COURSE_WINDOW_CM, course)) {
      headingFromTrack(course, imuOk ? 0.1f : 0.5f);   // with the gyro, only nudge it
    }
    float err = wrap180(atan2f(dy, dx) * RAD_TO_DEG - headingDeg);
    float nearFieldCm = fmaxf(rcfg.tolCm * NEAR_FIELD_MULT, NEAR_FIELD_MIN_CM);
    if (dist < nearFieldCm && fabsf(err) > 100.0f) {
      // Close to the target but facing (roughly) away from it - this means a slight
      // overshoot carried it past. Rather than stop, turn around and drive back (the
      // visible to-and-fro), just creep straight backwards onto it: smoother and avoids
      // the stop/turn/redrive cycle entirely.
      float revErr = wrap180(err - 180.0f);
      float fRev = constrain(revErr / 45.0f, -1.0f, 1.0f) * 0.5f;
      float creep = fmaxf(missionSpeed() * MIN_CREEP_FRAC, (float)min(MIN_MOVE_PWM, missionSpeed()));   // v3-4: never below the PWM that actually moves the rover
      int cl, cr;
      steerMix(creep, fRev, min(MIN_MOVE_PWM, missionSpeed()), missionSpeed(), cl, cr);   // v3-7: inner wheel never below MIN_MOVE_PWM
      setMotors(-cl, -cr);
      setMsg("Creeping back onto target");
      return;
    }
    if ((fabsf(err) > RETURN_DEG && dist > 50.0f) || fabsf(err) > 100.0f) {
      stopMotors();
      setMsg("Off course - re-aligning");
      enterState(R_SETTLE);
      return;
    }
    float base = (float)missionSpeed();
    // Ramp speed down as the rover nears the target, instead of one fixed-speed cut - this
    // shortens both its coasting distance and how far it can travel between UWB position
    // fixes, which is what was causing it to overshoot the destination. Quadratic (squared)
    // so the last stretch is noticeably gentler than a straight linear ramp would give.
    // v3-4: the ramp now goes from driveSpeed DOWN TO MIN_MOVE_PWM (not to ~0), so the motors never get
    // a PWM too small to overcome friction; the floor is applied to the final wheel speeds.
    int minPwm = min(MIN_MOVE_PWM, missionSpeed());
    bool slowZone = (dist < SLOW_ZONE_CM);
    if (slowZone) {
      float frac = constrain(dist / SLOW_ZONE_CM, 0.0f, 1.0f);
      base = minPwm + (missionSpeed() - minPwm) * frac * frac;
    }
    float f = constrain(err / 45.0f, -1.0f, 1.0f) * 0.5f;   // err>0 = target on the left -> right wheel faster
    // v3-7: floor applies in ALL driving, not just the slow zone. The fast wheel may go up to the full Drive speed
    // (the old max) while steering; near the target it stays within the reduced mission speed.
    int lSpd, rSpd;
    steerMix(base, f, minPwm, slowZone ? missionSpeed() : rcfg.driveSpeed, lSpd, rSpd);
    setMotors(lSpd, rSpd);
  }
}

// Called every pass of loop(): handles web requests, timed steps and safety stops.
void roverTick() {
  unsigned long now = millis();
  if (reqStop) {
    reqStop = false; jogging = false; jogTurnActive = false;
    if (roverActive()) finishMission(R_IDLE, "Stopped by user"); else stopMotors();
  }
  if (reqGo)  { reqGo = false;  startMission(reqX, reqY); }
  if (reqJog) { reqJog = false; startJog(); }
  if (jogTurnActive) {
    jogTurned += wrap180(headingDeg - jogLastHd) * jogTurnSign;
    jogLastHd = headingDeg;
    float left = jogTurnTarget - jogTurned;
    float spin = imuRate * jogTurnSign;                         // deg/s in the requested direction
    float lead = ((jogTurnSign > 0) ? JOG_COAST_SEC_L : JOG_COAST_SEC_R) * (spin > 0 ? spin : 0);
    if (left <= lead) {                                         // cut motors early by the expected coast angle
      jogTurnActive = false; jogging = false; stopMotors();
    } else if (millis() - jogTurnStartMs > 800 && jogTurned < -15.0f) {
      jogTurnActive = false; jogging = false; stopMotors();   // wrong way -> check IMU_YAW_SIGN
    } else {
      int ts = rcfg.turnSpeed;
      int sp = (left > 30.0f) ? ts : (int)(ts * IMU_SLOW_FACTOR);
      int cmd = jogTurnSign * sp;
      if (cmd != lastTurnCmd) { setMotors(-cmd, cmd); lastTurnCmd = cmd; }
    }
  }
  if (jogging && (long)(now - jogEndMs) >= 0) { jogging = false; jogTurnActive = false; stopMotors(); }

  if (roverActive()) {
    if (now - lastPosMs > POS_STALE_MS) finishMission(R_FAIL, "Lost UWB position - stopped");
    else if (now - missionStartMs > MISSION_TIMEOUT_MS) finishMission(R_FAIL, "Mission timeout - stopped");
    else if (rstate == R_PROBE && now - stateStartMs > PROBE_TIMEOUT_MS) finishMission(R_FAIL, "Rover did not move - check motors/battery");
    else if (rstate == R_TURN && imuOk) {
      float err = wrap180(turnTargetDeg - headingDeg);
      if (fabsf(err) <= IMU_TURN_STOP_DEG) {
        stopMotors();
        setMsg("Aligned with destination");
        enterState(R_SETTLE);
      } else if (now - stateStartMs > IMU_TURN_TIMEOUT_MS) {
        finishMission(R_FAIL, "Turn did not finish - check turnSpeed / gyro");
      } else if (now - stateStartMs > 800 && wrap180(headingDeg - turnStartHeading) * turnDirSign < -15.0f) {
        finishMission(R_FAIL, "Turning the wrong way - check IMU_YAW_SIGN");
      } else {
        int ts = rcfg.turnSpeed;
        int sp = (fabsf(err) > 30.0f) ? ts : (int)(ts * IMU_SLOW_FACTOR);
        int cmd = (err > 0) ? sp : -sp;      // err>0: target is to the left -> spin counter-clockwise
        if (cmd != lastTurnCmd) { setMotors(-cmd, cmd); lastTurnCmd = cmd; }
      }
    }
    else if (rstate == R_TURN && now - stateStartMs >= turnDurMs) {
      stopMotors();
      headingDeg = wrap180(headingDeg + turnDeltaDeg);   // assume the turn was completed
      headingMs = now;
      enterState(R_SETTLE);
    }
    else if (rstate == R_SETTLE && now - stateStartMs >= SETTLE_MS) {
      if (imuOk) {
        planTurn();          // gyro knows the heading: no verify drive, go straight to turn/drive
      } else {
        verifyX0 = fx; verifyY0 = fy;
        setMotors(missionSpeed(), missionSpeed());
        enterState(R_VERIFY);
      }
    }
    else if (rstate == R_VERIFY && now - stateStartMs > VERIFY_TIMEOUT_MS) {
      finishMission(R_FAIL, "Rover didn't move after turn - check torque/turnSpeed");
    }
  }
}
// ROVER_CORE_END

/* ================== ROVER: settings storage + status broadcast ================== */

void loadRoverCfg() {
  if (prefs.begin("rovercfg", true)) {
    rcfg.driveSpeed = prefs.getInt("ds", rcfg.driveSpeed);
    rcfg.turnSpeed  = prefs.getInt("ts", rcfg.turnSpeed);
    rcfg.turnRate   = prefs.getFloat("tr", rcfg.turnRate);
    rcfg.tolCm      = prefs.getFloat("tol", rcfg.tolCm);
    // The motor defaults were flipped. Saves made before that (no "mv" key) hold the old invert/swap flags,
    // so ignore those once and use the new defaults; the next Save Settings writes mv = 2.
    if (prefs.getInt("mv", 0) >= 2) {
      rcfg.invertL    = prefs.getBool("il", rcfg.invertL);
      rcfg.invertR    = prefs.getBool("ir", rcfg.invertR);
      rcfg.swapLR     = prefs.getBool("sw", rcfg.swapLR);
    }
    prefs.end();
  }
}

void saveRoverCfg() {
  prefs.begin("rovercfg", false);
  prefs.putInt("ds", rcfg.driveSpeed);
  prefs.putInt("ts", rcfg.turnSpeed);
  prefs.putFloat("tr", rcfg.turnRate);
  prefs.putFloat("tol", rcfg.tolCm);
  prefs.putBool("il", rcfg.invertL);
  prefs.putBool("ir", rcfg.invertR);
  prefs.putBool("sw", rcfg.swapLR);
  prefs.putInt("mv", 2);
  prefs.end();
}

void roverCfgJson(String &out) {
  StaticJsonDocument<256> doc;   // ArduinoJson v6: fixed-size doc instead of the v7-only bare JsonDocument
  doc["ds"] = rcfg.driveSpeed; doc["ts"] = rcfg.turnSpeed;
  doc["tr"] = rcfg.turnRate;   doc["tol"] = rcfg.tolCm;
  doc["il"] = rcfg.invertL;    doc["ir"] = rcfg.invertR;    doc["sw"] = rcfg.swapLR;
  serializeJson(doc, out);
}

// Destination must lie inside the rectangle spanned by the anchors.
bool insideAnchorArea(float x, float y) {
  float minX = anchors[0].x, maxX = anchors[0].x, minY = anchors[0].y, maxY = anchors[0].y;
  for (int i = 1; i < 4; i++) {
    minX = min(minX, anchors[i].x); maxX = max(maxX, anchors[i].x);
    minY = min(minY, anchors[i].y); maxY = max(maxY, anchors[i].y);
  }
  return x >= minX && x <= maxX && y >= minY && y <= maxY;
}

/* ================== BATTERY MONITOR (v3-14) ==================
   Wiring is described in the header comment at the top of this file (100 k / 20 k divider + 100 nF). */
#define BATT_ADC_PIN 4                 // ADC1_CH3. NOTE: GPIO 21 has no ADC on the ESP32-S3 - do not use it here
#define BATT_R_TOP_OHM    100000.0f    // R1: pack (+) to the ADC pin
#define BATT_R_BOTTOM_OHM  20000.0f    // R2: ADC pin to GND
#define BATT_CELLS 4                   // 4 x 3.7 V cells in series
#define BATT_CAL 1.000f                // fine trim: set to (voltage on a multimeter) / (bv shown by the page) if they differ

float battV = 0.0f;                    // smoothed pack voltage (V)
int   battPct = -1;                    // 0..100, or -1 = no reading (page shows "--")
bool  battHave = false;
unsigned long battLastReadMs = 0, battActiveMs = 0;

// Typical Li-ion resting voltage of ONE cell -> percent (piecewise-linear)
static const float BATT_CELL_V[] = {3.30f, 3.50f, 3.60f, 3.68f, 3.73f, 3.77f, 3.80f, 3.85f, 3.90f, 3.96f, 4.06f, 4.20f};
static const int   BATT_CELL_P[] = {0,     5,     10,    20,    30,    40,    50,    60,    70,    80,    90,    100};

int battPercentFromCell(float v) {
  const int n = sizeof(BATT_CELL_P) / sizeof(BATT_CELL_P[0]);
  if (v <= BATT_CELL_V[0]) return 0;
  if (v >= BATT_CELL_V[n - 1]) return 100;
  for (int i = 1; i < n; i++) {
    if (v <= BATT_CELL_V[i]) {
      float t = (v - BATT_CELL_V[i - 1]) / (BATT_CELL_V[i] - BATT_CELL_V[i - 1]);
      return (int)lroundf(BATT_CELL_P[i - 1] + t * (BATT_CELL_P[i] - BATT_CELL_P[i - 1]));
    }
  }
  return 100;
}

void batteryInit() {
  pinMode(BATT_ADC_PIN, INPUT);
  analogSetPinAttenuation(BATT_ADC_PIN, ADC_11db);   // full 0 - ~3.1 V range (the divider keeps the pin below 2.8 V)
}

void batteryTick() {
  unsigned long now = millis();
  if (roverActive() || jogging) { battActiveMs = now; return; }   // motors running: pack voltage sags, keep the last value
  if (battHave && now - battActiveMs < 3000) return;              // give the pack a moment to recover after the motors stop
  if (now - battLastReadMs < 500) return;
  battLastReadMs = now;
  uint32_t mv = 0;
  for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(BATT_ADC_PIN);
  float vpin = mv / 16.0f / 1000.0f;
  if (vpin < 0.15f) { battHave = false; battPct = -1; battV = 0.0f; return; }   // divider not connected / pack off
  float vbat = vpin * ((BATT_R_TOP_OHM + BATT_R_BOTTOM_OHM) / BATT_R_BOTTOM_OHM) * BATT_CAL;
  battV = battHave ? (battV * 0.8f + vbat * 0.2f) : vbat;
  battHave = true;
  battPct = battPercentFromCell(battV / BATT_CELLS);
}

// Pushed to every browser ~5x per second (independent of UWB updates).
void roverBroadcastPeriodic() {
  batteryTick();                                  // v3-14: battery level for the page
  static unsigned long lastB = 0, lastClean = 0;
  unsigned long now = millis();
  if (now - lastClean >= 1000) { lastClean = now; ws.cleanupClients(); }
  if (now - lastB < 200) return;
  lastB = now;
  StaticJsonDocument<1024> doc;   // v3-9: was 512; the survey reason string needs the room. (ArduinoJson v6 style fixed-size doc)
  doc["type"] = "rover";
  doc["state"] = roverStateName();
  doc["msg"] = (const char *)rmsg;
  doc["hasDest"] = hasDest;
  doc["dx"] = destX; doc["dy"] = destY;
  doc["dist"] = havePos ? roundf(hypotf(destX - fx, destY - fy)) : 0;
  doc["imu"] = imuOk;
  doc["hdValid"] = headingValid;
  doc["hd"] = roundf(headingDeg);
  doc["tol"] = rcfg.tolCm;
  doc["svyState"] = (int)svyState;
  doc["svyMsg"] = svyMsg;
  doc["svyCurrent"] = svyCurrent;
  doc["svyPass"] = svyFullRetries + 1;          // v3-9: which full pass the survey is on (1-based)
  doc["svyPassMax"] = SVY_MAX_FULL_RETRIES + 1;
  doc["svyRetry"] = svyRetryReason;             // v3-9: non-empty once a pass was thrown away and restarted
  doc["anchorsSuspect"] = anchorsSuspect;
  doc["svyAtt"] = (svyCurrent >= 0 && svyCurrent < 4) ? svyAttempts[svyCurrent] : 0;   // v3-14: tries already used on the current anchor (for the % ring)
  doc["svyAttMax"] = SVY_MAX_ATTEMPTS_PER_ANCHOR;
  doc["bp"] = battPct;                                   // v3-14: battery % (-1 = no reading)
  doc["bv"] = roundf(battV * 100.0f) / 100.0f;           // pack voltage (V)
  String out; serializeJson(doc, out);
  ws.textAll(out);
}

void registerRoverRoutes() {
  server.on("/goto", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (!anchorsConfigured) { request->send(400, "text/plain", "Configure the anchors first"); return; }
    if (!request->hasParam("x") || !request->hasParam("y")) { request->send(400, "text/plain", "need x and y"); return; }
    float x = request->getParam("x")->value().toFloat();
    float y = request->getParam("y")->value().toFloat();
    if (!insideAnchorArea(x, y)) { request->send(400, "text/plain", "Destination is outside the anchor area"); return; }
    reqX = x; reqY = y; reqGo = true;
    request->send(200, "text/plain", "ok");
  });

  server.on("/stop", HTTP_GET, [](AsyncWebServerRequest *request) {
    reqStop = true;
    stopMotors();                       // immediate cut, loop() then updates the state
    request->send(200, "text/plain", "stopped");
  });

  // v3-11: restart this board from the web page (software reset, like pressing RST). POST only, so a link
  // prefetch or a crawler can never reboot the rover. The reply is sent first; loop() reboots 0.8 s later.
  server.on("/restart", HTTP_POST, [](AsyncWebServerRequest *request) {
    reqStop = true;
    stopMotors();                       // wheels off immediately
    restartAtMs = millis() + 800;
    reqRestart = true;
    request->send(200, "text/plain", "restarting");
  });

  // v3-13: ask the four anchors to restart themselves. Needs a POST /restart route on the anchor firmware.
  // The slow HTTP calls run in loop() (not here) so this web task never blocks.
  server.on("/restart_anchors", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (svyState != SVY_IDLE && svyState != SVY_DONE && svyState != SVY_FAILED) { request->send(409, "text/plain", "survey in progress - wait for it to finish"); return; }
    if (roverActive()) { request->send(409, "text/plain", "rover is mid-mission - stop it first"); return; }
    if (reqRestartAnchors || anchorRestartState == 1) { request->send(409, "text/plain", "anchor restart already running"); return; }
    anchorRestartState = 1;
    anchorRestartMsg = "Sending the restart command to the anchors...";
    reqRestartAnchors = true;
    request->send(200, "text/plain", "restarting anchors");
  });
  server.on("/restart_anchors/status", HTTP_GET, [](AsyncWebServerRequest *request) {
    StaticJsonDocument<320> doc;
    doc["state"] = anchorRestartState;
    doc["msg"] = anchorRestartMsg;
    String out; serializeJson(doc, out);
    request->send(200, "application/json", out);
  });

  server.on("/jog", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (!request->hasParam("d")) { request->send(400, "text/plain", "need d"); return; }
    String d = request->getParam("d")->value();
    int ms = request->hasParam("ms") ? request->getParam("ms")->value().toInt() : 1000;
    reqJogDir = d.charAt(0);
    reqJogMs = constrain(ms, 100, 3000);
    reqJog = true;
    request->send(200, "text/plain", "ok");
  });

  server.on("/rover_cfg", HTTP_GET, [](AsyncWebServerRequest *request) {
    bool changed = false;
    if (request->hasParam("ds"))  { rcfg.driveSpeed = constrain(request->getParam("ds")->value().toInt(), 60, 255); changed = true; }
    if (request->hasParam("ts"))  { rcfg.turnSpeed  = constrain(request->getParam("ts")->value().toInt(), 60, 255); changed = true; }
    if (request->hasParam("tr"))  { rcfg.turnRate   = constrain(request->getParam("tr")->value().toFloat(), 20.0f, 720.0f); changed = true; }
    if (request->hasParam("tol")) { rcfg.tolCm      = constrain(request->getParam("tol")->value().toFloat(), 8.0f, 100.0f); changed = true; }
    if (request->hasParam("il"))  { rcfg.invertL = request->getParam("il")->value().toInt() != 0; changed = true; }
    if (request->hasParam("ir"))  { rcfg.invertR = request->getParam("ir")->value().toInt() != 0; changed = true; }
    if (request->hasParam("sw"))  { rcfg.swapLR  = request->getParam("sw")->value().toInt() != 0; changed = true; }
    if (changed) saveRoverCfg();
    String out; roverCfgJson(out);
    request->send(200, "application/json", out);
  });
}
/* ================== OLED status display (128x64 SSD1306 on the tag board) ================== */
// OLED_BEGIN
bool oledOk = false;
String ipText = "WiFi: connecting...";
float lastSolvedX = 0, lastSolvedY = 0;
unsigned long lastSolvedMs = 0;

void oledInit() {
  pinMode(AD0_PIN, OUTPUT);
  digitalWrite(AD0_PIN, LOW);    // holds MPU6050 AD0 low so its address is 0x68
  Wire.begin(I2C_SDA, I2C_SCL);          // OLED bus
  Wire1.begin(IMU_SDA, IMU_SCL);         // MPU6050 bus
  Wire1.setClock(400000);
  delay(100);                            // MPU6050 power-up time
  imuInit();                   // MPU6050 heading sensor (rover must be still)
  Wire.setClock(400000);                 // fast I2C: one screen refresh ~25 ms instead of ~100 ms
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (!oledOk) { SERIAL_LOG.println(F("SSD1306 allocation failed")); return; }
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
}

// Simple 2-line message used during boot.
void oledBoot(const char *l1, const char *l2) {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(0, 0);  display.println(F("UWB ROVER"));
  display.setTextSize(1);
  display.setCursor(0, 24); display.println(l1);
  display.setCursor(0, 36); display.println(l2);
  display.display();
}

// Called from loop(); redraws at most twice a second.
void oledUpdate() {
  static unsigned long last = 0;
  unsigned long now = millis();
  if (!oledOk || now - last < 500) return;
  last = now;
  char buf[32];

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  // line 1: rover state (+ distance left while moving)
  display.setCursor(0, 0);
  if (roverActive() && hasDest && havePos) {
    snprintf(buf, sizeof(buf), "%s %.0fcm", roverStateName(), hypotf(destX - fx, destY - fy));
  } else {
    snprintf(buf, sizeof(buf), "%s", roverStateName());
  }
  display.print(buf);

  // line 2: IP address
  display.setCursor(0, 11);
  display.print(ipText);

  // coordinates
  if (!anchorsConfigured) {
    display.setCursor(0, 30); display.print(F("Anchors not set."));
    display.setCursor(0, 42); display.print(F("Open the web page"));
    display.setCursor(0, 54); display.print(F("and press CONFIGURE"));
  } else if (now - lastSolvedMs < 1500) {
    display.setTextSize(2);
    snprintf(buf, sizeof(buf), "X:%.0fcm", lastSolvedX);
    display.setCursor(0, 26); display.print(buf);
    snprintf(buf, sizeof(buf), "Y:%.0fcm", lastSolvedY);
    display.setCursor(0, 46); display.print(buf);
  } else {
    display.setTextSize(2);
    display.setCursor(0, 32); display.print(F("No signal"));
  }
  display.display();
}
// OLED_END

/* ================== Filtering / calibration / solving ================== */
// Same logic as server.py's process_update(): median filter -> subtract
// calibration offset -> slant-height correction -> closed-form solve ->
// bounding-box clamp as a safety net.

float distHistory[4][3] = {{0}};

float medianFilter(int uwbId, float value) {
  if (value <= 0) return value;
  distHistory[uwbId][distHistIdx[uwbId]] = value;
  distHistIdx[uwbId] = (distHistIdx[uwbId] + 1) % 3;
  if (distHistCount[uwbId] < 3) distHistCount[uwbId]++;
  float buf[3];
  for (int i = 0; i < distHistCount[uwbId]; i++) buf[i] = distHistory[uwbId][i];
  for (int i = 0; i < distHistCount[uwbId]; i++)
    for (int j = i + 1; j < distHistCount[uwbId]; j++)
      if (buf[j] < buf[i]) { float t = buf[i]; buf[i] = buf[j]; buf[j] = t; }
  return buf[distHistCount[uwbId] / 2];
}

float slantCorrect(AnchorCfg &a, float measured) {
  if (measured <= 0) return -1;
  float dz = a.z - tagHeightCm;
  float horizSq = measured * measured - dz * dz;
  if (horizSq <= 0) return -1;
  return sqrt(horizSq);
}

bool solvePositionLinear(AnchorCfg* pts[], float dists[], int n, float &outX, float &outY, float &outResidual) {
  AnchorCfg* v[4]; float vd[4]; int m = 0;
  for (int i = 0; i < n; i++) if (dists[i] > 0) { v[m] = pts[i]; vd[m] = dists[i]; m++; }
  if (m < 3) return false;

  float xr = v[m - 1]->x, yr = v[m - 1]->y, dr = vd[m - 1];
  int rows = m - 1;
  float A[3][2], b[3];
  for (int i = 0; i < rows; i++) {
    float xi = v[i]->x, yi = v[i]->y, di = vd[i];
    A[i][0] = 2 * (xi - xr);
    A[i][1] = 2 * (yi - yr);
    b[i] = (xi * xi - xr * xr) + (yi * yi - yr * yr) - (di * di - dr * dr);
  }
  float ATA00 = 0, ATA01 = 0, ATA11 = 0, ATb0 = 0, ATb1 = 0;
  for (int i = 0; i < rows; i++) {
    ATA00 += A[i][0] * A[i][0];
    ATA01 += A[i][0] * A[i][1];
    ATA11 += A[i][1] * A[i][1];
    ATb0  += A[i][0] * b[i];
    ATb1  += A[i][1] * b[i];
  }
  float det = ATA00 * ATA11 - ATA01 * ATA01;
  if (fabs(det) < 1e-6) return false;
  float invDet = 1.0f / det;
  float x = invDet * (ATA11 * ATb0 - ATA01 * ATb1);
  float y = invDet * (ATA00 * ATb1 - ATA01 * ATb0);

  float sq = 0;
  for (int i = 0; i < m; i++) {
    float pred = sqrt((v[i]->x - x) * (v[i]->x - x) + (v[i]->y - y) * (v[i]->y - y));
    float e = pred - vd[i];
    sq += e * e;
  }
  outResidual = sqrt(sq / m);
  outX = x; outY = y;
  return true;
}

void clampToBounds(float &x, float &y, bool &clamped) {
  float minX = anchors[0].x, maxX = anchors[0].x, minY = anchors[0].y, maxY = anchors[0].y;
  for (int i = 1; i < 4; i++) {
    minX = min(minX, anchors[i].x); maxX = max(maxX, anchors[i].x);
    minY = min(minY, anchors[i].y); maxY = max(maxY, anchors[i].y);
  }
  float mx = max((maxX - minX) * 0.15f, 50.0f);
  float my = max((maxY - minY) * 0.15f, 50.0f);
  float loX = minX - mx, hiX = maxX + mx, loY = minY - my, hiY = maxY + my;
  float cx = constrain(x, loX, hiX);
  float cy = constrain(y, loY, hiY);
  clamped = (cx != x) || (cy != y);
  x = cx; y = cy;
}

void processUpdate(float rawD[4]) {

  AnchorCfg* matched[4]; float corrected[4]; int mcount = 0;

  for (int uwbId = 0; uwbId < 4; uwbId++) {
    AnchorCfg* a = findAnchorByUwbId(uwbId);
    if (!a) continue;
    float filtered = medianFilter(uwbId, rawD[uwbId]);
    float calibrated = -1;
    if (filtered > 0) {
      calibrated = filtered - a->cal;
      if (calibrated <= 0) calibrated = -1;
    }
    matched[mcount] = a;
    corrected[mcount] = slantCorrect(*a, calibrated);
    mcount++;
    
  }

  // First time all 4 anchors are heard from and nothing is configured yet,
  // kick off a survey automatically - no button needed for the initial setup.
  // v3-3: the survey is NO LONGER started automatically. The web page asks
  // "Do you want to auto-calibrate?" after CONFIGURE / Reconfigure and only then calls /survey/start.

  float x = 0, y = 0, residual = 0;
  bool ok = solvePositionLinear(matched, corrected, mcount, x, y, residual);
  if (!anchorsConfigured) ok = false;   // never show/act on a position from default (fake) anchor coordinates
  bool clamped = false;
  if (ok) clampToBounds(x, y, clamped);
  if (ok) roverOnPosition(x, y);
  if (ok) { lastSolvedX = x; lastSolvedY = y; lastSolvedMs = millis(); }
  if (ok && svyState == SVY_IDLE) checkAnchorHealth(residual);   // don't judge health mid-survey

  StaticJsonDocument<384> doc;   // ArduinoJson v6: fixed-size doc instead of the v7-only bare JsonDocument
  doc["type"] = "tag_update";
  doc["tag"] = 0;
  JsonArray da = doc["distances"].to<JsonArray>();
  for (int i = 0; i < 4; i++) da.add(rawD[i]);
  if (ok) {
    doc["x"] = x;
    doc["y"] = y;
    doc["residual_cm"] = roundf(residual * 10) / 10.0;
    doc["clamped"] = clamped;
  }
  String out;
  serializeJson(doc, out);
  ws.textAll(out);

#if DEBUG_SERIAL
  static int rateCount = 0;
  static unsigned long lastPrint = 0;
  rateCount++;
  if (millis() - lastPrint >= 2000) {
    SERIAL_LOG.printf("[rate] %.1f updates/sec\n", rateCount / 2.0);
    rateCount = 0;
    lastPrint = millis();
  }
#endif
}

/* ================== Web routes ================== */

void fillAnchorsDoc(JsonDocument &doc) {
  JsonObject anchorsObj = doc["anchors"].to<JsonObject>();
  for (int i = 0; i < 4; i++) {
    JsonObject a = anchorsObj[anchors[i].name].to<JsonObject>();
    a["x"] = anchors[i].x; a["y"] = anchors[i].y; a["z"] = anchors[i].z; a["cal"] = anchors[i].cal;
  }
  JsonArray grid = doc["grid"].to<JsonArray>();
  for (int i = 0; i < 4; i++) {
    int j = (i + 1) % 4;
    float d = hypot(anchors[j].x - anchors[i].x, anchors[j].y - anchors[i].y);
    JsonObject g = grid.createNestedObject();   // ArduinoJson v6: no add<JsonObject>(), use createNestedObject()
    g["from"] = anchors[i].name; g["to"] = anchors[j].name;
    g["distance_cm"] = roundf(d * 10) / 10.0;
  }
  doc["tagHeight"] = tagHeightCm;
  doc["configured"] = anchorsConfigured;
}

void broadcastAnchorsUpdated() {
  StaticJsonDocument<768> doc;   // ArduinoJson v6: fixed-size doc instead of the v7-only bare JsonDocument
  doc["type"] = "anchors_updated";
  fillAnchorsDoc(doc);
  String out; serializeJson(doc, out);
  ws.textAll(out);
}

void handleSetAnchorsBody(String &body, AsyncWebServerRequest *request) {
  StaticJsonDocument<768> doc;   // ArduinoJson v6: fixed-size doc instead of the v7-only bare JsonDocument
  if (deserializeJson(doc, body) || !doc["anchors"].is<JsonArray>()) {
    request->send(400, "text/plain", "bad request");
    return;
  }
  JsonArray arr = doc["anchors"].as<JsonArray>();
  if (arr.size() != 4) {
    request->send(400, "text/plain", "need exactly 4 anchors");
    return;
  }
  int i = 0;
  for (JsonObject a : arr) {
    anchors[i].name = a["name"].as<String>();
    anchors[i].x = a["x"].as<float>();
    anchors[i].y = a["y"].as<float>();
    anchors[i].z = a["z"] | 0.0f;
    anchors[i].cal = a["cal"] | 0.0f;
    i++;
  }
  if (doc["tagHeight"].is<float>()) tagHeightCm = doc["tagHeight"].as<float>();

  anchorsConfigured = true;
  savePrefs();
  for (int k = 0; k < 4; k++) { distHistCount[k] = 0; distHistIdx[k] = 0; }

  broadcastAnchorsUpdated();
  request->send(200, "text/plain", "ok");
}

void onWsEvent(AsyncWebSocket *srv, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    SERIAL_LOG.printf("WS client #%u connected\n", client->id());
  } else if (type == WS_EVT_DISCONNECT) {
    SERIAL_LOG.printf("WS client #%u disconnected\n", client->id());
  }
}

/* ================== Embedded webpage (adapted from index.html) ================== */
/* Same UI as before (v3-12: home page removed - opens straight on the grid with "-" until configured) - shape detection, calibration inputs, grid, diagnostics -
   with the Socket.IO client replaced by a plain browser WebSocket, so the page
   has zero external dependencies (works even with no internet on this WiFi). */
const char INDEX_HTML[] PROGMEM = R"HTMLPAGE(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>UWB Live Tracking & Grid Detection</title>
<style>
  body { background: #121212; color: #e0e0e0; font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif; text-align: center; margin: 0; padding: 20px; }
  h1 { color: #00b8ff; margin-bottom: 4px; }
  #status { font-size: 14px; color: #888; margin-bottom: 12px; }
  #status.connected { color: #00e676; }
  #controls { margin-bottom: 14px; }
  button { background: #0066ff; color: #fff; border: none; padding: 10px 18px; margin: 0 6px; border-radius: 6px; cursor: pointer; font-weight: bold; }
  button:hover { background: #0052cc; }
  button.danger { background: #d32f2f; }
  button.danger:hover { background: #b71c1c; }
  #setupBar { display: none; background: #1e1e1e; padding: 16px; border-radius: 8px; margin: 0 auto 12px auto; max-width: 820px; border: 1px solid #333; }
  #coordTable { margin: 0 auto 12px auto; border-collapse: collapse; }
  #coordTable th { color: #00b8ff; font-size: 13px; padding: 6px 10px; }
  #coordTable td { padding: 4px 10px; }
  #coordTable input { width: 90px; padding: 7px; background: #2a2a2a; color: #fff; border: 1px solid #444; border-radius: 4px; text-align: center; font-size: 14px; }
  #coordTable input:focus { outline: none; border-color: #0066ff; }
  .anchor-label { font-weight: bold; color: #ffb74d; }
  canvas { background: #1a1a1a; border-radius: 8px; box-shadow: 0 0 20px rgba(0,0,0,0.8); border: 1px solid #333; }
  #coords { margin-top: 10px; font-size: 18px; color: #00e676; font-weight: bold; }
  #shapeBanner { margin: 14px auto 0 auto; max-width: 650px; background: #1b2838; border: 1px solid #0066ff; border-radius: 8px; padding: 12px 18px; }
  #shapeName { font-size: 20px; font-weight: bold; color: #00b8ff; }
  #shapeDetail { font-size: 13px; color: #aaa; margin-top: 6px; line-height: 1.6; }
  #gridDetails { margin-top: 15px; font-size: 14px; color: #bbb; display: flex; justify-content: center; gap: 20px; flex-wrap: wrap; }
  .grid-card { background: #222; padding: 8px 14px; border-radius: 6px; border-left: 3px solid #0066ff; }
  #diagRow { margin-top: 10px; font-size: 13px; color: #888; display: flex; justify-content: center; gap: 16px; flex-wrap: wrap; }
  #diagRow span { background: #1c1c1c; padding: 4px 10px; border-radius: 5px; }
  .clamp-warning { color: #ff5252; font-weight: bold; }
  #roverPanel { margin: 14px auto 0 auto; max-width: 720px; background: #1e1e1e; border: 1px solid #333; border-radius: 8px; padding: 14px; }
  #roverPanel h3 { margin: 0 0 10px 0; color: #ffb74d; }
  #roverPanel input[type=number] { width: 80px; padding: 7px; background: #2a2a2a; color: #fff; border: 1px solid #444; border-radius: 4px; text-align: center; font-size: 14px; }
  #roverPanel label { color: #bbb; font-size: 13px; margin: 0 4px 0 10px; }
  #goBtn { background: #00a152; } #goBtn:hover { background: #007a3d; }
  #stopBtn { background: #d32f2f; font-size: 20px; padding: 10px 26px; }
  #roverStatus { margin-top: 10px; font-size: 15px; color: #00e676; min-height: 20px; }
  #roverCmdMsg { margin-top: 6px; font-size: 13px; color: #ffb74d; min-height: 16px; }
  #roverTune { display: none; margin-top: 12px; border-top: 1px solid #333; padding-top: 12px; text-align: left; }
  #roverTune .row { margin: 8px 0; }
  #roverTune .hint { color: #777; font-size: 12px; margin: 2px 0 0 0; }
  #configureBtn:hover { background: #007a3d; }
  #cfgModal { display: none; position: fixed; inset: 0; background: rgba(0,0,0,0.75); z-index: 1000; align-items: center; justify-content: center; }
  #cfgBox { background: #1e1e1e; border: 1px solid #333; border-radius: 12px; padding: 28px 34px; max-width: 480px; width: 90%; text-align: center; }
  #cfgBox h2 { margin: 0 0 14px 0; color: #00b8ff; font-size: 22px; }
  #cfgBox button { margin: 8px 6px 0 6px; font-size: 16px; padding: 10px 28px; }
  #cfgRetry { display: none; background: #3a2a12; border: 1px solid #ff9800; color: #ffcc80; border-radius: 8px; padding: 8px 12px; margin: 0 0 14px 0; font-size: 13px; line-height: 1.45; text-align: left; font-weight: bold; }
  #cfgRingWrap { margin: 4px 0 8px 0; text-align: center; }
  #cfgRingArc { transition: stroke-dashoffset 0.45s linear; }
  #cfgAutoTime { color: #aaa; font-size: 15px; margin-top: 4px; font-variant-numeric: tabular-nums; }
  #cfgYesBtn { background: #00a152; } #cfgYesBtn:hover { background: #007a3d; }
  button.small { padding: 7px 12px; font-size: 13px; background: #37474f; } button.small:hover { background: #263238; }
  /* ===== v3-8 layout: one screen, no scrolling. Map + destination = left 70%, controls = right 30%. Explanations live in the Help dialog. ===== */
  html, body { height: 100%; overflow: hidden; }
  body { padding: 0; }
  #app { height: 100vh; }
  #appWrap { display: flex; height: 100%; }
  #leftPane { flex: 7 1 0; min-width: 0; display: flex; flex-direction: column; padding: 6px 6px 6px 8px; box-sizing: border-box; }
  #mapBox { flex: 1; min-height: 0; display: flex; align-items: center; justify-content: center; }
  /* Tag location + destination now live in the right pane */
  #locBox { margin: 6px 0 4px 0; }
  #locBox #coords { margin: 0; font-size: 15px; text-align: left; line-height: 1.35; }
  #destBar { margin: 0 0 16px 0; display: grid; grid-template-columns: auto auto 1fr auto 1fr; align-items: center; gap: 8px; }
  #destBar label { color: #ffffff; font-size: 15px; font-weight: 600; margin: 0; white-space: nowrap; }
  #destBar .dLbl { margin-right: 10px; }
  #destBar input::placeholder { color: #9aa0a6; }
  #destBar input { width: 100%; min-width: 0; box-sizing: border-box; padding: 14px 4px; background: #2a2a2a; color: #fff; border: 1px solid #444; border-radius: 4px; text-align: center; font-size: 14px; }
  .btnRow { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; margin: 0 0 16px 0; }
  .btnRow button { margin: 0; padding: 0 6px; min-height: 60px; font-size: 20px; display: flex; align-items: center; justify-content: center; gap: 8px; }
  .btnRow button .ic { font-size: 30px; line-height: 1; }
  #rpHead { margin: 12px 0 14px 0; }
  #locBox { margin: 16px 0 10px 0; }
  #roverStatus { margin-top: 8px; line-height: 1.5; }
  #roverCmdMsg { margin-top: 6px; }
  #goBtn { flex: 2; }
  #goRow { grid-template-columns: 2fr 1fr; }
  #tuneBtn { width: 100%; margin: 12px 0 16px 0; min-height: 52px; font-size: 20px; }
  #rightPane { flex: 3 1 0; min-width: 290px; box-sizing: border-box; padding: 10px 12px 10px 8px; display: flex; flex-direction: column; overflow-y: auto; border-left: 1px solid #262626; text-align: left; }
  #rpHead { display: flex; justify-content: space-between; align-items: center; gap: 10px; }
  #batt { display: flex; align-items: center; gap: 6px; font-size: 15px; font-weight: bold; flex-shrink: 0; color: var(--txt2); }
  #rpTitle { color: #00b8ff; font-size: 22px; font-weight: bold; line-height: 1.15; }
  #rightPane #status { margin: 2px 0 8px 0; font-size: 14px; }
  #anomalyBanner { display: none; margin: 0 0 8px 0; background: #3a1f1f; border: 1px solid #ff5252; border-radius: 8px; padding: 7px 10px; color: #ffb3b3; font-size: 12px; }
  #btnGrid { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; margin: 2px 0 6px 0; }
  #btnGrid button { margin: 0; padding: 9px 6px; font-size: 13px; }
  #btnGrid { grid-template-columns: 1fr; }
  #btnGrid button { font-size: 15px; padding: 11px 6px; }
  #rpBtns button, #rpBtns2 button { margin: 0; flex: 1; }
  #rpBtns2 { display: flex; gap: 6px; }
  #restartCloseBtn { display: none; margin: 14px auto 0 auto; }
  #helpBtn { padding: 5px 10px; font-size: 14px; white-space: nowrap; }
  #roverStatus { margin-top: 4px; font-size: 15px; min-height: 60px; text-align: left; }
  #roverCmdMsg { margin-top: 2px; font-size: 15px; min-height: 18px; text-align: left; }
  #rightPane > * { flex-shrink: 0; }   /* v3-17: never squeeze a row smaller than its text (that made the lines overlap) */
  #rightPane #shapeBanner { margin: 8px 0 0 0; max-width: none; padding: 8px 10px; text-align: left; }
  #rightPane #shapeName { font-size: 14px; }
  #rightPane #shapeDetail { display: none; }   /* only the shape name is shown; sides/diagonals are in the cards below */
  #residual { margin-top: 6px; font-size: 12.5px; color: #888; text-align: left; }
  #rightPane #diagRow { justify-content: flex-start; margin-top: 6px; font-size: 11.5px; gap: 8px; }
  #rightPane #gridDetails { margin-top: 8px; display: grid; grid-template-columns: 1fr 1fr; gap: 6px; font-size: 12px; text-align: left; }
  #rightPane .grid-card { padding: 5px 8px; }
  /* Setup & Test Drive: the headings above stay; only the controls below are replaced by this boxed grid */
  #roverTune { display: none; margin: 8px 0 0 0; padding: 14px; background: #1e1e1e; border: 1px solid #333; border-radius: 10px; text-align: left; }
  #roverTune #tuneHead { display: flex; gap: 6px; margin-bottom: 8px; }
  #roverTune #tuneHead button { margin: 0; flex: 1; padding: 14px 6px; font-size: 15px; }
  #roverTune .sec { color: #ffb74d; font-weight: bold; font-size: 13px; margin: 10px 0 5px 0; }
  #roverTune .jogGrid { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
  #roverTune .jogGrid button { margin: 0; padding: 14px 6px; font-size: 15px; }
  #roverTune .setGrid { display: grid; grid-template-columns: 1fr 1fr; gap: 6px 8px; }
  #roverTune label { display: block; color: #bbb; font-size: 12px; margin: 0 0 2px 0; }
  #roverTune .chk { display: flex; align-items: center; gap: 6px; margin: 5px 0 0 0; font-size: 12.5px; }
  #roverTune input[type=number] { width: 100%; box-sizing: border-box; padding: 6px; background: #2a2a2a; color: #fff; border: 1px solid #444; border-radius: 4px; text-align: center; font-size: 14px; }
  #roverTune #cfgSave { margin: 10px 0 0 0; width: 100%; }
  #setupBar { position: fixed; z-index: 900; left: 50%; top: 50%; transform: translate(-50%, -50%); width: min(780px, 94vw); max-height: 92vh; overflow: auto; box-sizing: border-box; box-shadow: 0 0 0 100vmax rgba(0,0,0,0.72), 0 10px 40px #000; }
  #helpModal { display: none; position: fixed; inset: 0; background: rgba(0,0,0,0.78); z-index: 1100; align-items: center; justify-content: center; }
  #helpBox { background: #1e1e1e; border: 1px solid #333; border-radius: 12px; width: min(880px, 94vw); max-height: 90vh; display: flex; flex-direction: column; text-align: left; }
  #helpHead { display: flex; justify-content: space-between; align-items: center; padding: 12px 18px; border-bottom: 1px solid #333; }
  #helpHead h2 { margin: 0; color: #00b8ff; font-size: 20px; }
  #helpHead button { margin: 0; }
  #helpBody { overflow-y: auto; padding: 6px 22px 16px 22px; font-size: 13.5px; line-height: 1.55; color: #ccc; }
  #helpBody h3 { color: #ffb74d; margin: 14px 0 4px 0; font-size: 15px; }
  #helpBody ul { margin: 4px 0; padding-left: 20px; }
  #helpBody li { margin: 2px 0; }
  #helpBody b { color: #fff; }
  #helpBody .dim { color: #888; }
  @media (max-width: 820px) {
    html, body { overflow: auto; height: auto; }
    #app { height: auto; }
    #appWrap { flex-direction: column; height: auto; }
    #leftPane, #rightPane { flex: none; width: 100%; padding: 8px; border-left: 0; overflow: visible; }
    #mapBox { flex: none; width: 100%; aspect-ratio: 1 / 1; }
  }
  /* ===== v3-10: light / dark theme. The class "light" is put on <html>; dark is the default. ===== */
  :root { color-scheme: dark; --ok: #00e676; --warn: #ffb74d; --bad: #ff5252; --muted: #888; --dim: #777; --txt2: #bbb; --acc: #00b8ff; }
  .light { color-scheme: light; --ok: #00873d; --warn: #b45f00; --bad: #d32f2f; --muted: #5f6b7a; --dim: #5f6b7a; --txt2: #3d4856; --acc: #0066cc; }
  body, button, canvas, input { transition: background-color .15s, color .15s, border-color .15s; }
  #rpTop { display: flex; flex-direction: column; align-items: stretch; gap: 8px; }
  button.themeBtn { margin: 0; padding: 5px 10px; font-size: 14px; background: #37474f; white-space: nowrap; }
  .light body { background: #f2f4f8; color: #1c2430; }
  .light h1, .light #rpTitle, .light #cfgBox h2, .light #helpHead h2, .light #coordTable th { color: var(--acc); }
  .light #status { color: #5f6b7a; } .light #status.connected { color: var(--ok); }
  .light #coords { color: var(--ok); }
  .light canvas { background: #ffffff; border: 1px solid #c4ccd8; box-shadow: 0 0 14px rgba(0,0,0,0.16); }
  .light #setupBar, .light #landing, .light #cfgBox, .light #helpBox, .light #roverPanel { background: #ffffff; border-color: #c4ccd8; }
  .light #coordTable input, .light #destBar input, .light #roverTune input[type=number], .light #tagHeight, .light #roverPanel input[type=number] { background: #ffffff !important; color: #111 !important; border: 1px solid #aeb8c6 !important; }
  .light .anchor-label, .light #roverTune .sec, .light #helpBody h3, .light #landing ol b, .light #roverPanel h3 { color: var(--warn); }
  .light #destBar label, .light #roverTune label { color: #3d4856; }
  .light #rightPane { border-left: 1px solid #ccd3de; }
  .light #shapeBanner { background: #e8f0fb; border-color: #0066ff; }
  .light #shapeName { color: #0050c8; }
  .light #shapeDetail { color: #44505e; }
  .light .grid-card { background: #e6eaf0; color: #1c2430; border-left-color: #0066ff; }
  .light #gridDetails { color: #2b3542; }
  .light #diagRow span { background: #e3e8ef; }
  .light #residual { color: var(--muted); }
  .light #roverCmdMsg { color: var(--warn); }
  .light #anomalyBanner { background: #fdecea; border-color: #d32f2f; color: #8a1f1f; }
  .light #cfgRetry { background: #fff3e0; border-color: #fb8c00; color: #8a4b00; }
  .light #cfgAutoTime { color: #4a5563; }
  .light #cfgModal { background: rgba(20,30,45,0.45); }
  .light #helpModal { background: rgba(20,30,45,0.5); }
  .light #setupBar { box-shadow: 0 0 0 100vmax rgba(20,30,45,0.45), 0 10px 40px rgba(0,0,0,0.3); }
  .light #helpHead { border-bottom-color: #d7dde6; }
  .light #helpBody { color: #2b3542; } .light #helpBody b { color: #000; } .light #helpBody .dim { color: var(--muted); }
  .light #roverTune { background: #ffffff; border-color: #c4ccd8; box-shadow: 0 0 14px rgba(0,0,0,0.12); }
  /* ===== v3-11: Restart button + "restarting" overlay ===== */
  button.rstBtn { margin: 0; padding: 5px 10px; font-size: 14px; background: #8a5a00; white-space: nowrap; }
  button.rstBtn:hover { background: #6d4700; }
  #rpBtns { display: flex; gap: 6px; }
  #restartOverlay { display: none; position: fixed; inset: 0; background: rgba(0,0,0,0.82); z-index: 1500; align-items: center; justify-content: center; }
  #restartBox { background: #1e1e1e; border: 1px solid #333; border-radius: 12px; padding: 26px 34px; max-width: 460px; width: 90%; text-align: center; }
  #restartBox h2 { margin: 0 0 12px 0; color: var(--acc); font-size: 21px; }
  #restartMsg { color: var(--warn); font-size: 15px; line-height: 1.5; min-height: 46px; white-space: pre-line; }
  #restartTime { color: var(--muted); font-size: 14px; margin-top: 6px; font-variant-numeric: tabular-nums; }
  .light #restartOverlay { background: rgba(20,30,45,0.55); }
  .light #restartBox { background: #ffffff; border-color: #c4ccd8; }
  /* ===== v3-15: compact test-drive box so it fits the screen without scrolling ===== */
  #rightPane.tuning #rpHead { margin: 8px 0 6px 0; }
  #rightPane.tuning #locBox { margin: 6px 0 2px 0; }
  #rightPane.tuning #roverStatus { margin-top: 2px; }
  #rightPane.tuning #roverCmdMsg { margin-top: 0; min-height: 0; }
  #rightPane.tuning #roverTune { margin: 6px 0 0 0; padding: 10px 12px; }
  #rightPane.tuning #roverTune #tuneHead { margin-bottom: 4px; gap: 8px; }
  #rightPane.tuning #roverTune #tuneHead button { padding: 10px 6px; font-size: 14px; }
  #rightPane.tuning #roverTune .sec { margin: 8px 0 4px 0; }
  #rightPane.tuning #roverTune .jogGrid { gap: 6px 8px; }
  #rightPane.tuning #roverTune .jogGrid button { padding: 10px 6px; font-size: 14px; }
  #rightPane.tuning #roverTune label { margin: 0 0 1px 0; font-size: 12px; }
  #rightPane.tuning #roverTune input[type=number] { padding: 5px; font-size: 14px; }
  #rightPane.tuning #roverTune .chk { margin: 3px 0 0 0; }
  #rightPane.tuning #roverTune #cfgSave { margin: 8px 0 0 0; padding: 10px 6px; font-size: 14px; }
  @media (max-height: 800px) {
    #rightPane.tuning #rpTop { gap: 4px; }
    #rightPane.tuning #roverTune .jogGrid button, #rightPane.tuning #roverTune #tuneHead button, #rightPane.tuning #roverTune #cfgSave { padding: 7px 6px; }
    #rightPane.tuning #roverTune .sec { margin: 5px 0 3px 0; }
    #rightPane.tuning #roverTune input[type=number] { padding: 3px; }
  }
  /* v3-16: the box fills exactly the space left under the status lines; the status area keeps room for the "arrived" message */
  #rightPane.tuning { overflow-y: hidden; }
  #rightPane.tuning > * { flex-shrink: 0; }
  #rightPane.tuning #roverStatus { min-height: 62px; margin-top: 4px; line-height: 1.5; }
  #rightPane.tuning #roverCmdMsg { min-height: 18px; margin-top: 2px; }
  #rightPane.tuning #roverTune { display: flex; flex-direction: column; justify-content: flex-start; gap: 8px; flex: 1 1 0; min-height: 0; margin: 4px 0 0 0; overflow-y: auto; }
  #rightPane.tuning #roverTune .jogGrid { flex: 1 1 auto; grid-auto-rows: minmax(36px, 1fr); max-height: 250px; min-height: 80px; }
  #rightPane.tuning #roverTune .jogGrid button { padding-top: 0; padding-bottom: 0; }
  #rightPane.tuning #roverTune #cfgSave { margin-top: auto; }
  #rightPane.tuning #roverTune #tuneHead { margin-bottom: 0; }
  #rightPane.tuning #roverTune #tuneHead button, #rightPane.tuning #roverTune .jogGrid button, #rightPane.tuning #roverTune #cfgSave { padding-top: 11px; padding-bottom: 11px; }
  #rightPane.tuning #roverTune .sec { margin: 0 0 4px 0; }
  #rightPane.tuning #roverTune .chk { margin: 0; }
  #rightPane.tuning #roverTune #cfgSave { margin: 0; }
  @media (max-height: 800px) {
    #rightPane.tuning #roverStatus { min-height: 54px; }
    #rightPane.tuning #roverTune #tuneHead button, #rightPane.tuning #roverTune .jogGrid button, #rightPane.tuning #roverTune #cfgSave { padding-top: 7px; padding-bottom: 7px; }
  }
  @media (max-height: 700px) {
    #rightPane.tuning #rpTop { gap: 3px; }
    #rightPane.tuning #roverStatus { min-height: 40px; font-size: 12px; }
    #rightPane.tuning #roverCmdMsg { min-height: 0; }
    #rightPane.tuning #roverTune { padding: 6px 10px; gap: 4px; }
    #rightPane.tuning #roverTune .jogGrid { grid-auto-rows: minmax(30px, 1fr); min-height: 64px; }
    #rightPane.tuning #roverTune #tuneHead button, #rightPane.tuning #roverTune #cfgSave { padding-top: 5px; padding-bottom: 5px; }
    #rightPane.tuning #roverTune .sec { margin: 0 0 2px 0; }
    #rightPane.tuning #roverTune label { font-size: 11px; }
    #rightPane.tuning #roverTune input[type=number] { padding: 2px; font-size: 13px; }
    #rightPane.tuning #roverTune .chk { font-size: 12px; }
  }
  /* v3-17: normal view on shorter windows - tighter rows so it still fits without scrolling */
  @media (max-height: 800px) {
    .btnRow { margin-bottom: 10px; gap: 10px; }
    .btnRow button { min-height: 60px; font-size: 20px; }
    #destBar { margin-bottom: 10px; }
    #destBar input { padding: 9px 4px; }
    #rpHead { margin: 12px 0 12px 0; }
    #locBox { margin: 10px 0 6px 0; }
    #tuneBtn { min-height: 44px; margin: 20px 0 10px 0; }
  }
  @media (max-height: 700px) {
    .btnRow { margin-bottom: 7px; }
    .btnRow button { min-height: 40px; }
    #destBar { margin-bottom: 7px; }
    #destBar input { padding: 6px 4px; }
    #locBox { margin: 6px 0 4px 0; }
    #roverStatus { min-height: 54px; }
    #roverCmdMsg { min-height: 14px; }
    #tuneBtn { min-height: 38px; margin: 18px 0 8px 0; }
  }
  /* ===== v3-18: while Setup & Test Drive is open, show only: Dark mode + Help, UWB Rover / Connected to Tag, Rover Tag Location, status lines, and the box ===== */
  #rightPane.tuning #rpBtns2 { display: none; }
  #rightPane.tuning #roverStatus { min-height: 68px; }
  #rightPane.tuning #roverCmdMsg { min-height: 22px; }
  @media (max-height: 800px) {
    #rightPane.tuning #roverTune { gap: 5px; }
    #rightPane.tuning #roverTune .jogGrid { grid-auto-rows: minmax(32px, 1fr); }
  }
  @media (max-height: 640px) {
    #rightPane.tuning #roverTune { gap: 3px; padding: 5px 10px; }
    #rightPane.tuning #roverTune .jogGrid { grid-auto-rows: minmax(28px, 1fr); }
    #rightPane.tuning #roverStatus { min-height: 62px; }
  }
</style>
</head>
<body>
<div id="app">
<div id="appWrap">
  <div id="leftPane">
    <div id="mapBox"><canvas id="map" width="650" height="650"></canvas></div>
  </div>
  <div id="rightPane">
    <div id="rpTop"><div id="rpBtns"><button id="themeBtn" class="small themeBtn"></button><button id="helpBtn" class="small">? Help</button></div><div id="rpBtns2"><button id="restartBtn" class="small rstBtn">&#8635; Restart tag</button><button id="restartAnchorsBtn" class="small rstBtn">&#8635; Restart anchors</button></div></div>
    <div id="rpHead"><div id="rpHeadL"><div id="rpTitle">UWB Rover</div><div id="status">Connecting to server...</div></div>
      <div id="batt" title="Battery: no reading"><svg viewBox="0 0 40 20" width="40" height="20"><rect x="1" y="2" width="33" height="16" rx="3" fill="none" stroke="currentColor" stroke-width="2"></rect><rect x="35" y="7" width="4" height="6" rx="1" fill="currentColor"></rect><rect id="battFill" x="3.5" y="4.5" width="0" height="11" rx="1.5" fill="var(--muted)"></rect></svg><span id="battPct">--</span></div></div>
    <div id="anomalyBanner">Position readings look off - an anchor may have moved. <button id="resurveyBtn" class="small" style="background:#d32f2f; margin:4px 0 0 0;">Re-Survey Anchors</button></div>
    <div id="mainTop">
      <div class="btnRow" id="cfgRow"><button id="calibBtn"><span class="ic">&#9678;</span>Calibration</button><button id="manualBtn"><span class="ic">&#9998;&#xFE0E;</span>Manual</button></div>
      <div id="destBar"><label class="dLbl">Destination</label><label for="destX">X</label><input id="destX" type="number" step="any" placeholder="cm"><label for="destY">Y</label><input id="destY" type="number" step="any" placeholder="cm"></div>
      <div class="btnRow" id="goRow"><button id="goBtn"><span class="ic">&#9654;&#xFE0E;</span>Set Destination &amp; Start</button><button id="stopBtn" class="danger"><span class="ic">&#9632;</span>Abort</button></div>
    </div>
    <div id="locBox"><div id="coords">Rover Tag Location: X = - | Y = -</div></div>
    <div id="roverStatus">Rover: waiting for data...</div>
    <div id="roverCmdMsg"></div>
    <div id="mainView">
      <button id="tuneBtn">Setup &amp; Test Drive</button>
      <div id="shapeBanner"><div id="shapeName">Detected Shape: -</div><div id="shapeDetail">-</div></div>
      <div id="residual">Residual error: -</div>
      <div id="diagRow"><span id="rateEl">Updates/sec: -</span><span id="ageEl">Last update: -</span></div>
      <div id="gridDetails"><div class="grid-card"><strong>A0 &#10142; A1:</strong> -</div><div class="grid-card"><strong>A1 &#10142; A2:</strong> -</div><div class="grid-card"><strong>A2 &#10142; A3:</strong> -</div><div class="grid-card"><strong>A3 &#10142; A0:</strong> -</div></div>
    </div>
    <div id="roverTune">
      <div id="tuneHead"><button id="tuneBack" class="small">&larr; Back</button><button id="stopBtn2" class="danger">Abort</button></div>
      <div class="sec">Test drive</div>
      <div class="jogGrid">
        <button class="small" data-jog="f">Forward</button>
        <button class="small" data-jog="b">Backward</button>
        <button class="small" data-jog="l">Spin Left</button>
        <button class="small" data-jog="r">Spin Right</button>
      </div>
      <div class="setGrid" style="margin-top:6px;"><div><label>Time (ms)</label><input id="jogMs" type="number" value="1000" step="100"></div></div>
      <div class="sec">Rover settings</div>
      <div class="setGrid">
        <div><label>Drive speed (60-255)</label><input id="cfgDs" type="number"></div>
        <div><label>Turn speed (60-255)</label><input id="cfgTs" type="number"></div>
        <div><label>Turn rate (deg/sec)</label><input id="cfgTr" type="number" step="any"></div>
        <div><label>Arrival tolerance (cm)</label><input id="cfgTol" type="number" step="any"></div>
      </div>
      <label class="chk"><input id="cfgIl" type="checkbox" checked> Invert LEFT motor</label>
      <label class="chk"><input id="cfgIr" type="checkbox" checked> Invert RIGHT motor</label>
      <label class="chk"><input id="cfgSw" type="checkbox"> Swap LEFT/RIGHT sides</label>
      <button id="cfgSave" class="small" style="background:#0066ff;">Save Settings</button>
    </div>
  </div>
</div>
<div id="setupBar">
  <div style="color:var(--txt2); font-size:13px; margin-bottom:10px;">Enter each anchor's X, Y and height Z, and the tag height, then click Apply.</div>
  <div style="margin-bottom:12px; display:none;">
    <button id="autoDetectBtn">Auto-Detect Anchors</button>
    <span id="svyStatus" style="color:var(--warn); margin-left:10px; font-size:13px;"></span>
  </div>
  <table id="coordTable">
    <tr><th>Anchor</th><th>X (cm)</th><th>Y (cm)</th><th>Height Z (cm)</th><th>Cal Offset (cm)</th></tr>
    <tr><td class="anchor-label">A0</td><td><input id="a0x" type="number" step="any" value="0"></td><td><input id="a0y" type="number" step="any" value="0"></td><td><input id="a0z" type="number" step="any" value="0"></td><td><input id="a0cal" type="number" step="any" value="0"></td></tr>
    <tr><td class="anchor-label">A1</td><td><input id="a1x" type="number" step="any" value="600"></td><td><input id="a1y" type="number" step="any" value="0"></td><td><input id="a1z" type="number" step="any" value="0"></td><td><input id="a1cal" type="number" step="any" value="0"></td></tr>
    <tr><td class="anchor-label">A2</td><td><input id="a2x" type="number" step="any" value="600"></td><td><input id="a2y" type="number" step="any" value="400"></td><td><input id="a2z" type="number" step="any" value="0"></td><td><input id="a2cal" type="number" step="any" value="0"></td></tr>
    <tr><td class="anchor-label">A3</td><td><input id="a3x" type="number" step="any" value="0"></td><td><input id="a3y" type="number" step="any" value="400"></td><td><input id="a3z" type="number" step="any" value="0"></td><td><input id="a3cal" type="number" step="any" value="0"></td></tr>
  </table>
  <div style="margin-bottom:12px;">
    <label style="color:var(--txt2); font-size:13px;">Tag height above floor (cm):</label>
    <input id="tagHeight" type="number" step="any" value="0" style="width:80px; padding:6px; margin-left:8px; background:#2a2a2a; color:#fff; border:1px solid #444; border-radius:4px; text-align:center;">
  </div>
  <div style="color:var(--dim); font-size:12px; margin-bottom:6px;">Height Z = how much higher each anchor is mounted than the tag. Corrects for slant-range error.</div>
  <div style="color:var(--dim); font-size:12px; margin-bottom:10px;">Cal Offset = that anchor's fixed ranging bias in cm. Leave at 0 until you calibrate.</div>
  <button id="applyBtn">Apply Anchor Coordinates</button>
  <button id="cancelSetupBtn" class="danger">Cancel</button>
  <div id="setupStatus" style="color:var(--warn); margin-top: 10px; min-height: 18px;"></div>
</div>
</div>
<div id="cfgModal"><div id="cfgBox">
  <div id="cfgAsk">
    <h2>Auto-calibrate anchors?</h2>
    <div style="color:var(--txt2); font-size:14px; line-height:1.6;">The anchors can measure the distances between each other and work out their own X/Y positions (takes 1-2 minutes). Choose <b>No</b> to type the coordinates in yourself.</div>
    <button id="cfgYesBtn">Yes</button><button id="cfgNoBtn">No</button>
    <div><button id="cfgCancelBtn" class="small">Cancel</button></div>
  </div>
  <div id="cfgAuto" style="display:none;">
    <div id="cfgRetry"></div>
    <h2>Auto-detecting anchors</h2>
    <div id="cfgRingWrap"><svg id="cfgRing" viewBox="0 0 120 120" width="132" height="132">
      <circle cx="60" cy="60" r="52" fill="none" stroke="var(--muted)" stroke-opacity="0.25" stroke-width="10"></circle>
      <circle id="cfgRingArc" cx="60" cy="60" r="52" fill="none" stroke="var(--acc)" stroke-width="10" stroke-linecap="round" stroke-dasharray="326.73" stroke-dashoffset="326.73" transform="rotate(-90 60 60)"></circle>
      <text id="cfgRingTxt" x="60" y="68" text-anchor="middle" font-size="24" font-weight="bold" fill="currentColor">0%</text>
    </svg></div>
    <div id="cfgAutoMsg" style="color:var(--warn); font-size:16px; min-height:44px; line-height:1.5;">Starting...</div>
    <div id="cfgAutoTime">Elapsed: 00:00</div>
    <div id="cfgAutoFail" style="display:none;">
      <button id="cfgRetryBtn">Try again</button><button id="cfgManualBtn">Enter manually</button>
    </div>
    <div><button id="cfgAutoCancelBtn" class="small">Cancel</button></div>
  </div>
</div></div>
<div id="restartOverlay"><div id="restartBox">
  <h2 id="restartTitle">Restarting the rover board</h2>
  <div id="restartMsg">Motors stopped. Waiting for the board to come back...</div>
  <div id="restartTime">0 s</div>
  <button id="restartCloseBtn" class="small">Close</button>
</div></div>
<div id="helpModal"><div id="helpBox">
  <div id="helpHead"><h2>Help</h2><button id="helpClose" class="small">Close &#10005;</button></div>
  <div id="helpBody">
    <h3>Set-up steps</h3>
    <ul>
      <li><b>Place and power the 4 anchors</b> (A0, A1, A2, A3) at fixed spots and switch the rover on. X/Y no longer need measuring by hand &mdash; the anchors range each other and solve their own layout. You only need each anchor's height Z above the floor (a straight tape-measure reading) if they are not all mounted at the same height.</li>
      <li><b>Measure the tag height</b> above the floor (cm) on the rover.</li>
      <li>Click <b>Calibration</b> to let the anchors measure their own positions (1-2 minutes), or <b>Manual</b> to type the coordinates in yourself. Until then the map is empty and every value shows <b>-</b>. You can use either button again any time (for example if an anchor gets bumped).</li>
      <li>While auto-calibrating, the pop-up shows the <b>elapsed time</b> and the <b>pass number</b>. If a full pass of A0-A3 leaves gaps (for example an anchor did not answer), an amber <b>Reattempting</b> box at the top explains why and the survey starts again from A0, up to 3 passes in total.</li>
      <li>With manual entry, enter each anchor's X, Y, Z and the tag height, then click <b>Apply Anchor Coordinates</b>. With auto-calibration the map opens by itself when the survey finishes. Carry the rover around by hand first and check that the red dot follows it.</li>
      <li><b>Test the motors</b> with <b>Setup &amp; Test Drive</b>, then <b>send the rover</b> with <b>Set destination &amp; start</b>. Keep 1 m of clear floor around it.</li>
    </ul>
    <h3>The map</h3>
    <ul>
      <li><b>Blue squares</b> = anchors (name and coordinates). The <b>blue outline</b> is the anchor area with each side length; dashed lines are the diagonals. A0 is the origin (0, 0) and +X points toward A1.</li>
      <li><b>Red dot</b> = the rover. The fading dots behind it are its last 30 positions. <b>Dashed grey lines</b> go from the rover to each anchor and show the live measured distance.</li>
      <li>A <b>red ring</b> around the dot means the position had to be forced back inside the safe area &mdash; check calibration.</li>
      <li><b>R</b> = the rover (tag). <b>Yellow cross</b> = destination preview. <b>Green circle</b> = active destination with its arrival tolerance; the dashed green line is the planned path. The <b>white arrow</b> shows which way the rover faces.</li>
    </ul>
    <h3>Destination X and Y</h3>
    <ul>
      <li>Type the destination in <b>centimetres</b> in the two boxes under the map, <b>or click the map</b> to fill them in.</li>
      <li>X and Y are measured from A0 (0, 0). The destination must lie <b>inside the anchor area</b>.</li>
      <li>Press <b>Set destination &amp; start</b> or the <b>Enter</b> key. The rover starts moving immediately.</li>
    </ul>
    <h3>Buttons</h3>
    <ul>
      <li><b>Set destination &amp; start</b> &mdash; sends the destination to the rover and starts the drive.</li>
      <li><b>Abort</b> &mdash; cuts the motors at once and returns the rover to IDLE. Also available inside Setup &amp; Test Drive.</li>
      <li><b>Setup &amp; Test Drive</b> &mdash; opens test-drive buttons and rover settings in the right-hand panel (use &larr; Back to return).</li>
      <li><b>Calibration / Manual</b> &mdash; Calibration measures the anchor positions by itself; Manual opens the form to type them.</li>
      <li><b>Restart tag</b> button (top of the right panel) &mdash; reboots the rover board, like pressing its RST button. The motors stop at once, the page waits while the board starts again (about 20 seconds, because it re-configures its UWB module) and then reloads by itself. Saved anchors and settings are kept. Do not use it while an anchor survey is running. It does not restart the four anchor boards.</li>
      <li><b>Battery icon</b> (next to the title) &mdash; estimated charge of the 4-cell pack, read on one ADC pin through a 100 k / 20 k divider (wiring is in the sketch). <b>--</b> means no reading. It is a voltage estimate, so it is held while the motors run and updates again a moment after they stop.</li>
      <li><b>Restart anchors</b> button (next to Restart tag) &mdash; asks the four anchor boards to reboot themselves. The result for each anchor is shown, and they need about 20 seconds to rejoin. It is refused during a survey or a mission. The anchor sketch needs a <code>/restart</code> route for this to work.</li>
      <li><b>Light / Dark mode</b> button (top of the right panel) &mdash; switches the whole page between a dark and a light colour scheme. Your choice is remembered on this device.</li>
      <li><b>Re-Survey Anchors</b> (red box) &mdash; appears when position quality has been poor for a while, which usually means an anchor was moved. Press it to measure the anchors again. It will not start while the rover is driving.</li>
    </ul>
    <h3>Setup &amp; Test Drive</h3>
    <ul>
      <li><b>Forward / Backward / Spin Left / Spin Right</b> move the rover for the <b>Time (ms)</b> set. Keep it on the floor with free space.</li>
      <li>Forward must move it forward and <b>Spin Left must turn it counter-clockwise</b> (seen from above). If not, use the Invert or Swap boxes below.</li>
      <li><b>Drive speed / Turn speed</b> (60-255) &mdash; motor power when driving and when spinning.</li>
      <li><b>Turn rate</b> &mdash; degrees per second the rover spins at the turn speed. To measure it: press Spin Left with 1000 ms, measure the angle it turned, type that number.</li>
      <li><b>Arrival tolerance</b> (cm) &mdash; how close counts as arrived. Values below the position noise (about 15-25 cm) make the rover circle the target.</li>
      <li><b>Invert LEFT / RIGHT motor</b> reverses a side that spins backwards. <b>Swap LEFT/RIGHT sides</b> exchanges the two sides if they are wired the other way round.</li>
      <li><b>Save Settings</b> stores everything on the rover.</li>
    </ul>
    <h3>Rover status line</h3>
    <ul>
      <li><b>IDLE</b> waiting &bull; <b>PROBING</b> driving about 50 cm straight to find its direction &bull; <b>TURNING / SETTLING</b> spinning to face the target, then a short pause &bull; <b>DRIVING</b> moving toward the target &bull; <b>ARRIVED</b> within tolerance &bull; <b>FAILED</b> stopped for safety &mdash; read the message shown.</li>
    </ul>
    <h3>Detected shape, residual and readouts</h3>
    <ul>
      <li><b>Detected Shape</b> classifies the anchor layout. A square or rectangle gives the best accuracy; a nearly straight line gives poor accuracy and is rejected.</li>
      <li><b>Rover Tag Location</b> (under the map) is the live X, Y in cm.</li>
      <li><b>Residual error</b> shows how well the four distances agree: <b>green</b> below 15 cm is good, <b>orange</b> 15-40 cm is fair, <b>red</b> above 40 cm means a blocked path, a wrong coordinate or a moved anchor.</li>
      <li><b>Updates/sec</b> and <b>Last update</b> show how fresh the position data is (it is capped at 10 per second).</li>
      <li>The small boxes list each <b>anchor-to-anchor side length</b>; compare them with a tape measure.</li>
    </ul>
    <h3>Anchor coordinate form</h3>
    <ul>
      <li><b>X, Y</b> = anchor position in cm from A0. <b>Height Z</b> = how high the anchor is mounted above the floor; it corrects slant-range error. <b>Cal Offset</b> = that anchor's fixed ranging error in cm &mdash; leave at 0 until you calibrate. <b>Tag height</b> = height of the rover's UWB board above the floor.</li>
    </ul>
    <h3>Safety</h3>
    <ul>
      <li>The rover has <b>no obstacle sensors</b>. Keep the floor clear and keep Abort (or the power switch) within reach.</li>
      <li>It stops by itself if position data is lost for 1 second or a drive takes longer than 3 minutes.</li>
    </ul>
  </div>
</div></div>
<script>
const canvas = document.getElementById("map");
const ctx = canvas.getContext("2d");
const statusEl = document.getElementById("status");
const coordsEl = document.getElementById("coords");
const gridDetailsEl = document.getElementById("gridDetails");
const setupBar = document.getElementById("setupBar");
const applyBtn = document.getElementById("applyBtn");
const cancelSetupBtn = document.getElementById("cancelSetupBtn");
const setupStatusEl = document.getElementById("setupStatus");
const shapeNameEl = document.getElementById("shapeName");
const shapeDetailEl = document.getElementById("shapeDetail");
const residualEl = document.getElementById("residual");
const rateEl = document.getElementById("rateEl");
const ageEl = document.getElementById("ageEl");

let anchors = {}, gridData = [], tagTrail = [], lastDistances = [0,0,0,0], tagHeight = 0, lastClamped = false;
const MAX_TRAIL = 30, PADDING = 15;
const ANCHOR_FONT = "bold 15px Arial";   // anchor labels, e.g. A0 (0,0)
const SIDE_FONT = "15px Arial";          // side-length labels along the shape
const SIDE_GAP = 15;                     // how far the side labels sit outside the line (px)
const RANGE_FONT = "15px Arial";         // tag-to-anchor distance labels
const DEST_FONT = "bold 15px Arial";     // destination (x, y) label

let updateTimestamps = [];
setInterval(() => {
  const now = performance.now();
  updateTimestamps = updateTimestamps.filter(t => now - t < 2000);
  const hz = updateTimestamps.length / 2;
  rateEl.textContent = `Updates/sec: ${hz.toFixed(1)}`;
  const lastTs = updateTimestamps[updateTimestamps.length - 1];
  if (lastTs !== undefined) {
    const ageMs = now - lastTs;
    ageEl.textContent = `Last update: ${ageMs < 1000 ? ageMs.toFixed(0) + "ms ago" : (ageMs/1000).toFixed(1) + "s ago"}`;
    ageEl.style.color = ageMs > 1000 ? "var(--bad)" : "var(--muted)";
  }
}, 300);

document.getElementById("calibBtn").onclick = () => startAutoCalibrate();   // v3-14: two buttons instead of the Yes/No question
document.getElementById("manualBtn").onclick = () => startManualEntry();
const autoDetectBtn = document.getElementById("autoDetectBtn"), svyStatusEl = document.getElementById("svyStatus");
const anomalyBannerEl = document.getElementById("anomalyBanner"), resurveyBtn = document.getElementById("resurveyBtn");
function triggerSurvey() {
  fetch("/survey/start").then(r => r.text()).then(t => svyStatusEl.textContent = t === "survey started" ? "Survey running..." : t)
    .catch(() => svyStatusEl.textContent = "Could not reach the rover.");
}
autoDetectBtn.onclick = triggerSurvey;
resurveyBtn.onclick = () => { anomalyBannerEl.style.display = "none"; triggerSurvey(); };
cancelSetupBtn.onclick = () => { setupStatusEl.textContent = ""; setupBar.style.display = "none"; if (configuring) { configuring = false; loadSavedAnchors(); } };

function prefillInputs() {
  ["A0","A1","A2","A3"].forEach((n, i) => {
    if (anchors[n]) {
      document.getElementById(`a${i}x`).value = anchors[n].x;
      document.getElementById(`a${i}y`).value = anchors[n].y;
      document.getElementById(`a${i}z`).value = anchors[n].z || 0;
      document.getElementById(`a${i}cal`).value = anchors[n].cal || 0;
    } else {
      document.getElementById(`a${i}x`).value = ""; document.getElementById(`a${i}y`).value = "";
      document.getElementById(`a${i}z`).value = 0; document.getElementById(`a${i}cal`).value = 0;
    }
  });
  document.getElementById("tagHeight").value = tagHeight;
}

applyBtn.onclick = () => {
  const raw = [];
  for (let i = 0; i < 4; i++) {
    const x = parseFloat(document.getElementById(`a${i}x`).value);
    const y = parseFloat(document.getElementById(`a${i}y`).value);
    const z = parseFloat(document.getElementById(`a${i}z`).value) || 0;
    const cal = parseFloat(document.getElementById(`a${i}cal`).value) || 0;
    if (isNaN(x) || isNaN(y)) { setupStatusEl.textContent = `Anchor A${i} has an invalid coordinate.`; return; }
    raw.push({ name: `A${i}`, x, y, z, cal });
  }
  const newTagHeight = parseFloat(document.getElementById("tagHeight").value) || 0;
  for (let i = 0; i < raw.length; i++)
    for (let j = i + 1; j < raw.length; j++)
      if (raw[i].x === raw[j].x && raw[i].y === raw[j].y) { setupStatusEl.textContent = `A${i} and A${j} are at the same position.`; return; }

  const ordered = orderByAngle(raw);
  fetch("/set_anchors", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ anchors: ordered, tagHeight: newTagHeight }) })
    .then(r => { if (!r.ok) throw new Error("server rejected"); setupStatusEl.textContent = "Anchors applied successfully."; setTimeout(() => { setupStatusEl.textContent = ""; setupBar.style.display = "none"; }, 1200); })
    .catch(() => { setupStatusEl.textContent = "Could not reach the tag - is it still powered and on WiFi?"; });
};

function orderByAngle(pts) {
  const cx = pts.reduce((s, p) => s + p.x, 0) / pts.length, cy = pts.reduce((s, p) => s + p.y, 0) / pts.length;
  return pts.slice().sort((a, b) => Math.atan2(a.y - cy, a.x - cx) - Math.atan2(b.y - cy, b.x - cx));
}

function fmtCm(v, dec) { return `${Number(v).toFixed(dec)}cm(${(Number(v) / 100).toFixed(2)}m)`; }
function dist(p, q) { return Math.hypot(q.x - p.x, q.y - p.y); }
function nearlyEqual(a, b, relTol = 0.06) { const m = Math.max(Math.abs(a), Math.abs(b), 1e-9); return Math.abs(a - b) / m <= relTol; }
function areParallel(p1, p2, p3, p4, tol = 0.06) {
  const v1 = { x: p2.x - p1.x, y: p2.y - p1.y }, v2 = { x: p4.x - p3.x, y: p4.y - p3.y };
  const cross = v1.x * v2.y - v1.y * v2.x, norm = Math.hypot(v1.x, v1.y) * Math.hypot(v2.x, v2.y);
  if (norm < 1e-9) return false;
  return Math.abs(cross / norm) <= tol;
}
function polygonArea(pts) { let a = 0; for (let i = 0; i < pts.length; i++) { const j = (i + 1) % pts.length; a += pts[i].x * pts[j].y - pts[j].x * pts[i].y; } return Math.abs(a) / 2; }

function detectShape(ptsObj) {
  const names = Object.keys(ptsObj);
  if (names.length !== 4) return { name: "Need exactly 4 anchors", detail: `${names.length} anchor(s) configured.` };
  const p = names.map(n => ({ x: ptsObj[n].x, y: ptsObj[n].y }));
  const s = [dist(p[0],p[1]), dist(p[1],p[2]), dist(p[2],p[3]), dist(p[3],p[0])];
  const diag1 = dist(p[0],p[2]), diag2 = dist(p[1],p[3]), area = polygonArea(p);
  const perimeter = s.reduce((a,b) => a+b, 0);
  if (area < (perimeter*perimeter) * 0.002) return { name: "Degenerate / collinear layout", detail: "The 4 anchors are nearly in a straight line. Spread them out into a proper quadrilateral.", metrics: { sides: s, diag1, diag2, area } };
  const oppSidesEqual = nearlyEqual(s[0],s[2]) && nearlyEqual(s[1],s[3]);
  const allSidesEqual = nearlyEqual(s[0],s[1]) && nearlyEqual(s[1],s[2]) && nearlyEqual(s[2],s[3]);
  const diagonalsEqual = nearlyEqual(diag1, diag2);
  const par02 = areParallel(p[0],p[1],p[3],p[2]), par13 = areParallel(p[1],p[2],p[0],p[3]);
  const kitePairA = nearlyEqual(s[0],s[1]) && nearlyEqual(s[2],s[3]);
  const kitePairB = nearlyEqual(s[1],s[2]) && nearlyEqual(s[3],s[0]);
  let name, detail;
  if (allSidesEqual && diagonalsEqual) { name = "Square"; detail = "All four sides equal and both diagonals equal - ideal anchor geometry."; }
  else if (oppSidesEqual && diagonalsEqual) { name = "Rectangle"; detail = "Opposite sides equal with equal diagonals. Very good geometry."; }
  else if (allSidesEqual) { name = "Rhombus"; detail = "All four sides equal but diagonals differ."; }
  else if (oppSidesEqual && par02 && par13) { name = "Parallelogram"; detail = "Both pairs of opposite sides are parallel and equal."; }
  else if (par02 !== par13) { name = "Trapezium (Trapezoid)"; detail = "Exactly one pair of opposite sides is parallel."; }
  else if (kitePairA || kitePairB) { name = "Kite"; detail = "Two distinct pairs of equal-length adjacent sides."; }
  else { name = "Irregular Quadrilateral"; detail = "No pairs of equal or parallel sides detected. Still works, but accuracy is best with a square/rectangle."; }
  return { name, detail, metrics: { sides: s, diag1, diag2, area } };
}

function updateShapeUI() {
  if (Object.keys(anchors).length === 0) { shapeNameEl.textContent = "Detected Shape: -"; shapeDetailEl.textContent = "-"; return; }
  const res = detectShape(anchors);
  shapeNameEl.textContent = "Detected Shape: " + res.name;
  let html = res.detail;
  if (res.metrics) {
    const m = res.metrics;
    html += `<br><span style="color:var(--dim)">Sides: ` + m.sides.map(v => fmtCm(v, 1)).join(" &nbsp;|&nbsp; ") +
            `<br>Diagonals: ${fmtCm(m.diag1, 1)} &nbsp;|&nbsp; ${fmtCm(m.diag2, 1)} &nbsp;&nbsp;Area: ${(m.area/10000).toFixed(2)} m²</span>`;
  }
  shapeDetailEl.innerHTML = html;
}

function bounds() {
  const xs = Object.values(anchors).map(a => a.x), ys = Object.values(anchors).map(a => a.y);
  if (xs.length === 0) return { minX: 0, maxX: 700, minY: 0, maxY: 700 };
  const padX = (Math.max(...xs) - Math.min(...xs)) * 0.1 || 50, padY = (Math.max(...ys) - Math.min(...ys)) * 0.1 || 50;
  return { minX: Math.min(...xs)-padX, maxX: Math.max(...xs)+padX, minY: Math.min(...ys)-padY, maxY: Math.max(...ys)+padY };
}

function toCanvas(x, y) {
  const b = bounds(), w = canvas.width - PADDING*2, h = canvas.height - PADDING*2;
  const spanX = b.maxX-b.minX || 1, spanY = b.maxY-b.minY || 1, span = Math.max(spanX, spanY);
  const cxOff = (span-spanX)/2, cyOff = (span-spanY)/2;
  const px = PADDING + ((x - b.minX + cxOff)/span) * w;
  const py = canvas.height - PADDING - ((y - b.minY + cyOff)/span) * h;
  return [px, py];
}

/* ---- v3-10: light / dark theme (the class "light" lives on <html>; saved in localStorage) ---- */
const PAL_DARK  = { grid: "#2a2a2a", fill: "rgba(0,102,255,0.08)", edge: "#0066ff", diag: "#33517a", side: "#6fa8ff", anchor: "#0066ff", anchorTxt: "#ffffff",
                    trail: "255,82,82", range: "#888", rangeTxt: "#ffb74d", clamp: "#ff5252", tag: "#ff2a2a", preview: "#ffd54f", dest: "#00e676", arrow: "#ffffff" };
const PAL_LIGHT = { grid: "#d9dee6", fill: "rgba(0,80,200,0.07)", edge: "#0050c8", diag: "#8fa6cf", side: "#1f4fa8", anchor: "#0050c8", anchorTxt: "#1c2430",
                    trail: "211,47,47", range: "#7a8594", rangeTxt: "#a35400", clamp: "#d32f2f", tag: "#d32f2f", preview: "#b58100", dest: "#00873d", arrow: "#1c2430" };
function isLight() { return document.documentElement.classList.contains("light"); }
function pal() { return isLight() ? PAL_LIGHT : PAL_DARK; }
function refreshThemeButtons() {
  const label = isLight() ? "&#9790; Dark mode" : "&#9728; Light mode";
  document.querySelectorAll(".themeBtn").forEach(b => { b.innerHTML = label; b.title = "Switch the whole page to " + (isLight() ? "dark" : "light") + " mode"; });
}
function applyTheme(light, save) {
  document.documentElement.classList.toggle("light", light);
  if (save) { try { localStorage.setItem("uwbTheme", light ? "light" : "dark"); } catch (e) {} }
  refreshThemeButtons();
  draw();
}
function toggleTheme() { applyTheme(!isLight(), true); }
document.querySelectorAll(".themeBtn").forEach(b => { b.onclick = toggleTheme; });
try { if (localStorage.getItem("uwbTheme") === "light") document.documentElement.classList.add("light"); } catch (e) {}
refreshThemeButtons();

function draw() {
  const P = pal();
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.strokeStyle = P.grid; ctx.lineWidth = 1;
  for (let i = 0; i <= 10; i++) {
    const p = PADDING + (i/10) * (canvas.width - PADDING*2);
    ctx.beginPath(); ctx.moveTo(p, PADDING); ctx.lineTo(p, canvas.height-PADDING); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(PADDING, p); ctx.lineTo(canvas.width-PADDING, p); ctx.stroke();
  }
  const anchorKeys = Object.keys(anchors);
  if (anchorKeys.length > 2) {
    ctx.beginPath();
    anchorKeys.forEach((key, index) => { const [px,py] = toCanvas(anchors[key].x, anchors[key].y); if (index===0) ctx.moveTo(px,py); else ctx.lineTo(px,py); });
    ctx.closePath(); ctx.fillStyle = P.fill; ctx.fill(); ctx.strokeStyle = P.edge; ctx.lineWidth = 2; ctx.stroke();
    if (anchorKeys.length === 4) {
      ctx.save(); ctx.setLineDash([3,5]); ctx.strokeStyle = P.diag; ctx.lineWidth = 1;
      const [x0,y0] = toCanvas(anchors[anchorKeys[0]].x, anchors[anchorKeys[0]].y);
      const [x2,y2] = toCanvas(anchors[anchorKeys[2]].x, anchors[anchorKeys[2]].y);
      const [x1,y1] = toCanvas(anchors[anchorKeys[1]].x, anchors[anchorKeys[1]].y);
      const [x3,y3] = toCanvas(anchors[anchorKeys[3]].x, anchors[anchorKeys[3]].y);
      ctx.beginPath(); ctx.moveTo(x0,y0); ctx.lineTo(x2,y2); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(x1,y1); ctx.lineTo(x3,y3); ctx.stroke();
      ctx.restore();
    }
    // side lengths: written along each side (rotated to follow it, even when angled), on the OUTSIDE of the shape
    ctx.fillStyle = P.side; ctx.font = SIDE_FONT;
    const pts = anchorKeys.map(k => toCanvas(anchors[k].x, anchors[k].y));
    const cenX = pts.reduce((t, q) => t + q[0], 0) / pts.length, cenY = pts.reduce((t, q) => t + q[1], 0) / pts.length;
    for (let i = 0; i < anchorKeys.length; i++) {
      const a = anchors[anchorKeys[i]], b = anchors[anchorKeys[(i+1)%anchorKeys.length]];
      const [ax,ay] = pts[i], [bx,by] = pts[(i+1)%pts.length];
      const len = Math.hypot(b.x-a.x, b.y-a.y), mx = (ax+bx)/2, my = (ay+by)/2;
      let ang = Math.atan2(by-ay, bx-ax);
      let nx = -(by-ay), ny = bx-ax; const nl = Math.hypot(nx, ny) || 1; nx /= nl; ny /= nl;
      if ((mx-cenX)*nx + (my-cenY)*ny < 0) { nx = -nx; ny = -ny; }          // normal pointing away from the centre
      // text direction: sides that run mostly left-right are written upright; sides that run mostly up-down are ALL written
      // the same way (bottom to top, letters facing left), so both 400 labels look alike
      if (Math.abs(Math.cos(ang)) >= Math.abs(Math.sin(ang))) { if (Math.cos(ang) < 0) ang += Math.PI; }
      else if (Math.sin(ang) > 0) ang += Math.PI;
      ctx.save(); ctx.translate(mx + nx*SIDE_GAP, my + ny*SIDE_GAP); ctx.rotate(ang);
      ctx.textAlign = "center"; ctx.textBaseline = "middle"; ctx.fillText(fmtCm(len, 0), 0, 0); ctx.restore();
    }
  }
  const anchorPixels = {};
  const midY = Object.values(anchors).reduce((t, a) => t + toCanvas(a.x, a.y)[1], 0) / (Object.keys(anchors).length || 1);
  Object.entries(anchors).forEach(([name,pos]) => {
    const [px,py] = toCanvas(pos.x,pos.y); anchorPixels[name] = [px,py];
    ctx.fillStyle = P.anchor; ctx.fillRect(px-10,py-10,20,20);
    // label sits OUTSIDE the shape: above the square for the top anchors, below it for the bottom ones
    const lbl = `${name} (${pos.x},${pos.y})`, below = py > midY;
    ctx.fillStyle = P.anchorTxt; ctx.font = ANCHOR_FONT;
    ctx.fillText(lbl, px - ctx.measureText(lbl).width / 2, below ? py + 26 : py - 16);
  });
  tagTrail.forEach((pos,i) => { const [px,py] = toCanvas(pos.x,pos.y); const alpha = (i+1)/tagTrail.length; ctx.fillStyle = `rgba(${P.trail},${alpha*0.5})`; ctx.beginPath(); ctx.arc(px,py,4,0,Math.PI*2); ctx.fill(); });
  if (tagTrail.length > 0) {
    const last = tagTrail[tagTrail.length-1]; const [tx,ty] = toCanvas(last.x,last.y);
    anchorKeys.forEach((name,i) => {
      const d = lastDistances[i]; if (!d || d<=0 || !anchorPixels[name]) return;
      const [ax,ay] = anchorPixels[name];
      ctx.save(); ctx.setLineDash([4,4]); ctx.strokeStyle = P.range; ctx.beginPath(); ctx.moveTo(ax,ay); ctx.lineTo(tx,ty); ctx.stroke(); ctx.restore();
      ctx.fillStyle = P.rangeTxt; ctx.font = RANGE_FONT; const dlbl = fmtCm(d, 0); ctx.fillText(dlbl, (ax+tx)/2 - ctx.measureText(dlbl).width/2, (ay+ty)/2);
    });
    if (lastClamped) { ctx.strokeStyle = P.clamp; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(tx,ty,13,0,Math.PI*2); ctx.stroke(); }
    ctx.fillStyle = P.tag; ctx.beginPath(); ctx.arc(tx,ty,11,0,Math.PI*2); ctx.fill();
    ctx.save(); ctx.fillStyle = "#ffffff"; ctx.font = "bold 13px Arial"; ctx.textAlign = "center"; ctx.textBaseline = "middle"; ctx.fillText("R", tx, ty + 1); ctx.restore();
  }
  drawRoverOverlay();
}

function updateGridUI(grid) {
  gridDetailsEl.innerHTML = "";
  if (!grid || !grid.length) grid = [{from:"A0",to:"A1"},{from:"A1",to:"A2"},{from:"A2",to:"A3"},{from:"A3",to:"A0"}];   // not configured: show "-"
  grid.forEach(g => { const card = document.createElement("div"); card.className = "grid-card"; card.innerHTML = `<strong>${g.from} &#10142; ${g.to}:</strong> ${g.distance_cm === undefined ? "-" : fmtCm(g.distance_cm, 0)}`; gridDetailsEl.appendChild(card); });
}

let configured = false;
const appEl = document.getElementById("app");
// v3-12: no home page. The page always opens on the grid; before anchors are configured it is empty and every value shows "-".
// One button: "Configure" until anchors are set, then "Reconfigure".
function updateCfgBtn() { /* v3-14: Calibration / Manual buttons never change their text */ }
let configuring = false;   // true while the user is entering a fresh set of anchors (saved ones are NOT shown)
function applyServerAnchors(data) {
  configured = !!data.configured;
  anchors = configured ? data.anchors : {}; gridData = configured ? data.grid : []; tagHeight = data.tagHeight || 0;
  updateGridUI(gridData); updateShapeUI(); updateCfgBtn(); draw();
}
function loadSavedAnchors() {
  return fetch("/anchors").then(r => r.json()).then(d => { if (!configuring) applyServerAnchors(d); });
}
// CONFIGURE: start from a blank form and an empty map - nothing saved is displayed.
function startFreshSetup() {
  configuring = true;
  anchors = {}; gridData = []; tagHeight = 0; tagTrail = [];
  updateGridUI([]); updateShapeUI();
  coordsEl.textContent = "Rover Tag Location: X = - | Y = -";
  residualEl.innerHTML = "Residual error: -";
  showApp(true);
}
// USE SAVED ANCHORS: load what is stored on the rover and show the grid.
function useSavedAnchors() {
  configuring = false;
  loadSavedAnchors().then(() => showApp(false)).catch(() => showApp(false));
}
function showApp(openSetup) {
  appEl.style.display = "block";
  if (openSetup) { setupBar.style.display = "block"; prefillInputs(); } else { setupBar.style.display = "none"; }
  fitCanvas(); draw();
}
/* ---- v3-3: CONFIGURE / Reconfigure -> "auto-calibrate?" -> Yes: survey, then grid page | No: manual entry form ---- */
const cfgModalEl = document.getElementById("cfgModal"), cfgAskEl = document.getElementById("cfgAsk"), cfgAutoEl = document.getElementById("cfgAuto");
const cfgAutoMsgEl = document.getElementById("cfgAutoMsg"), cfgAutoFailEl = document.getElementById("cfgAutoFail");
const cfgRetryEl = document.getElementById("cfgRetry"), cfgTimeEl = document.getElementById("cfgAutoTime");
// v3-9: elapsed-time clock and pass counter for the auto-calibrate window
let cfgTimerStart = 0, cfgTimerHandle = null, cfgPass = 1, cfgPassMax = 3;
function cfgFmt(ms) { const t = Math.floor(ms / 1000); return String(Math.floor(t / 60)).padStart(2, "0") + ":" + String(t % 60).padStart(2, "0"); }
function cfgUpdateTimer() { cfgTimeEl.textContent = "Elapsed: " + cfgFmt(Date.now() - cfgTimerStart) + "   |   Pass " + cfgPass + " of " + cfgPassMax; }
function cfgStopTimer() { if (cfgTimerHandle) { clearInterval(cfgTimerHandle); cfgTimerHandle = null; } }
function cfgStartTimer() { cfgStopTimer(); cfgTimerStart = Date.now(); cfgPass = 1; cfgUpdateTimer(); cfgTimerHandle = setInterval(cfgUpdateTimer, 500); cfgProgKey = ""; cfgProgMax = 0; cfgProgPass = 1; cfgRingSet(0); }
// Progress ring: each of A0..A3 is worth 25%. Inside an anchor's 25%, every try (attempt 1/3, 2/3, 3/3) owns one
// third of it (about 8.3%): while a try runs the ring creeps toward the END of that try's third (8% -> 16% -> 25%),
// and the next try starts exactly where the previous one ended, so the ring never drops back between tries.
// When an anchor answers, the ring jumps to the full share of that anchor. Within one full pass (A0..A3) the ring never
// goes backwards (cfgProgMax is a high-water mark). When a full pass is thrown away and the survey starts again from A0
// (svyPass goes 1 -> 2 -> 3), the ring restarts from 0% and climbs again for that pass.
let cfgProgKey = "", cfgProgT0 = 0, cfgProgMax = 0, cfgProgPass = 1;
function cfgRingSet(p) {
  p = Math.max(0, Math.min(1, p));
  document.getElementById("cfgRingArc").setAttribute("stroke-dashoffset", (326.73 * (1 - p)).toFixed(1));
  document.getElementById("cfgRingArc").setAttribute("stroke", p >= 1 ? "var(--ok)" : "var(--acc)");
  document.getElementById("cfgRingTxt").textContent = Math.round(p * 100) + "%";
}
function cfgProgress(d) {
  const pass = d.svyPass || 1;
  if (pass !== cfgProgPass) { cfgProgPass = pass; cfgProgMax = 0; cfgProgKey = ""; }   // new full pass -> ring starts again from 0%
  if (d.svyState === 3) { cfgProgMax = 1; return 1; }   // all 4 anchors measured, solving the layout
  const cur = d.svyCurrent;
  if (cur === undefined || cur < 0) return cfgProgMax;
  const mx = d.svyAttMax || 3, att = Math.min(d.svyAtt || 0, mx - 1);
  const key = (d.svyPass || 1) + ":" + cur + ":" + att;
  if (key !== cfgProgKey) { cfgProgKey = key; cfgProgT0 = Date.now(); }
  const bandLo = att / mx, bandHi = (att + 1) / mx;      // this try's slice of the anchor's share (0..1)
  const t = (Date.now() - cfgProgT0) / 17000;            // about 17 s is a normal try
  const frac = bandLo + (bandHi - bandLo) * 0.98 * (1 - Math.exp(-3 * t));
  const p = (cur + frac) / 4;
  if (p > cfgProgMax) cfgProgMax = p;                    // never move backwards
  return cfgProgMax;
}
let cfgAutoWaiting = false, cfgSawRunning = false;
function cfgShow(step) { cfgModalEl.style.display = "flex"; cfgAskEl.style.display = step === "ask" ? "block" : "none"; cfgAutoEl.style.display = step === "auto" ? "block" : "none"; }
function openCfgWizard() { cfgAutoWaiting = false; cfgShow("ask"); }
function closeCfgWizard() { cfgAutoWaiting = false; cfgStopTimer(); cfgModalEl.style.display = "none"; }
function cfgAutoFailed(msg) { cfgAutoWaiting = false; if (cfgTimerHandle) { cfgStopTimer(); cfgTimeEl.textContent = "Stopped after " + cfgFmt(Date.now() - cfgTimerStart) + "   |   Pass " + cfgPass + " of " + cfgPassMax; } cfgAutoMsgEl.style.color = "var(--bad)"; cfgAutoMsgEl.textContent = msg; cfgAutoFailEl.style.display = "block"; }
function startAutoCalibrate() {
  cfgShow("auto"); cfgAutoWaiting = false; cfgSawRunning = false;
  cfgRetryEl.style.display = "none"; cfgRetryEl.textContent = ""; cfgStartTimer();
  cfgAutoFailEl.style.display = "none"; cfgAutoMsgEl.style.color = "var(--warn)"; cfgAutoMsgEl.textContent = "Starting survey...";
  fetch("/survey/start").then(r => r.text().then(t => ({ ok: r.ok, t }))).then(res => {
    if (res.ok || res.t === "survey already in progress") { cfgAutoWaiting = true; }
    else cfgAutoFailed(res.t);
  }).catch(() => cfgAutoFailed("Could not reach the rover."));
}
function startManualEntry() { closeCfgWizard(); startFreshSetup(); }
document.getElementById("cfgYesBtn").onclick = startAutoCalibrate;
document.getElementById("cfgRetryBtn").onclick = startAutoCalibrate;
document.getElementById("cfgNoBtn").onclick = startManualEntry;
document.getElementById("cfgManualBtn").onclick = startManualEntry;
document.getElementById("cfgCancelBtn").onclick = closeCfgWizard;
document.getElementById("cfgAutoCancelBtn").onclick = closeCfgWizard;
updateCfgBtn();

let rover = { state: "IDLE", msg: "", hasDest: false, dx: 0, dy: 0, dist: 0, hdValid: false, hd: 0, tol: 25 };
let previewDest = null;
const roverStatusEl = document.getElementById("roverStatus");
const roverCmdMsgEl = document.getElementById("roverCmdMsg");
const destXEl = document.getElementById("destX"), destYEl = document.getElementById("destY");

function cmdMsg(t) { roverCmdMsgEl.textContent = t; }

const SVY_STATE_NAMES = {0:"Idle",1:"Requesting",2:"Waiting on an anchor",3:"Solving",4:"Done",5:"Failed"};
function updateBatt(bp, bv) {
  const fill = document.getElementById("battFill"), txt = document.getElementById("battPct"), box = document.getElementById("batt");
  if (bp === undefined || bp < 0) { fill.setAttribute("width", "0"); txt.textContent = "--"; box.title = "Battery: no reading (check the divider wiring on the battery pin)"; return; }
  fill.setAttribute("width", (28 * bp / 100).toFixed(1));
  fill.setAttribute("fill", bp > 40 ? "var(--ok)" : (bp > 20 ? "var(--warn)" : "var(--bad)"));
  txt.textContent = bp + "%";
  box.title = "Battery: " + bp + "% (about " + (bv !== undefined ? bv.toFixed(2) : "?") + " V). Estimated from voltage; held while the motors run.";
}
function handleRover(d) {
  rover = d;
  updateBatt(d.bp, d.bv);
  if (cfgAutoWaiting && d.svyState !== undefined) {   // v3-3: show "Waiting on A0..." etc. in the auto-calibrate window
    if (d.svyState >= 1 && d.svyState <= 3) {
      cfgSawRunning = true; cfgAutoMsgEl.style.color = "var(--warn)"; cfgAutoMsgEl.textContent = d.svyMsg;
      cfgRingSet(cfgProgress(d));
      cfgPass = d.svyPass || 1; cfgPassMax = d.svyPassMax || 3;   // v3-9: pass counter + "Reattempting" box at the top
      if (cfgPass > 1 && d.svyRetry) {
        cfgRetryEl.style.display = "block";
        cfgRetryEl.textContent = "Reattempting (pass " + cfgPass + " of " + cfgPassMax + ", starting again from A0). Reason: " + d.svyRetry + ".";
      }
    }
    else if (d.svyState === 5 && cfgSawRunning) { cfgPass = d.svyPass || cfgPass; cfgPassMax = d.svyPassMax || cfgPassMax; cfgAutoFailed(d.svyMsg); }
  }
  let s = `Rover: <b>${d.state}</b> - ${d.msg}`;
  if (d.hasDest) s += `<br>Target (${d.dx.toFixed(0)}, ${d.dy.toFixed(0)}) cm | Distance left: ${d.dist} cm`;
  const hsep = d.hasDest ? "<br>" : " | ";          // with a destination the heading gets its own line
  if (d.hdValid) s += `${hsep}Heading: ${d.hd}&deg;${d.imu ? " (gyro)" : ""}`;
  else if (d.imu) s += `${hsep}Gyro heading: ${d.hd}&deg; (not yet aligned)`;
  roverStatusEl.innerHTML = s;
  roverStatusEl.style.color = d.state === "FAILED" ? "var(--bad)" : (d.state === "ARRIVED" ? "var(--ok)" : "var(--warn)");
  if (d.svyState !== undefined && d.svyState !== 0) {
    svyStatusEl.textContent = `${SVY_STATE_NAMES[d.svyState] || ""}: ${d.svyMsg}`;
  } else if (d.svyState === 0 && svyStatusEl.textContent && !svyStatusEl.textContent.startsWith("Could not")) {
    // leave the last "Done"/"Failed" message showing rather than blanking it immediately
  }
  anomalyBannerEl.style.display = d.anchorsSuspect ? "block" : "none";
  draw();
}

function mapScale() {
  const b = bounds(), w = canvas.width - PADDING*2, h = canvas.height - PADDING*2;
  const spanX = b.maxX-b.minX || 1, spanY = b.maxY-b.minY || 1, span = Math.max(spanX, spanY);
  return { b, w, h, span, cxOff: (span-spanX)/2, cyOff: (span-spanY)/2 };
}
function toWorld(px, py) {
  const m = mapScale();
  const x = ((px - PADDING) / m.w) * m.span - m.cxOff + m.b.minX;
  const y = ((canvas.height - PADDING - py) / m.h) * m.span - m.cyOff + m.b.minY;
  return [x, y];
}

canvas.addEventListener("click", (evt) => {
  if (Object.keys(anchors).length < 3) return;
  const r = canvas.getBoundingClientRect();
  const px = (evt.clientX - r.left) * canvas.width / r.width;
  const py = (evt.clientY - r.top) * canvas.height / r.height;
  const [x, y] = toWorld(px, py);
  destXEl.value = Math.round(x); destYEl.value = Math.round(y);
  previewDest = { x: Math.round(x), y: Math.round(y) };
  cmdMsg("Destination filled in - press Set destination & start.");
  draw();
});
[destXEl, destYEl].forEach(el => el.addEventListener("input", () => {
  const x = parseFloat(destXEl.value), y = parseFloat(destYEl.value);
  previewDest = (isNaN(x) || isNaN(y)) ? null : { x, y };
  draw();
}));

function roverCall(url, okText) {
  fetch(url).then(r => r.text().then(t => { if (!r.ok) throw new Error(t); return t; }))
    .then(() => { if (okText) cmdMsg(okText); })
    .catch(e => cmdMsg("Error: " + (e.message || "could not reach the rover")));
}
document.getElementById("goBtn").onclick = () => {
  if (!configured) { cmdMsg("Press Calibration or Manual first to set the anchor positions."); return; }
  const x = parseFloat(destXEl.value), y = parseFloat(destYEl.value);
  if (isNaN(x) || isNaN(y)) { cmdMsg("Enter destination X and Y first."); return; }
  previewDest = { x, y };
  roverCall(`/goto?x=${x}&y=${y}`, "Destination sent - rover is starting.");
};
[destXEl, destYEl].forEach(el => el.addEventListener("keydown", e => { if (e.key === "Enter") document.getElementById("goBtn").onclick(); }));
document.getElementById("stopBtn").onclick = () => roverCall("/stop", "Aborted.");
document.querySelectorAll("[data-jog]").forEach(b => b.onclick = () => {
  const ms = parseInt(document.getElementById("jogMs").value) || 1000;
  roverCall(`/jog?d=${b.dataset.jog}&ms=${ms}`, "Test drive sent.");
});
// v3-8: "Setup & Test Drive" swaps the right-hand panel between the main controls and the tune view.
function setTune(open) {
  document.getElementById("mainView").style.display = open ? "none" : "block";
  document.getElementById("mainTop").style.display = open ? "none" : "block";
  document.getElementById("roverTune").style.display = open ? "flex" : "none";
  document.getElementById("rightPane").classList.toggle("tuning", open);
  if (open) loadRoverCfgUI();
}
document.getElementById("tuneBtn").onclick = () => setTune(true);
document.getElementById("tuneBack").onclick = () => setTune(false);
document.getElementById("stopBtn2").onclick = () => roverCall("/stop", "Aborted.");
function loadRoverCfgUI() {
  fetch("/rover_cfg").then(r => r.json()).then(c => {
    document.getElementById("cfgDs").value = c.ds; document.getElementById("cfgTs").value = c.ts;
    document.getElementById("cfgTr").value = c.tr; document.getElementById("cfgTol").value = c.tol;
    document.getElementById("cfgIl").checked = !!c.il; document.getElementById("cfgIr").checked = !!c.ir;
    document.getElementById("cfgSw").checked = !!c.sw;
  }).catch(() => {});
}
document.getElementById("cfgSave").onclick = () => {
  const q = `ds=${document.getElementById("cfgDs").value}&ts=${document.getElementById("cfgTs").value}` +
            `&tr=${document.getElementById("cfgTr").value}&tol=${document.getElementById("cfgTol").value}` +
            `&il=${document.getElementById("cfgIl").checked ? 1 : 0}&ir=${document.getElementById("cfgIr").checked ? 1 : 0}` +
            `&sw=${document.getElementById("cfgSw").checked ? 1 : 0}`;
  roverCall("/rover_cfg?" + q, "Settings saved.");
};

function drawRoverOverlay() {
  const P = pal();
  const last = tagTrail.length ? tagTrail[tagTrail.length - 1] : null;
  const m = mapScale(), pxPerCm = m.w / m.span;
  const drawTarget = (x, y, color, tol) => {
    const [px, py] = toCanvas(x, y);
    ctx.save(); ctx.strokeStyle = color; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(px, py, Math.max(tol * pxPerCm, 6), 0, Math.PI * 2); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(px - 8, py - 8); ctx.lineTo(px + 8, py + 8); ctx.moveTo(px + 8, py - 8); ctx.lineTo(px - 8, py + 8); ctx.stroke();
    ctx.fillStyle = color; ctx.font = DEST_FONT; ctx.fillText(`(${Math.round(x)}, ${Math.round(y)})`, px + 12, py - 12);
    ctx.restore();
  };
  if (previewDest && !(rover.hasDest && previewDest.x === rover.dx && previewDest.y === rover.dy)) drawTarget(previewDest.x, previewDest.y, P.preview, rover.tol);
  if (rover.hasDest) {
    if (last) {
      const [ax, ay] = toCanvas(last.x, last.y), [bx, by] = toCanvas(rover.dx, rover.dy);
      ctx.save(); ctx.setLineDash([8, 6]); ctx.strokeStyle = P.dest; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke(); ctx.restore();
    }
    drawTarget(rover.dx, rover.dy, P.dest, rover.tol);
  }
  if (last && rover.hdValid) {
    const [tx, ty] = toCanvas(last.x, last.y), a = rover.hd * Math.PI / 180;
    ctx.save(); ctx.strokeStyle = P.arrow; ctx.lineWidth = 3;
    ctx.beginPath(); ctx.moveTo(tx + Math.cos(a) * 12, ty - Math.sin(a) * 12); ctx.lineTo(tx + Math.cos(a) * 36, ty - Math.sin(a) * 36); ctx.stroke(); ctx.restore();
  }
}

let ws;
function connectWS() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onopen = () => {
    statusEl.textContent = "Connected to Tag";
    statusEl.classList.add("connected");
    fetch("/anchors").then(r => r.json()).then(data => {
      if (!configuring) applyServerAnchors(data); else { configured = !!data.configured; updateCfgBtn(); }
    }).catch(() => {});
  };
  ws.onclose = () => { statusEl.textContent = "Disconnected from tag"; statusEl.classList.remove("connected"); setTimeout(connectWS, 1000); };
  ws.onerror = () => { ws.close(); };
  ws.onmessage = (evt) => {
    const data = JSON.parse(evt.data);
    if (data.type === "rover") { handleRover(data); return; }
    if (data.type === "anchors_updated") {
      configured = true; configuring = false;
      anchors = data.anchors; gridData = data.grid; tagHeight = data.tagHeight || 0; tagTrail = [];
      updateGridUI(gridData); updateShapeUI(); updateCfgBtn(); draw();
      if (setupBar.style.display === "block") prefillInputs();   // show freshly-surveyed X/Y if the form is open
      if (cfgAutoWaiting) {   // v3-3: auto-calibration finished -> open the grid page (after a moment on 100%)
        cfgAutoWaiting = false; cfgStopTimer(); cfgRingSet(1);
        setTimeout(() => { closeCfgWizard(); showApp(false); }, 900);
      }
      return;
    }
    if (configuring) return;   // don't show positions computed from the old saved anchors
    updateTimestamps.push(performance.now());
    if (data.distances) lastDistances = data.distances;
    lastClamped = !!data.clamped;
    if (data.x !== undefined && data.y !== undefined) {
      tagTrail.push({ x: data.x, y: data.y });
      if (tagTrail.length > MAX_TRAIL) tagTrail.shift();
      coordsEl.textContent = `Rover Tag Location: X = ${data.x.toFixed(1)} cm | Y = ${data.y.toFixed(1)} cm`;
    }
    if (data.residual_cm !== undefined) {
      const r = data.residual_cm; let color = "var(--ok)";
      if (r > 40) color = "var(--bad)"; else if (r > 15) color = "var(--warn)";
      let html = `Residual error: <span style="color:${color}">${r.toFixed(1)} cm</span>`;
      if (lastClamped) html += ` &nbsp; <span class="clamp-warning">(position clamped to grid - check calibration)</span>`;
      residualEl.innerHTML = html;
    }
    draw();
  };
}
/* ---- v3-8: fit the map into the left 75% without scrolling, and the Help dialog ---- */
function fitCanvas() {
  const box = document.getElementById("mapBox");
  const side = Math.floor(Math.min(box.clientWidth, box.clientHeight));
  if (side > 50) { canvas.style.width = side + "px"; canvas.style.height = side + "px"; }   // clicks are mapped through getBoundingClientRect, so CSS scaling is safe
}
window.addEventListener("resize", fitCanvas);
if (window.ResizeObserver) new ResizeObserver(fitCanvas).observe(document.getElementById("mapBox"));
const helpModalEl = document.getElementById("helpModal");
function openHelp() { helpModalEl.style.display = "flex"; document.getElementById("helpBody").scrollTop = 0; }
function closeHelp() { helpModalEl.style.display = "none"; }
document.getElementById("helpBtn").onclick = openHelp;
document.getElementById("helpClose").onclick = closeHelp;
helpModalEl.addEventListener("click", (e) => { if (e.target === helpModalEl) closeHelp(); });
document.addEventListener("keydown", (e) => { if (e.key === "Escape") closeHelp(); });
/* ---- v3-11: restart the rover board from the page ---- */
let restartRun = 0;
function hideRestart() { document.getElementById("restartOverlay").style.display = "none"; restartRun++; }
function restartBoard() {
  if (!confirm("Restart the rover board?\n\nThe motors stop, this page disconnects, and the board starts again (about 20 seconds, it re-configures its UWB module). Saved anchors and settings are kept.\nDo not do this while an anchor survey is running.")) return;
  const run = ++restartRun, t0 = Date.now();
  const msgEl = document.getElementById("restartMsg"), timeEl = document.getElementById("restartTime");
  document.getElementById("restartTitle").textContent = "Restarting the rover board";
  document.getElementById("restartCloseBtn").style.display = "none";
  msgEl.textContent = "Motors stopped. Waiting for the board to come back..."; msgEl.style.color = "var(--warn)";
  document.getElementById("restartOverlay").style.display = "flex";
  const clock = setInterval(() => { if (run !== restartRun) { clearInterval(clock); return; } timeEl.textContent = Math.floor((Date.now() - t0) / 1000) + " s"; }, 500);
  fetch("/restart", { method: "POST" }).then(r => {
    if (run !== restartRun) return;
    if (!r.ok) { clearInterval(clock); hideRestart(); alert("The board refused the restart (HTTP " + r.status + "). Does it have the version of the sketch that includes Restart?"); }
  }).catch(() => {});
  const poll = () => {
    if (run !== restartRun) return;
    if (Date.now() - t0 > 120000) { clearInterval(clock); msgEl.style.color = "var(--bad)"; msgEl.textContent = "The board did not come back within 2 minutes. Check its power and WiFi, then reload this page."; return; }
    const ctl = new AbortController(), kill = setTimeout(() => ctl.abort(), 2500);
    fetch("/anchors", { cache: "no-store", signal: ctl.signal }).then(r => { clearTimeout(kill); if (r.ok && run === restartRun) location.reload(); else setTimeout(poll, 1500); })
      .catch(() => { clearTimeout(kill); setTimeout(poll, 1500); });
  };
  setTimeout(poll, 4000);                 // give the board time to actually go down first
}
document.getElementById("restartBtn").onclick = restartBoard;

/* ---- v3-13: restart the four anchor boards ---- */
function restartAnchors() {
  if (!confirm("Restart the 4 anchors?\n\nThe tag asks each anchor to reboot. They need about 20 seconds to come back. The rover motors are not affected, but do not do this during a mission or a survey.")) return;
  const run = ++restartRun, t0 = Date.now();
  const msgEl = document.getElementById("restartMsg"), timeEl = document.getElementById("restartTime");
  const closeBtn = document.getElementById("restartCloseBtn");
  document.getElementById("restartTitle").textContent = "Restarting the anchors";
  closeBtn.style.display = "none";
  msgEl.style.color = "var(--warn)"; msgEl.textContent = "Sending the restart command to the anchors...";
  timeEl.textContent = "0 s";
  document.getElementById("restartOverlay").style.display = "flex";
  const clock = setInterval(() => { if (run !== restartRun) { clearInterval(clock); return; } timeEl.textContent = Math.floor((Date.now() - t0) / 1000) + " s"; }, 500);
  const fail = (t) => { clearInterval(clock); msgEl.style.color = "var(--bad)"; msgEl.textContent = t; closeBtn.style.display = "block"; };
  fetch("/restart_anchors", { method: "POST" }).then(r => r.text().then(t => ({ ok: r.ok, t }))).then(res => {
    if (run !== restartRun) return;
    if (!res.ok) { fail(res.t); return; }
    const poll = () => {
      if (run !== restartRun) return;
      fetch("/restart_anchors/status", { cache: "no-store" }).then(r => r.json()).then(d => {
        if (run !== restartRun) return;
        msgEl.textContent = d.msg;
        if (d.state === 2) {
          if (d.msg.indexOf("no reply") < 0) {
            // all 4 anchors accepted the restart: keep the timer running while they reboot, then go back to the grid by itself
            msgEl.style.color = "var(--ok)";
            const first = d.msg.split("\n")[0], tDone = Date.now(), waitMs = 20000;
            const tick = () => {
              if (run !== restartRun) return;
              const left = Math.ceil((waitMs - (Date.now() - tDone)) / 1000);
              if (left <= 0) { clearInterval(clock); hideRestart(); return; }
              msgEl.textContent = first + "\nAnchors are rebooting - back to the grid in " + left + " s...";
              setTimeout(tick, 250);
            };
            tick();
          } else {
            // at least one anchor did not accept it: stay here so the result can be read
            clearInterval(clock);
            document.getElementById("restartTitle").textContent = "Anchor restart finished with errors";
            msgEl.style.color = "var(--bad)";
            closeBtn.style.display = "block";
          }
        } else setTimeout(poll, 800);
      }).catch(() => setTimeout(poll, 1000));
    };
    poll();
  }).catch(() => { if (run === restartRun) fail("Could not reach the tag. Check the connection and try again."); });
}
document.getElementById("restartAnchorsBtn").onclick = restartAnchors;
document.getElementById("restartCloseBtn").onclick = hideRestart;
connectWS();
fitCanvas();
draw();
</script>
</body>
</html>
)HTMLPAGE";

/* ================== AT command plumbing (unchanged from tag firmware) ================== */

unsigned long lastProcess = 0;
const unsigned long PROCESS_INTERVAL_MS = 100; // cap at 10 updates/sec

String response = "";
String rec_head = "AT+RANGE";

void handleRangeLine(String line) {
  int rangeStart = line.indexOf("range:(");
  if (rangeStart == -1) return;
  int contentStart = rangeStart + 7;
  int rangeEnd = line.indexOf(")", contentStart);
  if (rangeEnd == -1) return;
  String rangeContent = line.substring(contentStart, rangeEnd);

  float d[4] = {0, 0, 0, 0};
  int idx = 0, start = 0;
  while (idx < 4) {
    int comma = rangeContent.indexOf(",", start);
    String piece = (comma == -1) ? rangeContent.substring(start) : rangeContent.substring(start, comma);
    d[idx] = piece.toFloat();
    idx++;
    if (comma == -1) break;
    start = comma + 1;
  }

  unsigned long now = millis();
  if (now - lastProcess >= PROCESS_INTERVAL_MS) {
    lastProcess = now;
    processUpdate(d);
  }
}

String sendData(String command, const int timeout, boolean debug) {
  String resp = "";
  SERIAL_LOG.println(command);
  SERIAL_AT.println(command);
  long int t0 = millis();
  while ((t0 + timeout) > (long int)millis()) {
    while (SERIAL_AT.available()) resp += (char)SERIAL_AT.read();
    yield();
  }
#if DEBUG_SERIAL
  if (debug) SERIAL_LOG.println(resp);
#endif
  return resp;
}

String config_cmd() {
  String t = "AT+SETCFG=" + String(UWB_INDEX) + ",0,1,1";
  return t;
}
String cap_cmd() {
  String t = "AT+SETCAP=" + String(UWB_TAG_COUNT) + ",10,1";
  return t;
}

/* ================== setup / loop ================== */

// Scans one I2C bus and prints every address that answers.
void i2cScanBus(TwoWire &bus, int sda, int scl, bool &has3C, uint8_t &mpuFound) {
  has3C = false; mpuFound = 0;
  int found = 0;
  SERIAL_LOG.printf("I2C scan SDA=%d SCL=%d:", sda, scl);
  for (uint8_t a = 1; a < 127; a++) {
    bus.beginTransmission(a);
    if (bus.endTransmission() == 0) {
      SERIAL_LOG.printf(" 0x%02X", a); found++;
      if (a == 0x3C) has3C = true;
      if (a == 0x68 || a == 0x69) mpuFound = a;
    }
  }
  if (!found) SERIAL_LOG.print(F(" none"));
  SERIAL_LOG.println();
}

void setup() {
  roverInit();                 // motors OFF immediately at boot
  batteryInit();               // v3-14: battery level ADC pin
  oledInit();
  oledBoot("Starting...", "");
  pinMode(RESET, OUTPUT);
  digitalWrite(RESET, HIGH);

  SERIAL_LOG.begin(115200);
  delay(200);
  SERIAL_LOG.println(F("ESP32-S3 UWB Tag - standalone web build"));
  // oledInit()/imuInit() ran BEFORE Serial was started, so their own messages were lost - report here instead.
  // NOTE: display.begin() returns true even when no screen is connected, so only the scan below proves the OLED is there.
  {
    SERIAL_LOG.println(F("--- I2C check ---"));
    bool oled3C, d1; uint8_t mpuA, d2;
    i2cScanBus(Wire,  I2C_SDA, I2C_SCL, oled3C, d2);          // OLED bus
    i2cScanBus(Wire1, IMU_SDA, IMU_SCL, d1, mpuA);            // MPU6050 bus
    SERIAL_LOG.printf("OLED 0x3C: %s\n", oled3C ? "FOUND" : "not found");
    if (mpuA) SERIAL_LOG.printf("MPU6050: FOUND at 0x%02X\n", mpuA);
    else      SERIAL_LOG.printf("MPU6050: not found - check VCC->3V3, GND, SDA->GPIO %d, SCL->GPIO %d, AD0->GPIO %d\n", IMU_SDA, IMU_SCL, AD0_PIN);
    if (!imuOk && mpuA) { mpuAddr = mpuA; imuInit(); }        // sensor is there but missed the first attempt - retry (keep rover still)
    SERIAL_LOG.println(F("-----------------"));
  }
  if (imuOk) SERIAL_LOG.printf("MPU6050 OK: gyro reg 0x%02X, axis sign %+d, zero offset %.2f deg/s\n", imuGyroReg, imuAxisSign, imuBias);
  else       SERIAL_LOG.println(F("MPU6050 NOT found/readable - using timed turns"));
  SERIAL_AT.setRxBufferSize(1024);   // bigger buffer so screen/WiFi work never drops UWB lines
  SERIAL_AT.begin(115200, SERIAL_8N1, IO_RXD2, IO_TXD2);
  oledBoot("Configuring UWB", "please wait ~15 s");
  SERIAL_AT.println("AT");

  sendData("AT?", 2000, 1);
  sendData("AT+RESTORE", 5000, 1);
  sendData(config_cmd(), 2000, 1);
  sendData(cap_cmd(), 2000, 1);
  sendData("AT+SETRPT=1", 2000, 1);
  sendData("AT+SAVE", 2000, 1);
  sendData("AT+RESTART", 2000, 1);
  SERIAL_LOG.println(F("Setup complete - entering loop"));

  loadPrefsOrDefaults();
  loadRoverCfg();

  oledBoot("Connecting to WiFi", ssid);
  SERIAL_LOG.print(F("Connecting to WiFi"));
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);            // modem sleep can make page loads stall or time out
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);
  unsigned long wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 20000) {
    delay(300); SERIAL_LOG.print("."); yield();
  }
  SERIAL_LOG.println();

  if (WiFi.status() == WL_CONNECTED) {
    SERIAL_LOG.print(F("WiFi connected. IP: "));
    SERIAL_LOG.println(WiFi.localIP());
    ipText = "IP " + WiFi.localIP().toString();

    if (MDNS.begin("uwbtag")) {
      SERIAL_LOG.println(F("mDNS started: try http://uwbtag.local (support varies by device)"));
    }

    ws.onEvent(onWsEvent);
    server.addHandler(&ws);

    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
      SERIAL_LOG.printf("GET / from %s  (free heap %u)\n", request->client()->remoteIP().toString().c_str(), (unsigned)ESP.getFreeHeap());
      AsyncWebServerResponse *res = request->beginResponse(200, "text/html", (const uint8_t *)INDEX_HTML, strlen(INDEX_HTML));
      res->addHeader("Cache-Control", "no-store");   // never let the browser cache a blank/failed page
      request->send(res);
    });

    // Unknown URLs: return a readable 404 instead of an empty reply
    server.onNotFound([](AsyncWebServerRequest *request) {
      SERIAL_LOG.printf("404: %s\n", request->url().c_str());
      request->send(404, "text/plain", "Not found: " + request->url());
    });

    server.on("/anchors", HTTP_GET, [](AsyncWebServerRequest *request) {
      StaticJsonDocument<768> doc;   // ArduinoJson v6: fixed-size doc instead of the v7-only bare JsonDocument
      fillAnchorsDoc(doc);
      String out; serializeJson(doc, out);
      request->send(200, "application/json", out);
    });

    server.on("/set_anchors", HTTP_POST,
      [](AsyncWebServerRequest *request) {},
      NULL,
      [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
        if (index == 0) pendingBody = "";
        for (size_t k = 0; k < len; k++) pendingBody += (char)data[k];
        if (index + len == total) handleSetAnchorsBody(pendingBody, request);
      }
    );

    server.on("/survey/start", HTTP_GET, [](AsyncWebServerRequest *request) {
      if (svyState != SVY_IDLE && svyState != SVY_DONE && svyState != SVY_FAILED) {
        request->send(409, "text/plain", "survey already in progress");
        return;
      }
      if (roverActive()) {
        request->send(409, "text/plain", "rover is mid-mission - stop it first, or wait for it to arrive");
        return;
      }
      startAnchorSurvey();
      anchorsSuspect = false;
      request->send(200, "text/plain", "survey started");
    });

    server.on("/survey/status", HTTP_GET, [](AsyncWebServerRequest *request) {
      StaticJsonDocument<192> doc;   // ArduinoJson v6: fixed-size doc instead of the v7-only bare JsonDocument
      doc["state"] = (int)svyState;
      doc["msg"] = svyMsg;
      doc["current"] = svyCurrent;
      String out; serializeJson(doc, out);
      request->send(200, "application/json", out);
    });

    // An anchor phones this in once it has finished ranging the other 3.
    server.on("/anchor_survey_result", HTTP_POST,
      [](AsyncWebServerRequest *request) {},
      NULL,
      [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
        static String body;
        if (index == 0) body = "";
        for (size_t k = 0; k < len; k++) body += (char)data[k];
        if (index + len != total) return;
        StaticJsonDocument<192> doc;   // ArduinoJson v6: fixed-size doc instead of the v7-only bare JsonDocument
        if (deserializeJson(doc, body)) { request->send(400, "text/plain", "bad json"); return; }
        String name = doc["anchor"] | "";
        if (name.length() < 2 || name.charAt(0) != 'A') { request->send(400, "text/plain", "bad anchor id"); return; }
        int fromIdx = name.substring(1).toInt();
        if (fromIdx < 0 || fromIdx > 3) { request->send(400, "text/plain", "bad anchor id"); return; }
        float d[4] = {-1,-1,-1,-1};
        JsonArray arr = doc["d"].as<JsonArray>();
        int i = 0;
        for (JsonVariant v : arr) { if (i < 4) d[i] = v.as<float>(); i++; }
        svyReceiveResult(fromIdx, d);
        request->send(200, "text/plain", "ok");
      }
    );

    registerRoverRoutes();
    server.begin();
    SERIAL_LOG.println(F("Web server + WebSocket started on port 80"));
    SERIAL_LOG.print(F("Open in browser:  http://")); SERIAL_LOG.println(WiFi.localIP());
    SERIAL_LOG.printf("Page size: %u bytes, free heap: %u bytes\n", (unsigned)strlen(INDEX_HTML), (unsigned)ESP.getFreeHeap());
  } else {
    ipText = "WiFi NOT connected";
    SERIAL_LOG.println(F("WiFi NOT connected - web UI unavailable, ranging continues over serial"));
  }
}

void loop() {
  if (reqRestart && (long)(millis() - restartAtMs) >= 0) {      // v3-11: restart requested from the web page
    stopMotors();
    if (oledOk) { display.clearDisplay(); display.setTextSize(2); display.setTextColor(SSD1306_WHITE); display.setCursor(0, 22); display.println(F("Restarting")); display.display(); }
    delay(100);
    ESP.restart();
  }
  if (reqRestartAnchors) {                                       // v3-13: restart the 4 anchors
    reqRestartAnchors = false;
    String res = "";
    int okCnt = 0;
    for (int k = 0; k < 4; k++) {
      String fb = ANCHOR_IP_FALLBACK[k];
      String url = fb.length() > 0 ? ("http://" + fb + "/restart") : ("http://uwbanchor" + String(k) + ".local/restart");
      HTTPClient http;
      http.setConnectTimeout(3000);
      http.setTimeout(3000);
      http.begin(url);
      int code = http.POST("");
      http.end();
      bool ok = (code == 200);
      if (ok) okCnt++;
      res += "A" + String(k) + ": " + (ok ? String("restarting") : ("no reply (" + String(code) + ")"));
      if (k < 3) res += "  |  ";
      RLOG("[anchors] restart A%d http=%d\n", k, code);
    }
    if (okCnt == 4) res += "\nAll 4 anchors restarting. Give them about 20 seconds to rejoin before configuring.";
    else res += "\nSome anchors did not answer. Check they are powered, on WiFi and running the anchor sketch that has the /restart route.";
    anchorRestartMsg = res;
    anchorRestartState = 2;
  }
  imuUpdate();
  while (SERIAL_LOG.available() > 0) { SERIAL_AT.write(SERIAL_LOG.read()); yield(); }
  while (SERIAL_AT.available() > 0) {
    char c = SERIAL_AT.read();
    if (c == '\r') continue;
    else if (c == '\n') {
#if DEBUG_SERIAL
      SERIAL_LOG.println(response);
#endif
      if (response.startsWith(rec_head)) handleRangeLine(response);
      response = "";
    } else response += c;
  }
  roverTick();
  roverBroadcastPeriodic();
  if (svyState != SVY_IDLE && svyState != SVY_DONE && svyState != SVY_FAILED) surveyTick();
  oledUpdate();
  yield();
}