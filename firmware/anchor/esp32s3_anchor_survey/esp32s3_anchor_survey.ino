/*
For ESP32S3 UWB AT Anchor - WITH AUTO-SURVEY (anchor-to-anchor ranging)

WHAT'S NEW vs the plain anchor sketch, AND WHY:
This anchor now joins WiFi (previously it didn't need to - it only replied to
UWB ranging pings). It joins WiFi for exactly one reason: so the tag/rover can
ask it, on demand, to briefly become a SECOND "tag" on the UWB network, range
against the other 3 anchors, and phone the results back. That's the only way
to get anchor-to-anchor distances - the AT module has no anchor-position
AT command of its own, so "auto-detect anchor position" has to be built on
top of the same tag<->anchor ranging primitive that already exists, just run
in the other direction, one anchor at a time (see SURVEY STATE MACHINE below).

Give this same file to all 4 anchor boards - the only thing you change per
board is ANCHOR_INDEX below (0 for A0, 1 for A1, 2 for A2, 3 for A3), exactly
as before.

ROLE-SWITCH RELIABILITY FIX (v2)
The original switchRole() sent SETCFG+SAVE+RESTART and then just delay(500)
before trusting the module was back - it never checked the module actually
came back. That is exactly what was causing anchors to silently "go to
sleep" (stop ranging) after a survey: AT+RESTART on this module does not
reliably finish in 500 ms (a working, earlier sketch for the same module
needed ~1500-2000 ms - see MODULE_BOOT_MS below), so commands sent too soon
after RESTART, or the assumption that the module is "back" too soon, were
being lost or acted on by a module still mid-reboot. There was also no
retry: if a single AT+SETCFG/AT+SAVE got corrupted on the UART (very
possible right as the module reboots), nothing noticed or fixed it, so
that anchor stayed wedged in whatever role it was last given - "asleep"
until manually power-cycled, matching what you saw (different anchors,
different times, no fixed pattern - it's a timing race, not a broken
board).
switchRole() now, after AT+RESTART: waits MODULE_BOOT_MS, flushes any
reboot-banner noise, then repeatedly sends plain "AT" and waits for "OK"
(moduleAlive()) up to MODULE_ALIVE_BUDGET_MS. If that handshake fails, it
redoes the ENTIRE bring-up (AT+RESTORE + SETCFG + SETCAP + SETRPT + SAVE +
RESTART, i.e. bringUpAs()) up to MODULE_SWITCH_RETRIES times - a full
factory-reset-and-reconfigure, not just a retry of the same two commands,
since a garbled config is exactly what a retry of the same commands can't
fix. If every retry fails, it gives up and returns to idle rather than
looping forever, so the anchor is available again next survey either way.

CHANGES CARRIED OVER FROM THE ORIGINAL ANCHOR SKETCH (unchanged reasoning):
1. UWB_TAG_COUNT is 2, not 1 - now permanently, on EVERY board (this anchor,
   every other anchor, and the tag/rover). Slot 0 is the rover's permanent
   tag identity; slot 1 is reserved for whichever anchor is currently
   surveying. Flashing this constant everywhere ONCE means the survey
   never has to touch AT+SETCAP at runtime - only AT+SETCFG (role/index)
   changes dynamically, which keeps each survey step to one config command
   instead of two.
2. DEBUG_SERIAL guard kept for the native-USB-CDC-stall reason as before.

Use 2.0.0   Wire
Use 1.11.7   Adafruit_GFX_Library
Use 1.14.4   Adafruit_BusIO
Use 2.0.0   SPI
Use 2.5.7   Adafruit_SSD1306
Use ESP Async WebServer (ESP32Async) + Async TCP (ESP32Async) - same as the tag
Use ArduinoJson v7.x (v7.4.3 tested)
*/

//去掉DTR脚串口， 否则一直拉低复位脚

// ==================== EDIT THESE PER BOARD/NETWORK ====================
#define ANCHOR_INDEX 0          // 0 for A0, 1 for A1, 2 for A2, 3 for A3 - UNIQUE PER BOARD
const char *ssid     = "YOUR_WIFI_SSID";     // must match the tag's WiFi
const char *password = "YOUR_WIFI_PASSWORD";
// v3: set this to the tag's fixed IP (e.g. "192.168.1.50") to skip mDNS for the report-back
// POST. RECOMMENDED - an mDNS ("uwbtag.local") lookup that silently fails here is what makes
// the WEBSITE say "Survey failed - not enough anchors reported in", even though this anchor
// surveyed correctly; a DHCP reservation for the tag + filling this in removes that failure
// mode outright. Leave "" to keep using uwbtag.local.
#define TAG_IP_FALLBACK ""
// ===================================================================================

#define UWB_INDEX ANCHOR_INDEX
#define ANCHOR
#define SURVEY_TAG_INDEX 1      // temporary "second tag" slot index used only while surveying
#define UWB_TAG_COUNT 2         // must match every anchor's AND the tag's value - see note above
#define DEBUG_SERIAL 0          // 1 only while a serial monitor is attached
#define MODULE_BOOT_MS 2000          // wait after AT+RESTART before the module is expected to respond at all
#define MODULE_ALIVE_BUDGET_MS 4000  // on top of that, how long to keep polling "AT" for "OK" before giving up
#define MODULE_SWITCH_RETRIES 2      // full re-bring-up attempts if the handshake never succeeds

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <HTTPClient.h>

HardwareSerial SERIAL_AT(2);
#define SERIAL_LOG Serial

// ESP32S3
#define RESET 16
#define IO_RXD2 18
#define IO_TXD2 17
#define I2C_SDA 39
#define I2C_SCL 38

Adafruit_SSD1306 display(128, 64, &Wire, -1);
AsyncWebServer server(80);

// Restart request from the tag's "Restart anchors" button (POST /restart). The reply is sent first,
// loop() reboots this board 0.8 s later. setup() then re-runs bringUpAsAnchor(), so the UWB module is
// configured as an anchor again.
volatile bool reqRestart = false;
unsigned long restartAtMs = 0;

/* ================== normal AT bring-up (same as the plain anchor sketch) ================== */

String config_cmd(int index, int role) {
  // x2: Device Role (0:Tag / 1:Anchor)
  return "AT+SETCFG=" + String(index) + "," + String(role) + ",1,1";
}
String cap_cmd() {
  return "AT+SETCAP=" + String(UWB_TAG_COUNT) + ",10,1";
}

String sendData(String command, const int timeout, boolean debug) {
  String response = "";
  SERIAL_LOG.println(command);
  SERIAL_AT.println(command);
  long int time = millis();
  while ((time + timeout) > (long int)millis()) {
    while (SERIAL_AT.available()) response += (char)SERIAL_AT.read();
  }
#if DEBUG_SERIAL
  if (debug) SERIAL_LOG.println(response);
#endif
  return response;
}

// index/role: same meaning as config_cmd() - (ANCHOR_INDEX,1) for normal anchor
// duty, (SURVEY_TAG_INDEX,0) for the temporary survey-tag role. Used both at
// boot and as the "full recovery" path when a plain switchRole() handshake fails.
void bringUpAs(int index, int role) {
  sendData("AT?", 2000, 1);
  sendData("AT+RESTORE", 5000, 1);          // full factory reset - clears out any half-applied config
  sendData(config_cmd(index, role), 2000, 1);
  sendData(cap_cmd(), 2000, 1);
  sendData("AT+SETRPT=1", 2000, 1);
  sendData("AT+SAVE", 2000, 1);
  SERIAL_AT.println("AT+RESTART");
  delay(MODULE_BOOT_MS);
}

void bringUpAsAnchor() { bringUpAs(ANCHOR_INDEX, 1); }

// Drains and discards anything sitting in the UART buffer (the AT+RESTART
// reboot banner, mid-command garbage, etc.) so the handshake below starts clean.
void flushSerialAt() { while (SERIAL_AT.available()) SERIAL_AT.read(); }

// Polls plain "AT" until "OK" comes back or the time budget runs out. This is
// the actual proof the module survived AT+RESTART and is ready for the next
// command - a fixed delay alone was the bug (see ROLE-SWITCH RELIABILITY FIX above).
bool moduleAlive(unsigned long budgetMs) {
  unsigned long start = millis();
  while ((long)(millis() - start) < (long)budgetMs) {
    flushSerialAt();
    SERIAL_AT.println("AT");
    String resp = "";
    unsigned long t0 = millis();
    while ((long)(millis() - t0) < 300) { while (SERIAL_AT.available()) resp += (char)SERIAL_AT.read(); }
    if (resp.indexOf("OK") >= 0) return true;
    delay(150);
  }
  return false;
}

/* ================== SURVEY STATE MACHINE ================== */
/* Idle until the tag asks (GET /survey). Then:
     1. Switch this board from ANCHOR/ANCHOR_INDEX to TAG/SURVEY_TAG_INDEX
        (AT+SETCFG + AT+SAVE + AT+RESTART - no AT+RESTORE, so per-board
        antenna-delay calibration if any is untouched).
     2. For a few seconds, read this board's own "range:(d0,d1,d2,d3)" lines
        the same way the main tag does, median-filtering each neighbour's
        distance and ignoring our own slot (can't range to ourselves).
     3. Switch back to ANCHOR/ANCHOR_INDEX the same way.
     4. POST the 3 neighbour distances to the tag's /anchor_survey_result.
   Runs from loop() using blocking sendData() calls, same style as the
   existing boot-time bring-up - this intentionally freezes this anchor's
   own ranging for the ~15-20s a role swap takes, which is fine since a
   survey is a deliberate, infrequent action, not something that runs while
   you're relying on live tracking. */

enum SurveyState { SV_IDLE, SV_REQUESTED, SV_RANGING, SV_REPORTING };
SurveyState svState = SV_IDLE;
unsigned long svRangeStart = 0;
const unsigned long SV_RANGE_WINDOW_MS = 4000;   // collect samples for this long before switching back

float svHist[4][3] = {{0}};
int svHistCount[4] = {0,0,0,0}, svHistIdx[4] = {0,0,0,0};
float svBest[4] = {-1,-1,-1,-1};   // median distance to each neighbour slot (self stays -1)

float svMedian(int slot, float value) {
  if (value <= 0) return -1;
  svHist[slot][svHistIdx[slot]] = value;
  svHistIdx[slot] = (svHistIdx[slot] + 1) % 3;
  if (svHistCount[slot] < 3) svHistCount[slot]++;
  float buf[3];
  for (int i = 0; i < svHistCount[slot]; i++) buf[i] = svHist[slot][i];
  for (int i = 0; i < svHistCount[slot]; i++)
    for (int j = i+1; j < svHistCount[slot]; j++)
      if (buf[j] < buf[i]) { float t = buf[i]; buf[i] = buf[j]; buf[j] = t; }
  return buf[svHistCount[slot]/2];
}

// Parses this board's own "range:(...)" lines while it is briefly a tag.
void svHandleRangeLine(String line) {
  int rs = line.indexOf("range:(");
  if (rs == -1) return;
  int cs = rs + 7, re = line.indexOf(")", cs);
  if (re == -1) return;
  String content = line.substring(cs, re);
  float d[4] = {0,0,0,0};
  int idx = 0, start = 0;
  while (idx < 4) {
    int comma = content.indexOf(",", start);
    String piece = (comma == -1) ? content.substring(start) : content.substring(start, comma);
    d[idx] = piece.toFloat();
    idx++;
    if (comma == -1) break;
    start = comma + 1;
  }
  for (int slot = 0; slot < 4; slot++) {
    if (slot == ANCHOR_INDEX) continue;         // can't range to ourselves
    float m = svMedian(slot, d[slot]);
    if (m > 0) svBest[slot] = m;
  }
}

void switchRole(int index, int role) {
  sendData(config_cmd(index, role), 2000, 1);
  sendData("AT+SAVE", 2000, 1);
  SERIAL_AT.println("AT+RESTART");
  delay(MODULE_BOOT_MS);              // matches the boot-time bring-up - AT+RESTART needs this, not 500 ms
  if (moduleAlive(MODULE_ALIVE_BUDGET_MS)) return;

  SERIAL_LOG.println(F("[survey] module did not respond after restart - redoing full bring-up"));
  for (int attempt = 0; attempt < MODULE_SWITCH_RETRIES; attempt++) {
    bringUpAs(index, role);
    if (moduleAlive(MODULE_ALIVE_BUDGET_MS)) {
      SERIAL_LOG.println(F("[survey] recovered after full re-bring-up"));
      return;
    }
    SERIAL_LOG.printf("[survey] recovery attempt %d/%d failed\n", attempt + 1, MODULE_SWITCH_RETRIES);
  }
  SERIAL_LOG.println(F("[survey] giving up on this role switch - module unresponsive; will retry on the next survey"));
}

String tagSurveyResultUrl() {
  String fb = TAG_IP_FALLBACK;
  if (fb.length() > 0) return "http://" + fb + "/anchor_survey_result";
  return "http://uwbtag.local/anchor_survey_result";
}

// v3: retries. The tag times out and retries ITS request to us if it never hears back
// (esp32s3_rover_web_autodetect.ino), but that doesn't help if OUR post-back is what's
// getting lost (e.g. a flaky mDNS lookup of uwbtag.local) - from the tag's side that looks
// identical to us never having surveyed at all, and is a common cause of the website's
// "not enough anchors reported in". So retry this side too before giving up.
const int REPORT_RETRIES = 3;
const unsigned long REPORT_RETRY_DELAY_MS = 800;

void reportSurveyResult() {
  StaticJsonDocument<192> doc;   // ArduinoJson v6: fixed-size doc instead of the v7-only bare JsonDocument
  doc["anchor"] = "A" + String(ANCHOR_INDEX);
  JsonArray d = doc["d"].to<JsonArray>();
  for (int i = 0; i < 4; i++) d.add(svBest[i]);
  String body; serializeJson(doc, body);
  String url = tagSurveyResultUrl();

  for (int attempt = 1; attempt <= REPORT_RETRIES; attempt++) {
    HTTPClient http;
    http.setConnectTimeout(3000);
    http.begin(url);
    http.addHeader("Content-Type", "application/json");
    int code = http.POST(body);
    http.end();
    SERIAL_LOG.printf("[survey] reported result (attempt %d/%d), http=%d\n", attempt, REPORT_RETRIES, code);
    if (code == 200) return;
    delay(REPORT_RETRY_DELAY_MS);
  }
  SERIAL_LOG.println(F("[survey] giving up reporting this result - tag unreachable; the tag will time out and retry its own request to us"));
}

void surveyTick() {
  unsigned long now = millis();
  if (svState == SV_REQUESTED) {
    SERIAL_LOG.println(F("[survey] switching to temporary tag role"));
    for (int i = 0; i < 4; i++) { svHistCount[i] = 0; svHistIdx[i] = 0; svBest[i] = -1; }
    switchRole(SURVEY_TAG_INDEX, 0);   // role 0 = tag
    svRangeStart = millis();
    svState = SV_RANGING;
  } else if (svState == SV_RANGING) {
    while (SERIAL_AT.available() > 0) {
      char c = SERIAL_AT.read();
      static String resp;
      if (c == '\r') continue;
      if (c == '\n') { if (resp.startsWith("AT+RANGE")) svHandleRangeLine(resp); resp = ""; }
      else resp += c;
    }
    if (now - svRangeStart >= SV_RANGE_WINDOW_MS) {
      SERIAL_LOG.println(F("[survey] switching back to anchor role"));
      switchRole(ANCHOR_INDEX, 1);      // role 1 = anchor, back to our normal identity
      svState = SV_REPORTING;
    }
  } else if (svState == SV_REPORTING) {
    reportSurveyResult();
    svState = SV_IDLE;
  }
}

/* ================== setup / loop ================== */

void logoshow() {
  display.clearDisplay();
  display.setTextSize(1); display.setTextColor(SSD1306_WHITE); display.setCursor(0,0);
  display.println(F("MaUWB DW3000"));
  display.setTextSize(2);
  String temp = "A"; temp += ANCHOR_INDEX; temp += "   6.8M";
  display.setCursor(0,20); display.println(temp);
  display.setCursor(0,40); temp = "Total: "; temp += UWB_TAG_COUNT; display.println(temp);
  display.display();
  delay(1500);
}

void setup() {
  pinMode(RESET, OUTPUT);
  digitalWrite(RESET, HIGH);
  SERIAL_LOG.begin(115200);
  SERIAL_LOG.print(F("Hello! ESP32-S3 Anchor with Auto-Survey"));
  SERIAL_AT.begin(115200, SERIAL_8N1, IO_RXD2, IO_TXD2);
  SERIAL_AT.setRxBufferSize(1024);
  Wire.begin(I2C_SDA, I2C_SCL);
  delay(1000);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    SERIAL_LOG.println(F("SSD1306 allocation failed"));
  } else {
    display.clearDisplay();
    logoshow();
  }

  SERIAL_AT.println("AT");
  bringUpAsAnchor();
  SERIAL_LOG.println(F("Setup complete - entering loop"));

  WiFi.begin(ssid, password);
  unsigned long wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 15000) { delay(300); yield(); }
  if (WiFi.status() == WL_CONNECTED) {
    SERIAL_LOG.print(F("WiFi connected. IP: ")); SERIAL_LOG.println(WiFi.localIP());
    String hostname = "uwbanchor" + String(ANCHOR_INDEX);
    if (MDNS.begin(hostname.c_str())) {
      SERIAL_LOG.print(F("mDNS started: ")); SERIAL_LOG.println(hostname);
    }
    // Tag hits this to kick off a survey - answers immediately, work happens in loop().
    server.on("/survey", HTTP_GET, [](AsyncWebServerRequest *request) {
      if (svState != SV_IDLE) { request->send(409, "text/plain", "already surveying"); return; }
      svState = SV_REQUESTED;
      request->send(202, "text/plain", "started");
    });
    // Manual bench-test endpoint - see the header comment: hit this from a
    // browser a few times to confirm the role-swap sequence actually works
    // on your hardware before relying on it from the full rover flow.
    server.on("/survey_test", HTTP_GET, [](AsyncWebServerRequest *request) {
      if (svState != SV_IDLE) { request->send(409, "text/plain", "already surveying"); return; }
      svState = SV_REQUESTED;
      request->send(200, "text/plain", "survey started - watch this board's Serial Monitor");
    });
    // POST only, so a link prefetch or crawler can never reboot the anchor.
    server.on("/restart", HTTP_POST, [](AsyncWebServerRequest *request) {
      restartAtMs = millis() + 800;
      reqRestart = true;
      request->send(200, "text/plain", "restarting");
    });
    server.begin();
  } else {
    SERIAL_LOG.println(F("WiFi NOT connected - auto-survey unavailable, ranging as anchor continues"));
  }
}

void loop() {
  if (reqRestart && (long)(millis() - restartAtMs) >= 0) {   // restart requested from the tag's web page
    SERIAL_LOG.println(F("Restart requested - rebooting"));
    delay(100);
    ESP.restart();
  }
  if (svState != SV_IDLE) {
    surveyTick();
    return;   // don't run the normal passthrough loop while mid-survey
  }
  while (SERIAL_LOG.available() > 0) { SERIAL_AT.write(SERIAL_LOG.read()); yield(); }
  while (SERIAL_AT.available() > 0) {
    char c = SERIAL_AT.read();
#if DEBUG_SERIAL
    static String resp;
    if (c == '\n') { SERIAL_LOG.println(resp); resp = ""; } else if (c != '\r') resp += c;
#endif
  }
}
