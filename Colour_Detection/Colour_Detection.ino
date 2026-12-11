/*
  Vertical-farm harvester - TOMATO VISION, WIRELESS LINK TO THE ARM, live web view
  Seeed XIAO ESP32S3 Sense (OV2640), mounted on the end effector.

  This is harvester_vision_web (same detection, same web page) with the wire to the motion board replaced by a
  radio link (ESP-NOW), and the "close enough, cut now" decision added. Pair it with arm_track_cut on the WROOM.

  WHAT IT SENDS
    One small radio packet per camera frame to the motion board (ESP-NOW broadcast: no MAC addresses to type in,
    and the motion board finds the right Wi-Fi channel by itself). Each packet holds:
      found   a red tomato is in this frame         -> the motion board OPENS the scissors and starts tracking
      ex, ey  where it is, measured from the AIM point, +right / +down, 1000 = half the picture width
      size    its width as a fraction of the picture width (1000 = fills it): the "how close" signal
      cut     the tomato is close enough AND lined up on the aim point for CUT_FRAMES frames in a row
                                                     -> the motion board CLOSES the scissors
      cutSize / cutSizeMax   the cut window, so the motion board knows how close it has to get
    A packet is sent every frame even when nothing is seen, so the motion board knows the camera is alive.

  TEACHING THE CUT POINT, SO IT CUTS THE STEM AND NOT THE FRUIT (do this once, with the page open)
    The camera only sees the red fruit, not the stem, so it works from the fruit: the stem is straight above it.
    1. Hang the tomato on its stem (or string) the way it will hang in the demo.
    2. Jog the arm (arm_track_cut: z, j1, j2, wrist, grip to 1120) until the OPEN scissors are round the stem,
       just above the top of the fruit, with the stem well inside the blades (not at the tips). Then type
       back 25 in arm_track_cut (25 = its CUT_PUSH_MM): the blades only reach a little past the camera, so the arm
       lines up from 25 mm back, where the camera still sees the whole fruit, and pushes the last 25 mm in blind.
    3. Press "Set cut point here" on the page. That records where the fruit sits in the picture and how big it looks
       from exactly that spot. It works straight away, and the Serial Monitor prints three lines to paste over
       AIM_X_PERMILLE / AIM_Y_PERMILLE / CUT_SIZE_PERMILLE so it is kept after a restart.
    From then on the arm steers until the camera sees the fruit exactly as it did from the taught spot, which puts the
    blades back on the stem. The cyan cross on the picture is the taught aim point. The box turns MAGENTA while the
    cut command is being sent. The command is only sent when ALL of these hold for CUT_FRAMES frames in a row:
      - the fruit is on the aim point (within CUT_CENTRE_TOL_PERMILLE),
      - it is CUT_SIZE_PERMILLE big, give or take a few % (CUT_BELOW_PERCENT / CUT_ABOVE_PERCENT): too small = not
        there yet, too big = too close (the blades would be past the stem, maybe on the fruit),
      - the fruit is not cut off by two edges of the picture at once (then its size can't be measured). Cut off
        at ONE edge is fine: its size and centre are worked out from the edge that is still visible.
    Cutting too far away or too close? Press "Cut closer" / "Cut further" on the page (5 % a press, works at once),
    or teach the cut point again. The Serial Monitor prints the CUT_SIZE_PERMILLE line to paste in to keep it.

  WI-FI AND THE RADIO LINK
    The page and the radio link share one radio, so they always use the same Wi-Fi channel. That is fine: the motion
    board listens on each channel in turn until it hears this board, then stays there.
    - USE_HOTSPOT = true: joins your hotspot (page at the address printed in the Serial Monitor). While it is still
      joining (up to 12 s) the radio link is patchy. If it cannot join, it makes its own network on
      OWN_NETWORK_CHANNEL, as before.
    - USE_HOTSPOT = false: makes its own network straight away (join TomatoVision, open http://192.168.4.1/).
      This is the steadiest link for a demo, because no phone can move the channel.
    LINK_ID must be the same number in both sketches. Change it if another group nearby uses this code.

  BOARD SETTINGS (Tools menu)
    Board: "XIAO_ESP32S3"    PSRAM: "OPI PSRAM"    USB CDC On Boot: "Enabled"
    No extra libraries (ESP-NOW and the camera driver come with the ESP32 board package, version 2.x or 3.x).

  Boot it with the camera looking at an ordinary, not-red scene so the colour order check has something to judge.
*/

#include <Arduino.h>
#include "esp_camera.h"
#include "img_converters.h"          // frame2jpg_cb (some board package versions do not pull this in on their own)
#include <WiFi.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <stdlib.h>
#include <math.h>

// =====================================================
// SETTINGS
// =====================================================

// ---- Wi-Fi (for the page; see the notes at the top) ----
const bool     USE_HOTSPOT   = true;                     // false = make our own network straight away (steadiest link)
const char*    WIFI_SSID     = "iPhone";
const char*    WIFI_PASSWORD = "12345678";
const uint32_t WIFI_CONNECT_TIMEOUT_MS = 12000;
const bool     FALLBACK_TO_OWN_NETWORK = true;           // if the hotspot cannot be joined, make a network of our own
const char*    OWN_NETWORK_NAME     = "TomatoVision";
const char*    OWN_NETWORK_PASSWORD = "tomato123";         // at least 8 characters
const uint8_t  OWN_NETWORK_CHANNEL  = 1;                   // 1-13. The motion board finds it by itself.

// ---- Radio link to the motion board (ESP-NOW) ----
const bool    ESPNOW_ENABLED = true;
const uint8_t LINK_ID        = 7;      // any number 0-255, must match LINK_ID in arm_track_cut

// ---- The old wire to the motion board (optional, off: the radio link replaces it) ----
const bool    WIRED_LINK_ENABLED = false;
const uint8_t PIN_LINK_RX  = 1;      // D0 / GPIO1 (unused, no wire needed)
const uint8_t PIN_LINK_TX  = 2;      // D1 / GPIO2 -> WROOM GPIO16
const long    LINK_BAUD    = 115200;

// ---- When to tell the arm to cut. TEACH the first three with the "Set cut point here" button (see the top). ----
const int AIM_X_PERMILLE          = 0;     // where the fruit sits in the picture when the blades are on its stem, +right
const int AIM_Y_PERMILLE          = 0;     // +down. Same scale as dx / dy on the page.
const int CUT_SIZE_PERMILLE       = 480;   // "size" of the fruit when the blades are on its stem (bigger = cuts closer)
const int CUT_BELOW_PERCENT       = 3;     // cut window: from this % smaller than CUT_SIZE (a touch further away) ...
const int CUT_ABOVE_PERCENT       = 10;    // ... to this % bigger (closer). Any bigger = too close, blades past the stem.
const int CLOSER_STEP_PERCENT     = 5;     // what one press of "Cut closer" / "Cut further" on the page changes
const int CUT_CENTRE_TOL_PERMILLE = 120;   // ... and within this of the aim point, left/right and up/down
const int CUT_FRAMES              = 3;     // ... in this many frames in a row

// ---- Camera ----
constexpr int IMAGE_WIDTH  = 160;                  // QQVGA, must match FRAMESIZE_QQVGA below
constexpr int IMAGE_HEIGHT = 120;
constexpr int TOTAL_PIXELS = IMAGE_WIDTH * IMAGE_HEIGHT;
// A camera mounted upside down needs BOTH set (turning a picture round by 180 degrees = flip + mirror). Setting only
// CAM_VFLIP would give a right-way-up picture that is mirrored left to right, and dx would then steer the wrong way.
const bool CAM_VFLIP   = true;
const bool CAM_HMIRROR = true;

// RGB565 byte order: 0 = decide at start-up, 1 = high byte first (what the camera driver normally delivers),
// 2 = low byte first (what you get by reading the buffer as a plain uint16_t). Set 1 or 2 by hand if the automatic
// choice ever picks wrongly; the Serial Monitor and the page say what was chosen.
const int RGB565_ORDER_MODE = 0;

// Auto white balance and exposure follow the scene, so reds drift as the arm moves. If detection flickers, try
// AUTO_WHITE_BALANCE = false and pick a WB_MODE (1 sunny, 2 cloudy, 3 office, 4 home) that suits your lighting.
const bool AUTO_WHITE_BALANCE = true;
const int  WB_MODE            = 0;
const bool AUTO_EXPOSURE      = true;
const int  CONTRAST = 1, SATURATION = 1;                   // -2 to 2. Saturation +2 can wash colours out.

// Picture too bright? A bright picture washes the red out towards white and the fruit stops passing the colour test.
// The page has Darker / Brighter buttons that change AE_LEVEL while it runs and show how bright the picture is. Put the
// level that looks right here. BRIGHTNESS is a second, weaker control: use it only if AE_LEVEL -2 is still too bright.
const int  AE_LEVEL   = -1;       // -2 (darkest) to 2. Where auto exposure aims.
const int  BRIGHTNESS = 0;        // -2 to 2. Added after exposure.

// JPEG quality of the picture on the page, 1-100: LARGER = BETTER picture (and a bigger file). Only affects what you
// see on the page; the detection works on the raw picture and is unaffected.
constexpr int JPEG_QUALITY = 90;

// ---- Which pixels count as red (0-255 scale) ----
constexpr int MIN_RED_CHANNEL            = 100;    // red must be at least this bright. Lower it if the fruit is dark.
constexpr int RED_OVER_GREEN_PERCENT     = 200;    // red must be >= 2.0 x green: rejects orange and yellow-ish
constexpr int RED_OVER_BLUE_PERCENT      = 150;    // red must be >= 1.5 x blue: rejects pink and magenta

// ---- Which red regions count as a fruit ----
constexpr int   JOIN_GAP            = 2;           // red pixels up to this many pixels apart still count as one region
constexpr int   MIN_RED_PIXELS      = 45;
constexpr int   MIN_BOX_WIDTH       = 7;
constexpr int   MIN_BOX_HEIGHT      = 7;
constexpr float MIN_FILL_RATIO      = 0.35f;       // a round fruit fills about 0.78 of its box
constexpr float MAX_ASPECT          = 2.2f;        // box at most this much wider than tall (or taller than wide)
constexpr float MAX_FRAME_FRACTION  = 0.60f;       // ignore a red region covering more than this share of the picture

// ---- Following the same fruit from frame to frame ----
constexpr float TRACK_MAX_JUMP  = 60.0f;           // pixels a fruit may move between frames and still be "the same"
constexpr float BOX_SMOOTHING   = 0.40f;           // for the drawn box only
constexpr int   HOLD_FRAMES     = 3;               // frames the last position is kept after the fruit is lost (drawn yellow)
const bool      REPORT_HELD_TO_ARM = true;         // also tell the arm about those held frames (marked as held, so it
                                                   // can stop the sweep on flickering detection but never cuts on them)
// "More sensitive" / "Less sensitive" on the page move all the thresholds above by this many steps at once (it
// prints the lines to paste in). Start value here: 0 = the values above, 1 = one step more sensitive, -1 = less.
const int       SENSITIVITY     = 0;

// ---- Page ----
constexpr uint32_t PAGE_ACTIVE_MS = 3000;          // a picture is kept for the page only while it has asked within this time

// =====================================================
// TYPES AND DATA
// =====================================================

// XIAO ESP32-S3 SENSE camera pins
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     10
#define SIOD_GPIO_NUM     40
#define SIOC_GPIO_NUM     39
#define Y9_GPIO_NUM       48
#define Y8_GPIO_NUM       11
#define Y7_GPIO_NUM       12
#define Y6_GPIO_NUM       14
#define Y5_GPIO_NUM       16
#define Y4_GPIO_NUM       18
#define Y3_GPIO_NUM       17
#define Y2_GPIO_NUM       15
#define VSYNC_GPIO_NUM    38
#define HREF_GPIO_NUM     47
#define PCLK_GPIO_NUM     13

// The radio packet. MUST be identical in arm_track_cut (same fields, same order).
const uint32_t LINK_MAGIC   = 0x544F4D41;          // "TOMA"
const uint8_t  LINK_VERSION = 2;
enum { PKT_FOUND = 1, PKT_CUT = 2, PKT_CLIPPED = 4, PKT_HELD = 8 };   // HELD: lost a moment ago, last position sent
struct __attribute__((packed)) VisionPacket {
  uint32_t magic;
  uint8_t  version;
  uint8_t  linkId;
  uint8_t  flags;        // PKT_FOUND, PKT_CUT, PKT_CLIPPED (fruit runs off the edge of the picture)
  uint8_t  channel;      // Wi-Fi channel this board is on (information only)
  uint32_t frame;
  int16_t  ex, ey;       // tomato centre from the aim point, +right / +down, permille of half the picture width
  int16_t  size;         // tomato width, permille of the picture width
  int16_t  red;          // how red, 0-255
  int16_t  cutSize;      // cut window: at least this big ...
  int16_t  cutSizeMax;   // ... and no bigger than this
};

const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

struct Region {                // one connected patch of red pixels
  int   count = 0;
  int   minX = 0, maxX = 0, minY = 0, maxY = 0;
  float cx = 0.0f, cy = 0.0f;  // centre of the red pixels
  float fill = 0.0f;           // red pixels / box area
  int   meanRed = 0;           // how red, 0-255
};

struct Target {                // the result for the latest frame
  bool   found = false;        // a qualifying fruit is in THIS frame (the only thing the arm is told)
  bool   held  = false;        // lost a moment ago; the old box is still drawn, but nothing is reported as found
  Region region;
};

enum NetState { NET_TRYING, NET_STATION, NET_OWN, NET_NONE };

WebServer server(80);

Target target;

// Diagnostics for the page. redPixelCount = every pixel passing the colour test, largestRegion* = the biggest
// connected group even if it was rejected, largestVerdict says why.
int         redPixelCount       = 0;
int         largestRegionPixels = 0;
float       largestRegionFill   = 0.0f;
const char* largestVerdict      = "no red at all";

// Following the fruit
bool  tracking = false;
float trackCx = 0.0f, trackCy = 0.0f;
int   trackPixels = 0;
int   missedFrames = 0;

// The smoothed box, for drawing only
bool  showValid = false;
float showMinX = 0, showMaxX = 0, showMinY = 0, showMaxY = 0;

// One byte per pixel holding how red it is (0 = not red), and the queue for the region search.
uint8_t  redMask[TOTAL_PIXELS];
uint16_t pixelQueue[TOTAL_PIXELS];

bool        lowByteFirst = false;               // decided in chooseByteOrder()
const char* orderNote    = "not checked yet";

// How bright the picture is. Measured on every 2nd pixel of every 2nd row of each frame.
int  pictureBrightness = 0;                     // average brightness, 0-255
int  washedOutPercent  = 0;                     // share of pixels that are almost white, 0-100
int  aeLevel           = AE_LEVEL;              // current exposure level (the page can change it)
bool aeSupported       = false;                 // false if this camera driver has no exposure-level control

uint8_t* snapshot      = nullptr;               // latest frame with the box drawn on it, for the page
bool     snapshotValid = false;
bool     pageEverAsked = false;
uint32_t lastPageRequestMs = 0;

uint32_t frameCounter = 0;
uint32_t fpsWindowStart = 0;
int      fpsFrames = 0;
float    fps = 0.0f;
uint32_t lastSerialReport = 0;
uint32_t lastWarnMs = 0;

NetState netState = NET_NONE;
uint32_t netStartMs = 0;
bool     serverStarted = false;
String   netNote = "Wi-Fi not started";

// Radio link and the cut decision
bool     espnowReady   = false;
uint32_t packetsSent   = 0;
uint32_t packetsFailed = 0;
uint8_t  radioChannel  = 0;                     // Wi-Fi channel the radio is on now
uint32_t lastChannelCheckMs = 0;
int      cutRun = 0;                            // frames in a row that met the cut rules
bool     cutNow = false;                        // the cut command is being sent
int      aimX    = AIM_X_PERMILLE;              // the cut point in use (the page button changes these)
int      aimY    = AIM_Y_PERMILLE;
int      cutSize = CUT_SIZE_PERMILLE;

// Detection thresholds in use (the page's sensitivity buttons change them).
int   sensitivity   = SENSITIVITY;
int   minRedChannel = MIN_RED_CHANNEL;
int   redOverGreen  = RED_OVER_GREEN_PERCENT;
int   redOverBlue   = RED_OVER_BLUE_PERCENT;
int   minRedPixels  = MIN_RED_PIXELS;
float minFill       = MIN_FILL_RATIO;

// The last real detection, sent again for HOLD_FRAMES frames if the fruit flickers out.
Region lastFound;

// How often the fruit is seen, and why not, over the last 2 seconds (for the page and the Serial Monitor).
const char* const WHY_NAMES[] = {"no red at all", "too few red pixels", "box too small", "covers too much of the picture",
                                 "too sparse (fill ratio)", "wrong shape (too long and thin)"};
const int NUM_WHY = sizeof(WHY_NAMES) / sizeof(WHY_NAMES[0]);
int      statFrames = 0, statFound = 0, statWhy[NUM_WHY] = {};
uint32_t statStartMs = 0;
int      seenPercent = 0;                       // results of the last 2 s window
const char* mainMissReason = "-";

// =====================================================
// SMALL HELPERS
// =====================================================

void fatal(const char* why) {      // plain function on purpose: the Arduino IDE writes its own prototypes, which breaks [[noreturn]]
  while (true) {
    Serial.printf("!! STOPPED: %s\n", why);
    delay(1000);
  }
}

static inline int clampInt(int v, int lo, int hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static inline uint16_t pixelAt(const uint8_t* buf, int i) {
  const uint8_t a = buf[2 * i], b = buf[2 * i + 1];
  return lowByteFirst ? (uint16_t)((b << 8) | a) : (uint16_t)((a << 8) | b);
}

static inline void setPixel(uint8_t* buf, int i, uint16_t v) {
  const uint8_t hi = v >> 8, lo = v & 0xFF;
  buf[2 * i]     = lowByteFirst ? lo : hi;
  buf[2 * i + 1] = lowByteFirst ? hi : lo;
}

// RGB565 to 8-bit R, G, B (scaled so full intensity is exactly 255)
static inline void decodeRGB(uint16_t p, int& r, int& g, int& b) {
  const int r5 = (p >> 11) & 0x1F;
  const int g6 = (p >> 5) & 0x3F;
  const int b5 = p & 0x1F;
  r = (r5 * 255 + 15) / 31;
  g = (g6 * 255 + 31) / 63;
  b = (b5 * 255 + 15) / 31;
}

// 0 = not red, otherwise how red this pixel is (1-255). Passing pixels always score at least 33.
static inline int rednessOf(uint16_t p) {
  int r, g, b;
  decodeRGB(p, r, g, b);
  if (r < minRedChannel) return 0;
  if (r * 100 < g * redOverGreen) return 0;
  if (r * 100 < b * redOverBlue) return 0;
  return r - (g > b ? g : b);
}

// Average brightness and the share of almost-white pixels, from a sample of the picture (for the page only).
static void measurePicture(const camera_fb_t* fb) {
  if (fb == nullptr || fb->width != IMAGE_WIDTH || fb->height != IMAGE_HEIGHT ||
      fb->format != PIXFORMAT_RGB565 || fb->len < (size_t)(TOTAL_PIXELS * 2)) return;
  long sum = 0;
  int n = 0, white = 0;
  for (int y = 0; y < IMAGE_HEIGHT; y += 2) {
    for (int x = 0; x < IMAGE_WIDTH; x += 2) {
      int r, g, b;
      decodeRGB(pixelAt(fb->buf, y * IMAGE_WIDTH + x), r, g, b);
      sum += (r + 2 * g + b) / 4;
      if (r >= 235 && g >= 235 && b >= 235) white++;
      n++;
    }
  }
  pictureBrightness = n ? (int)(sum / n) : 0;
  washedOutPercent  = n ? (white * 100 + n / 2) / n : 0;
}

// =====================================================
// RGB565 BYTE ORDER
// =====================================================

// How far the colours of a sample of the picture are from neutral grey, read with either byte order.
static float colourSpread(const camera_fb_t* fb, bool lowFirst) {
  unsigned long sum = 0;
  int n = 0;
  for (int i = 0; i < TOTAL_PIXELS; i += 3) {
    const uint8_t a = fb->buf[2 * i], b = fb->buf[2 * i + 1];
    const uint16_t p = lowFirst ? (uint16_t)((b << 8) | a) : (uint16_t)((a << 8) | b);
    int r, g, bl;
    decodeRGB(p, r, g, bl);
    sum += (unsigned long)(abs(r - g) + abs(g - bl));
    n++;
  }
  return n ? (float)sum / n : 0.0f;
}

// Everyday surroundings are mostly neutral colours. Read with the right byte order they have a low colour spread,
// with the wrong one they turn into noise. Compare both on a few frames and pick the calmer one.
void chooseByteOrder() {
  if (RGB565_ORDER_MODE == 1) { lowByteFirst = false; orderNote = "high byte first (set by hand)"; return; }
  if (RGB565_ORDER_MODE == 2) { lowByteFirst = true;  orderNote = "low byte first (set by hand)";  return; }

  float high = 0.0f, low = 0.0f;
  int used = 0;
  for (int i = 0; i < 8; i++) {                       // the first frames after power-up can be dark, so skip them
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb == nullptr) { delay(30); continue; }
    if (i >= 2 && fb->len >= (size_t)(TOTAL_PIXELS * 2)) {
      high += colourSpread(fb, false);
      low  += colourSpread(fb, true);
      used++;
    }
    esp_camera_fb_return(fb);
    delay(30);
  }
  if (used == 0) {
    lowByteFirst = false;
    orderNote = "could not grab frames to check, assuming high byte first";
    Serial.println("WARNING: colour order not checked (no frames), assuming high byte first");
    return;
  }
  high /= used;
  low  /= used;
  const float calmer = high < low ? high : low;
  const float noisier = high < low ? low : high;
  Serial.printf("Colour order check: spread %.0f if high byte first, %.0f if low byte first\n", high, low);

  if (noisier < 25.0f || calmer > 0.6f * noisier) {
    lowByteFirst = false;
    orderNote = "could not tell (scene too plain or too colourful), assuming high byte first";
    Serial.println("WARNING: could not tell the colour order, assuming high byte first.");
    Serial.println("         Restart with the camera facing an ordinary scene, or set RGB565_ORDER_MODE by hand.");
  } else {
    lowByteFirst = low < high;
    orderNote = lowByteFirst ? "low byte first (found automatically)" : "high byte first (found automatically)";
    Serial.printf("Colour order: %s\n", orderNote);
  }
}

// =====================================================
// FIND THE FRUIT
// =====================================================

// nullptr = acceptable. Otherwise a short reason, shown on the page.
static const char* rejectReason(int count, int boxW, int boxH, float fill) {
  if (count < minRedPixels) return "too few red pixels";
  if (boxW < MIN_BOX_WIDTH || boxH < MIN_BOX_HEIGHT) return "box too small";
  if (count > MAX_FRAME_FRACTION * TOTAL_PIXELS) return "covers too much of the picture";
  if (fill < minFill) return "too sparse (fill ratio)";
  const float aspect = boxW > boxH ? (float)boxW / boxH : (float)boxH / boxW;
  if (aspect > MAX_ASPECT) return "wrong shape (too long and thin)";
  return nullptr;
}

void resetDetection() {
  target.found = false;
  target.held = false;
  target.region = Region();
  redPixelCount = 0;
  largestRegionPixels = 0;
  largestRegionFill = 0.0f;
  largestVerdict = "no red at all";
}

void detectTomato(const camera_fb_t* fb) {
  const bool hadTrack = tracking && missedFrames <= HOLD_FRAMES;
  const float prevCx = trackCx, prevCy = trackCy;
  const int prevPixels = trackPixels;

  resetDetection();

  if (fb == nullptr || fb->width != IMAGE_WIDTH || fb->height != IMAGE_HEIGHT ||
      fb->format != PIXFORMAT_RGB565 || fb->len < (size_t)(TOTAL_PIXELS * 2)) {
    if (millis() - lastWarnMs > 2000) {
      lastWarnMs = millis();
      Serial.println("Detection skipped: unexpected camera frame format/size");
    }
    return;
  }

  // 1) how red is every pixel
  for (int i = 0; i < TOTAL_PIXELS; i++) {
    const int v = rednessOf(pixelAt(fb->buf, i));
    redMask[i] = (uint8_t)v;
    if (v) redPixelCount++;
  }

  // 2) group red pixels (up to JOIN_GAP pixels apart) into regions, keep the acceptable ones
  constexpr int R = JOIN_GAP + 1;
  Region best, biggest;                  // best = chosen by the tracking rules, biggest = largest acceptable
  bool haveBest = false, haveBiggest = false;
  float bestDistance = 1.0e9f;

  for (int i = 0; i < TOTAL_PIXELS; i++) {
    if (!redMask[i]) continue;

    int head = 0, tail = 0;
    long redSum = redMask[i], sumX = 0, sumY = 0;
    pixelQueue[tail++] = (uint16_t)i;
    redMask[i] = 0;
    int count = 0, minX = IMAGE_WIDTH, maxX = -1, minY = IMAGE_HEIGHT, maxY = -1;

    while (head < tail) {                // every pixel is queued at most once, so the queue cannot overflow
      const int index = pixelQueue[head++];
      const int x = index % IMAGE_WIDTH;
      const int y = index / IMAGE_WIDTH;
      count++;
      sumX += x;
      sumY += y;
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
      for (int dy = -R; dy <= R; dy++) {
        const int ny = y + dy;
        if (ny < 0 || ny >= IMAGE_HEIGHT) continue;
        for (int dx = -R; dx <= R; dx++) {
          const int nx = x + dx;
          if (nx < 0 || nx >= IMAGE_WIDTH) continue;
          const int nb = ny * IMAGE_WIDTH + nx;
          if (redMask[nb]) {
            redSum += redMask[nb];
            redMask[nb] = 0;
            pixelQueue[tail++] = (uint16_t)nb;
          }
        }
      }
    }

    Region r;
    r.count = count;
    r.minX = minX; r.maxX = maxX; r.minY = minY; r.maxY = maxY;
    r.cx = (float)sumX / count;
    r.cy = (float)sumY / count;
    const int boxW = maxX - minX + 1, boxH = maxY - minY + 1;
    r.fill = (float)count / (boxW * boxH);
    r.meanRed = (int)(redSum / count);

    const char* why = rejectReason(count, boxW, boxH, r.fill);
    if (count > largestRegionPixels) {
      largestRegionPixels = count;
      largestRegionFill = r.fill;
      largestVerdict = why ? why : "accepted";
    }
    if (why) continue;

    if (!haveBiggest || count > biggest.count) { biggest = r; haveBiggest = true; }

    if (hadTrack) {
      // Prefer the region nearest the one followed so far, ignoring unrelated red patches far away.
      const float dx = r.cx - prevCx, dy = r.cy - prevCy;
      const float distance = sqrtf(dx * dx + dy * dy);
      const int minimumRelated = prevPixels / 4 > 20 ? prevPixels / 4 : 20;
      if (distance <= TRACK_MAX_JUMP && count >= minimumRelated && distance < bestDistance) {
        bestDistance = distance;
        best = r;
        haveBest = true;
      }
    } else if (!haveBest || count > best.count) {
      best = r;
      haveBest = true;
    }
  }

  // Nothing near the old track: start following the largest acceptable region instead.
  if (!haveBest && haveBiggest) { best = biggest; haveBest = true; }

  if (haveBest) {
    const float jx = best.cx - prevCx, jy = best.cy - prevCy;
    const bool reacquiring = !hadTrack || sqrtf(jx * jx + jy * jy) > TRACK_MAX_JUMP;

    if (reacquiring || !showValid) {
      showMinX = best.minX; showMaxX = best.maxX; showMinY = best.minY; showMaxY = best.maxY;
    } else {
      showMinX += BOX_SMOOTHING * (best.minX - showMinX);
      showMaxX += BOX_SMOOTHING * (best.maxX - showMaxX);
      showMinY += BOX_SMOOTHING * (best.minY - showMinY);
      showMaxY += BOX_SMOOTHING * (best.maxY - showMaxY);
    }
    showValid = true;

    tracking = true;
    trackCx = best.cx;
    trackCy = best.cy;
    trackPixels = best.count;
    missedFrames = 0;

    target.found = true;
    target.region = best;               // the arm gets this raw measurement, not the smoothed box
    lastFound = best;
  } else {
    missedFrames++;
    if (tracking && missedFrames <= HOLD_FRAMES && showValid) {
      target.held = true;               // still drawn; sent to the arm as HELD (never as found)
      target.region = lastFound;
    } else {
      tracking = false;
      showValid = false;
      trackPixels = 0;
    }
  }
}

// =====================================================
// WHAT THE ARM IS TOLD, AND THE CUT DECISION
// =====================================================

// Does the fruit run off an edge of the picture? (Close up this happens easily.)
static bool touchesSide()   { return target.region.minX <= 0 || target.region.maxX >= IMAGE_WIDTH - 1; }
static bool touchesTopBot() { return target.region.minY <= 0 || target.region.maxY >= IMAGE_HEIGHT - 1; }
bool fruitClipped() { return target.found && (touchesSide() || touchesTopBot()); }

// Cut off at two edges (both sides, top and bottom, or a side and the top/bottom): the size can't be worked out.
bool fruitBadlyClipped() {
  if (!target.found) return false;
  const Region& r = target.region;
  const bool l = r.minX <= 0, rt = r.maxX >= IMAGE_WIDTH - 1, t = r.minY <= 0, b = r.maxY >= IMAGE_HEIGHT - 1;
  return (l && rt) || (t && b) || ((l || rt) && (t || b));
}

int cutSizeMin() { return cutSize * (100 - CUT_BELOW_PERCENT) / 100; }
int cutSizeMax() { return cutSize * (100 + CUT_ABOVE_PERCENT) / 100; }

// From the raw measurement of this frame. dx / dy are from the picture centre (what the page shows).
// A fruit cut off by an edge has a box that is too small and a centre pulled inwards. A round fruit is as tall as it
// is wide, so the side that is NOT cut off gives the true size, and the centre is put half that size in from the
// edge that is still visible.
static void armNumbers(int& dx, int& dy, int& size) {
  const Region& r = target.region;
  const float boxW = (float)(r.maxX - r.minX + 1), boxH = (float)(r.maxY - r.minY + 1);
  const bool side = touchesSide(), topBot = touchesTopBot();
  float cx = r.cx, cy = r.cy, diam;
  if (!side && !topBot) {
    diam = 0.5f * (boxW + boxH);
  } else if (!side) {                                        // cut off at the top or bottom: trust the width
    diam = boxW;
    const bool top = r.minY <= 0, bottom = r.maxY >= IMAGE_HEIGHT - 1;
    if (top && !bottom)      cy = (r.maxY + 0.5f) - 0.5f * diam;
    else if (bottom && !top) cy = (r.minY - 0.5f) + 0.5f * diam;
  } else if (!topBot) {                                      // cut off at the left or right: trust the height
    diam = boxH;
    const bool left = r.minX <= 0, right = r.maxX >= IMAGE_WIDTH - 1;
    if (left && !right)      cx = (r.maxX + 0.5f) - 0.5f * diam;
    else if (right && !left) cx = (r.minX - 0.5f) + 0.5f * diam;
  } else {
    diam = boxW > boxH ? boxW : boxH;                        // cut off both ways: best guess only
  }
  const float half = IMAGE_WIDTH / 2.0f;
  dx = (int)lroundf((cx - IMAGE_WIDTH / 2.0f) * 1000.0f / half);
  dy = (int)lroundf((cy - IMAGE_HEIGHT / 2.0f) * 1000.0f / half);
  size = (int)lroundf(1000.0f * diam / IMAGE_WIDTH);
}

// Lined up on the taught cut point, inside the size window, whole fruit in view, for CUT_FRAMES frames in a row
// = send the cut command.
void updateCutState() {
  bool ok = false;
  if (target.found && !fruitBadlyClipped()) {
    int dx, dy, size;
    armNumbers(dx, dy, size);
    ok = size >= cutSizeMin() && size <= cutSizeMax() &&
         abs(dx - aimX) <= CUT_CENTRE_TOL_PERMILLE &&
         abs(dy - aimY) <= CUT_CENTRE_TOL_PERMILLE;
  }
  cutRun = ok ? cutRun + 1 : 0;
  const bool was = cutNow;
  cutNow = cutRun >= CUT_FRAMES;
  if (cutNow && !was) Serial.println("CUT: tomato is close enough and lined up - telling the arm to close the scissors");
  if (!cutNow && was) Serial.println("CUT command stopped (tomato moved, lost, or not close enough any more)");
}

// =====================================================
// DRAWING (into a copy of the frame, in the camera's own byte order)
// =====================================================

static void drawPixel(uint8_t* buf, int x, int y, uint16_t colour) {
  if (x >= 0 && x < IMAGE_WIDTH && y >= 0 && y < IMAGE_HEIGHT) setPixel(buf, y * IMAGE_WIDTH + x, colour);
}

// Cyan cross on the aim point (where the arm steers the tomato to)
void drawAim(uint8_t* buf) {
  const float half = IMAGE_WIDTH / 2.0f;
  const int ax = (int)lroundf(IMAGE_WIDTH / 2.0f + aimX * half / 1000.0f);
  const int ay = (int)lroundf(IMAGE_HEIGHT / 2.0f + aimY * half / 1000.0f);
  for (int i = 2; i <= 4; i++) {                               // a cross with a gap in the middle
    drawPixel(buf, ax + i, ay, 0x07FF);
    drawPixel(buf, ax - i, ay, 0x07FF);
    drawPixel(buf, ax, ay + i, 0x07FF);
    drawPixel(buf, ax, ay - i, 0x07FF);
  }
}

void drawDetection(uint8_t* buf) {
  drawAim(buf);
  if (!(target.found || target.held) || !showValid) return;
  // magenta while sending the cut command, green when found, yellow while only holding the old position
  const uint16_t colour = (target.found && cutNow) ? 0xF81F : (target.found ? 0x07E0 : 0xFFE0);

  const int minX = clampInt((int)lroundf(showMinX), 0, IMAGE_WIDTH - 1);
  const int maxX = clampInt((int)lroundf(showMaxX), 0, IMAGE_WIDTH - 1);
  const int minY = clampInt((int)lroundf(showMinY), 0, IMAGE_HEIGHT - 1);
  const int maxY = clampInt((int)lroundf(showMaxY), 0, IMAGE_HEIGHT - 1);

  for (int t = 0; t < 2; t++) {                                // two pixels thick
    for (int x = minX; x <= maxX; x++) {
      drawPixel(buf, x, minY + t, colour);
      drawPixel(buf, x, maxY - t, colour);
    }
    for (int y = minY; y <= maxY; y++) {
      drawPixel(buf, minX + t, y, colour);
      drawPixel(buf, maxX - t, y, colour);
    }
  }

  if (target.found) {                                          // crosshair on the measured centre
    const int cx = clampInt((int)lroundf(target.region.cx), 0, IMAGE_WIDTH - 1);
    const int cy = clampInt((int)lroundf(target.region.cy), 0, IMAGE_HEIGHT - 1);
    for (int i = -5; i <= 5; i++) {
      drawPixel(buf, cx + i, cy, colour);
      drawPixel(buf, cx, cy + i, colour);
    }
  }
}

// How often the fruit was seen over the last 2 s, and the commonest reason when it wasn't.
void updateStats() {
  statFrames++;
  if (target.found) statFound++;
  else for (int i = 0; i < NUM_WHY; i++) if (!strcmp(largestVerdict, WHY_NAMES[i])) { statWhy[i]++; break; }
  if (millis() - statStartMs < 2000) return;
  seenPercent = statFrames ? statFound * 100 / statFrames : 0;
  int top = -1;
  for (int i = 0; i < NUM_WHY; i++) if (statWhy[i] > 0 && (top < 0 || statWhy[i] > statWhy[top])) top = i;
  mainMissReason = top >= 0 ? WHY_NAMES[top] : "-";
  statFrames = statFound = 0;
  for (int i = 0; i < NUM_WHY; i++) statWhy[i] = 0;
  statStartMs = millis();
}

// Applies a sensitivity level: each step up loosens every red test a little (each step down tightens it).
void applySensitivity() {
  minRedChannel = clampInt(MIN_RED_CHANNEL - 10 * sensitivity, 40, 200);
  redOverGreen  = clampInt(RED_OVER_GREEN_PERCENT - 15 * sensitivity, 110, 300);
  redOverBlue   = clampInt(RED_OVER_BLUE_PERCENT - 10 * sensitivity, 105, 250);
  minRedPixels  = clampInt(MIN_RED_PIXELS - 8 * sensitivity, 10, 200);
  minFill       = constrain(MIN_FILL_RATIO - 0.04f * sensitivity, 0.10f, 0.70f);
}

// =====================================================
// RADIO LINK TO THE MOTION BOARD
// =====================================================

// Broadcast "peer": every listening board gets the packets, so no MAC address has to be typed in anywhere.
// It goes on the station side when that exists (it does in both of our Wi-Fi modes), otherwise on the access point.
void espnowAddPeer() {
  if (!espnowReady) return;
  if (esp_now_is_peer_exist(BROADCAST_MAC)) esp_now_del_peer(BROADCAST_MAC);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST_MAC, 6);
  peer.channel = 0;                                            // 0 = whatever channel the radio is on
  peer.ifidx   = (WiFi.getMode() & WIFI_MODE_STA) ? WIFI_IF_STA : WIFI_IF_AP;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) Serial.println("ESP-NOW: could not add the broadcast peer - the arm will hear nothing");
}

// Must be called after Wi-Fi has been switched on (WiFi.mode).
void espnowStart() {
  if (!ESPNOW_ENABLED || espnowReady) return;
  if (esp_now_init() != ESP_OK) {
    Serial.println("!! ESP-NOW did not start - the arm link will not work");
    return;
  }
  espnowReady = true;
  espnowAddPeer();
  Serial.printf("ESP-NOW started (link id %d). This board's MAC: %s\n", LINK_ID, WiFi.macAddress().c_str());
}

static inline int16_t to16(int v) { return (int16_t)clampInt(v, -32000, 32000); }

void sendToArm() {
  int dx = 0, dy = 0, size = 0;
  const bool held = REPORT_HELD_TO_ARM && target.held && !target.found;
  if (target.found || held) armNumbers(dx, dy, size);

  if (ESPNOW_ENABLED && espnowReady) {
    VisionPacket p = {};
    p.magic   = LINK_MAGIC;
    p.version = LINK_VERSION;
    p.linkId  = LINK_ID;
    p.flags   = (target.found ? PKT_FOUND : 0) | ((target.found && cutNow) ? PKT_CUT : 0) |
                (fruitBadlyClipped() ? PKT_CLIPPED : 0) | (held ? PKT_HELD : 0);
    p.channel = radioChannel;
    p.frame   = frameCounter;
    p.ex      = (target.found || held) ? to16(dx - aimX) : 0;
    p.ey      = (target.found || held) ? to16(dy - aimY) : 0;
    p.size    = to16(size);
    p.red     = target.found ? to16(target.region.meanRed) : 0;
    p.cutSize    = to16(cutSizeMin());
    p.cutSizeMax = to16(cutSizeMax());
    if (esp_now_send(BROADCAST_MAC, (const uint8_t*)&p, sizeof(p)) == ESP_OK) packetsSent++;
    else packetsFailed++;
  }

  if (WIRED_LINK_ENABLED) {               // old line format, for harvester_pick / arm_scan on the wire
    if (target.found) Serial1.printf("V,%lu,1,%d,%d,%d,%d\n", (unsigned long)frameCounter, dx, dy, size, target.region.meanRed);
    else              Serial1.printf("V,%lu,0,0,0,0,0\n", (unsigned long)frameCounter);
  }
}

String linkText() {
  if (!ESPNOW_ENABLED) return "Radio link switched off (ESPNOW_ENABLED = false)";
  if (!espnowReady)    return "Radio link NOT running (ESP-NOW did not start)";
  return "ESP-NOW broadcast, channel " + String(radioChannel) + ", link id " + String(LINK_ID) + ", " +
         String(packetsSent) + " sent, " + String(packetsFailed) + " failed";
}

// =====================================================
// REPORTING
// =====================================================

void countFrame() {
  fpsFrames++;
  const uint32_t now = millis();
  if (now - fpsWindowStart >= 1000) {
    fps = fpsFrames * 1000.0f / (float)(now - fpsWindowStart);
    fpsFrames = 0;
    fpsWindowStart = now;
  }
}

void reportDetection() {
  const unsigned long now = millis();
  if (now - lastSerialReport < 1000) return;
  lastSerialReport = now;

  Serial.printf("Seen in %d%% of frames (missed mostly: %s) | Red pixels: %d | Largest region: %d (%s) | Detected: %s | %.1f frames/s | radio ch %d, %lu sent",
                seenPercent, mainMissReason, redPixelCount, largestRegionPixels, largestVerdict,
                target.found ? "YES" : (target.held ? "holding" : "NO"), fps, radioChannel, (unsigned long)packetsSent);
  if (target.found) {
    int dx, dy, size;
    armNumbers(dx, dy, size);
    Serial.printf(" | dx %d dy %d size %d (cut window %d-%d)%s%s", dx, dy, size, cutSizeMin(), cutSizeMax(),
                  fruitBadlyClipped() ? " | cut off at two edges" : (fruitClipped() ? " | off one edge" : ""),
                  cutNow ? " | CUT" : "");
  }
  Serial.println();
}

// =====================================================
// ONE FRAME: CAPTURE, DETECT, TELL THE ARM, KEEP A PICTURE FOR THE PAGE
// =====================================================

void processNextFrame(bool forceSnapshot) {
  camera_fb_t* fb = esp_camera_fb_get();
  if (fb == nullptr) { delay(5); return; }

  detectTomato(fb);
  measurePicture(fb);
  frameCounter++;
  updateStats();
  updateCutState();
  sendToArm();
  countFrame();

  const bool pageWatching = forceSnapshot || (pageEverAsked && millis() - lastPageRequestMs < PAGE_ACTIVE_MS);
  if (pageWatching && snapshot != nullptr && fb->len >= (size_t)(TOTAL_PIXELS * 2)) {
    memcpy(snapshot, fb->buf, TOTAL_PIXELS * 2);
    drawDetection(snapshot);
    snapshotValid = true;
  }

  reportDetection();
  esp_camera_fb_return(fb);
}

// =====================================================
// WEB PAGE AND DATA
// =====================================================

// The JPEG for the page is built in this buffer (allocated once at start-up). A 160x120 picture is about 5-15 KB.
struct JpegSink { uint8_t* buf; size_t cap; size_t len; bool overflow; };
uint8_t* jpegBuf     = nullptr;
size_t   jpegBufSize = 0;

static size_t jpegCollect(void* arg, size_t index, const void* data, size_t len) {
  JpegSink* sink = (JpegSink*)arg;
  if (sink->len + len > sink->cap) { sink->overflow = true; return 0; }
  memcpy(sink->buf + sink->len, data, len);
  sink->len += len;
  return len;
}

void allocateJpegBuffer() {
  const size_t sizes[3] = {48 * 1024, 24 * 1024, 12 * 1024};
  for (int i = 0; i < 3 && jpegBuf == nullptr; i++) {
    jpegBuf = (uint8_t*)(psramFound() ? ps_malloc(sizes[i]) : malloc(sizes[i]));
    if (jpegBuf != nullptr) jpegBufSize = sizes[i];
  }
  if (jpegBuf == nullptr) Serial.println("WARNING: no memory for the JPEG picture, the page will not show video");
  else Serial.printf("JPEG buffer: %u KB in %s\n", (unsigned)(jpegBufSize / 1024), psramFound() ? "PSRAM" : "internal RAM");
}

void handleCapture() {
  pageEverAsked = true;
  lastPageRequestMs = millis();
  if (!snapshotValid) processNextFrame(true);         // first request: make a picture now
  if (!snapshotValid || snapshot == nullptr) {
    server.send(503, "text/plain", "No camera picture yet");
    return;
  }

  camera_fb_t view = {};
  view.buf = snapshot;
  view.len = TOTAL_PIXELS * 2;
  view.width = IMAGE_WIDTH;
  view.height = IMAGE_HEIGHT;
  view.format = PIXFORMAT_RGB565;

  if (jpegBuf == nullptr) {
    server.send(500, "text/plain", "No memory for the JPEG picture (see the Serial Monitor at start-up)");
    return;
  }

  // Encode into our own buffer, piece by piece. (frame2jpg would ask for a 128 KB block every time, which fails
  // when PSRAM is off or memory is short: "to_jpg: JPG buffer malloc failed".) Too big for the buffer: try lower quality.
  JpegSink sink = { jpegBuf, jpegBufSize, 0, false };
  bool success = frame2jpg_cb(&view, JPEG_QUALITY, jpegCollect, &sink) && !sink.overflow;
  if (!success) {
    sink.len = 0;
    sink.overflow = false;
    success = frame2jpg_cb(&view, 50, jpegCollect, &sink) && !sink.overflow;
  }
  if (!success || sink.len == 0) {
    server.send(500, "text/plain", "JPEG conversion failed");
    return;
  }

  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.setContentLength(sink.len);
  server.send(200, "image/jpeg", "");

  WiFiClient client = server.client();
  const size_t written = client.write(jpegBuf, sink.len);
  if (written != sink.len) {
    Serial.printf("Warning: JPEG write incomplete (%u / %u bytes)\n", (unsigned int)written, (unsigned int)sink.len);
  }
}

void handleData() {
  pageEverAsked = true;
  lastPageRequestMs = millis();

  int dx = 0, dy = 0, size = 0;
  if (target.found) armNumbers(dx, dy, size);
  const Region& r = target.region;

  String json;
  json.reserve(700);
  json = "{";
  json += "\"detected\":";
  json += target.found ? "true" : "false";
  json += ",\"held\":";
  json += target.held ? "true" : "false";
  json += ",\"cut\":";
  json += (target.found && cutNow) ? "true" : "false";
  json += ",\"x\":" + String((int)lroundf(r.cx));
  json += ",\"y\":" + String((int)lroundf(r.cy));
  json += ",\"dx\":" + String(dx);
  json += ",\"dy\":" + String(dy);
  json += ",\"ex\":" + String(target.found ? dx - aimX : 0);
  json += ",\"ey\":" + String(target.found ? dy - aimY : 0);
  json += ",\"size\":" + String(size);
  json += ",\"cutSize\":" + String(cutSizeMin());
  json += ",\"cutSizeMax\":" + String(cutSizeMax());
  json += ",\"aimX\":" + String(aimX);
  json += ",\"aimY\":" + String(aimY);
  json += ",\"clipped\":";
  json += fruitBadlyClipped() ? "true" : "false";
  json += ",\"pixels\":" + String(r.count);
  json += ",\"redPixels\":" + String(redPixelCount);
  json += ",\"largestRegion\":" + String(largestRegionPixels);
  json += ",\"fillRatio\":" + String(largestRegionFill, 2);
  json += ",\"verdict\":\"" + String(largestVerdict) + "\"";
  json += ",\"fps\":" + String(fps, 1);
  json += ",\"frame\":" + String((unsigned long)frameCounter);
  json += ",\"order\":\"" + String(orderNote) + "\"";
  json += ",\"bright\":" + String(pictureBrightness);
  json += ",\"washed\":" + String(washedOutPercent);
  json += ",\"ae\":" + String(aeSupported ? aeLevel : 99);       // 99 = this camera has no exposure-level control
  json += ",\"net\":\"" + netNote + "\"";
  json += ",\"link\":\"" + linkText() + "\"";
  json += ",\"seen\":" + String(seenPercent);
  json += ",\"why\":\"" + String(mainMissReason) + "\"";
  json += ",\"sens\":" + String(sensitivity);
  json += "}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

// "Set cut point here": the arm has been jogged so the open blades are round the stem. Remember how the fruit looks
// from here. Works at once; prints lines to paste into the settings so it survives a restart.
void handleSetCut() {
  String msg;
  if (!target.found) {
    msg = "No tomato in view - nothing set.";
  } else if (fruitBadlyClipped()) {
    msg = "The tomato is cut off by two edges of the picture - nothing set. Move it more into view.";
  } else {
    int dx, dy, size;
    armNumbers(dx, dy, size);
    aimX = dx;
    aimY = dy;
    cutSize = size;
    cutRun = 0;
    msg = "Cut point set: aim " + String(aimX) + ", " + String(aimY) + ", size " + String(cutSize) + " (cuts between " +
          String(cutSizeMin()) + " and " + String(cutSizeMax()) + "). Paste the lines from the Serial Monitor into the sketch to keep it.";
    Serial.println("CUT POINT SET - paste these over the matching lines in the settings to keep it after a restart:");
    Serial.printf("const int AIM_X_PERMILLE          = %d;\n", aimX);
    Serial.printf("const int AIM_Y_PERMILLE          = %d;\n", aimY);
    Serial.printf("const int CUT_SIZE_PERMILLE       = %d;\n", cutSize);
  }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", msg);
}

// "Cut closer" (/cutsize?step=1) / "Cut further" (/cutsize?step=-1): the size the fruit must reach before the cut.
void handleCutSize() {
  const int step = server.hasArg("step") ? clampInt(server.arg("step").toInt(), -1, 1) : 0;
  if (step != 0) {
    cutSize = clampInt(cutSize * (100 + step * CLOSER_STEP_PERCENT) / 100, 50, 900);
    cutRun = 0;
    Serial.printf("Cut size now %d (cuts between %d and %d). To keep it, paste:\nconst int CUT_SIZE_PERMILLE       = %d;\n",
                  cutSize, cutSizeMin(), cutSizeMax(), cutSize);
  }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", "Cut size " + String(cutSize) + " (cuts between " + String(cutSizeMin()) + " and " +
                                 String(cutSizeMax()) + "). Paste CUT_SIZE_PERMILLE = " + String(cutSize) + " into the sketch to keep it.");
}

// /sens?step=1 = more sensitive, /sens?step=-1 = less. Works at once; prints the line to paste in to keep it.
void handleSens() {
  const int step = server.hasArg("step") ? clampInt(server.arg("step").toInt(), -1, 1) : 0;
  sensitivity = clampInt(sensitivity + step, -4, 6);
  applySensitivity();
  Serial.printf("Sensitivity %d: red >= %d, red/green >= %d%%, red/blue >= %d%%, region >= %d pixels, fill >= %.2f. "
                "To keep it, paste:  const int       SENSITIVITY     = %d;\n",
                sensitivity, minRedChannel, redOverGreen, redOverBlue, minRedPixels, minFill, sensitivity);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", "Sensitivity " + String(sensitivity) + " (red/green at least " + String(redOverGreen) +
                                 "%, region at least " + String(minRedPixels) + " pixels). Paste SENSITIVITY = " +
                                 String(sensitivity) + " into the sketch to keep it.");
}

// Applies aeLevel to the camera. Returns false if the camera driver has no exposure-level control.
bool applyExposure() {
  sensor_t* sensor = esp_camera_sensor_get();
  if (sensor == nullptr || sensor->set_ae_level == nullptr) return false;
  return sensor->set_ae_level(sensor, aeLevel) == 0;
}

// /cam?ae=-1 makes the picture a step darker, /cam?ae=1 a step brighter.
void handleCam() {
  if (server.hasArg("ae")) {
    const int step = clampInt(server.arg("ae").toInt(), -1, 1);
    const int previous = aeLevel;
    aeLevel = clampInt(aeLevel + step, -2, 2);
    aeSupported = applyExposure();
    if (!aeSupported) aeLevel = previous;
    Serial.printf("Exposure level now %d%s\n", aeLevel, aeSupported ? "" : " (camera driver has no exposure-level control)");
  }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", String(aeSupported ? aeLevel : 99));
}

const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <title>Tomato Vision System</title>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    body {
      background: #202124;
      color: white;
      font-family: Arial, sans-serif;
      text-align: center;
      margin: 20px;
    }
    h1 { color: #00ff88; }
    img {
      width: 100%;
      max-width: 640px;
      border: 2px solid #00ff88;
      border-radius: 8px;
      image-rendering: pixelated;
    }
    .panel {
      background: #303134;
      padding: 15px;
      margin: 15px auto;
      max-width: 600px;
      border-radius: 8px;
    }
    button { font-size: 18px; padding: 8px 18px; margin: 0 8px; border-radius: 6px; border: 0; background: #00ff88; color: #202124; }
    .data { font-size: 18px; margin: 9px; }
    .small { color: #bbbbbb; font-size: 14px; margin-top: 6px; }
  </style>
</head>
<body>
  <h1>Tomato Vision System</h1>

  <div class="panel">
    <h2>Live Camera Feed</h2>
    <img id="camera" alt="Camera feed">
    <div class="small">Green box = the tomato being reported to the arm, crosshair = its centre. Yellow box = lost a moment ago.</div>
    <div class="small">Cyan cross = aim point. The box turns magenta while the cut command is being sent.</div>
  </div>

  <div class="panel">
    <h2>Arm Link</h2>
    <div class="data" id="cutStatus">-</div>
    <div class="data">From the aim point: ex <span id="ex">0</span> | ey <span id="ey">0</span></div>
    <div class="data">Size <span id="size2">0</span> (cuts between <span id="cutSize">0</span> and <span id="cutSizeMax">0</span>)</div>
    <div class="data">Aim point: <span id="aim">-</span></div>
    <div class="data"><button onclick="setCut()">Set cut point here</button></div>
    <div class="data"><button onclick="cutSize(-1)">Cut further</button><button onclick="cutSize(1)">Cut closer</button></div>
    <div class="small" id="setCutMsg"></div>
    <div class="small"><span id="link">-</span></div>
    <h2>Detection reliability</h2>
    <div class="data">Tomato seen in <span id="seen">0</span>% of frames (last 2 s)</div>
    <div class="data">When missed, mostly: <span id="why">-</span></div>
    <div class="small" id="whyHint"></div>
    <div class="data"><button onclick="sens(-1)">Less sensitive</button><span id="sensLevel">0</span><button onclick="sens(1)">More sensitive</button></div>
    <div class="small">With the tomato where the arm stops to look, aim for 80% or more. Raise the sensitivity a step at a time; if red things that are NOT tomatoes start being detected, go back one step.</div>
    <div class="small">To teach the cut point: jog the arm until the open scissors are round the stem just above the fruit, type <b>back 25</b> in the arm's Serial Monitor, then press the button.</div>
  </div>

  <div class="panel">
    <h2>Picture Brightness</h2>
    <div class="data">Brightness <span id="bright">0</span> / 255 | washed-out pixels <span id="washed">0</span>%</div>
    <div class="data">
      <button onclick="exposure(-1)">Darker</button>
      <span id="ae">-</span>
      <button onclick="exposure(1)">Brighter</button>
    </div>
    <div class="small" id="brightHint"></div>
    <div class="small">Rule of thumb: brightness roughly 70 to 160 and washed-out pixels under about 5%. Exposure level runs from -2 (darkest) to 2. Once it looks right, put that level in AE_LEVEL in the sketch.</div>
  </div>

  <div class="panel">
    <h2>Detection Diagnostics</h2>
    <div class="data" id="status">Waiting for camera...</div>
    <div class="data">Centre (pixels): <span id="x">0</span>, <span id="y">0</span></div>
    <div class="data">From the picture centre: dx <span id="dx">0</span> | dy <span id="dy">0</span> | size <span id="size">0</span></div>
    <div class="data">Total red pixels: <span id="redPixels">0</span></div>
    <div class="data">Largest red region: <span id="largestRegion">0</span> (<span id="verdict">-</span>)</div>
    <div class="data">Region fill ratio: <span id="fillRatio">0</span></div>
    <div class="data">Fruit pixels: <span id="pixels">0</span></div>
    <div class="data">Frames/s: <span id="fps">0</span> | frame <span id="frame">0</span></div>
    <div class="small">Colour order: <span id="order">-</span></div>
    <div class="small"><span id="net">-</span></div>
    <div class="small">dx / dy: +right / +down, 1000 = half the picture width. size: 1000 = fruit as wide as the picture.</div>
    <div class="small">With a plain wall, total red pixels should be close to the largest region. A much bigger total points at a wrong colour order.</div>
  </div>

  <script>
    const camera = document.getElementById("camera");
    let previousURL = null;

    function set(id, value) { document.getElementById(id).textContent = value; }

    async function sens(step) {
      try {
        const r = await fetch("/sens?step=" + step, { cache: "no-store" });
        set("setCutMsg", await r.text());
      }
      catch (error) { set("setCutMsg", "Could not reach the camera board"); }
    }

    const WHY_HINTS = {
      "no red at all": "Nothing passes the colour test: picture too bright (washed out) or too dark? Check Picture Brightness, then try More sensitive.",
      "too few red pixels": "Only a small patch passes the colour test: tomato far away, or its colour is borderline. Try More sensitive.",
      "box too small": "The tomato looks very small: it is far away. Move the sweep closer to the plants.",
      "covers too much of the picture": "Something red fills most of the picture (too close, or a red background).",
      "too sparse (fill ratio)": "The red patch is broken up (shine on the fruit, or leaves in front). Try More sensitive.",
      "wrong shape (too long and thin)": "The red patch is long and thin: part of the fruit hidden, or it is not a tomato.",
      "-": ""
    };

    async function setCut() {
      try {
        const r = await fetch("/setcut", { cache: "no-store" });
        set("setCutMsg", await r.text());
      }
      catch (error) { set("setCutMsg", "Could not reach the camera board"); }
    }

    async function cutSize(step) {
      try {
        const r = await fetch("/cutsize?step=" + step, { cache: "no-store" });
        set("setCutMsg", await r.text());
      }
      catch (error) { set("setCutMsg", "Could not reach the camera board"); }
    }

    async function exposure(step) {
      try { await fetch("/cam?ae=" + step, { cache: "no-store" }); }
      catch (error) { console.log(error); }
    }

    async function updateFrame() {
      try {
        const imageResponse = await fetch("/capture", { cache: "no-store" });
        if (!imageResponse.ok) throw new Error("Camera capture failed");

        const imageBlob = await imageResponse.blob();
        const newURL = URL.createObjectURL(imageBlob);
        camera.src = newURL;

        if (previousURL !== null) URL.revokeObjectURL(previousURL);
        previousURL = newURL;

        // Fetch data after the image so the values match the picture just shown.
        const dataResponse = await fetch("/data", { cache: "no-store" });
        if (!dataResponse.ok) throw new Error("Detection data request failed");
        const data = await dataResponse.json();

        const status = document.getElementById("status");
        if (data.detected) { status.textContent = "RED OBJECT DETECTED"; status.style.color = "#00ff88"; }
        else if (data.held) { status.textContent = "HOLDING LAST POSITION"; status.style.color = "#ffd34d"; }
        else { status.textContent = "NO QUALIFYING RED OBJECT"; status.style.color = "#ff7777"; }

        const cut = document.getElementById("cutStatus");
        if (data.cut) { cut.textContent = "CUT - close the scissors"; cut.style.color = "#ff66ff"; }
        else if (data.detected && data.clipped) { cut.textContent = "Tomato cut off by two edges of the picture - no cut"; cut.style.color = "#ffd34d"; }
        else if (data.detected && data.size > data.cutSizeMax) { cut.textContent = "Too close - no cut"; cut.style.color = "#ffd34d"; }
        else if (data.detected) { cut.textContent = "Tomato found - scissors open, tracking"; cut.style.color = "#00ff88"; }
        else { cut.textContent = "No tomato"; cut.style.color = "#bbbbbb"; }

        set("x", data.x); set("y", data.y);
        set("dx", data.dx); set("dy", data.dy); set("size", data.size);
        set("ex", data.ex); set("ey", data.ey); set("size2", data.size); set("cutSize", data.cutSize);
        set("cutSizeMax", data.cutSizeMax); set("aim", data.aimX + ", " + data.aimY);
        set("link", data.link);
        set("seen", data.seen); set("why", data.why); set("sensLevel", " sensitivity " + data.sens + " ");
        set("whyHint", WHY_HINTS[data.why] || "");
        set("redPixels", data.redPixels);
        set("largestRegion", data.largestRegion);
        set("verdict", data.verdict);
        set("fillRatio", data.fillRatio);
        set("pixels", data.pixels);
        set("fps", data.fps); set("frame", data.frame);
        set("order", data.order);
        set("net", data.net);

        set("bright", data.bright);
        set("washed", data.washed);
        set("ae", data.ae === 99 ? "exposure level: not available" : "exposure level " + data.ae);
        let hint = "Brightness looks fine.";
        if (data.washed > 10 || data.bright > 170) hint = "Too bright: press Darker.";
        else if (data.bright < 60) hint = "Too dark: press Brighter.";
        set("brightHint", hint);
      }
      catch (error) {
        console.log(error);
        const status = document.getElementById("status");
        status.textContent = "Camera/webserver error";
        status.style.color = "#ff7777";
      }

      // Wait for the current frame and data request to finish before asking again.
      setTimeout(updateFrame, 100);
    }

    updateFrame();
  </script>
</body>
</html>
)rawliteral";

// =====================================================
// CAMERA INITIALISATION
// =====================================================

void initialiseCamera() {
  camera_config_t config = {};

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;

  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;

  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;

  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size = FRAMESIZE_QQVGA;
  config.jpeg_quality = 12;                  // not used for RGB565 capture, retained as driver config
  config.fb_count = 2;
  config.grab_mode = CAMERA_GRAB_LATEST;

  if (psramFound()) {
    config.fb_location = CAMERA_FB_IN_PSRAM;
    Serial.println("PSRAM detected");
  } else {
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    Serial.println("WARNING: PSRAM not detected (set Tools > PSRAM to 'OPI PSRAM')");
  }

  const esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    fatal("camera init failed - check the camera ribbon is clipped in");
  }
  Serial.println("Camera initialised");

  sensor_t* sensor = esp_camera_sensor_get();
  if (sensor != nullptr) {
    if (sensor->set_vflip) sensor->set_vflip(sensor, CAM_VFLIP ? 1 : 0);
    if (sensor->set_hmirror) sensor->set_hmirror(sensor, CAM_HMIRROR ? 1 : 0);
    if (sensor->set_brightness) sensor->set_brightness(sensor, BRIGHTNESS);
    aeSupported = applyExposure();           // sets the exposure level (aeLevel starts as AE_LEVEL)
    if (sensor->set_contrast) sensor->set_contrast(sensor, CONTRAST);
    if (sensor->set_saturation) sensor->set_saturation(sensor, SATURATION);
    if (sensor->set_exposure_ctrl) sensor->set_exposure_ctrl(sensor, AUTO_EXPOSURE ? 1 : 0);
    if (sensor->set_gain_ctrl) sensor->set_gain_ctrl(sensor, 1);
    if (sensor->set_whitebal) sensor->set_whitebal(sensor, AUTO_WHITE_BALANCE ? 1 : 0);
    if (sensor->set_awb_gain) sensor->set_awb_gain(sensor, 1);
    if (sensor->set_wb_mode) sensor->set_wb_mode(sensor, WB_MODE);
  }
}

// =====================================================
// WI-FI (never blocks the detection)
// =====================================================

void startServerOnce() {
  if (serverStarted) return;
  server.begin();
  serverStarted = true;
  Serial.println("Webserver started");
}

// Our own network on a fixed channel. The station side stays switched on (unconnected) so the radio link keeps
// the same interface in every mode.
void startOwnNetwork() {
  WiFi.setAutoReconnect(false);
  if (WiFi.getMode() & WIFI_MODE_STA) WiFi.disconnect();
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  WiFi.softAP(OWN_NETWORK_NAME, OWN_NETWORK_PASSWORD, OWN_NETWORK_CHANNEL);
  espnowStart();                         // does nothing if it is already running
  espnowAddPeer();
  netState = NET_OWN;
  const String ip = WiFi.softAPIP().toString();
  netNote = "Own network: join " + String(OWN_NETWORK_NAME) + " (channel " + String(OWN_NETWORK_CHANNEL) +
            "), page at http://" + ip + "/";
  Serial.printf("Made network '%s' (password %s, channel %d). Open http://%s/\n",
                OWN_NETWORK_NAME, OWN_NETWORK_PASSWORD, OWN_NETWORK_CHANNEL, ip.c_str());
  startServerOnce();
}

void startNetwork() {
  WiFi.persistent(false);                // don't wear the flash saving Wi-Fi settings
  if (!USE_HOTSPOT) { startOwnNetwork(); return; }
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  espnowStart();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  netState = NET_TRYING;
  netStartMs = millis();
  netNote = "Wi-Fi: joining " + String(WIFI_SSID) + " ...";
  Serial.printf("Joining Wi-Fi '%s' in the background ...\n", WIFI_SSID);
}

// Called from loop(): keeps the channel number up to date, notices when the hotspot was joined, or gives up and makes
// a network of its own.
void serviceNetwork() {
  if (millis() - lastChannelCheckMs >= 500) {
    lastChannelCheckMs = millis();
    uint8_t ch = 0;
    wifi_second_chan_t second;
    if (esp_wifi_get_channel(&ch, &second) == ESP_OK && ch != radioChannel) {
      radioChannel = ch;
      if (espnowReady) Serial.printf("Radio link now on channel %d (the motion board follows by itself)\n", ch);
    }
  }

  if (netState != NET_TRYING) return;

  if (WiFi.status() == WL_CONNECTED) {
    netState = NET_STATION;
    const String ip = WiFi.localIP().toString();
    netNote = "Wi-Fi: joined " + String(WIFI_SSID) + ", page at http://" + ip + "/";
    Serial.printf("WiFi connected. Open http://%s/\n", ip.c_str());
    startServerOnce();
    return;
  }

  if (millis() - netStartMs > WIFI_CONNECT_TIMEOUT_MS) {
    if (FALLBACK_TO_OWN_NETWORK) {
      Serial.printf("Could not join '%s'.\n", WIFI_SSID);
      startOwnNetwork();
    } else {
      netState = NET_NONE;
      netNote = "No Wi-Fi (could not join the hotspot)";
      Serial.println("Could not join the Wi-Fi. Detection and the arm link keep running without the page.");
    }
  }
}

// =====================================================
// SETUP AND LOOP
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("Starting Tomato Vision System (wireless arm link)");

  if (WIRED_LINK_ENABLED) Serial1.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);

  initialiseCamera();

  snapshot = (uint8_t*)(psramFound() ? ps_malloc(TOTAL_PIXELS * 2) : malloc(TOTAL_PIXELS * 2));
  if (snapshot == nullptr) Serial.println("WARNING: no memory for the page picture, the page will not show video");
  allocateJpegBuffer();

  applySensitivity();
  chooseByteOrder();

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", webpage);
  });
  server.on("/capture", HTTP_GET, handleCapture);
  server.on("/data", HTTP_GET, handleData);
  server.on("/cam", HTTP_GET, handleCam);
  server.on("/setcut", HTTP_GET, handleSetCut);
  server.on("/cutsize", HTTP_GET, handleCutSize);
  server.on("/sens", HTTP_GET, handleSens);

  startNetwork();                        // does not wait: the frame loop below starts straight away
  fpsWindowStart = millis();
}

void loop() {
  serviceNetwork();
  if (serverStarted) server.handleClient();
  processNextFrame(false);
}