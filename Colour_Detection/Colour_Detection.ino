/*
  Vertical-farm harvester - TOMATO VISION with live web view
  Seeed XIAO ESP32S3 Sense (OV2640), mounted on the end effector.

  This is your red-detection sketch, kept (same web page, same box and crosshair, same diagnostics) and improved.
  It now also feeds the arm, so it can replace harvester_vision.ino.

  WHAT IS DIFFERENT
    1. Detection runs on every camera frame in loop(). Before, it only ran when a browser asked for a picture, so the
       arm would have received nothing with no page open. The page just shows the latest result.
    2. One line per frame goes to the ESP32 WROOM, in the same format the motion sketch (harvester_pick) reads:
           V,<frame>,<found>,<dx>,<dy>,<size>,<red>\n
       dx / dy = fruit centre from the image centre, +right / +down, 1000 = half the image width.
       size = fruit width as a fraction of image width (1000 = fills it): the "how close" signal for one camera.
       Wiring: XIAO D1 (GPIO2) -> WROOM GPIO16 (RX2), and GND to GND.
    3. Wi-Fi no longer blocks start-up. If the hotspot cannot be joined within 12 s it makes a network of its own
       (see OWN_NETWORK_NAME) so the page still works. The detection and the arm link run the whole time either way.
    4. RGB565 byte order is checked at start-up (see RGB565_ORDER_MODE). The old code read the buffer as a plain
       uint16_t, which only decodes correctly if the camera delivers the low byte first. If it does not, red is
       misread as orange-ish and the background fills with false red pixels. The box is drawn in the same order.
    5. Red test: green is now compared at 200 % (was 150 %, which accepts hues up to about 40 degrees, i.e. orange,
       despite the comment). The gap test was dropped: it only ever decided for red values 100-102.
    6. Region rules: pixels up to 2 px apart join into one fruit (a glint, wire or leaf edge no longer splits it),
       a region must be reasonably round (MIN_FILL_RATIO 0.35, was 0.18, plus MAX_ASPECT), and a red patch covering
       most of the picture is ignored (red wall, something right in front of the lens).
    7. The arm gets the raw measurement of the current frame. The smoothed box is for drawing only, so the arm is
       not working with a 1-2 frame lag. A position held for a moment after losing the fruit is drawn in yellow and
       is never reported to the arm as found.
    8. The page also shows why the largest red region was accepted or rejected, the frame rate, the colour order and
       the network, which makes tuning from real readings much quicker.

  BOARD SETTINGS (Tools menu)
    Board: "XIAO_ESP32S3"    PSRAM: "OPI PSRAM"    USB CDC On Boot: "Enabled"

  USING IT
    Enter your hotspot name and password below (an iPhone hotspot needs "Maximise Compatibility" switched on, because
    the ESP32 only uses 2.4 GHz). Open the Serial Monitor (115200): it prints the address of the page.
    Boot it with the camera looking at an ordinary, not-red scene so the colour order check has something to judge.
    If the page is unreachable, join the TomatoVision network and open http://192.168.4.1/
*/

#include <Arduino.h>
#include "esp_camera.h"
#include "img_converters.h"          // frame2jpg (some board package versions do not pull this in on their own)
#include <WiFi.h>
#include <WebServer.h>
#include <stdlib.h>
#include <math.h>

// =====================================================
// SETTINGS
// =====================================================

// ---- Wi-Fi (only for looking at the picture and tuning; the arm link does not need it) ----
const char*    WIFI_SSID     = "iPhone";
const char*    WIFI_PASSWORD = "12345678";
const uint32_t WIFI_CONNECT_TIMEOUT_MS = 12000;
const bool     FALLBACK_TO_OWN_NETWORK = true;           // if the hotspot cannot be joined, make a network of our own
const char*    OWN_NETWORK_NAME     = "TomatoVision";
const char*    OWN_NETWORK_PASSWORD = "tomato123";         // at least 8 characters

// ---- Link to the motion board (same line format as harvester_vision.ino) ----
const bool    LINK_ENABLED = true;
const uint8_t PIN_LINK_RX  = 1;      // D0 / GPIO1 (unused, no wire needed)
const uint8_t PIN_LINK_TX  = 2;      // D1 / GPIO2 -> WROOM GPIO16
const long    LINK_BAUD    = 115200;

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
constexpr int   HOLD_FRAMES     = 2;               // frames the old box is still drawn (yellow) after the fruit is lost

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
  if (r < MIN_RED_CHANNEL) return 0;
  if (r * 100 < g * RED_OVER_GREEN_PERCENT) return 0;
  if (r * 100 < b * RED_OVER_BLUE_PERCENT) return 0;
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
  if (count < MIN_RED_PIXELS) return "too few red pixels";
  if (boxW < MIN_BOX_WIDTH || boxH < MIN_BOX_HEIGHT) return "box too small";
  if (count > MAX_FRAME_FRACTION * TOTAL_PIXELS) return "covers too much of the picture";
  if (fill < MIN_FILL_RATIO) return "too sparse (fill ratio)";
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
  } else {
    missedFrames++;
    if (tracking && missedFrames <= HOLD_FRAMES && showValid) {
      target.held = true;               // still drawn, but never reported as found
    } else {
      tracking = false;
      showValid = false;
      trackPixels = 0;
    }
  }
}

// =====================================================
// DRAWING (into a copy of the frame, in the camera's own byte order)
// =====================================================

static void drawPixel(uint8_t* buf, int x, int y, uint16_t colour) {
  if (x >= 0 && x < IMAGE_WIDTH && y >= 0 && y < IMAGE_HEIGHT) setPixel(buf, y * IMAGE_WIDTH + x, colour);
}

void drawDetection(uint8_t* buf) {
  if (!(target.found || target.held) || !showValid) return;
  const uint16_t colour = target.found ? 0x07E0 : 0xFFE0;      // green, or yellow while only holding the old position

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

  if (target.found) {                                          // crosshair on the centre that is sent to the arm
    const int cx = clampInt((int)lroundf(target.region.cx), 0, IMAGE_WIDTH - 1);
    const int cy = clampInt((int)lroundf(target.region.cy), 0, IMAGE_HEIGHT - 1);
    for (int i = -5; i <= 5; i++) {
      drawPixel(buf, cx + i, cy, colour);
      drawPixel(buf, cx, cy + i, colour);
    }
  }
}

// =====================================================
// LINK TO THE MOTION BOARD, REPORTING
// =====================================================

// What the arm is told, from the raw measurement of this frame.
static void armNumbers(int& dx, int& dy, int& size) {
  const Region& r = target.region;
  const float half = IMAGE_WIDTH / 2.0f;
  dx = (int)lroundf((r.cx - IMAGE_WIDTH / 2.0f) * 1000.0f / half);
  dy = (int)lroundf((r.cy - IMAGE_HEIGHT / 2.0f) * 1000.0f / half);
  const float boxW = (float)(r.maxX - r.minX + 1), boxH = (float)(r.maxY - r.minY + 1);
  size = (int)lroundf(1000.0f * (boxW + boxH) * 0.5f / IMAGE_WIDTH);
}

void sendToArm() {
  if (!LINK_ENABLED) return;
  if (target.found) {
    int dx, dy, size;
    armNumbers(dx, dy, size);
    Serial1.printf("V,%lu,1,%d,%d,%d,%d\n", (unsigned long)frameCounter, dx, dy, size, target.region.meanRed);
  } else {
    Serial1.printf("V,%lu,0,0,0,0,0\n", (unsigned long)frameCounter);   // still sent, so the motion board knows we are alive
  }
}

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

  Serial.printf("Red pixels: %d | Largest region: %d (%s) | Detected: %s | %.1f frames/s",
                redPixelCount, largestRegionPixels, largestVerdict,
                target.found ? "YES" : (target.held ? "holding" : "NO"), fps);
  if (target.found) {
    int dx, dy, size;
    armNumbers(dx, dy, size);
    Serial.printf(" | Centre: (%d, %d) | to arm: dx %d dy %d size %d",
                  (int)lroundf(target.region.cx), (int)lroundf(target.region.cy), dx, dy, size);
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

  uint8_t* jpegBuffer = nullptr;
  size_t jpegLength = 0;
  const bool success = frame2jpg(&view, JPEG_QUALITY, &jpegBuffer, &jpegLength);

  if (!success || jpegBuffer == nullptr || jpegLength == 0) {
    if (jpegBuffer != nullptr) free(jpegBuffer);
    server.send(500, "text/plain", "JPEG conversion failed");
    return;
  }

  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.setContentLength(jpegLength);
  server.send(200, "image/jpeg", "");

  WiFiClient client = server.client();
  const size_t written = client.write(jpegBuffer, jpegLength);
  free(jpegBuffer);

  if (written != jpegLength) {
    Serial.printf("Warning: JPEG write incomplete (%u / %u bytes)\n", (unsigned int)written, (unsigned int)jpegLength);
  }
}

void handleData() {
  pageEverAsked = true;
  lastPageRequestMs = millis();

  int dx = 0, dy = 0, size = 0;
  if (target.found) armNumbers(dx, dy, size);
  const Region& r = target.region;

  String json;
  json.reserve(460);
  json = "{";
  json += "\"detected\":";
  json += target.found ? "true" : "false";
  json += ",\"held\":";
  json += target.held ? "true" : "false";
  json += ",\"x\":" + String((int)lroundf(r.cx));
  json += ",\"y\":" + String((int)lroundf(r.cy));
  json += ",\"dx\":" + String(dx);
  json += ",\"dy\":" + String(dy);
  json += ",\"size\":" + String(size);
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
  json += "}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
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
    <div class="small">Green box = the fruit being reported to the arm, crosshair = its centre. Yellow box = fruit lost a moment ago.</div>
    <div class="small">Use even lighting and a non-red background.</div>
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
    <div class="data">Sent to arm: dx <span id="dx">0</span> | dy <span id="dy">0</span> | size <span id="size">0</span></div>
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

        set("x", data.x); set("y", data.y);
        set("dx", data.dx); set("dy", data.dy); set("size", data.size);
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

void startNetwork() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  netState = NET_TRYING;
  netStartMs = millis();
  netNote = "Wi-Fi: joining " + String(WIFI_SSID) + " ...";
  Serial.printf("Joining Wi-Fi '%s' in the background ...\n", WIFI_SSID);
}

// Called from loop(): notices when the hotspot was joined, or gives up and makes a network of its own.
void serviceNetwork() {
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
      WiFi.disconnect();
      WiFi.mode(WIFI_AP);
      WiFi.softAP(OWN_NETWORK_NAME, OWN_NETWORK_PASSWORD);
      netState = NET_OWN;
      const String ip = WiFi.softAPIP().toString();
      netNote = "Own network: join " + String(OWN_NETWORK_NAME) + ", page at http://" + ip + "/";
      Serial.printf("Could not join '%s'. Made network '%s' (password %s). Open http://%s/\n",
                    WIFI_SSID, OWN_NETWORK_NAME, OWN_NETWORK_PASSWORD, ip.c_str());
      startServerOnce();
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
  Serial.println("Starting Tomato Vision System");

  if (LINK_ENABLED) Serial1.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);

  initialiseCamera();

  snapshot = (uint8_t*)(psramFound() ? ps_malloc(TOTAL_PIXELS * 2) : malloc(TOTAL_PIXELS * 2));
  if (snapshot == nullptr) Serial.println("WARNING: no memory for the page picture, the page will not show video");

  chooseByteOrder();

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", webpage);
  });
  server.on("/capture", HTTP_GET, handleCapture);
  server.on("/data", HTTP_GET, handleData);
  server.on("/cam", HTTP_GET, handleCam);

  startNetwork();                        // does not wait: the frame loop below starts straight away
  fpsWindowStart = millis();
}

void loop() {
  serviceNetwork();
  if (serverStarted) server.handleClient();
  processNextFrame(false);
}