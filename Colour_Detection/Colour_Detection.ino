//Jacob Holwill 10859926
//this file runs the tomato vision camera on the end effector: it finds the red tomato, sends it to the arm over the radio and shows a live web page

#include <Arduino.h>
#include "esp_camera.h"
#include "img_converters.h"          // frame2jpg_cb (some board package versions do not pull this in on their own)
#include <WiFi.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <stdlib.h>
#include <math.h>

// settings

// Wi-Fi (for the page; see the notes at the top)
const bool     Use_Hotspot   = true;                     // false = make our own network straight away (steadiest link)
const char*    WIFI_SSID     = "iPhone";
const char*    WIFI_Password = "12345678";
const uint32_t WIFI_Connect_Timeout_ms = 12000;
const bool     Fallback_To_Own_Network = true;           // if the hotspot cannot be joined, make a network of our own
const char*    Own_Network_Name     = "TomatoVision";
const char*    Own_Network_Password = "tomato123";         // at least 8 characters
const uint8_t  Own_Network_Channel  = 1;                   // 1-13. the motion board finds it by itself

// radio link to the motion board (ESP-NOW)
const bool    ESPNOW_Enabled = true;
const uint8_t Link_ID        = 7;      // any number 0-255, must match Link_ID in arm_track_cut

// the old wire to the motion board (optional, off: the radio link replaces it)
const bool    Wired_Link_Enabled = false;
const uint8_t Link_RX_Pin  = 1;      // D0 / GPIO1 (unused, no wire needed)
const uint8_t Link_TX_Pin  = 2;      // D1 / GPIO2 -> WROOM GPIO16
const long    Link_Baud    = 115200;

// when to tell the arm to cut. teach the first three with the "Set cut point here" button (see the top)
const int Aim_X_Permille          = 0;     // where the fruit sits in the picture when the blades are on its stem, +right
const int Aim_Y_Permille          = 0;     // +down. same scale as dx / dy on the page
const int Cut_Size_Permille       = 480;   // "size" of the fruit when the blades are on its stem (bigger = cuts closer)
const int Cut_Below_Percent       = 3;     // cut window: from this % smaller than Cut_Size_Permille (a touch further away) ...
const int Cut_Above_Percent       = 10;    // ... to this % bigger (closer). any bigger = too close, blades past the stem
const int Closer_Step_Percent     = 5;     // what one press of "Cut closer" / "Cut further" on the page changes
const int Cut_Centre_Tol_Permille = 120;   // ... and within this of the aim point, left/right and up/down
const int Cut_Frames              = 3;     // ... in this many frames in a row

// camera
constexpr int Image_Width  = 160;                  // QQVGA, must match FRAMESIZE_QQVGA below
constexpr int Image_Height = 120;
constexpr int Total_Pixels = Image_Width * Image_Height;
// a camera mounted upside down needs both set (turning a picture round by 180 degrees = flip + mirror). setting only
// Cam_VFlip would give a right-way-up picture that is mirrored left to right, and dx would then steer the wrong way
const bool Cam_VFlip   = true;
const bool Cam_HMirror = true;

// RGB565 byte order: 0 = decide at start-up, 1 = high byte first (what the camera driver normally delivers),
// 2 = low byte first (what you get by reading the buffer as a plain uint16_t). set 1 or 2 by hand if the automatic
// choice ever picks wrongly; the Serial Monitor and the page say what was chosen
const int RGB565_Order_Mode = 0;

// auto white balance and exposure follow the scene, so reds drift as the arm moves. if detection flickers, try
// Auto_White_Balance = false and pick a WB_Mode (1 sunny, 2 cloudy, 3 office, 4 home) that suits your lighting
const bool Auto_White_Balance = true;
const int  WB_Mode            = 0;
const bool Auto_Exposure      = true;
const int  Contrast = 1, Saturation = 1;                   // -2 to 2. Saturation +2 can wash colours out

// picture too bright? a bright picture washes the red out towards white and the fruit stops passing the colour test
// the page has Darker / Brighter buttons that change AE_Level while it runs and show how bright the picture is. put the
// level that looks right here. Brightness is a second, weaker control: use it only if AE_Level -2 is still too bright
const int  AE_Level   = -1;       // -2 (darkest) to 2. where auto exposure aims
const int  Brightness = 0;        // -2 to 2. added after exposure

// JPEG quality of the picture on the page, 1-100: larger = better picture (and a bigger file). only affects what you
// see on the page; the detection works on the raw picture and is unaffected
constexpr int JPEG_Quality = 90;

// which pixels count as red (0-255 scale)
constexpr int Min_Red_Channel            = 100;    // red must be at least this bright. lower it if the fruit is dark
constexpr int Red_Over_Green_Percent     = 200;    // red must be >= 2.0 x green: rejects orange and yellow-ish
constexpr int Red_Over_Blue_Percent      = 150;    // red must be >= 1.5 x blue: rejects pink and magenta

// which red regions count as a fruit
constexpr int   Join_Gap            = 2;           // red pixels up to this many pixels apart still count as one region
constexpr int   Min_Red_Pixels      = 45;
constexpr int   Min_Box_Width       = 7;
constexpr int   Min_Box_Height      = 7;
constexpr float Min_Fill_Ratio      = 0.35f;       // a round fruit fills about 0.78 of its box
constexpr float Max_Aspect          = 2.2f;        // box at most this much wider than tall (or taller than wide)
constexpr float Max_Frame_Fraction  = 0.60f;       // ignore a red region covering more than this share of the picture

// following the same fruit from frame to frame
constexpr float Track_Max_Jump  = 60.0f;           // pixels a fruit may move between frames and still be "the same"
constexpr float Box_Smoothing   = 0.40f;           // for the drawn box only
constexpr int   Hold_Frames     = 3;               // frames the last position is kept after the fruit is lost (drawn yellow)
const bool      Report_Held_To_Arm = true;         // also tell the arm about those held frames (marked as held, so it
                                                   // can stop the sweep on flickering detection but never cuts on them)
// "More sensitive" / "Less sensitive" on the page move all the thresholds above by this many steps at once (it
// prints the lines to paste in). start value here: 0 = the values above, 1 = one step more sensitive, -1 = less
const int       Sensitivity     = 0;

// page
constexpr uint32_t Page_Active_ms = 3000;          // a picture is kept for the page only while it has asked within this time

// types and data

// XIAO ESP32-S3 sense camera pins
#define PWDN_GPIO_Num     -1
#define Reset_GPIO_Num    -1
#define XCLK_GPIO_Num     10
#define SIOD_GPIO_Num     40
#define SIOC_GPIO_Num     39
#define Y9_GPIO_Num       48
#define Y8_GPIO_Num       11
#define Y7_GPIO_Num       12
#define Y6_GPIO_Num       14
#define Y5_GPIO_Num       16
#define Y4_GPIO_Num       18
#define Y3_GPIO_Num       17
#define Y2_GPIO_Num       15
#define VSYNC_GPIO_Num    38
#define HREF_GPIO_Num     47
#define PCLK_GPIO_Num     13

// the radio packet. must be identical in arm_track_cut (same fields, same order)
const uint32_t Link_Magic   = 0x544F4D41;          // "TOMA"
const uint8_t  Link_Version = 2;
enum { PKT_FOUND = 1, PKT_CUT = 2, PKT_CLIPPED = 4, PKT_HELD = 8 };   // held: lost a moment ago, last position sent
struct __attribute__((packed)) VisionPacket {
  uint32_t magic;
  uint8_t  version;
  uint8_t  link_id;
  uint8_t  flags;        // PKT_FOUND, PKT_CUT, PKT_CLIPPED (fruit runs off the edge of the picture)
  uint8_t  channel;      // Wi-Fi channel this board is on (information only)
  uint32_t frame;
  int16_t  ex, ey;       // tomato centre from the aim point, +right / +down, permille of half the picture width
  int16_t  size;         // tomato width, permille of the picture width
  int16_t  red;          // how red, 0-255
  int16_t  cut_size;      // cut window: at least this big ...
  int16_t  cut_size_max;   // ... and no bigger than this
};

const uint8_t Broadcast_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

struct Region {                // one connected patch of red pixels
  int   count = 0;
  int   min_x = 0, max_x = 0, min_y = 0, max_y = 0;
  float cx = 0.0f, cy = 0.0f;  // centre of the red pixels
  float fill = 0.0f;           // red pixels / box area
  int   mean_red = 0;           // how red, 0-255
};

struct Target {                // the result for the latest frame
  bool   found = false;        // a qualifying fruit is in this frame (the only thing the arm is told)
  bool   held  = false;        // lost a moment ago; the old box is still drawn, but nothing is reported as found
  Region region;
};

enum NetState { NET_TRYING, NET_STATION, NET_OWN, NET_NONE };

WebServer server(80);

Target target;

// diagnostics for the page. red_pixel_count = every pixel passing the colour test, largest_region_* = the biggest
// connected group even if it was rejected, largest_verdict says why
int         red_pixel_count       = 0;
int         largest_region_pixels = 0;
float       largest_region_fill   = 0.0f;
const char* largest_verdict      = "no red at all";

// following the fruit
bool  tracking = false;
float track_cx = 0.0f, track_cy = 0.0f;
int   track_pixels = 0;
int   missed_frames = 0;

// the smoothed box, for drawing only
bool  show_valid = false;
float show_min_x = 0, show_max_x = 0, show_min_y = 0, show_max_y = 0;

// one byte per pixel holding how red it is (0 = not red), and the queue for the region search
uint8_t  red_mask[Total_Pixels];
uint16_t pixel_queue[Total_Pixels];

bool        low_byte_first = false;               // decided in Choose_Byte_Order()
const char* order_note    = "not checked yet";

// how bright the picture is. measured on every 2nd pixel of every 2nd row of each frame
int  picture_brightness = 0;                     // average brightness, 0-255
int  washed_out_percent  = 0;                     // share of pixels that are almost white, 0-100
int  ae_level           = AE_Level;              // current exposure level (the page can change it)
bool ae_supported       = false;                 // false if this camera driver has no exposure-level control

uint8_t* snapshot      = nullptr;               // latest frame with the box drawn on it, for the page
bool     snapshot_valid = false;
bool     page_ever_asked = false;
uint32_t last_page_request_ms = 0;

uint32_t frame_counter = 0;
uint32_t fps_window_start = 0;
int      fps_frames = 0;
float    fps = 0.0f;
uint32_t last_serial_report = 0;
uint32_t last_warn_ms = 0;

NetState net_state = NET_NONE;
uint32_t net_start_ms = 0;
bool     server_started = false;
String   net_note = "Wi-Fi not started";

// radio link and the cut decision
bool     espnow_ready   = false;
uint32_t packets_sent   = 0;
uint32_t packets_failed = 0;
uint8_t  radio_channel  = 0;                     // Wi-Fi channel the radio is on now
uint32_t last_channel_check_ms = 0;
int      cut_run = 0;                            // frames in a row that met the cut rules
bool     cut_now = false;                        // the cut command is being sent
int      aim_x    = Aim_X_Permille;              // the cut point in use (the page button changes these)
int      aim_y    = Aim_Y_Permille;
int      cut_size = Cut_Size_Permille;

// detection thresholds in use (the page's sensitivity buttons change them)
int   sensitivity   = Sensitivity;
int   min_red_channel = Min_Red_Channel;
int   red_over_green  = Red_Over_Green_Percent;
int   red_over_blue   = Red_Over_Blue_Percent;
int   min_red_pixels  = Min_Red_Pixels;
float min_fill       = Min_Fill_Ratio;

// the last real detection, sent again for Hold_Frames frames if the fruit flickers out
Region last_found;

// how often the fruit is seen, and why not, over the last 2 seconds (for the page and the Serial Monitor)
const char* const Why_Names[] = {"no red at all", "too few red pixels", "box too small", "covers too much of the picture",
                                 "too sparse (fill ratio)", "wrong shape (too long and thin)"};
const int Num_Why = sizeof(Why_Names) / sizeof(Why_Names[0]);
int      stat_frames = 0, stat_found = 0, stat_why[Num_Why] = {};
uint32_t stat_start_ms = 0;
int      seen_percent = 0;                       // results of the last 2 s window
const char* main_miss_reason = "-";

// small helpers

void Fatal(const char* why) {      // plain function on purpose: the Arduino IDE writes its own prototypes, which breaks [[noreturn]]
  while (true) {
    Serial.printf("!! STOPPED: %s\n", why);
    delay(1000);
  }
}

static inline int Clamp_Int(int v, int lo, int hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static inline uint16_t Pixel_At(const uint8_t* buf, int i) {
  const uint8_t a = buf[2 * i], b = buf[2 * i + 1];
  return low_byte_first ? (uint16_t)((b << 8) | a) : (uint16_t)((a << 8) | b);
}

static inline void Set_Pixel(uint8_t* buf, int i, uint16_t v) {
  const uint8_t hi = v >> 8, lo = v & 0xFF;
  buf[2 * i]     = low_byte_first ? lo : hi;
  buf[2 * i + 1] = low_byte_first ? hi : lo;
}

// RGB565 to 8-bit R, G, B (scaled so full intensity is exactly 255)
static inline void Decode_RGB(uint16_t p, int& r, int& g, int& b) {
  const int r5 = (p >> 11) & 0x1F;
  const int g6 = (p >> 5) & 0x3F;
  const int b5 = p & 0x1F;
  r = (r5 * 255 + 15) / 31;
  g = (g6 * 255 + 31) / 63;
  b = (b5 * 255 + 15) / 31;
}

// 0 = not red, otherwise how red this pixel is (1-255). passing pixels always score at least 33
static inline int Redness_Of(uint16_t p) {
  int r, g, b;
  Decode_RGB(p, r, g, b);
  if (r < min_red_channel) return 0;
  if (r * 100 < g * red_over_green) return 0;
  if (r * 100 < b * red_over_blue) return 0;
  return r - (g > b ? g : b);
}

// average brightness and the share of almost-white pixels, from a sample of the picture (for the page only)
static void Measure_Picture(const camera_fb_t* fb) {
  if (fb == nullptr || fb->width != Image_Width || fb->height != Image_Height ||
      fb->format != PIXFORMAT_RGB565 || fb->len < (size_t)(Total_Pixels * 2)) return;
  long sum = 0;
  int n = 0, white = 0;
  for (int y = 0; y < Image_Height; y += 2) {
    for (int x = 0; x < Image_Width; x += 2) {
      int r, g, b;
      Decode_RGB(Pixel_At(fb->buf, y * Image_Width + x), r, g, b);
      sum += (r + 2 * g + b) / 4;
      if (r >= 235 && g >= 235 && b >= 235) white++;
      n++;
    }
  }
  picture_brightness = n ? (int)(sum / n) : 0;
  washed_out_percent  = n ? (white * 100 + n / 2) / n : 0;
}

// RGB565 byte order

// how far the colours of a sample of the picture are from neutral grey, read with either byte order
static float Colour_Spread(const camera_fb_t* fb, bool low_first) {
  unsigned long sum = 0;
  int n = 0;
  for (int i = 0; i < Total_Pixels; i += 3) {
    const uint8_t a = fb->buf[2 * i], b = fb->buf[2 * i + 1];
    const uint16_t p = low_first ? (uint16_t)((b << 8) | a) : (uint16_t)((a << 8) | b);
    int r, g, bl;
    Decode_RGB(p, r, g, bl);
    sum += (unsigned long)(abs(r - g) + abs(g - bl));
    n++;
  }
  return n ? (float)sum / n : 0.0f;
}

// everyday surroundings are mostly neutral colours. read with the right byte order they have a low colour spread,
// with the wrong one they turn into noise. compare both on a few frames and pick the calmer one
void Choose_Byte_Order() {
  if (RGB565_Order_Mode == 1) { low_byte_first = false; order_note = "high byte first (set by hand)"; return; }
  if (RGB565_Order_Mode == 2) { low_byte_first = true;  order_note = "low byte first (set by hand)";  return; }

  float high = 0.0f, low = 0.0f;
  int used = 0;
  for (int i = 0; i < 8; i++) {                       // the first frames after power-up can be dark, so skip them
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb == nullptr) { delay(30); continue; }
    if (i >= 2 && fb->len >= (size_t)(Total_Pixels * 2)) {
      high += Colour_Spread(fb, false);
      low  += Colour_Spread(fb, true);
      used++;
    }
    esp_camera_fb_return(fb);
    delay(30);
  }
  if (used == 0) {
    low_byte_first = false;
    order_note = "could not grab frames to check, assuming high byte first";
    Serial.println("WARNING: colour order not checked (no frames), assuming high byte first");
    return;
  }
  high /= used;
  low  /= used;
  const float calmer = high < low ? high : low;
  const float noisier = high < low ? low : high;
  Serial.printf("Colour order check: spread %.0f if high byte first, %.0f if low byte first\n", high, low);

  if (noisier < 25.0f || calmer > 0.6f * noisier) {
    low_byte_first = false;
    order_note = "could not tell (scene too plain or too colourful), assuming high byte first";
    Serial.println("WARNING: could not tell the colour order, assuming high byte first.");
    Serial.println("         Restart with the camera facing an ordinary scene, or set RGB565_Order_Mode by hand.");
  } else {
    low_byte_first = low < high;
    order_note = low_byte_first ? "low byte first (found automatically)" : "high byte first (found automatically)";
    Serial.printf("Colour order: %s\n", order_note);
  }
}

// find the fruit

// nullptr = acceptable. otherwise a short reason, shown on the page
static const char* Reject_Reason(int count, int box_w, int box_h, float fill) {
  if (count < min_red_pixels) return "too few red pixels";
  if (box_w < Min_Box_Width || box_h < Min_Box_Height) return "box too small";
  if (count > Max_Frame_Fraction * Total_Pixels) return "covers too much of the picture";
  if (fill < min_fill) return "too sparse (fill ratio)";
  const float aspect = box_w > box_h ? (float)box_w / box_h : (float)box_h / box_w;
  if (aspect > Max_Aspect) return "wrong shape (too long and thin)";
  return nullptr;
}

void Reset_Detection() {
  target.found = false;
  target.held = false;
  target.region = Region();
  red_pixel_count = 0;
  largest_region_pixels = 0;
  largest_region_fill = 0.0f;
  largest_verdict = "no red at all";
}

void Detect_Tomato(const camera_fb_t* fb) {
  const bool had_track = tracking && missed_frames <= Hold_Frames;
  const float prev_cx = track_cx, prev_cy = track_cy;
  const int prev_pixels = track_pixels;

  Reset_Detection();

  if (fb == nullptr || fb->width != Image_Width || fb->height != Image_Height ||
      fb->format != PIXFORMAT_RGB565 || fb->len < (size_t)(Total_Pixels * 2)) {
    if (millis() - last_warn_ms > 2000) {
      last_warn_ms = millis();
      Serial.println("Detection skipped: unexpected camera frame format/size");
    }
    return;
  }

  // 1) how red is every pixel
  for (int i = 0; i < Total_Pixels; i++) {
    const int v = Redness_Of(Pixel_At(fb->buf, i));
    red_mask[i] = (uint8_t)v;
    if (v) red_pixel_count++;
  }

  // 2) group red pixels (up to Join_Gap pixels apart) into regions, keep the acceptable ones
  constexpr int reach = Join_Gap + 1;
  Region best, biggest;                  // best = chosen by the tracking rules, biggest = largest acceptable
  bool have_best = false, have_biggest = false;
  float best_distance = 1.0e9f;

  for (int i = 0; i < Total_Pixels; i++) {
    if (!red_mask[i]) continue;

    int head = 0, tail = 0;
    long red_sum = red_mask[i], sum_x = 0, sum_y = 0;
    pixel_queue[tail++] = (uint16_t)i;
    red_mask[i] = 0;
    int count = 0, min_x = Image_Width, max_x = -1, min_y = Image_Height, max_y = -1;

    while (head < tail) {                // every pixel is queued at most once, so the queue cannot overflow
      const int index = pixel_queue[head++];
      const int x = index % Image_Width;
      const int y = index / Image_Width;
      count++;
      sum_x += x;
      sum_y += y;
      if (x < min_x) min_x = x;
      if (x > max_x) max_x = x;
      if (y < min_y) min_y = y;
      if (y > max_y) max_y = y;
      for (int dy = -reach; dy <= reach; dy++) {
        const int ny = y + dy;
        if (ny < 0 || ny >= Image_Height) continue;
        for (int dx = -reach; dx <= reach; dx++) {
          const int nx = x + dx;
          if (nx < 0 || nx >= Image_Width) continue;
          const int nb = ny * Image_Width + nx;
          if (red_mask[nb]) {
            red_sum += red_mask[nb];
            red_mask[nb] = 0;
            pixel_queue[tail++] = (uint16_t)nb;
          }
        }
      }
    }

    Region r;
    r.count = count;
    r.min_x = min_x; r.max_x = max_x; r.min_y = min_y; r.max_y = max_y;
    r.cx = (float)sum_x / count;
    r.cy = (float)sum_y / count;
    const int box_w = max_x - min_x + 1, box_h = max_y - min_y + 1;
    r.fill = (float)count / (box_w * box_h);
    r.mean_red = (int)(red_sum / count);

    const char* why = Reject_Reason(count, box_w, box_h, r.fill);
    if (count > largest_region_pixels) {
      largest_region_pixels = count;
      largest_region_fill = r.fill;
      largest_verdict = why ? why : "accepted";
    }
    if (why) continue;

    if (!have_biggest || count > biggest.count) { biggest = r; have_biggest = true; }

    if (had_track) {
      // prefer the region nearest the one followed so far, ignoring unrelated red patches far away
      const float dx = r.cx - prev_cx, dy = r.cy - prev_cy;
      const float distance = sqrtf(dx * dx + dy * dy);
      const int minimum_related = prev_pixels / 4 > 20 ? prev_pixels / 4 : 20;
      if (distance <= Track_Max_Jump && count >= minimum_related && distance < best_distance) {
        best_distance = distance;
        best = r;
        have_best = true;
      }
    } else if (!have_best || count > best.count) {
      best = r;
      have_best = true;
    }
  }

  // nothing near the old track: start following the largest acceptable region instead
  if (!have_best && have_biggest) { best = biggest; have_best = true; }

  if (have_best) {
    const float jx = best.cx - prev_cx, jy = best.cy - prev_cy;
    const bool reacquiring = !had_track || sqrtf(jx * jx + jy * jy) > Track_Max_Jump;

    if (reacquiring || !show_valid) {
      show_min_x = best.min_x; show_max_x = best.max_x; show_min_y = best.min_y; show_max_y = best.max_y;
    } else {
      show_min_x += Box_Smoothing * (best.min_x - show_min_x);
      show_max_x += Box_Smoothing * (best.max_x - show_max_x);
      show_min_y += Box_Smoothing * (best.min_y - show_min_y);
      show_max_y += Box_Smoothing * (best.max_y - show_max_y);
    }
    show_valid = true;

    tracking = true;
    track_cx = best.cx;
    track_cy = best.cy;
    track_pixels = best.count;
    missed_frames = 0;

    target.found = true;
    target.region = best;               // the arm gets this raw measurement, not the smoothed box
    last_found = best;
  } else {
    missed_frames++;
    if (tracking && missed_frames <= Hold_Frames && show_valid) {
      target.held = true;               // still drawn; sent to the arm as held (never as found)
      target.region = last_found;
    } else {
      tracking = false;
      show_valid = false;
      track_pixels = 0;
    }
  }
}

// what the arm is told, and the cut decision

// does the fruit run off an edge of the picture? (close up this happens easily)
static bool Touches_Side()   { return target.region.min_x <= 0 || target.region.max_x >= Image_Width - 1; }
static bool Touches_Top_Bot() { return target.region.min_y <= 0 || target.region.max_y >= Image_Height - 1; }
bool Fruit_Clipped() { return target.found && (Touches_Side() || Touches_Top_Bot()); }

// cut off at two edges (both sides, top and bottom, or a side and the top/bottom): the size can't be worked out
bool Fruit_Badly_Clipped() {
  if (!target.found) return false;
  const Region& r = target.region;
  const bool l = r.min_x <= 0, rt = r.max_x >= Image_Width - 1, t = r.min_y <= 0, b = r.max_y >= Image_Height - 1;
  return (l && rt) || (t && b) || ((l || rt) && (t || b));
}

int Cut_Size_Min() { return cut_size * (100 - Cut_Below_Percent) / 100; }
int Cut_Size_Max() { return cut_size * (100 + Cut_Above_Percent) / 100; }

// from the raw measurement of this frame. dx / dy are from the picture centre (what the page shows)
// a fruit cut off by an edge has a box that is too small and a centre pulled inwards. a round fruit is as tall as it
// is wide, so the side that is not cut off gives the true size, and the centre is put half that size in from the
// edge that is still visible
static void Arm_Numbers(int& dx, int& dy, int& size) {
  const Region& r = target.region;
  const float box_w = (float)(r.max_x - r.min_x + 1), box_h = (float)(r.max_y - r.min_y + 1);
  const bool side = Touches_Side(), top_bot = Touches_Top_Bot();
  float cx = r.cx, cy = r.cy, diam;
  if (!side && !top_bot) {
    diam = 0.5f * (box_w + box_h);
  } else if (!side) {                                        // cut off at the top or bottom: trust the width
    diam = box_w;
    const bool top = r.min_y <= 0, bottom = r.max_y >= Image_Height - 1;
    if (top && !bottom)      cy = (r.max_y + 0.5f) - 0.5f * diam;
    else if (bottom && !top) cy = (r.min_y - 0.5f) + 0.5f * diam;
  } else if (!top_bot) {                                      // cut off at the left or right: trust the height
    diam = box_h;
    const bool left = r.min_x <= 0, right = r.max_x >= Image_Width - 1;
    if (left && !right)      cx = (r.max_x + 0.5f) - 0.5f * diam;
    else if (right && !left) cx = (r.min_x - 0.5f) + 0.5f * diam;
  } else {
    diam = box_w > box_h ? box_w : box_h;                        // cut off both ways: best guess only
  }
  const float half = Image_Width / 2.0f;
  dx = (int)lroundf((cx - Image_Width / 2.0f) * 1000.0f / half);
  dy = (int)lroundf((cy - Image_Height / 2.0f) * 1000.0f / half);
  size = (int)lroundf(1000.0f * diam / Image_Width);
}

// lined up on the taught cut point, inside the size window, whole fruit in view, for Cut_Frames frames in a row
// = send the cut command
void Update_Cut_State() {
  bool ok = false;
  if (target.found && !Fruit_Badly_Clipped()) {
    int dx, dy, size;
    Arm_Numbers(dx, dy, size);
    ok = size >= Cut_Size_Min() && size <= Cut_Size_Max() &&
         abs(dx - aim_x) <= Cut_Centre_Tol_Permille &&
         abs(dy - aim_y) <= Cut_Centre_Tol_Permille;
  }
  cut_run = ok ? cut_run + 1 : 0;
  const bool was = cut_now;
  cut_now = cut_run >= Cut_Frames;
  if (cut_now && !was) Serial.println("CUT: tomato is close enough and lined up - telling the arm to close the scissors");
  if (!cut_now && was) Serial.println("CUT command stopped (tomato moved, lost, or not close enough any more)");
}

// drawing (into a copy of the frame, in the camera's own byte order)

static void Draw_Pixel(uint8_t* buf, int x, int y, uint16_t colour) {
  if (x >= 0 && x < Image_Width && y >= 0 && y < Image_Height) Set_Pixel(buf, y * Image_Width + x, colour);
}

// cyan cross on the aim point (where the arm steers the tomato to)
void Draw_Aim(uint8_t* buf) {
  const float half = Image_Width / 2.0f;
  const int ax = (int)lroundf(Image_Width / 2.0f + aim_x * half / 1000.0f);
  const int ay = (int)lroundf(Image_Height / 2.0f + aim_y * half / 1000.0f);
  for (int i = 2; i <= 4; i++) {                               // a cross with a gap in the middle
    Draw_Pixel(buf, ax + i, ay, 0x07FF);
    Draw_Pixel(buf, ax - i, ay, 0x07FF);
    Draw_Pixel(buf, ax, ay + i, 0x07FF);
    Draw_Pixel(buf, ax, ay - i, 0x07FF);
  }
}

void Draw_Detection(uint8_t* buf) {
  Draw_Aim(buf);
  if (!(target.found || target.held) || !show_valid) return;
  // magenta while sending the cut command, green when found, yellow while only holding the old position
  const uint16_t colour = (target.found && cut_now) ? 0xF81F : (target.found ? 0x07E0 : 0xFFE0);

  const int min_x = Clamp_Int((int)lroundf(show_min_x), 0, Image_Width - 1);
  const int max_x = Clamp_Int((int)lroundf(show_max_x), 0, Image_Width - 1);
  const int min_y = Clamp_Int((int)lroundf(show_min_y), 0, Image_Height - 1);
  const int max_y = Clamp_Int((int)lroundf(show_max_y), 0, Image_Height - 1);

  for (int t = 0; t < 2; t++) {                                // two pixels thick
    for (int x = min_x; x <= max_x; x++) {
      Draw_Pixel(buf, x, min_y + t, colour);
      Draw_Pixel(buf, x, max_y - t, colour);
    }
    for (int y = min_y; y <= max_y; y++) {
      Draw_Pixel(buf, min_x + t, y, colour);
      Draw_Pixel(buf, max_x - t, y, colour);
    }
  }

  if (target.found) {                                          // crosshair on the measured centre
    const int cx = Clamp_Int((int)lroundf(target.region.cx), 0, Image_Width - 1);
    const int cy = Clamp_Int((int)lroundf(target.region.cy), 0, Image_Height - 1);
    for (int i = -5; i <= 5; i++) {
      Draw_Pixel(buf, cx + i, cy, colour);
      Draw_Pixel(buf, cx, cy + i, colour);
    }
  }
}

// how often the fruit was seen over the last 2 s, and the commonest reason when it wasn't
void Update_Stats() {
  stat_frames++;
  if (target.found) stat_found++;
  else for (int i = 0; i < Num_Why; i++) if (!strcmp(largest_verdict, Why_Names[i])) { stat_why[i]++; break; }
  if (millis() - stat_start_ms < 2000) return;
  seen_percent = stat_frames ? stat_found * 100 / stat_frames : 0;
  int top = -1;
  for (int i = 0; i < Num_Why; i++) if (stat_why[i] > 0 && (top < 0 || stat_why[i] > stat_why[top])) top = i;
  main_miss_reason = top >= 0 ? Why_Names[top] : "-";
  stat_frames = stat_found = 0;
  for (int i = 0; i < Num_Why; i++) stat_why[i] = 0;
  stat_start_ms = millis();
}

// applies a sensitivity level: each step up loosens every red test a little (each step down tightens it)
void Apply_Sensitivity() {
  min_red_channel = Clamp_Int(Min_Red_Channel - 10 * sensitivity, 40, 200);
  red_over_green  = Clamp_Int(Red_Over_Green_Percent - 15 * sensitivity, 110, 300);
  red_over_blue   = Clamp_Int(Red_Over_Blue_Percent - 10 * sensitivity, 105, 250);
  min_red_pixels  = Clamp_Int(Min_Red_Pixels - 8 * sensitivity, 10, 200);
  min_fill       = constrain(Min_Fill_Ratio - 0.04f * sensitivity, 0.10f, 0.70f);
}

// radio link to the motion board

// broadcast "peer": every listening board gets the packets, so no MAC address has to be typed in anywhere
// it goes on the station side when that exists (it does in both of our Wi-Fi modes), otherwise on the access point
void ESPNOW_Add_Peer() {
  if (!espnow_ready) return;
  if (esp_now_is_peer_exist(Broadcast_MAC)) esp_now_del_peer(Broadcast_MAC);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, Broadcast_MAC, 6);
  peer.channel = 0;                                            // 0 = whatever channel the radio is on
  peer.ifidx   = (WiFi.getMode() & WIFI_MODE_STA) ? WIFI_IF_STA : WIFI_IF_AP;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) Serial.println("ESP-NOW: could not add the broadcast peer - the arm will hear nothing");
}

// must be called after Wi-Fi has been switched on (WiFi.mode)
void ESPNOW_Start() {
  if (!ESPNOW_Enabled || espnow_ready) return;
  if (esp_now_init() != ESP_OK) {
    Serial.println("!! ESP-NOW did not start - the arm link will not work");
    return;
  }
  espnow_ready = true;
  ESPNOW_Add_Peer();
  Serial.printf("ESP-NOW started (link id %d). This board's MAC: %s\n", Link_ID, WiFi.macAddress().c_str());
}

static inline int16_t To_Int16(int v) { return (int16_t)Clamp_Int(v, -32000, 32000); }

void Send_To_Arm() {
  int dx = 0, dy = 0, size = 0;
  const bool held = Report_Held_To_Arm && target.held && !target.found;
  if (target.found || held) Arm_Numbers(dx, dy, size);

  if (ESPNOW_Enabled && espnow_ready) {
    VisionPacket p = {};
    p.magic   = Link_Magic;
    p.version = Link_Version;
    p.link_id  = Link_ID;
    p.flags   = (target.found ? PKT_FOUND : 0) | ((target.found && cut_now) ? PKT_CUT : 0) |
                (Fruit_Badly_Clipped() ? PKT_CLIPPED : 0) | (held ? PKT_HELD : 0);
    p.channel = radio_channel;
    p.frame   = frame_counter;
    p.ex      = (target.found || held) ? To_Int16(dx - aim_x) : 0;
    p.ey      = (target.found || held) ? To_Int16(dy - aim_y) : 0;
    p.size    = To_Int16(size);
    p.red     = target.found ? To_Int16(target.region.mean_red) : 0;
    p.cut_size    = To_Int16(Cut_Size_Min());
    p.cut_size_max = To_Int16(Cut_Size_Max());
    if (esp_now_send(Broadcast_MAC, (const uint8_t*)&p, sizeof(p)) == ESP_OK) packets_sent++;
    else packets_failed++;
  }

  if (Wired_Link_Enabled) {               // old line format, for harvester_pick / arm_scan on the wire
    if (target.found) Serial1.printf("V,%lu,1,%d,%d,%d,%d\n", (unsigned long)frame_counter, dx, dy, size, target.region.mean_red);
    else              Serial1.printf("V,%lu,0,0,0,0,0\n", (unsigned long)frame_counter);
  }
}

String Link_Text() {
  if (!ESPNOW_Enabled) return "Radio link switched off (ESPNOW_Enabled = false)";
  if (!espnow_ready)    return "Radio link NOT running (ESP-NOW did not start)";
  return "ESP-NOW broadcast, channel " + String(radio_channel) + ", link id " + String(Link_ID) + ", " +
         String(packets_sent) + " sent, " + String(packets_failed) + " failed";
}

// reporting

void Count_Frame() {
  fps_frames++;
  const uint32_t now = millis();
  if (now - fps_window_start >= 1000) {
    fps = fps_frames * 1000.0f / (float)(now - fps_window_start);
    fps_frames = 0;
    fps_window_start = now;
  }
}

void Report_Detection() {
  const unsigned long now = millis();
  if (now - last_serial_report < 1000) return;
  last_serial_report = now;

  Serial.printf("Seen in %d%% of frames (missed mostly: %s) | Red pixels: %d | Largest region: %d (%s) | Detected: %s | %.1f frames/s | radio ch %d, %lu sent",
                seen_percent, main_miss_reason, red_pixel_count, largest_region_pixels, largest_verdict,
                target.found ? "YES" : (target.held ? "holding" : "NO"), fps, radio_channel, (unsigned long)packets_sent);
  if (target.found) {
    int dx, dy, size;
    Arm_Numbers(dx, dy, size);
    Serial.printf(" | dx %d dy %d size %d (cut window %d-%d)%s%s", dx, dy, size, Cut_Size_Min(), Cut_Size_Max(),
                  Fruit_Badly_Clipped() ? " | cut off at two edges" : (Fruit_Clipped() ? " | off one edge" : ""),
                  cut_now ? " | CUT" : "");
  }
  Serial.println();
}

// one frame: capture, detect, tell the arm, keep a picture for the page

void Process_Next_Frame(bool force_snapshot) {
  camera_fb_t* fb = esp_camera_fb_get();
  if (fb == nullptr) { delay(5); return; }

  Detect_Tomato(fb);
  Measure_Picture(fb);
  frame_counter++;
  Update_Stats();
  Update_Cut_State();
  Send_To_Arm();
  Count_Frame();

  const bool page_watching = force_snapshot || (page_ever_asked && millis() - last_page_request_ms < Page_Active_ms);
  if (page_watching && snapshot != nullptr && fb->len >= (size_t)(Total_Pixels * 2)) {
    memcpy(snapshot, fb->buf, Total_Pixels * 2);
    Draw_Detection(snapshot);
    snapshot_valid = true;
  }

  Report_Detection();
  esp_camera_fb_return(fb);
}

// web page and data

// the JPEG for the page is built in this buffer (allocated once at start-up). a 160x120 picture is about 5-15 KB
struct JpegSink { uint8_t* buf; size_t cap; size_t len; bool overflow; };
uint8_t* jpeg_buf     = nullptr;
size_t   jpeg_buf_size = 0;

static size_t JPEG_Collect(void* arg, size_t index, const void* data, size_t len) {
  JpegSink* sink = (JpegSink*)arg;
  if (sink->len + len > sink->cap) { sink->overflow = true; return 0; }
  memcpy(sink->buf + sink->len, data, len);
  sink->len += len;
  return len;
}

void Allocate_JPEG_Buffer() {
  const size_t sizes[3] = {48 * 1024, 24 * 1024, 12 * 1024};
  for (int i = 0; i < 3 && jpeg_buf == nullptr; i++) {
    jpeg_buf = (uint8_t*)(psramFound() ? ps_malloc(sizes[i]) : malloc(sizes[i]));
    if (jpeg_buf != nullptr) jpeg_buf_size = sizes[i];
  }
  if (jpeg_buf == nullptr) Serial.println("WARNING: no memory for the JPEG picture, the page will not show video");
  else Serial.printf("JPEG buffer: %u KB in %s\n", (unsigned)(jpeg_buf_size / 1024), psramFound() ? "PSRAM" : "internal RAM");
}

void Handle_Capture() {
  page_ever_asked = true;
  last_page_request_ms = millis();
  if (!snapshot_valid) Process_Next_Frame(true);         // first request: make a picture now
  if (!snapshot_valid || snapshot == nullptr) {
    server.send(503, "text/plain", "No camera picture yet");
    return;
  }

  camera_fb_t view = {};
  view.buf = snapshot;
  view.len = Total_Pixels * 2;
  view.width = Image_Width;
  view.height = Image_Height;
  view.format = PIXFORMAT_RGB565;

  if (jpeg_buf == nullptr) {
    server.send(500, "text/plain", "No memory for the JPEG picture (see the Serial Monitor at start-up)");
    return;
  }

  // encode into our own buffer, piece by piece. (frame2jpg would ask for a 128 KB block every time, which fails
  // when PSRAM is off or memory is short: "to_jpg: JPG buffer malloc failed") too big for the buffer: try lower quality
  JpegSink sink = { jpeg_buf, jpeg_buf_size, 0, false };
  bool success = frame2jpg_cb(&view, JPEG_Quality, JPEG_Collect, &sink) && !sink.overflow;
  if (!success) {
    sink.len = 0;
    sink.overflow = false;
    success = frame2jpg_cb(&view, 50, JPEG_Collect, &sink) && !sink.overflow;
  }
  if (!success || sink.len == 0) {
    server.send(500, "text/plain", "JPEG conversion failed");
    return;
  }

  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.setContentLength(sink.len);
  server.send(200, "image/jpeg", "");

  WiFiClient client = server.client();
  const size_t written = client.write(jpeg_buf, sink.len);
  if (written != sink.len) {
    Serial.printf("Warning: JPEG write incomplete (%u / %u bytes)\n", (unsigned int)written, (unsigned int)sink.len);
  }
}

void Handle_Data() {
  page_ever_asked = true;
  last_page_request_ms = millis();

  int dx = 0, dy = 0, size = 0;
  if (target.found) Arm_Numbers(dx, dy, size);
  const Region& r = target.region;

  String json;
  json.reserve(700);
  json = "{";
  json += "\"detected\":";
  json += target.found ? "true" : "false";
  json += ",\"held\":";
  json += target.held ? "true" : "false";
  json += ",\"cut\":";
  json += (target.found && cut_now) ? "true" : "false";
  json += ",\"x\":" + String((int)lroundf(r.cx));
  json += ",\"y\":" + String((int)lroundf(r.cy));
  json += ",\"dx\":" + String(dx);
  json += ",\"dy\":" + String(dy);
  json += ",\"ex\":" + String(target.found ? dx - aim_x : 0);
  json += ",\"ey\":" + String(target.found ? dy - aim_y : 0);
  json += ",\"size\":" + String(size);
  json += ",\"cutSize\":" + String(Cut_Size_Min());
  json += ",\"cutSizeMax\":" + String(Cut_Size_Max());
  json += ",\"aimX\":" + String(aim_x);
  json += ",\"aimY\":" + String(aim_y);
  json += ",\"clipped\":";
  json += Fruit_Badly_Clipped() ? "true" : "false";
  json += ",\"pixels\":" + String(r.count);
  json += ",\"redPixels\":" + String(red_pixel_count);
  json += ",\"largestRegion\":" + String(largest_region_pixels);
  json += ",\"fillRatio\":" + String(largest_region_fill, 2);
  json += ",\"verdict\":\"" + String(largest_verdict) + "\"";
  json += ",\"fps\":" + String(fps, 1);
  json += ",\"frame\":" + String((unsigned long)frame_counter);
  json += ",\"order\":\"" + String(order_note) + "\"";
  json += ",\"bright\":" + String(picture_brightness);
  json += ",\"washed\":" + String(washed_out_percent);
  json += ",\"ae\":" + String(ae_supported ? ae_level : 99);       // 99 = this camera has no exposure-level control
  json += ",\"net\":\"" + net_note + "\"";
  json += ",\"link\":\"" + Link_Text() + "\"";
  json += ",\"seen\":" + String(seen_percent);
  json += ",\"why\":\"" + String(main_miss_reason) + "\"";
  json += ",\"sens\":" + String(sensitivity);
  json += "}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

// "Set cut point here": the arm has been jogged so the open blades are round the stem. remember how the fruit looks
// from here. works at once; prints lines to paste into the settings so it survives a restart
void Handle_Set_Cut() {
  String msg;
  if (!target.found) {
    msg = "No tomato in view - nothing set.";
  } else if (Fruit_Badly_Clipped()) {
    msg = "The tomato is cut off by two edges of the picture - nothing set. Move it more into view.";
  } else {
    int dx, dy, size;
    Arm_Numbers(dx, dy, size);
    aim_x = dx;
    aim_y = dy;
    cut_size = size;
    cut_run = 0;
    msg = "Cut point set: aim " + String(aim_x) + ", " + String(aim_y) + ", size " + String(cut_size) + " (cuts between " +
          String(Cut_Size_Min()) + " and " + String(Cut_Size_Max()) + "). Paste the lines from the Serial Monitor into the sketch to keep it.";
    Serial.println("CUT POINT SET - paste these over the matching lines in the settings to keep it after a restart:");
    Serial.printf("const int Aim_X_Permille          = %d;\n", aim_x);
    Serial.printf("const int Aim_Y_Permille          = %d;\n", aim_y);
    Serial.printf("const int Cut_Size_Permille       = %d;\n", cut_size);
  }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", msg);
}

// "Cut closer" (/cutsize?step=1) / "Cut further" (/cutsize?step=-1): the size the fruit must reach before the cut
void Handle_Cut_Size() {
  const int step = server.hasArg("step") ? Clamp_Int(server.arg("step").toInt(), -1, 1) : 0;
  if (step != 0) {
    cut_size = Clamp_Int(cut_size * (100 + step * Closer_Step_Percent) / 100, 50, 900);
    cut_run = 0;
    Serial.printf("Cut size now %d (cuts between %d and %d). To keep it, paste:\nconst int Cut_Size_Permille       = %d;\n",
                  cut_size, Cut_Size_Min(), Cut_Size_Max(), cut_size);
  }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", "Cut size " + String(cut_size) + " (cuts between " + String(Cut_Size_Min()) + " and " +
                                 String(Cut_Size_Max()) + "). Paste Cut_Size_Permille = " + String(cut_size) + " into the sketch to keep it.");
}

// /sens?step=1 = more sensitive, /sens?step=-1 = less. works at once; prints the line to paste in to keep it
void Handle_Sens() {
  const int step = server.hasArg("step") ? Clamp_Int(server.arg("step").toInt(), -1, 1) : 0;
  sensitivity = Clamp_Int(sensitivity + step, -4, 6);
  Apply_Sensitivity();
  Serial.printf("Sensitivity %d: red >= %d, red/green >= %d%%, red/blue >= %d%%, region >= %d pixels, fill >= %.2f. "
                "To keep it, paste:  const int       Sensitivity     = %d;\n",
                sensitivity, min_red_channel, red_over_green, red_over_blue, min_red_pixels, min_fill, sensitivity);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", "Sensitivity " + String(sensitivity) + " (red/green at least " + String(red_over_green) +
                                 "%, region at least " + String(min_red_pixels) + " pixels). Paste Sensitivity = " +
                                 String(sensitivity) + " into the sketch to keep it.");
}

// applies ae_level to the camera. returns false if the camera driver has no exposure-level control
bool Apply_Exposure() {
  sensor_t* sensor = esp_camera_sensor_get();
  if (sensor == nullptr || sensor->set_ae_level == nullptr) return false;
  return sensor->set_ae_level(sensor, ae_level) == 0;
}

// /cam?ae=-1 makes the picture a step darker, /cam?ae=1 a step brighter
void Handle_Cam() {
  if (server.hasArg("ae")) {
    const int step = Clamp_Int(server.arg("ae").toInt(), -1, 1);
    const int previous = ae_level;
    ae_level = Clamp_Int(ae_level + step, -2, 2);
    ae_supported = Apply_Exposure();
    if (!ae_supported) ae_level = previous;
    Serial.printf("Exposure level now %d%s\n", ae_level, ae_supported ? "" : " (camera driver has no exposure-level control)");
  }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", String(ae_supported ? ae_level : 99));
}

const char Web_Page[] PROGMEM = R"rawliteral(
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
    <div class="small">Rule of thumb: brightness roughly 70 to 160 and washed-out pixels under about 5%. Exposure level runs from -2 (darkest) to 2. Once it looks right, put that level in AE_Level in the sketch.</div>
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

        // fetch data after the image so the values match the picture just shown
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

      // wait for the current frame and data request to finish before asking again
      setTimeout(updateFrame, 100);
    }

    updateFrame();
  </script>
</body>
</html>
)rawliteral";

// camera initialisation

void Initialise_Camera() {
  camera_config_t config = {};

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;

  config.pin_d0 = Y2_GPIO_Num;
  config.pin_d1 = Y3_GPIO_Num;
  config.pin_d2 = Y4_GPIO_Num;
  config.pin_d3 = Y5_GPIO_Num;
  config.pin_d4 = Y6_GPIO_Num;
  config.pin_d5 = Y7_GPIO_Num;
  config.pin_d6 = Y8_GPIO_Num;
  config.pin_d7 = Y9_GPIO_Num;

  config.pin_xclk = XCLK_GPIO_Num;
  config.pin_pclk = PCLK_GPIO_Num;
  config.pin_vsync = VSYNC_GPIO_Num;
  config.pin_href = HREF_GPIO_Num;
  config.pin_sccb_sda = SIOD_GPIO_Num;
  config.pin_sccb_scl = SIOC_GPIO_Num;
  config.pin_pwdn = PWDN_GPIO_Num;
  config.pin_reset = Reset_GPIO_Num;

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
    Fatal("camera init failed - check the camera ribbon is clipped in");
  }
  Serial.println("Camera initialised");

  sensor_t* sensor = esp_camera_sensor_get();
  if (sensor != nullptr) {
    if (sensor->set_vflip) sensor->set_vflip(sensor, Cam_VFlip ? 1 : 0);
    if (sensor->set_hmirror) sensor->set_hmirror(sensor, Cam_HMirror ? 1 : 0);
    if (sensor->set_brightness) sensor->set_brightness(sensor, Brightness);
    ae_supported = Apply_Exposure();           // sets the exposure level (ae_level starts as AE_Level)
    if (sensor->set_contrast) sensor->set_contrast(sensor, Contrast);
    if (sensor->set_saturation) sensor->set_saturation(sensor, Saturation);
    if (sensor->set_exposure_ctrl) sensor->set_exposure_ctrl(sensor, Auto_Exposure ? 1 : 0);
    if (sensor->set_gain_ctrl) sensor->set_gain_ctrl(sensor, 1);
    if (sensor->set_whitebal) sensor->set_whitebal(sensor, Auto_White_Balance ? 1 : 0);
    if (sensor->set_awb_gain) sensor->set_awb_gain(sensor, 1);
    if (sensor->set_wb_mode) sensor->set_wb_mode(sensor, WB_Mode);
  }
}

// wi-fi (never blocks the detection)

void Start_Server_Once() {
  if (server_started) return;
  server.begin();
  server_started = true;
  Serial.println("Webserver started");
}

// our own network on a fixed channel. the station side stays switched on (unconnected) so the radio link keeps
// the same interface in every mode
void Start_Own_Network() {
  WiFi.setAutoReconnect(false);
  if (WiFi.getMode() & WIFI_MODE_STA) WiFi.disconnect();
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  WiFi.softAP(Own_Network_Name, Own_Network_Password, Own_Network_Channel);
  ESPNOW_Start();                         // does nothing if it is already running
  ESPNOW_Add_Peer();
  net_state = NET_OWN;
  const String ip = WiFi.softAPIP().toString();
  net_note = "Own network: join " + String(Own_Network_Name) + " (channel " + String(Own_Network_Channel) +
            "), page at http://" + ip + "/";
  Serial.printf("Made network '%s' (password %s, channel %d). Open http://%s/\n",
                Own_Network_Name, Own_Network_Password, Own_Network_Channel, ip.c_str());
  Start_Server_Once();
}

void Start_Network() {
  WiFi.persistent(false);                // don't wear the flash saving Wi-Fi settings
  if (!Use_Hotspot) { Start_Own_Network(); return; }
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  ESPNOW_Start();
  WiFi.begin(WIFI_SSID, WIFI_Password);
  net_state = NET_TRYING;
  net_start_ms = millis();
  net_note = "Wi-Fi: joining " + String(WIFI_SSID) + " ...";
  Serial.printf("Joining Wi-Fi '%s' in the background ...\n", WIFI_SSID);
}

// called from loop(): keeps the channel number up to date, notices when the hotspot was joined, or gives up and makes
// a network of its own
void Service_Network() {
  if (millis() - last_channel_check_ms >= 500) {
    last_channel_check_ms = millis();
    uint8_t ch = 0;
    wifi_second_chan_t second;
    if (esp_wifi_get_channel(&ch, &second) == ESP_OK && ch != radio_channel) {
      radio_channel = ch;
      if (espnow_ready) Serial.printf("Radio link now on channel %d (the motion board follows by itself)\n", ch);
    }
  }

  if (net_state != NET_TRYING) return;

  if (WiFi.status() == WL_CONNECTED) {
    net_state = NET_STATION;
    const String ip = WiFi.localIP().toString();
    net_note = "Wi-Fi: joined " + String(WIFI_SSID) + ", page at http://" + ip + "/";
    Serial.printf("WiFi connected. Open http://%s/\n", ip.c_str());
    Start_Server_Once();
    return;
  }

  if (millis() - net_start_ms > WIFI_Connect_Timeout_ms) {
    if (Fallback_To_Own_Network) {
      Serial.printf("Could not join '%s'.\n", WIFI_SSID);
      Start_Own_Network();
    } else {
      net_state = NET_NONE;
      net_note = "No Wi-Fi (could not join the hotspot)";
      Serial.println("Could not join the Wi-Fi. Detection and the arm link keep running without the page.");
    }
  }
}

// setup and loop

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("Starting Tomato Vision System (wireless arm link)");

  if (Wired_Link_Enabled) Serial1.begin(Link_Baud, SERIAL_8N1, Link_RX_Pin, Link_TX_Pin);

  Initialise_Camera();

  snapshot = (uint8_t*)(psramFound() ? ps_malloc(Total_Pixels * 2) : malloc(Total_Pixels * 2));
  if (snapshot == nullptr) Serial.println("WARNING: no memory for the page picture, the page will not show video");
  Allocate_JPEG_Buffer();

  Apply_Sensitivity();
  Choose_Byte_Order();

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", Web_Page);
  });
  server.on("/capture", HTTP_GET, Handle_Capture);
  server.on("/data", HTTP_GET, Handle_Data);
  server.on("/cam", HTTP_GET, Handle_Cam);
  server.on("/setcut", HTTP_GET, Handle_Set_Cut);
  server.on("/cutsize", HTTP_GET, Handle_Cut_Size);
  server.on("/sens", HTTP_GET, Handle_Sens);

  Start_Network();                        // does not wait: the frame loop below starts straight away
  fps_window_start = millis();
}

void loop() {
  Service_Network();
  if (server_started) server.handleClient();
  Process_Next_Frame(false);
}