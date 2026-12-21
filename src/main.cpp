// ESP32-S3 CAM (N16R8, OV3660) camera  -  v2
//  - live view on a 3.2" ILI9341 (320x240) display
//  - photo button (GPIO 1): photo -> /photos/IMG_xxxx.jpg  (with rotation tag from the MPU6050)
//  - video button (GPIO 41): start/stop video -> /videos/VID_xxxx.avi
//  - HOLD the video button 1.5 s: switch between Camera and Gallery
//  - Gallery: photo button = next, video button = previous,
//             hold photo button on a video = play it (press any button to stop)
//
// Built-in SD slot (SD_MMC 1-bit): CLK 39, CMD 38, D0 40
// MPU6050 tilt sensor: SDA -> GPIO 2, SCL -> GPIO 42

#include <Arduino.h>
#include <Wire.h>
#include <vector>
#include <algorithm>
#include "esp_camera.h"
#include "FS.h"
#include "SD_MMC.h"
#include <Preferences.h>

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

// ------------------------------------------------------------
// Settings you may want to change
// ------------------------------------------------------------
#define LIVE_FRAMESIZE   FRAMESIZE_QVGA   // 320x240: live view + video
#define PHOTO_FRAMESIZE  FRAMESIZE_UXGA   // 1600x1200 photos
#define LIVE_QUALITY     12               // JPEG quality, lower number = better
#define PHOTO_QUALITY    10
#define CAM_VFLIP        1
#define CAM_HMIRROR      0
#define SCREEN_ROTATION  1
#define MAX_VIDEO_FRAMES 18000
#define LONG_PRESS_MS    1500

// MPU6050 axis fixes (change these if the TOP/LEFT/RIGHT/BOTTOM label is wrong)
#define MPU_SWAP_XY      0
#define MPU_INVERT_X     0
#define MPU_INVERT_Y     0
#define SHOW_ORIENTATION 1   // small label in the top-right corner of the live view

// ------------------------------------------------------------
// Pins
// ------------------------------------------------------------
#define TFT_MOSI_PIN 47
#define TFT_SCLK_PIN 48
#define TFT_DC_PIN   14
#define TFT_RST_PIN  3
#define BTN_PHOTO    1
#define BTN_REC      41
#define MPU_SDA_PIN  2
#define MPU_SCL_PIN  42
#define MPU_ADDR     0x68

#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM  4
#define SIOC_GPIO_NUM  5
#define Y9_GPIO_NUM    16
#define Y8_GPIO_NUM    17
#define Y7_GPIO_NUM    18
#define Y6_GPIO_NUM    12
#define Y5_GPIO_NUM    10
#define Y4_GPIO_NUM    8
#define Y3_GPIO_NUM    9
#define Y2_GPIO_NUM    11
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM  7
#define PCLK_GPIO_NUM  13

#define SD_CLK_PIN 39
#define SD_CMD_PIN 38
#define SD_D0_PIN  40

// ------------------------------------------------------------
// Display driver (LovyanGFX)
// ------------------------------------------------------------
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ILI9341 _panel;
  lgfx::Bus_SPI _bus;

 public:
  LGFX() {
    {
      auto cfg = _bus.config();
      cfg.spi_host = SPI2_HOST;
      cfg.spi_mode = 0;
      cfg.freq_write = 40000000;
      cfg.freq_read = 16000000;
      cfg.spi_3wire = true;
      cfg.use_lock = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = TFT_SCLK_PIN;
      cfg.pin_mosi = TFT_MOSI_PIN;
      cfg.pin_miso = -1;
      cfg.pin_dc = TFT_DC_PIN;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs = -1;
      cfg.pin_rst = TFT_RST_PIN;
      cfg.pin_busy = -1;
      cfg.panel_width = 240;
      cfg.panel_height = 320;
      cfg.offset_x = 0;
      cfg.offset_y = 0;
      cfg.offset_rotation = 0;
      cfg.dummy_read_pixel = 8;
      cfg.dummy_read_bits = 1;
      cfg.readable = false;
      cfg.invert = false;
      cfg.rgb_order = false;
      cfg.dlen_16bit = false;
      cfg.bus_shared = false;
      _panel.config(cfg);
    }
    setPanel(&_panel);
  }
};

static LGFX lcd;
static Preferences prefs;

static bool sdOk = false;
static uint32_t photoNo = 0;
static uint32_t videoNo = 0;

static String toastText = "";
static uint32_t toastUntil = 0;

static void toast(const String &s, uint32_t ms = 2000) {
  toastText = s;
  toastUntil = millis() + ms;
  Serial.println(s);
}

// ------------------------------------------------------------
// Tilt sensor (MPU6050) -> which edge of the board points up
// ------------------------------------------------------------
enum UpEdge { UP_TOP = 0, UP_RIGHT, UP_LEFT, UP_BOTTOM };
static UpEdge upEdge = UP_TOP;
static bool mpuOk = false;

static bool mpuInit() {
  Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN, 400000);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);  // power management: wake up
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);  // accel range +-2g
  Wire.write(0x00);
  Wire.endTransmission();
  return true;
}

static bool mpuReadAccel(float &x, float &y, float &z) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;
  uint8_t b[6];
  for (int i = 0; i < 6; i++) b[i] = Wire.read();
  int16_t rx = (int16_t)((b[0] << 8) | b[1]);
  int16_t ry = (int16_t)((b[2] << 8) | b[3]);
  int16_t rz = (int16_t)((b[4] << 8) | b[5]);
  x = rx / 16384.0f;
  y = ry / 16384.0f;
  z = rz / 16384.0f;
  return true;
}

static void updateOrientation(bool force = false) {
  if (!mpuOk) return;
  static uint32_t last = 0;
  if (!force && millis() - last < 150) return;
  last = millis();

  float ax, ay, az;
  if (!mpuReadAccel(ax, ay, az)) return;
#if MPU_SWAP_XY
  float t = ax;
  ax = ay;
  ay = t;
#endif
#if MPU_INVERT_X
  ax = -ax;
#endif
#if MPU_INVERT_Y
  ay = -ay;
#endif
  // At rest the sensor reads +1 g toward "up".
  float mag = sqrtf(ax * ax + ay * ay);
  if (mag < 0.6f) return;  // board is lying flat: keep the last orientation

  UpEdge n;
  if (fabsf(ay) >= fabsf(ax)) n = (ay > 0) ? UP_TOP : UP_BOTTOM;
  else n = (ax > 0) ? UP_RIGHT : UP_LEFT;

  static UpEdge pending = UP_TOP;
  static int cnt = 0;
  if (force) {
    upEdge = n;
    pending = n;
    cnt = 0;
    return;
  }
  if (n == pending) {
    if (++cnt >= 2) upEdge = n;
  } else {
    pending = n;
    cnt = 0;
  }
}

static int exifValue() {
  switch (upEdge) {
    case UP_TOP:    return 1;
    case UP_RIGHT:  return 8;  // rotate 90 deg counter-clockwise to show upright
    case UP_LEFT:   return 6;  // rotate 90 deg clockwise to show upright
    case UP_BOTTOM: return 3;
  }
  return 1;
}

static const char *upEdgeName() {
  switch (upEdge) {
    case UP_TOP:    return "TOP";
    case UP_RIGHT:  return "RIGHT";
    case UP_LEFT:   return "LEFT";
    case UP_BOTTOM: return "BOTTOM";
  }
  return "";
}

// ------------------------------------------------------------
// Save a JPEG, adding an EXIF rotation tag when needed
// ------------------------------------------------------------
static bool saveJpeg(const char *path, const uint8_t *buf, size_t len, int orient) {
  File f = SD_MMC.open(path, FILE_WRITE);
  if (!f) return false;
  bool ok = true;
  if (orient != 1 && len > 2 && buf[0] == 0xFF && buf[1] == 0xD8) {
    uint8_t hdr[38] = {
        0xFF, 0xD8,                          // SOI
        0xFF, 0xE1, 0x00, 0x22,              // APP1, length 34
        'E', 'x', 'i', 'f', 0x00, 0x00,      // "Exif"
        'M', 'M', 0x00, 0x2A, 0x00, 0x00, 0x00, 0x08,  // TIFF header (big endian)
        0x00, 0x01,                          // one entry
        0x01, 0x12, 0x00, 0x03, 0x00, 0x00, 0x00, 0x01,  // Orientation, SHORT, count 1
        0x00, (uint8_t)orient, 0x00, 0x00,   // value
        0x00, 0x00, 0x00, 0x00};             // no next IFD
    ok = ok && (f.write(hdr, sizeof(hdr)) == sizeof(hdr));
    ok = ok && (f.write(buf + 2, len - 2) == len - 2);
  } else {
    ok = (f.write(buf, len) == len);
  }
  f.close();
  return ok;
}

// ------------------------------------------------------------
// AVI (MJPEG) writer
// ------------------------------------------------------------
static File aviFile;
static bool recording = false;
static uint32_t recFrames = 0;
static uint32_t recMoviBytes = 0;
static uint32_t recStartMs = 0;
static uint32_t recMaxFrame = 0;
static uint32_t *idxOff = nullptr;
static uint32_t *idxSize = nullptr;
static uint16_t recW = 0, recH = 0;
static char recName[40];

static void put32(uint8_t *b, size_t &p, uint32_t v) {
  b[p++] = v & 0xFF;
  b[p++] = (v >> 8) & 0xFF;
  b[p++] = (v >> 16) & 0xFF;
  b[p++] = (v >> 24) & 0xFF;
}
static void put16(uint8_t *b, size_t &p, uint16_t v) {
  b[p++] = v & 0xFF;
  b[p++] = (v >> 8) & 0xFF;
}
static void putTag(uint8_t *b, size_t &p, const char *t) {
  memcpy(b + p, t, 4);
  p += 4;
}

static void buildAviHeader(uint8_t *b, uint32_t fileSize, uint32_t frames, float fps,
                           uint32_t maxFrame, uint16_t w, uint16_t h, uint32_t moviBytes) {
  size_t p = 0;
  memset(b, 0, 224);
  putTag(b, p, "RIFF");
  put32(b, p, fileSize - 8);
  putTag(b, p, "AVI ");

  putTag(b, p, "LIST");
  put32(b, p, 192);
  putTag(b, p, "hdrl");

  putTag(b, p, "avih");
  put32(b, p, 56);
  put32(b, p, (uint32_t)(1000000.0f / fps));
  put32(b, p, (uint32_t)(maxFrame * fps));
  put32(b, p, 0);
  put32(b, p, 0x10);
  put32(b, p, frames);
  put32(b, p, 0);
  put32(b, p, 1);
  put32(b, p, maxFrame);
  put32(b, p, w);
  put32(b, p, h);
  put32(b, p, 0);
  put32(b, p, 0);
  put32(b, p, 0);
  put32(b, p, 0);

  putTag(b, p, "LIST");
  put32(b, p, 116);
  putTag(b, p, "strl");

  putTag(b, p, "strh");
  put32(b, p, 56);
  putTag(b, p, "vids");
  putTag(b, p, "MJPG");
  put32(b, p, 0);
  put16(b, p, 0);
  put16(b, p, 0);
  put32(b, p, 0);
  put32(b, p, 1000);
  put32(b, p, (uint32_t)(fps * 1000.0f));
  put32(b, p, 0);
  put32(b, p, frames);
  put32(b, p, maxFrame);
  put32(b, p, 0xFFFFFFFF);
  put32(b, p, 0);
  put16(b, p, 0);
  put16(b, p, 0);
  put16(b, p, w);
  put16(b, p, h);

  putTag(b, p, "strf");
  put32(b, p, 40);
  put32(b, p, 40);
  put32(b, p, w);
  put32(b, p, h);
  put16(b, p, 1);
  put16(b, p, 24);
  putTag(b, p, "MJPG");
  put32(b, p, (uint32_t)w * h * 3);
  put32(b, p, 0);
  put32(b, p, 0);
  put32(b, p, 0);
  put32(b, p, 0);

  putTag(b, p, "LIST");
  put32(b, p, 4 + moviBytes);
  putTag(b, p, "movi");
}

static bool startRecording() {
  if (!sdOk) {
    toast("No SD card");
    return false;
  }
  idxOff = (uint32_t *)ps_malloc(MAX_VIDEO_FRAMES * sizeof(uint32_t));
  idxSize = (uint32_t *)ps_malloc(MAX_VIDEO_FRAMES * sizeof(uint32_t));
  if (!idxOff || !idxSize) {
    toast("Out of memory");
    free(idxOff);
    free(idxSize);
    idxOff = idxSize = nullptr;
    return false;
  }
  videoNo++;
  prefs.putUInt("v", videoNo);
  snprintf(recName, sizeof(recName), "/videos/VID_%04u.avi", (unsigned)videoNo);
  aviFile = SD_MMC.open(recName, FILE_WRITE);
  if (!aviFile) {
    toast("Cannot create video file");
    free(idxOff);
    free(idxSize);
    idxOff = idxSize = nullptr;
    return false;
  }
  uint8_t zeros[224] = {0};
  aviFile.write(zeros, 224);
  recFrames = 0;
  recMoviBytes = 0;
  recMaxFrame = 0;
  recW = recH = 0;
  recStartMs = millis();
  recording = true;
  return true;
}

static void stopRecording() {
  if (!recording) return;
  recording = false;

  if (recFrames == 0) {
    aviFile.close();
    SD_MMC.remove(recName);
    free(idxOff);
    free(idxSize);
    idxOff = idxSize = nullptr;
    toast("Video empty, removed");
    return;
  }

  uint32_t ms = millis() - recStartMs;
  float fps = (ms > 0) ? (recFrames * 1000.0f / ms) : 15.0f;
  if (fps < 1.0f) fps = 1.0f;

  uint8_t tag[8] = {'i', 'd', 'x', '1', 0, 0, 0, 0};
  uint32_t isz = recFrames * 16;
  tag[4] = isz & 0xFF;
  tag[5] = (isz >> 8) & 0xFF;
  tag[6] = (isz >> 16) & 0xFF;
  tag[7] = (isz >> 24) & 0xFF;
  aviFile.write(tag, 8);

  uint8_t buf[512];
  size_t bp = 0;
  for (uint32_t i = 0; i < recFrames; i++) {
    size_t q = bp;
    putTag(buf, q, "00dc");
    put32(buf, q, 0x10);
    put32(buf, q, idxOff[i]);
    put32(buf, q, idxSize[i]);
    bp += 16;
    if (bp >= sizeof(buf)) {
      aviFile.write(buf, bp);
      bp = 0;
    }
  }
  if (bp) aviFile.write(buf, bp);

  uint32_t fsize = aviFile.position();
  uint8_t hdr[224];
  buildAviHeader(hdr, fsize, recFrames, fps, recMaxFrame, recW, recH, recMoviBytes);
  aviFile.seek(0);
  aviFile.write(hdr, 224);
  aviFile.close();

  free(idxOff);
  free(idxSize);
  idxOff = idxSize = nullptr;

  toast(String("Saved ") + (recName + 8) + " " + String(fps, 1) + "fps", 3000);
}

static void recordFrame(camera_fb_t *fb) {
  if (recFrames >= MAX_VIDEO_FRAMES) {
    stopRecording();
    return;
  }
  if (recFrames == 0) {
    recW = fb->width;
    recH = fb->height;
  }
  uint32_t pos = aviFile.position();
  uint32_t len = fb->len;
  uint8_t h[8] = {'0', '0', 'd', 'c',
                  (uint8_t)(len & 0xFF), (uint8_t)((len >> 8) & 0xFF),
                  (uint8_t)((len >> 16) & 0xFF), (uint8_t)((len >> 24) & 0xFF)};
  size_t w1 = aviFile.write(h, 8);
  size_t w2 = aviFile.write(fb->buf, len);
  uint32_t pad = len & 1;
  if (pad) {
    uint8_t z = 0;
    aviFile.write(&z, 1);
  }
  if (w1 != 8 || w2 != len) {
    toast("SD write error", 3000);
    stopRecording();
    return;
  }
  idxOff[recFrames] = pos - 220;
  idxSize[recFrames] = len;
  recFrames++;
  recMoviBytes += 8 + len + pad;
  if (len > recMaxFrame) recMaxFrame = len;
}

// ------------------------------------------------------------
// Camera + SD setup
// ------------------------------------------------------------
static bool initCamera() {
  camera_config_t cfg = {};
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.ledc_timer = LEDC_TIMER_0;
  cfg.pin_d0 = Y2_GPIO_NUM;
  cfg.pin_d1 = Y3_GPIO_NUM;
  cfg.pin_d2 = Y4_GPIO_NUM;
  cfg.pin_d3 = Y5_GPIO_NUM;
  cfg.pin_d4 = Y6_GPIO_NUM;
  cfg.pin_d5 = Y7_GPIO_NUM;
  cfg.pin_d6 = Y8_GPIO_NUM;
  cfg.pin_d7 = Y9_GPIO_NUM;
  cfg.pin_xclk = XCLK_GPIO_NUM;
  cfg.pin_pclk = PCLK_GPIO_NUM;
  cfg.pin_vsync = VSYNC_GPIO_NUM;
  cfg.pin_href = HREF_GPIO_NUM;
  cfg.pin_sccb_sda = SIOD_GPIO_NUM;
  cfg.pin_sccb_scl = SIOC_GPIO_NUM;
  cfg.pin_pwdn = PWDN_GPIO_NUM;
  cfg.pin_reset = RESET_GPIO_NUM;
  cfg.xclk_freq_hz = 20000000;
  cfg.pixel_format = PIXFORMAT_JPEG;
  cfg.frame_size = PHOTO_FRAMESIZE;
  cfg.jpeg_quality = LIVE_QUALITY;
  cfg.fb_count = 2;
  cfg.fb_location = CAMERA_FB_IN_PSRAM;
  cfg.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&cfg);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed 0x%x\n", err);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s->id.PID == OV3660_PID) {
    s->set_brightness(s, 1);
    s->set_saturation(s, -2);
  }
  s->set_vflip(s, CAM_VFLIP);
  s->set_hmirror(s, CAM_HMIRROR);
  s->set_framesize(s, LIVE_FRAMESIZE);
  s->set_quality(s, LIVE_QUALITY);
  return true;
}

static bool initSD() {
  SD_MMC.setPins(SD_CLK_PIN, SD_CMD_PIN, SD_D0_PIN);
  if (!SD_MMC.begin("/sdcard", true)) {
    Serial.println("SD mount failed");
    return false;
  }
  if (SD_MMC.cardType() == CARD_NONE) {
    Serial.println("No SD card");
    return false;
  }
  if (!SD_MMC.exists("/photos")) SD_MMC.mkdir("/photos");
  if (!SD_MMC.exists("/videos")) SD_MMC.mkdir("/videos");
  return true;
}

// ------------------------------------------------------------
// Photo
// ------------------------------------------------------------
static void flushFrames(int n) {
  for (int i = 0; i < n; i++) {
    camera_fb_t *t = esp_camera_fb_get();
    if (t) esp_camera_fb_return(t);
  }
}

static void takePhoto() {
  if (!sdOk) {
    toast("No SD card");
    return;
  }
  updateOrientation(true);  // read the tilt right now
  int orient = exifValue();

  sensor_t *s = esp_camera_sensor_get();
  s->set_framesize(s, PHOTO_FRAMESIZE);
  s->set_quality(s, PHOTO_QUALITY);
  delay(200);
  flushFrames(2);

  camera_fb_t *fb = esp_camera_fb_get();
  bool ok = false;
  char path[40] = "";
  if (fb) {
    photoNo++;
    prefs.putUInt("p", photoNo);
    snprintf(path, sizeof(path), "/photos/IMG_%04u.jpg", (unsigned)photoNo);
    ok = saveJpeg(path, fb->buf, fb->len, orient);
    esp_camera_fb_return(fb);
  }

  s->set_framesize(s, LIVE_FRAMESIZE);
  s->set_quality(s, LIVE_QUALITY);
  delay(100);
  flushFrames(2);

  if (ok) toast(String("Saved ") + (path + 8));
  else toast("Photo failed", 3000);
}

// ------------------------------------------------------------
// Gallery
// ------------------------------------------------------------
enum Mode { MODE_CAMERA, MODE_GALLERY };
static Mode mode = MODE_CAMERA;
static std::vector<String> gFiles;
static int gIndex = 0;
static bool gDirty = true;

static void addDir(const char *dir, const char *ext) {
  File d = SD_MMC.open(dir);
  if (!d || !d.isDirectory()) return;
  std::vector<String> tmp;
  File f = d.openNextFile();
  while (f) {
    if (!f.isDirectory()) {
      String n = f.name();
      int sl = n.lastIndexOf('/');
      if (sl >= 0) n = n.substring(sl + 1);
      if (n.endsWith(ext) && !n.startsWith(".")) tmp.push_back(String(dir) + "/" + n);
    }
    f.close();
    f = d.openNextFile();
  }
  d.close();
  std::sort(tmp.begin(), tmp.end(), [](const String &a, const String &b) { return a < b; });
  for (auto &s : tmp) gFiles.push_back(s);
}

static void buildGalleryList() {
  gFiles.clear();
  addDir("/photos", ".jpg");
  addDir("/videos", ".avi");
}

static uint8_t *loadFile(const String &path, size_t &len, size_t maxLen = 1500000) {
  File f = SD_MMC.open(path.c_str(), FILE_READ);
  if (!f) return nullptr;
  len = f.size();
  if (len == 0 || len > maxLen) {
    f.close();
    return nullptr;
  }
  uint8_t *b = (uint8_t *)ps_malloc(len);
  if (!b) {
    f.close();
    return nullptr;
  }
  size_t r = f.read(b, len);
  f.close();
  if (r != len) {
    free(b);
    return nullptr;
  }
  return b;
}

// Reads the width/height of a JPEG from its header
static bool jpegSize(const uint8_t *b, size_t len, int &w, int &h) {
  size_t i = 2;
  while (i + 9 < len) {
    if (b[i] != 0xFF) {
      i++;
      continue;
    }
    uint8_t m = b[i + 1];
    if (m == 0xFF) {
      i++;
      continue;
    }
    if (m == 0xD8 || m == 0x01 || (m >= 0xD0 && m <= 0xD7)) {
      i += 2;
      continue;
    }
    uint16_t seg = (uint16_t)((b[i + 2] << 8) | b[i + 3]);
    if (m >= 0xC0 && m <= 0xCF && m != 0xC4 && m != 0xC8 && m != 0xCC) {
      h = (b[i + 5] << 8) | b[i + 6];
      w = (b[i + 7] << 8) | b[i + 8];
      return true;
    }
    i += 2 + seg;
  }
  return false;
}

// Draws a JPEG scaled to fit the 320x240 screen, centered
static void drawJpegFit(const uint8_t *b, size_t len) {
  int w = 320, h = 240;
  jpegSize(b, len, w, h);
  if (w <= 0 || h <= 0) {
    w = 320;
    h = 240;
  }
  float sc = min(320.0f / w, 240.0f / h);
  int x = (int)((320 - w * sc) / 2);
  int y = (int)((240 - h * sc) / 2);
  lcd.drawJpg(b, len, x, y, 0, 0, 0, 0, sc, sc);
}

static void drawBottomBar(const String &text) {
  lcd.fillRect(0, 216, 320, 24, TFT_BLACK);
  lcd.setTextSize(2);
  lcd.setTextColor(TFT_WHITE, TFT_BLACK);
  lcd.setCursor(4, 220);
  lcd.print(text);
}

static void drawGalleryItem() {
  lcd.fillScreen(TFT_BLACK);
  lcd.setTextSize(2);
  lcd.setTextColor(TFT_WHITE, TFT_BLACK);
  if (gFiles.empty()) {
    lcd.setCursor(20, 100);
    lcd.print("No photos or videos");
    lcd.setCursor(20, 130);
    lcd.print("Hold REC btn: camera");
    return;
  }
  String p = gFiles[gIndex];
  bool isVideo = p.endsWith(".avi");
  String name = p.substring(p.lastIndexOf('/') + 1);

  if (!isVideo) {
    size_t len = 0;
    uint8_t *b = loadFile(p, len);
    if (b) {
      drawJpegFit(b, len);
      free(b);
    } else {
      lcd.setCursor(20, 100);
      lcd.print("Cannot open file");
    }
  } else {
    File f = SD_MMC.open(p.c_str(), FILE_READ);
    if (f) {
      f.seek(224);
      uint8_t h[8];
      if (f.read(h, 8) == 8 && h[0] == '0' && h[1] == '0') {
        uint32_t n = h[4] | (h[5] << 8) | ((uint32_t)h[6] << 16) | ((uint32_t)h[7] << 24);
        if (n > 0 && n < 200000) {
          uint8_t *b = (uint8_t *)ps_malloc(n);
          if (b) {
            if (f.read(b, n) == n) drawJpegFit(b, n);
            free(b);
          }
        }
      }
      f.close();
    }
    lcd.setTextSize(2);
    lcd.setTextColor(TFT_YELLOW, TFT_BLACK);
    lcd.setCursor(4, 4);
    lcd.print("VIDEO - hold PHOTO btn");
  }
  drawBottomBar(String(gIndex + 1) + "/" + String((int)gFiles.size()) + " " + name);
}

static void playVideo(const String &p) {
  File f = SD_MMC.open(p.c_str(), FILE_READ);
  if (!f) return;
  uint8_t hdr[224];
  if (f.read(hdr, 224) != 224) {
    f.close();
    return;
  }
  uint32_t us = hdr[32] | (hdr[33] << 8) | ((uint32_t)hdr[34] << 16) | ((uint32_t)hdr[35] << 24);
  if (us < 10000 || us > 1000000) us = 66666;

  const size_t BUFSZ = 200000;
  uint8_t *b = (uint8_t *)ps_malloc(BUFSZ);
  if (!b) {
    f.close();
    return;
  }
  lcd.fillScreen(TFT_BLACK);
  uint32_t next = millis();
  while (true) {
    uint8_t h[8];
    if (f.read(h, 8) != 8) break;
    if (!(h[0] == '0' && h[1] == '0' && h[2] == 'd' && h[3] == 'c')) break;
    uint32_t n = h[4] | (h[5] << 8) | ((uint32_t)h[6] << 16) | ((uint32_t)h[7] << 24);
    if (n == 0 || n > BUFSZ) break;
    if (f.read(b, n) != n) break;
    if (n & 1) f.seek(f.position() + 1);
    drawJpegFit(b, n);

    if (digitalRead(BTN_PHOTO) == LOW || digitalRead(BTN_REC) == LOW) break;
    next += us / 1000;
    int32_t d = (int32_t)(next - millis());
    if (d > 0) delay(d);
    else next = millis();
  }
  free(b);
  f.close();
  // wait until the buttons are released
  while (digitalRead(BTN_PHOTO) == LOW || digitalRead(BTN_REC) == LOW) delay(10);
  delay(100);
}

// ------------------------------------------------------------
// Buttons
// ------------------------------------------------------------
struct Btn {
  int pin;
  bool down;
  uint32_t t0;
  bool longFired;
};
static Btn bPhoto = {BTN_PHOTO, false, 0, false};
static Btn bRec = {BTN_REC, false, 0, false};

// 0 = nothing, 1 = short press (fires on release), 2 = long press (fires while held)
static int pollBtn(Btn &b) {
  bool low = digitalRead(b.pin) == LOW;
  uint32_t now = millis();
  if (low && !b.down) {
    b.down = true;
    b.t0 = now;
    b.longFired = false;
    return 0;
  }
  if (low && b.down) {
    if (!b.longFired && now - b.t0 >= LONG_PRESS_MS) {
      b.longFired = true;
      return 2;
    }
    return 0;
  }
  if (!low && b.down) {
    b.down = false;
    if (!b.longFired && now - b.t0 >= 40) return 1;
  }
  return 0;
}

static void toggleMode() {
  if (mode == MODE_CAMERA) {
    if (!sdOk) {
      toast("No SD card");
      return;
    }
    if (recording) stopRecording();
    buildGalleryList();
    gIndex = gFiles.empty() ? 0 : (int)gFiles.size() - 1;  // newest first
    gDirty = true;
    mode = MODE_GALLERY;
  } else {
    mode = MODE_CAMERA;
    lcd.fillScreen(TFT_BLACK);
  }
}

static void handleButtons() {
  int a = pollBtn(bPhoto);
  int b = pollBtn(bRec);

  if (b == 2) {
    toggleMode();
    return;
  }
  if (mode == MODE_CAMERA) {
    if (a == 1) {
      if (recording) toast("Stop video first");
      else takePhoto();
    }
    if (b == 1) {
      if (recording) stopRecording();
      else startRecording();
    }
  } else {
    int n = (int)gFiles.size();
    if (a == 1 && n > 0) {
      gIndex = (gIndex + 1) % n;
      gDirty = true;
    }
    if (b == 1 && n > 0) {
      gIndex = (gIndex + n - 1) % n;
      gDirty = true;
    }
    if (a == 2 && n > 0 && gFiles[gIndex].endsWith(".avi")) {
      playVideo(gFiles[gIndex]);
      bPhoto.down = false;
      bRec.down = false;
      gDirty = true;
    }
  }
}

// ------------------------------------------------------------
// Live view overlay
// ------------------------------------------------------------
static void drawOverlay() {
  lcd.setTextSize(2);
  lcd.setTextColor(TFT_WHITE, TFT_BLACK);
  if (recording) {
    lcd.fillCircle(14, 14, 7, TFT_RED);
    uint32_t sec = (millis() - recStartMs) / 1000;
    lcd.setCursor(28, 6);
    char t[16];
    snprintf(t, sizeof(t), "%02u:%02u", (unsigned)(sec / 60), (unsigned)(sec % 60));
    lcd.print(t);
  }
#if SHOW_ORIENTATION
  if (mpuOk) {
    lcd.setTextSize(1);
    lcd.setCursor(268, 4);
    lcd.print("UP:");
    lcd.print(upEdgeName());
  }
#endif
  if (millis() < toastUntil) {
    lcd.setTextSize(2);
    lcd.setCursor(6, 216);
    lcd.print(toastText);
  }
}

// ------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("ESP32-S3 CAM v2 starting");

  pinMode(BTN_PHOTO, INPUT_PULLUP);
  pinMode(BTN_REC, INPUT_PULLUP);

  lcd.init();
  lcd.setRotation(SCREEN_ROTATION);
  lcd.fillScreen(TFT_BLACK);
  lcd.setTextSize(2);
  lcd.setTextColor(TFT_WHITE, TFT_BLACK);
  lcd.setCursor(10, 10);
  lcd.println("Starting...");

  Serial.printf("PSRAM: %s\n", psramFound() ? "yes" : "NO");

  prefs.begin("cam", false);
  photoNo = prefs.getUInt("p", 0);
  videoNo = prefs.getUInt("v", 0);

  bool camOk = initCamera();
  sdOk = initSD();
  mpuOk = mpuInit();
  if (mpuOk) updateOrientation(true);

  lcd.setCursor(10, 40);
  lcd.println(camOk ? "Camera OK" : "CAMERA FAILED");
  lcd.setCursor(10, 70);
  lcd.println(sdOk ? "SD OK" : "NO SD CARD");
  lcd.setCursor(10, 100);
  lcd.println(mpuOk ? "TILT SENSOR OK" : "NO TILT SENSOR");
  delay(1500);
  lcd.fillScreen(TFT_BLACK);

  if (!camOk) {
    lcd.setCursor(10, 110);
    lcd.println("Check camera ribbon");
    while (true) delay(1000);
  }
  if (!sdOk) toast("No SD: live view only", 4000);
}

void loop() {
  handleButtons();

  if (mode == MODE_GALLERY) {
    if (gDirty) {
      gDirty = false;
      drawGalleryItem();
    }
    delay(20);
    return;
  }

  updateOrientation();

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    delay(10);
    return;
  }
  if (recording) recordFrame(fb);

  float sc = 320.0f / (float)fb->width;
  lcd.drawJpg(fb->buf, fb->len, 0, 0, 320, 240, 0, 0, sc, sc);
  esp_camera_fb_return(fb);

  drawOverlay();
}
