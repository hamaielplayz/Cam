// ESP32-S3 CAM (N16R8, OV3660) camera
//  - live view on a 3.2" ILI9341 (320x240) display
//  - button 1: take a photo  -> /photos/IMG_xxxx.jpg on the SD card
//  - button 2: start/stop video -> /videos/VID_xxxx.avi on the SD card (MJPEG AVI)
//
// Built-in SD slot (SD_MMC 1-bit): CLK 39, CMD 38, D0 40
// Camera pins: GOOUU / Freenove style ESP32-S3 CAM

#include <Arduino.h>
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
#define CAM_VFLIP        1                // OV3660 is usually upside down; set 0 if wrong
#define CAM_HMIRROR      0                // set 1 if the picture is mirrored
#define SCREEN_ROTATION  1                // 1 or 3 = landscape
#define MAX_VIDEO_FRAMES 18000            // safety limit (about 15-20 minutes)

// ------------------------------------------------------------
// Pins: display + buttons (wire these yourself)
// ------------------------------------------------------------
#define TFT_MOSI_PIN 47
#define TFT_SCLK_PIN 48
#define TFT_DC_PIN   14
#define TFT_RST_PIN  3
// TFT CS -> GND, TFT LED -> 3.3V
#define BTN_PHOTO    1    // other leg to GND
#define BTN_REC      41   // other leg to GND

// ------------------------------------------------------------
// Pins: camera (already wired on the board)
// ------------------------------------------------------------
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

// SD card (built-in slot)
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
      cfg.invert = false;      // if colors look inverted, set true
      cfg.rgb_order = false;   // if red and blue are swapped, set true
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

// Builds the fixed 224-byte AVI header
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
  put32(b, p, (uint32_t)(1000000.0f / fps));  // microseconds per frame
  put32(b, p, (uint32_t)(maxFrame * fps));    // max bytes per second
  put32(b, p, 0);                             // padding
  put32(b, p, 0x10);                          // has index
  put32(b, p, frames);                        // total frames
  put32(b, p, 0);                             // initial frames
  put32(b, p, 1);                             // streams
  put32(b, p, maxFrame);                      // suggested buffer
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
  put32(b, p, 0);                             // flags
  put16(b, p, 0);                             // priority
  put16(b, p, 0);                             // language
  put32(b, p, 0);                             // initial frames
  put32(b, p, 1000);                          // scale
  put32(b, p, (uint32_t)(fps * 1000.0f));     // rate
  put32(b, p, 0);                             // start
  put32(b, p, frames);                        // length
  put32(b, p, maxFrame);                      // suggested buffer
  put32(b, p, 0xFFFFFFFF);                    // quality
  put32(b, p, 0);                             // sample size
  put16(b, p, 0);
  put16(b, p, 0);
  put16(b, p, w);
  put16(b, p, h);

  putTag(b, p, "strf");
  put32(b, p, 40);
  put32(b, p, 40);                            // BITMAPINFOHEADER size
  put32(b, p, w);
  put32(b, p, h);
  put16(b, p, 1);                             // planes
  put16(b, p, 24);                            // bit count
  putTag(b, p, "MJPG");
  put32(b, p, (uint32_t)w * h * 3);
  put32(b, p, 0);
  put32(b, p, 0);
  put32(b, p, 0);
  put32(b, p, 0);

  putTag(b, p, "LIST");
  put32(b, p, 4 + moviBytes);
  putTag(b, p, "movi");
  // p is now 224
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
  aviFile.write(zeros, 224);  // header placeholder, filled in at the end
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

  // idx1 index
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
    put32(buf, q, 0x10);  // key frame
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
  idxOff[recFrames] = pos - 220;  // offset from the 'movi' tag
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
  // Start with the biggest size so the buffers are big enough for photos,
  // then drop to the live size below.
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
  if (!SD_MMC.begin("/sdcard", true)) {  // true = 1-bit mode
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
  sensor_t *s = esp_camera_sensor_get();
  s->set_framesize(s, PHOTO_FRAMESIZE);
  s->set_quality(s, PHOTO_QUALITY);
  delay(200);
  flushFrames(2);

  camera_fb_t *fb = esp_camera_fb_get();
  bool ok = false;
  char path[40];
  if (fb) {
    photoNo++;
    prefs.putUInt("p", photoNo);
    snprintf(path, sizeof(path), "/photos/IMG_%04u.jpg", (unsigned)photoNo);
    File f = SD_MMC.open(path, FILE_WRITE);
    if (f) {
      ok = (f.write(fb->buf, fb->len) == fb->len);
      f.close();
    }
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
// UI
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
  if (millis() < toastUntil) {
    lcd.setCursor(6, 216);
    lcd.print(toastText);
  }
}

static uint32_t lastPhotoBtn = 0, lastRecBtn = 0;

static bool pressed(int pin, uint32_t &last) {
  if (digitalRead(pin) == LOW && millis() - last > 400) {
    last = millis();
    return true;
  }
  return false;
}

static void handleButtons() {
  if (pressed(BTN_PHOTO, lastPhotoBtn)) {
    if (recording) toast("Stop video first");
    else takePhoto();
  }
  if (pressed(BTN_REC, lastRecBtn)) {
    if (recording) stopRecording();
    else startRecording();
  }
}

// ------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("ESP32-S3 CAM starting");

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

  lcd.setCursor(10, 40);
  lcd.println(camOk ? "Camera OK" : "CAMERA FAILED");
  lcd.setCursor(10, 70);
  lcd.println(sdOk ? "SD OK" : "NO SD CARD");
  delay(1200);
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
