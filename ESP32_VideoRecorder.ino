/*
  ESP32-CAM Video Recorder

  AI-Thinker ESP32-CAM + 2.8" ILI9341 SPI display (320x240) with XPT2046 touch.
  Shows live video on the display. Tap REC to record a video to the onboard microSD card, tap STOP
  to end it. Videos are recorded at the camera's maximum resolution (1600x1200 on the OV2640)
  unless a smaller size is chosen on the Setup screen (smaller = more frames per second). Each recording is
  saved to a new file, /Videos/Video_001.mov, Video_002.mov, ... (Motion-JPEG in a QuickTime
  .mov file; plays in VLC, QuickTime, ffmpeg, and most editors).

  Controls:
    REC   (live video)           or type r  = start recording
    STOP  (while recording)      or type s  = stop recording and save the file
    Setup (live video)                      = video size, JPEG quality, brightness, contrast,
                                              touch calibration
    type c in the Serial Monitor            = touch calibration

  Touch calibration, video size, JPEG quality, brightness, contrast, and the file counter are
  saved in EEPROM.

  Frame rate: while recording, the camera fills a queue of frame buffers in PSRAM, so it keeps
  capturing while the SD card is busy (cards pause now and then). The Serial Monitor shows where
  the time goes (camera wait vs. SD write) every 2 seconds, and the summary after STOP shows the
  camera's frame rate and how many frames were dropped.

  IMPORTANT: the microSD slot and the display share GPIO 2, 14, and 15 (see the SD card section),
  so they can't both be used at the same time. While recording, the card stays mounted and the
  screen keeps showing the last preview frame with the REC / STOP controls on top. The STOP button
  is still read: the sketch briefly borrows the card's clock pin to talk to the touch controller
  between frames (see "Touch while recording").

  Hardware (same wiring as the ESP32_VideoCamera project)
    Camera   AI-Thinker ESP32-CAM (OV2640)
    Display  2.8" ILI9341 SPI TFT with XPT2046 touch
*/

// ===========================
// Includes
// ===========================
// Libraries to install (Arduino IDE: Tools > Manage Libraries):
//   Adafruit GFX Library        https://github.com/adafruit/Adafruit-GFX-Library
//   Adafruit BusIO              https://github.com/adafruit/Adafruit_BusIO  (needed by Adafruit GFX)
//   Adafruit ILI9341            https://github.com/adafruit/Adafruit_ILI9341
//   TJpg_Decoder (Bodmer)       https://github.com/Bodmer/TJpg_Decoder  (draws camera JPEGs)
//   XPT2046_Touchscreen         https://github.com/PaulStoffregen/XPT2046_Touchscreen
// Included with the ESP32 board package (https://github.com/espressif/arduino-esp32, 3.x):
//   esp_camera, SPI, EEPROM, SD_MMC
#include <Arduino.h>
#include "esp_camera.h"
#include <SPI.h>
#include <EEPROM.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <TJpg_Decoder.h>
#include <XPT2046_Touchscreen.h>
#include "SD_MMC.h"
#include "soc/io_mux_reg.h"     // direct pin control for "Touch while recording"
#include "soc/gpio_reg.h"
#include "soc/gpio_sig_map.h"
#include <Fonts/FreeSans18pt7b.h>  // fonts that ship with Adafruit_GFX
#include <Fonts/FreeSans12pt7b.h>
#include <Fonts/FreeSans9pt7b.h>
#include "board_config.h"          // camera model and pins
#include "MovWriter.h"             // writes the .mov video files

#define VIDEO_RECORDER_VERSION "1.08"

// ===========================
// Defines
// ===========================

// 2.8" ILI9341 SPI display (320x240), same pins as the ESP32_VideoCamera project
// VCC -> 5V, GND -> GND, LED -> 3.3V, RESET -> 3.3V, SDO(MISO) -> not connected
// Touch (XPT2046) shares SCK/MOSI: T_CLK -> 14, T_DIN -> 13, T_DO -> 4, T_CS -> 12, T_IRQ -> not connected
#define TFT_SCK    14
#define TFT_MOSI   13
#define TFT_CS     15
#define TFT_DC     2
#define TOUCH_MISO 4   // T_DO
#define TOUCH_CS   12  // T_CS

// Touch calibration: crosshairs are drawn this far in from the corners
#define CAL_MARGIN 20

// Touch pressure needed to count as a press (same as the XPT2046 library)
#define TOUCH_Z_THRESHOLD 400

// Videos: VIDEO_FOLDER/Video_001.mov, Video_002.mov, ... never overwriting existing files
#define VIDEO_FOLDER "/Videos"
#define VIDEO_PREFIX "Video_"
#define VIDEO_EXT    ".mov"

// Recording limits
#define MAX_VIDEO_FRAMES 100000                     // frame index size (8 bytes each, in PSRAM)
#define MAX_VIDEO_BYTES  3900000000ULL              // FAT32 files must stay under 4 GB
#define MIN_FREE_BYTES   (10ULL * 1024 * 1024)      // don't start recording with less free space
#define SD_RESERVE_BYTES (2ULL * 1024 * 1024)       // stop this far before the card is full
#define TOUCH_POLL_MS    150                        // how often STOP is checked while recording

// Live preview size (fast, fills the 320x240 screen). Videos use the size chosen in Setup.
#define PREVIEW_FRAMESIZE FRAMESIZE_QVGA
#define PREVIEW_JPEG_QUALITY 12    // preview only; the Quality setting is for videos
#define CAMERA_STALL_MS      3000  // no frames for this long = camera stuck: restart / stop

// Frame queue: the camera runs all the time with as many frame buffers as fit in PSRAM (up to
// CAM_MAX_FB), each big enough for the camera's maximum resolution, handed out oldest first.
// While recording, frames captured while the SD card is busy wait in the queue instead of being
// lost. The live preview just skips ahead to the newest frame.
#define CAM_MAX_FB        24            // most frame buffers in the queue
#define CAM_PSRAM_RESERVE (256 * 1024)  // PSRAM left free when sizing the queue

// EEPROM (ESP32: emulated in flash)
#define EEPROM_SIZE    64
#define SETTINGS_MAGIC 0x43455256UL  // "VREC"

// UI color theme (RGB565)
#define RGB565(r, g, b) ((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3))
#define COL_BG      RGB565(12, 16, 28)     // near-black navy background
#define COL_PANEL   RGB565(30, 38, 58)     // buttons / panels
#define COL_LINE    RGB565(55, 65, 90)     // divider lines
#define COL_ACCENT  RGB565(0, 190, 255)    // cyan
#define COL_ACCENT2 RGB565(120, 70, 255)   // violet (gradient start)
#define COL_TEXT    RGB565(255, 255, 255)
#define COL_MUTED   RGB565(150, 160, 185)
#define COL_OK      RGB565(70, 225, 130)
#define COL_ERR     RGB565(255, 90, 80)
#define COL_REC     RGB565(230, 30, 40)    // record red

// ===========================
// User settings
// ===========================

// JPEG quality of the video frames, 4 (best, biggest files, slowest) to 63 (worst). 10-15 is a
// good range. Lower numbers give a sharper picture but bigger frames, so fewer frames per second.
// This is the default: it can be changed on the Setup screen (saved in EEPROM).
const int VIDEO_JPEG_QUALITY = 12;

// Camera clock (XCLK) in Hz. The OV2640's frame rate scales with it: at 1600x1200 it's rated for
// 15 fps at 24 MHz, so 20 MHz gives about 12.5 fps. 24000000 gets about 20% more frames per second
// but is above the commonly recommended 20 MHz for the ESP32: if the picture breaks up, frames go
// missing, or the Serial Monitor shows camera errors, go back to 20000000.
const int CAMERA_XCLK_HZ = 20000000;

// Values the Setup screen's Quality - / + buttons step through
const int QUALITY_STEPS[] = { 4, 5, 6, 8, 10, 12, 15, 20, 25, 30, 40, 50, 63 };
const int QUALITY_STEP_COUNT = sizeof(QUALITY_STEPS) / sizeof(QUALITY_STEPS[0]);

// Camera picture settings. Brightness and contrast are set on the Setup screen (saved in EEPROM);
// these are the values used until then.
const int DEFAULT_BRIGHTNESS = 0;    // -2 (darker) to 2 (brighter)
const int DEFAULT_CONTRAST = 0;      // -2 to 2
const int CAMERA_SATURATION = 0;     // -2 (washed out) to 2 (vivid)
const int CAMERA_AE_LEVEL = 0;       // auto-exposure target, -2 to 2: higher lets in more light
const gainceiling_t CAMERA_GAIN_CEILING = GAINCEILING_8X;  // max gain, GAINCEILING_2X to 128X:
                                                           // higher = brighter in the dark but grainier
const bool CAMERA_MIRROR = false;    // flip the picture left-right
const bool CAMERA_FLIP = false;      // flip the picture upside down

// ===========================
// Types
// (types used by function parameters must be declared before the first function, because the
// Arduino IDE inserts its automatic function prototypes there)
// ===========================

// Screen rectangle (buttons, panels)
struct Rect {
  int16_t x, y, w, h;
};

// Everything saved in EEPROM
// (jpegQuality and videoSize sit in the struct's padding, so the size and the checksum position are unchanged
// from version 1.00; checked by the static_assert below)
struct Settings {
  uint32_t magic;          // SETTINGS_MAGIC when valid
  int16_t calLeft, calRight, calTop, calBottom;  // raw touch readings at the screen edges
  int8_t brightness;       // -2..2
  int8_t contrast;         // -2..2
  uint16_t nextVideo;      // number for the next Video_nnn file
  uint8_t checksum;        // sum of all bytes before this one
  int8_t jpegQuality;      // 4..63. Added after the checksum (in what was padding), so settings saved
                           // by version 1.00 still load; it's range-checked instead.
  int8_t videoSize;        // framesize_t of recordings (also in the padding; anything that isn't
                           // one of the offered sizes means "maximum")
};

static_assert(sizeof(Settings) == 20 && offsetof(Settings, checksum) == 16, "Settings layout changed: saved EEPROM settings would be lost");

// Button styles
enum ButtonStyle { STYLE_NORMAL, STYLE_PRIMARY };

// Why a recording ended
enum StopReason { STOP_TOUCH, STOP_SERIAL, STOP_FULL, STOP_WRITE_ERROR, STOP_CAMERA };

// ===========================
// Screen layout (320x240 landscape)
// ===========================

// Live video screen: video fills the screen, these sit on top of it
const Rect BTN_SETUP = { 6, 6, 80, 30 };       // also the "REC" badge while recording
const Rect LBL_FILE = { 190, 6, 124, 26 };     // name of the next / current video file
const Rect BTN_REC = { 105, 188, 110, 44 };    // REC, and STOP while recording

// Setup overlay (live video keeps running above it so changes can be seen)
const Rect PANEL_SETUP = { 8, 40, 304, 194 };
const Rect BTN_SIZE_MINUS = { 150, 46, 44, 32 };
const Rect BTN_SIZE_PLUS = { 258, 46, 44, 32 };
const Rect BTN_QUA_MINUS = { 150, 82, 44, 32 };
const Rect BTN_QUA_PLUS = { 258, 82, 44, 32 };
const Rect BTN_BRI_MINUS = { 150, 118, 44, 32 };
const Rect BTN_BRI_PLUS = { 258, 118, 44, 32 };
const Rect BTN_CON_MINUS = { 150, 154, 44, 32 };
const Rect BTN_CON_PLUS = { 258, 154, 44, 32 };
const Rect BTN_CAL = { 18, 194, 138, 34 };
const Rect BTN_DONE = { 164, 194, 138, 34 };

// Recording screen note
const Rect PANEL_REC_NOTE = { 40, 150, 240, 28 };

// Message / summary panel
const Rect PANEL_MSG = { 24, 48, 272, 140 };

// Is (px, py) on the rectangle, with pad pixels of slack. (Defined up here because the Arduino IDE
// doesn't make automatic prototypes for functions with default arguments.)
bool inRect(int px, int py, const Rect &r, int pad = 4) {
  return px >= r.x - pad && px <= r.x + r.w + pad && py >= r.y - pad && py <= r.y + r.h + pad;
}

// ===========================
// Global variables
// ===========================

Settings settings;

// Touch calibration: raw XPT2046 readings at the left/right/top/bottom screen edges. Measured by
// the calibration screen and stored in EEPROM. A panel that counts backwards just gets
// left > right (or top > bottom) and map() handles it. These defaults are used until then.
long calLeft = 300, calRight = 3800, calTop = 300, calBottom = 3800;

int brightness = DEFAULT_BRIGHTNESS;
int contrast = DEFAULT_CONTRAST;
int jpegQuality = VIDEO_JPEG_QUALITY;
int nextVideoNum = 1;      // number for the next Video_nnn file

bool sdPresent = false;    // SD card found at the last check
bool inSetup = false;      // Setup overlay is open
bool cameraOk = false;

framesize_t maxFrameSize = FRAMESIZE_UXGA;  // camera's largest resolution (found at startup)
framesize_t videoSize = FRAMESIZE_INVALID;  // resolution of recordings (chosen in Setup)
framesize_t videoSizes[8];                  // sizes offered in Setup, largest first
int videoSizeCount = 0;
bool cameraRunning = false;
int recFbCount = 0;                         // frame buffers in the camera's queue

// Areas the live video must not draw over (the buttons on top of it)
Rect noDraw[4];
int noDrawCount = 0;

// Saved pin setup of the SD clock pin while it is borrowed for the touch controller
uint32_t savedClkMux, savedClkOutSel;
bool savedClkEnable;

// ===========================
// Objects
// ===========================
Adafruit_ILI9341 tft(&SPI, TFT_DC, TFT_CS, -1);  // RESET is tied to 3.3V, so the library uses a software reset
XPT2046_Touchscreen touch(TOUCH_CS);             // no T_IRQ pin: the library polls touch pressure over SPI
MovWriter mov;                                   // .mov video file writer

// ===========================
// setup()
// ===========================
void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println("ESP32-CAM Video Recorder " VIDEO_RECORDER_VERSION);

  EEPROM.begin(EEPROM_SIZE);
  bool calOk = loadSettings();

  setupDisplay();
  drawSplash();

  // Touch calibration: runs if nothing valid is saved, or if the user taps the splash screen
  if (!calOk || calibrationRequested()) {
    runTouchCalibration();
    drawSplash();
  }

  // Frame index first, before the camera buffers, so it doesn't split up PSRAM
  if (!mov.allocate(MAX_VIDEO_FRAMES)) {
    splashStatus("Out of memory", COL_ERR, "Videos can't be recorded");
    delay(3000);
  }
  Serial.printf("Frame index: up to %lu frames per video\n", (unsigned long)mov.maxFrames());

  splashStatus("Starting camera...", COL_TEXT, "");
  char err[40];
  cameraOk = startCamera(err, sizeof(err));
  if (!cameraOk) {
    splashStatus("Camera init failed!", COL_ERR, err);
    return;  // loop() does nothing without a camera
  }

  // Check the SD card (mounting it resets the display, so redraw the splash afterwards)
  splashStatus("Checking SD card...", COL_TEXT, "");
  char sdInfo[40];
  sdPresent = checkSDCard(sdInfo, sizeof(sdInfo));
  drawSplash();
  splashStatus(sdInfo, sdPresent ? COL_OK : COL_ERR, sdPresent ? "Tap REC to record a video" : "Videos can't be saved");
  delay(2000);

  Serial.println("Ready. Tap REC or type 'r' to record, 's' to stop; 'c' = touch calibration");
  tft.fillScreen(COL_BG);
  enterLive();
}

// ===========================
// loop()
// ===========================
void loop() {
  if (!cameraOk) {
    delay(100);
    return;
  }

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') {
      recordVideo();
    } else if (c == 'c' || c == 'C') {
      runTouchCalibration();
      tft.fillScreen(COL_BG);
      inSetup ? openSetup() : enterLive();
    }
  }

  if (screenPressed()) {
    int x, y;
    touchPosition(x, y);
    waitForRelease();
    handleTap(x, y);
  }

  // Live video. If the camera stops delivering frames, restart it instead of freezing.
  static unsigned long lastFrameMs = millis();
  if (showCameraFrame()) {
    lastFrameMs = millis();
  } else if (millis() - lastFrameMs > CAMERA_STALL_MS) {
    Serial.println("Camera stopped sending frames, restarting it");
    cameraOk = startQueueCamera();
    lastFrameMs = millis();
  }
}

// What a tap on the live screen or the Setup overlay does
void handleTap(int x, int y) {
  if (!inSetup) {
    if (inRect(x, y, BTN_REC)) {
      recordVideo();
    } else if (inRect(x, y, BTN_SETUP)) {
      openSetup();
    }
    return;
  }

  if (inRect(x, y, BTN_SIZE_MINUS)) {
    changeVideoSize(1);   // - = smaller (the list runs largest first)
  } else if (inRect(x, y, BTN_SIZE_PLUS)) {
    changeVideoSize(-1);
  } else if (inRect(x, y, BTN_QUA_MINUS)) {
    changeQuality(-1);
  } else if (inRect(x, y, BTN_QUA_PLUS)) {
    changeQuality(1);
  } else if (inRect(x, y, BTN_BRI_MINUS)) {
    changeSetting(brightness, -1);
  } else if (inRect(x, y, BTN_BRI_PLUS)) {
    changeSetting(brightness, 1);
  } else if (inRect(x, y, BTN_CON_MINUS)) {
    changeSetting(contrast, -1);
  } else if (inRect(x, y, BTN_CON_PLUS)) {
    changeSetting(contrast, 1);
  } else if (inRect(x, y, BTN_CAL)) {
    runTouchCalibration();
    tft.fillScreen(COL_BG);
    openSetup();
  } else if (inRect(x, y, BTN_DONE)) {
    saveSettings();
    tft.fillScreen(COL_BG);
    enterLive();
  }
}

// ===========================
// Camera
// ===========================

// Start the camera (stopping it first if it's running) and apply the picture settings.
//   size        frame size to deliver
//   bufferSize  frame size the buffers are allocated for (same or bigger: the driver sizes each
//               JPEG buffer from it, width x height / 5 bytes)
//   mode        CAMERA_GRAB_LATEST (newest frame only) or CAMERA_GRAB_WHEN_EMPTY (queue)
//   fbCount     number of frame buffers
//   quality     JPEG quality
// Used at startup (and to recover if the camera stops sending frames): see startQueueCamera().
esp_err_t initCamera(framesize_t size, framesize_t bufferSize, camera_grab_mode_t mode, int fbCount, int quality) {
  if (cameraRunning) {
    esp_camera_deinit();
    cameraRunning = false;
  }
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
  config.xclk_freq_hz = CAMERA_XCLK_HZ;
  config.frame_size = bufferSize;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode = mode;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = quality;
  config.fb_count = fbCount;
  esp_err_t e = esp_camera_init(&config);
  if (e == ESP_OK) {
    cameraRunning = true;
    if (size != bufferSize) {
      sensor_t *s = esp_camera_sensor_get();
      s->set_framesize(s, size);
    }
    applyPictureSettings(quality);
  }
  return e;
}

// Start (or restart) the camera in queue mode: as many frame buffers as fit in PSRAM, each sized
// for the camera's maximum resolution, so frames of every size fit even at low quality numbers.
// Starts in preview mode. The camera stays running like this; recording only switches the
// resolution, which keeps the automatic exposure and white balance (a restart would reset them).
bool startQueueCamera() {
  if (cameraRunning) {
    esp_camera_deinit();  // free the old buffers before measuring PSRAM
    cameraRunning = false;
  }
  // The camera driver allocates width x height / 5 bytes per JPEG frame buffer
  size_t fbBytes = (size_t)resolution[maxFrameSize].width * resolution[maxFrameSize].height / 5 + 1024;
  size_t freePs = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
  int n = freePs > CAM_PSRAM_RESERVE + 2 * fbBytes ? (freePs - CAM_PSRAM_RESERVE) / fbBytes : 2;
  n = constrain(n, 2, CAM_MAX_FB);
  while (n >= 2) {
    esp_err_t e = initCamera(PREVIEW_FRAMESIZE, maxFrameSize, CAMERA_GRAB_WHEN_EMPTY, n, PREVIEW_JPEG_QUALITY);
    if (e == ESP_OK) {
      recFbCount = n;
      Serial.printf("Camera queue: %d frame buffers of %u KB\n", n, (unsigned)(fbBytes / 1024));
      return true;
    }
    Serial.printf("Camera start with %d buffers failed (0x%x)\n", n, e);
    n = n > 4 ? n * 3 / 4 : n - 1;  // didn't fit: try fewer
  }
  return false;
}

// Live preview: small frames at the preview quality
void setPreviewMode() {
  sensor_t *s = esp_camera_sensor_get();
  s->set_framesize(s, PREVIEW_FRAMESIZE);
  applyPictureSettings(PREVIEW_JPEG_QUALITY);
}

// Recording: the video size and the Quality setting
void setRecordMode() {
  sensor_t *s = esp_camera_sensor_get();
  s->set_framesize(s, videoSize);
  applyPictureSettings(jpegQuality);
}

// Sizes offered in Setup: the camera's maximum, then common smaller sizes, largest first
void buildVideoSizes() {
  const framesize_t candidates[] = { FRAMESIZE_FHD, FRAMESIZE_HD, FRAMESIZE_SVGA, FRAMESIZE_VGA, FRAMESIZE_CIF, FRAMESIZE_QVGA };
  videoSizeCount = 0;
  videoSizes[videoSizeCount++] = maxFrameSize;
  for (framesize_t f : candidates) {
    if (f < maxFrameSize) videoSizes[videoSizeCount++] = f;
  }
  bool known = false;
  for (int i = 0; i < videoSizeCount; i++) known |= videoSizes[i] == videoSize;
  if (!known) videoSize = maxFrameSize;
}

// Short name of a video size for the Setup screen
const char *videoSizeName(framesize_t f) {
  if (f == maxFrameSize) return "Max";
  switch (f) {
    case FRAMESIZE_FHD: return "1080p";
    case FRAMESIZE_HD: return "720p";
    case FRAMESIZE_SVGA: return "SVGA";
    case FRAMESIZE_VGA: return "VGA";
    case FRAMESIZE_CIF: return "CIF";
    case FRAMESIZE_QVGA: return "QVGA";
    default: return "?";
  }
}

// Find the camera and its maximum resolution, then start it in queue mode for the live preview.
// Puts an error message in err on failure.
bool startCamera(char *err, size_t errSize) {
  if (!psramFound()) {
    strlcpy(err, "PSRAM not found", errSize);
    Serial.println("PSRAM is required (select the AI Thinker ESP32-CAM board)");
    return false;
  }
  // First a small start, just to identify the sensor
  esp_err_t e = initCamera(PREVIEW_FRAMESIZE, FRAMESIZE_SVGA, CAMERA_GRAB_LATEST, 2, PREVIEW_JPEG_QUALITY);
  if (e != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", e);
    snprintf(err, errSize, "Error 0x%x", e);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  camera_sensor_info_t *info = esp_camera_sensor_get_info(&s->id);
  maxFrameSize = info ? info->max_size : FRAMESIZE_UXGA;
  buildVideoSizes();
  Serial.printf("Camera: %s, maximum %ux%u, videos at %ux%u\n", info ? info->name : "unknown sensor",
                resolution[maxFrameSize].width, resolution[maxFrameSize].height,
                resolution[videoSize].width, resolution[videoSize].height);
  if (!startQueueCamera()) {
    strlcpy(err, "Not enough memory", errSize);
    return false;
  }
  return true;
}

// Apply brightness, contrast, and the other picture settings to the camera
void applyPictureSettings(int quality) {
  sensor_t *s = esp_camera_sensor_get();
  bool flip = CAMERA_FLIP;
  if (s->id.PID == OV3660_PID) flip = !flip;  // OV3660 images come out upside down
  s->set_quality(s, quality);
  s->set_brightness(s, brightness);
  s->set_contrast(s, contrast);
  s->set_saturation(s, CAMERA_SATURATION);
  s->set_ae_level(s, CAMERA_AE_LEVEL);
  s->set_gainceiling(s, CAMERA_GAIN_CEILING);
  s->set_hmirror(s, CAMERA_MIRROR ? 1 : 0);
  s->set_vflip(s, flip ? 1 : 0);
}

// ===========================
// Display and live video
// ===========================

// Start the shared SPI bus, the display (landscape), and the touch controller, then clear the
// screen. Also called after every SD card access, because the card borrows the display's pins.
void setupDisplay() {
  pinMode(TOUCH_CS, OUTPUT);
  digitalWrite(TOUCH_CS, HIGH);  // keep the touch controller deselected until it's set up
  SPI.begin(TFT_SCK, TOUCH_MISO, TFT_MOSI, TFT_CS);
  tft.begin(40000000);  // lower to 20000000 if the picture is garbled
  touch.begin(SPI);     // shares the display's SPI bus
  tft.setRotation(1);   // landscape, 320x240
  touch.setRotation(1); // match the display orientation
  tft.fillScreen(COL_BG);
  tft.setTextSize(1);
  TJpgDec.setCallback(tftOutput);
}

// Is pixel (px, py) under one of the buttons the video must not draw over
bool covered(int px, int py) {
  for (int i = 0; i < noDrawCount; i++) {
    const Rect &r = noDraw[i];
    if (px >= r.x && px < r.x + r.w && py >= r.y && py < r.y + r.h) return true;
  }
  return false;
}

// Does the block x, y, w, h overlap any of the no-draw areas
bool blockCovered(int x, int y, int w, int h) {
  for (int i = 0; i < noDrawCount; i++) {
    const Rect &r = noDraw[i];
    if (x < r.x + r.w && x + w > r.x && y < r.y + r.h && y + h > r.y) return true;
  }
  return false;
}

// TJpg_Decoder callback: it hands us decoded blocks of pixels, which we push to the display.
// Pixels under the on-screen buttons are skipped, so the buttons never flicker.
bool tftOutput(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t *bitmap) {
  if (y >= tft.height()) return false;  // stop decoding once we're off the bottom of the screen
  if (!blockCovered(x, y, w, h)) {
    tft.drawRGBBitmap(x, y, bitmap, w, h);
    return true;
  }
  // Block overlaps a button: draw each row in the visible pieces only
  for (int row = 0; row < h; row++) {
    int py = y + row;
    int col = 0;
    while (col < w) {
      while (col < w && covered(x + col, py)) col++;
      int start = col;
      while (col < w && !covered(x + col, py)) col++;
      if (col > start) tft.drawRGBBitmap(x + start, py, bitmap + row * w + start, col - start, 1);
    }
  }
  return true;
}

// Decode a JPEG onto the display, halving its size until it fits
void drawJpegFit(const uint8_t *jpg, size_t len, int w, int h) {
  uint8_t scale = 1;
  while (scale < 8 && (w / scale > tft.width() || h / scale > tft.height())) {
    scale *= 2;
  }
  TJpgDec.setJpgScale(scale);
  TJpgDec.drawJpg(0, 0, jpg, len);
}

// Draw the newest camera frame on the display (older queued frames are skipped, so the preview
// doesn't lag). Returns false if there was no frame.
bool showCameraFrame() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return false;
  while (esp_camera_available_frames()) {
    esp_camera_fb_return(fb);
    fb = esp_camera_fb_get();
    if (!fb) return false;
  }
  if (fb->format == PIXFORMAT_JPEG) {
    drawJpegFit(fb->buf, fb->len, fb->width, fb->height);
  }
  esp_camera_fb_return(fb);
  return true;
}

// ===========================
// Text and drawing helpers
// ===========================

// Width in pixels of the first n characters of s drawn in the given GFX font
int textWidthN(const char *s, int n, const GFXfont *font) {
  int w = 0;
  for (int i = 0; i < n && s[i]; i++) {
    uint8_t c = s[i];
    if (c >= font->first && c <= font->last) {
      w += font->glyph[c - font->first].xAdvance;
    }
  }
  return w;
}

// Width in pixels of a string drawn in the given GFX font
int textWidth(const char *s, const GFXfont *font) {
  return textWidthN(s, strlen(s), font);
}

// Copy s into out, shortened with "..." if needed so it fits in maxW pixels. Returns out.
char *fitText(const char *s, const GFXfont *font, int maxW, char *out, size_t outSize) {
  strlcpy(out, s, outSize);
  if (textWidth(out, font) <= maxW) return out;
  int dots = textWidth("...", font);
  int n = strlen(out);
  while (n > 0 && textWidthN(out, n, font) + dots > maxW) n--;
  if (n + 4 > (int)outSize) n = outSize - 4;
  strcpy(out + n, "...");
  return out;
}

// Print a string in the given font and color with its baseline at (x, baseline)
void printAt(const char *s, int x, int baseline, const GFXfont *font, uint16_t color) {
  tft.setFont(font);
  tft.setTextColor(color);
  tft.setCursor(x, baseline);
  tft.print(s);
}

// Print a string horizontally centered on the screen
void printCentered(const char *s, int baseline, const GFXfont *font, uint16_t color) {
  printAt(s, (tft.width() - textWidth(s, font)) / 2, baseline, font, color);
}

// Print a string centered in a rectangle (vertically centered for the given font height)
void printInRect(const char *s, const Rect &r, const GFXfont *font, uint16_t color) {
  int capH = font == &FreeSans9pt7b ? 13 : (font == &FreeSans12pt7b ? 17 : 25);
  printAt(s, r.x + (r.w - textWidth(s, font)) / 2, r.y + (r.h + capH) / 2, font, color);
}

// Mix two RGB565 colors: t = 0 gives a, t = n gives b
uint16_t blend565(uint16_t a, uint16_t b, int t, int n) {
  int r = ((a >> 11) * (n - t) + (b >> 11) * t) / n;
  int g = (((a >> 5) & 0x3F) * (n - t) + ((b >> 5) & 0x3F) * t) / n;
  int bl = ((a & 0x1F) * (n - t) + (b & 0x1F) * t) / n;
  return (r << 11) | (g << 5) | bl;
}

// Horizontal gradient band across the screen width
void drawGradientBar(int y, int h, uint16_t left, uint16_t right) {
  int w = tft.width();
  for (int x = 0; x < w; x++) {
    tft.drawFastVLine(x, y, h, blend565(left, right, x, w - 1));
  }
}

// Rounded text button: normal (panel color) or primary (filled accent)
void drawButton(const Rect &r, const char *label, ButtonStyle style) {
  uint16_t fill = style == STYLE_PRIMARY ? COL_ACCENT : COL_PANEL;
  uint16_t fg = style == STYLE_PRIMARY ? COL_BG : COL_TEXT;
  tft.fillRoundRect(r.x, r.y, r.w, r.h, 8, fill);
  tft.drawRoundRect(r.x, r.y, r.w, r.h, 8, COL_ACCENT);
  printInRect(label, r, &FreeSans12pt7b, fg);
}

// Little video camera icon centered on (cx, cy)
void drawCameraIcon(int cx, int cy) {
  tft.fillRoundRect(cx - 46, cy - 24, 64, 48, 8, COL_PANEL);  // body
  tft.drawRoundRect(cx - 46, cy - 24, 64, 48, 8, COL_ACCENT);
  tft.fillTriangle(cx + 22, cy, cx + 46, cy - 20, cx + 46, cy + 20, COL_PANEL);  // lens hood
  tft.drawTriangle(cx + 22, cy, cx + 46, cy - 20, cx + 46, cy + 20, COL_ACCENT);
  tft.fillCircle(cx - 14, cy, 13, COL_BG);  // lens
  tft.drawCircle(cx - 14, cy, 13, COL_ACCENT);
  tft.drawCircle(cx - 14, cy, 8, COL_ACCENT2);
  tft.fillCircle(cx - 38, cy - 15, 4, COL_REC);  // record light
}

// Start-up screen: gradient title bar, camera icon, and a status area we can update
void drawSplash() {
  tft.fillScreen(COL_BG);
  drawGradientBar(0, 44, COL_ACCENT2, COL_ACCENT);
  printCentered("ESP32-CAM Video Recorder", 29, &FreeSans12pt7b, COL_TEXT);
  drawCameraIcon(tft.width() / 2, 100);
  tft.drawFastHLine(40, 152, tft.width() - 80, COL_LINE);
}

// Replace the splash screen's status area with one large line (in color1) and a smaller, muted
// second line (pass "" for none)
void splashStatus(const char *line1, uint16_t color1, const char *line2) {
  char buf[96];
  tft.fillRect(0, 156, tft.width(), tft.height() - 156, COL_BG);
  printCentered(fitText(line1, &FreeSans12pt7b, tft.width() - 16, buf, sizeof(buf)), 186, &FreeSans12pt7b, color1);
  if (line2[0]) {
    printCentered(fitText(line2, &FreeSans9pt7b, tft.width() - 16, buf, sizeof(buf)), 214, &FreeSans9pt7b, COL_MUTED);
  }
}

// Panel in the middle of the screen with a title and up to three lines. Waits for a tap or
// timeoutMs, whichever comes first.
void showMessage(const char *title, uint16_t titleColor, const char *l1, const char *l2, const char *l3, unsigned long timeoutMs) {
  const Rect &p = PANEL_MSG;
  char buf[64];
  tft.fillRoundRect(p.x, p.y, p.w, p.h, 12, COL_PANEL);
  tft.drawRoundRect(p.x, p.y, p.w, p.h, 12, titleColor);
  printCentered(fitText(title, &FreeSans12pt7b, p.w - 20, buf, sizeof(buf)), p.y + 32, &FreeSans12pt7b, titleColor);
  tft.drawFastHLine(p.x + 20, p.y + 44, p.w - 40, COL_LINE);
  const char *lines[3] = { l1, l2, l3 };
  for (int i = 0; i < 3; i++) {
    if (lines[i] && lines[i][0]) {
      printCentered(fitText(lines[i], &FreeSans9pt7b, p.w - 20, buf, sizeof(buf)), p.y + 70 + i * 22, &FreeSans9pt7b, i == 0 ? COL_TEXT : COL_MUTED);
    }
  }
  waitForRelease();
  unsigned long t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if (screenPressed()) {
      waitForRelease();
      break;
    }
    delay(20);
  }
}

// ===========================
// Live screen and Setup overlay
// ===========================

// Name of video number n, e.g. "Video_007.mov"
void videoName(int n, char *out, size_t outSize) {
  snprintf(out, outSize, VIDEO_PREFIX "%03d" VIDEO_EXT, n);
}

// Full path of video number n, e.g. "/Videos/Video_007.mov"
void videoPath(int n, char *out, size_t outSize) {
  snprintf(out, outSize, VIDEO_FOLDER "/" VIDEO_PREFIX "%03d" VIDEO_EXT, n);
}

// Label in the top-right corner (file name, or "No SD card")
void drawFileLabel(const char *text, uint16_t color) {
  const Rect &r = LBL_FILE;
  char buf[32];
  tft.fillRoundRect(r.x, r.y, r.w, r.h, 6, COL_BG);
  printInRect(fitText(text, &FreeSans9pt7b, r.w - 10, buf, sizeof(buf)), r, &FreeSans9pt7b, color);
}

// Red-ringed REC button with a red dot
void drawRecButton() {
  const Rect &r = BTN_REC;
  tft.fillRoundRect(r.x, r.y, r.w, r.h, 10, COL_PANEL);
  tft.drawRoundRect(r.x, r.y, r.w, r.h, 10, COL_REC);
  tft.drawRoundRect(r.x + 1, r.y + 1, r.w - 2, r.h - 2, 9, COL_REC);
  tft.fillCircle(r.x + 26, r.y + r.h / 2, 11, COL_REC);
  printAt("REC", r.x + 46, r.y + r.h / 2 + 8, &FreeSans12pt7b, COL_TEXT);
}

// Red STOP button with a white square. Grayed text while the recording is starting.
void drawStopButton(bool ready) {
  const Rect &r = BTN_REC;
  tft.fillRoundRect(r.x, r.y, r.w, r.h, 10, COL_REC);
  tft.drawRoundRect(r.x, r.y, r.w, r.h, 10, COL_TEXT);
  uint16_t fg = ready ? COL_TEXT : COL_MUTED;
  tft.fillRect(r.x + 16, r.y + r.h / 2 - 9, 18, 18, fg);
  printAt("STOP", r.x + 42, r.y + r.h / 2 + 8, &FreeSans12pt7b, fg);
}

// Live video with Setup, file name, and REC on top
void enterLive() {
  inSetup = false;
  noDrawCount = 0;
  noDraw[noDrawCount++] = BTN_SETUP;
  noDraw[noDrawCount++] = LBL_FILE;
  noDraw[noDrawCount++] = BTN_REC;

  drawButton(BTN_SETUP, "Setup", STYLE_NORMAL);
  if (sdPresent) {
    char name[24];
    videoName(nextVideoNum, name, sizeof(name));
    drawFileLabel(name, COL_MUTED);
  } else {
    drawFileLabel("No SD card", COL_ERR);
  }
  drawRecButton();
}

// Value between the - and + buttons of a Setup row. Shown in white at its default value, in the
// accent color otherwise. showSign: put a + in front of positive values.
void drawSettingValue(const Rect &minus, int value, int defaultValue, bool showSign) {
  Rect r = { (int16_t)(minus.x + minus.w + 2), minus.y, (int16_t)(BTN_BRI_PLUS.x - minus.x - minus.w - 4), minus.h };
  char buf[8];
  snprintf(buf, sizeof(buf), showSign && value > 0 ? "+%d" : "%d", value);
  tft.fillRect(r.x, r.y, r.w, r.h, COL_PANEL);
  printInRect(buf, r, &FreeSans12pt7b, value == defaultValue ? COL_TEXT : COL_ACCENT);
}

// Text value between the - and + buttons of a Setup row (white when it's the default)
void drawSettingText(const Rect &minus, const char *text, bool isDefault) {
  Rect r = { (int16_t)(minus.x + minus.w + 2), minus.y, (int16_t)(BTN_BRI_PLUS.x - minus.x - minus.w - 4), minus.h };
  tft.fillRect(r.x, r.y, r.w, r.h, COL_PANEL);
  printInRect(text, r, &FreeSans9pt7b, isDefault ? COL_TEXT : COL_ACCENT);
}

// Setup overlay: video size, JPEG quality, brightness, and contrast -/+, Calibrate, Done. The live video keeps running
// above the panel so the effect can be seen right away.
void openSetup() {
  inSetup = true;
  noDrawCount = 0;
  noDraw[noDrawCount++] = PANEL_SETUP;

  const Rect &p = PANEL_SETUP;
  tft.fillRoundRect(p.x, p.y, p.w, p.h, 12, COL_PANEL);
  tft.drawRoundRect(p.x, p.y, p.w, p.h, 12, COL_ACCENT);

  // Video size: smaller = more frames per second
  printAt("Size", 20, BTN_SIZE_MINUS.y + 23, &FreeSans12pt7b, COL_TEXT);
  drawButton(BTN_SIZE_MINUS, "-", STYLE_NORMAL);
  drawButton(BTN_SIZE_PLUS, "+", STYLE_NORMAL);
  drawSettingText(BTN_SIZE_MINUS, videoSizeName(videoSize), videoSize == maxFrameSize);

  // JPEG quality: lower number = sharper picture, bigger files, fewer frames per second
  printAt("Quality", 20, BTN_QUA_MINUS.y + 23, &FreeSans12pt7b, COL_TEXT);
  drawButton(BTN_QUA_MINUS, "-", STYLE_NORMAL);
  drawButton(BTN_QUA_PLUS, "+", STYLE_NORMAL);
  drawSettingValue(BTN_QUA_MINUS, jpegQuality, VIDEO_JPEG_QUALITY, false);

  printAt("Brightness", 20, BTN_BRI_MINUS.y + 23, &FreeSans12pt7b, COL_TEXT);
  drawButton(BTN_BRI_MINUS, "-", STYLE_NORMAL);
  drawButton(BTN_BRI_PLUS, "+", STYLE_NORMAL);
  drawSettingValue(BTN_BRI_MINUS, brightness, DEFAULT_BRIGHTNESS, true);

  printAt("Contrast", 20, BTN_CON_MINUS.y + 23, &FreeSans12pt7b, COL_TEXT);
  drawButton(BTN_CON_MINUS, "-", STYLE_NORMAL);
  drawButton(BTN_CON_PLUS, "+", STYLE_NORMAL);
  drawSettingValue(BTN_CON_MINUS, contrast, DEFAULT_CONTRAST, true);

  drawButton(BTN_CAL, "Calibrate", STYLE_NORMAL);
  drawButton(BTN_DONE, "Done", STYLE_PRIMARY);
}

// Step brightness or contrast by delta (-2..2), apply it to the camera, and redraw its value.
// Saved to EEPROM when Done is tapped.
void changeSetting(int &value, int delta) {
  value = constrain(value + delta, -2, 2);
  sensor_t *s = esp_camera_sensor_get();
  if (&value == &brightness) {
    s->set_brightness(s, brightness);
    drawSettingValue(BTN_BRI_MINUS, brightness, DEFAULT_BRIGHTNESS, true);
  } else {
    s->set_contrast(s, contrast);
    drawSettingValue(BTN_CON_MINUS, contrast, DEFAULT_CONTRAST, true);
  }
  Serial.printf("Brightness %d, contrast %d\n", brightness, contrast);
}

// Step to the next larger (-1) or smaller (+1) video size. Used for the next recording (the live
// preview always runs at 320x240). Saved to EEPROM when Done is tapped.
void changeVideoSize(int delta) {
  int i = 0;
  while (i < videoSizeCount - 1 && videoSizes[i] != videoSize) i++;
  i = constrain(i + delta, 0, videoSizeCount - 1);
  videoSize = videoSizes[i];
  drawSettingText(BTN_SIZE_MINUS, videoSizeName(videoSize), videoSize == maxFrameSize);
  Serial.printf("Video size %ux%u\n", resolution[videoSize].width, resolution[videoSize].height);
}

// Step the JPEG quality to the next lower (-1) or higher (+1) value in QUALITY_STEPS. Used for
// the next recording (the live preview always uses PREVIEW_JPEG_QUALITY). Saved to EEPROM when
// Done is tapped.
void changeQuality(int delta) {
  int i = 0;
  while (i < QUALITY_STEP_COUNT - 1 && QUALITY_STEPS[i] < jpegQuality) i++;  // nearest step
  i = constrain(i + delta, 0, QUALITY_STEP_COUNT - 1);
  jpegQuality = QUALITY_STEPS[i];
  drawSettingValue(BTN_QUA_MINUS, jpegQuality, VIDEO_JPEG_QUALITY, false);
  Serial.printf("JPEG quality %d (lower = sharper, bigger files, fewer frames per second)\n", jpegQuality);
}

// ===========================
// Touch input (normal: display and touch share the SPI bus, SD card not mounted)
// ===========================

// True when the screen is being pressed (two readings 20 ms apart, to ignore noise)
bool screenPressed() {
  if (!touch.touched()) return false;
  delay(20);
  return touch.touched();
}

// Convert a raw touch reading to screen coordinates using the calibration
void mapTouch(int rawX, int rawY, int &x, int &y) {
  x = constrain(map(rawX, calLeft, calRight, 0, tft.width() - 1), 0, tft.width() - 1);
  y = constrain(map(rawY, calTop, calBottom, 0, tft.height() - 1), 0, tft.height() - 1);
}

// Screen position of the current touch (also printed to the Serial Monitor)
void touchPosition(int &x, int &y) {
  TS_Point p = touch.getPoint();
  mapTouch(p.x, p.y, x, y);
  Serial.printf("Screen tapped at x=%d, y=%d (raw %d, %d)\n", x, y, p.x, p.y);
}

// Wait (up to 3 s) for the finger to lift so one tap doesn't trigger twice
void waitForRelease() {
  unsigned long t0 = millis();
  while (touch.touched() && millis() - t0 < 3000) {
    delay(20);
  }
}

// ===========================
// Touch while recording
// While the SD card is mounted, GPIO 14 is the card's clock and belongs to the SD controller, so
// the SPI bus (and the touch library) can't be used. Between frames, when the card is idle, the
// sketch takes GPIO 14 back for a moment and talks to the XPT2046 by toggling the pins directly.
// The card ignores these clock pulses because its command line (GPIO 15) stays high, and the
// display ignores them because its CS (also GPIO 15) stays high. GPIO 4, 12, and 13 aren't used by
// the card in 1-bit mode. Afterwards GPIO 14 is handed back to the SD controller exactly as it was.
// ===========================

static_assert(TFT_SCK == 14, "Touch while recording uses the GPIO 14 registers");

// Take GPIO 14 from the SD controller and make it a plain output, low (SPI clock idle)
void borrowClockPin() {
  savedClkMux = REG_READ(IO_MUX_GPIO14_REG);
  savedClkOutSel = REG_READ(GPIO_FUNC14_OUT_SEL_CFG_REG);
  savedClkEnable = REG_READ(GPIO_ENABLE_REG) & BIT(TFT_SCK);
  REG_WRITE(GPIO_OUT_W1TC_REG, BIT(TFT_SCK));
  REG_WRITE(GPIO_FUNC14_OUT_SEL_CFG_REG, SIG_GPIO_OUT_IDX);
  REG_WRITE(GPIO_ENABLE_W1TS_REG, BIT(TFT_SCK));
  PIN_FUNC_SELECT(IO_MUX_GPIO14_REG, PIN_FUNC_GPIO);
}

// Give GPIO 14 back to the SD controller
void returnClockPin() {
  REG_WRITE(IO_MUX_GPIO14_REG, savedClkMux);
  REG_WRITE(GPIO_FUNC14_OUT_SEL_CFG_REG, savedClkOutSel);
  REG_WRITE(savedClkEnable ? GPIO_ENABLE_W1TS_REG : GPIO_ENABLE_W1TC_REG, BIT(TFT_SCK));
}

// Set up GPIO 13 (T_DIN), 4 (T_DO), and 12 (T_CS) after the card is mounted
void setupTouchPinsForRecording() {
  pinMode(TFT_MOSI, OUTPUT);
  digitalWrite(TFT_MOSI, HIGH);
  pinMode(TOUCH_MISO, INPUT_PULLDOWN);  // pulled down so the flash LED (also GPIO 4) stays off
  pinMode(TOUCH_CS, OUTPUT);
  digitalWrite(TOUCH_CS, HIGH);
}

// One XPT2046 conversion: send the command byte, then clock in the 12-bit result
// (SPI mode 0, about 400 kHz; the chip allows up to 2.5 MHz)
uint16_t xptTransfer(uint8_t cmd) {
  for (int i = 7; i >= 0; i--) {
    REG_WRITE((cmd >> i) & 1 ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, BIT(TFT_MOSI));
    delayMicroseconds(1);
    REG_WRITE(GPIO_OUT_W1TS_REG, BIT(TFT_SCK));
    delayMicroseconds(1);
    REG_WRITE(GPIO_OUT_W1TC_REG, BIT(TFT_SCK));
  }
  REG_WRITE(GPIO_OUT_W1TC_REG, BIT(TFT_MOSI));
  uint16_t v = 0;
  for (int i = 0; i < 16; i++) {
    delayMicroseconds(1);
    REG_WRITE(GPIO_OUT_W1TS_REG, BIT(TFT_SCK));
    delayMicroseconds(1);
    v = (v << 1) | ((REG_READ(GPIO_IN_REG) >> TOUCH_MISO) & 1);
    REG_WRITE(GPIO_OUT_W1TC_REG, BIT(TFT_SCK));
  }
  return (v >> 3) & 0x0FFF;
}

// Average of the two closest of three readings (same filtering as the XPT2046 library)
int bestTwoAvg(int a, int b, int c) {
  int dab = abs(a - b), dac = abs(a - c), dbc = abs(b - c);
  if (dab <= dac && dab <= dbc) return (a + b) / 2;
  if (dac <= dab && dac <= dbc) return (a + c) / 2;
  return (b + c) / 2;
}

// Read the touch controller with the SD card mounted. Returns true and the screen position if
// the screen is pressed. Uses the same commands and orientation (rotation 1) as the library, so
// the saved calibration applies.
bool touchWhileRecording(int &x, int &y) {
  borrowClockPin();
  REG_WRITE(GPIO_OUT_W1TC_REG, BIT(TOUCH_CS));
  delayMicroseconds(2);
  int z = xptTransfer(0xB1) + 4095 - xptTransfer(0xC1);  // pressure from Z1 and Z2
  bool pressed = z >= TOUCH_Z_THRESHOLD;
  int rx = 0, ry = 0;
  if (pressed) {
    xptTransfer(0x91);  // the first reading is noisy, skip it
    int xs[3], ys[3];
    for (int i = 0; i < 3; i++) {
      xs[i] = xptTransfer(0x91);  // X
      ys[i] = xptTransfer(0xD1);  // Y
    }
    rx = bestTwoAvg(xs[0], xs[1], xs[2]);
    ry = bestTwoAvg(ys[0], ys[1], ys[2]);
  }
  xptTransfer(0xD0);  // power down between conversions
  REG_WRITE(GPIO_OUT_W1TS_REG, BIT(TOUCH_CS));
  returnClockPin();
  if (pressed) mapTouch(rx, ry, x, y);
  return pressed;
}

// ===========================
// Settings (EEPROM)
// ===========================

uint8_t settingsChecksum(const Settings &s) {
  const uint8_t *p = (const uint8_t *)&s;
  uint8_t sum = 0x5A;
  for (size_t i = 0; i < offsetof(Settings, checksum); i++) sum += p[i];
  return sum;
}

// A real calibration is inside the 0 - 4095 range and spans most of it
bool touchCalibrationValid() {
  if (calLeft < 0 || calLeft > 4095 || calRight < 0 || calRight > 4095) return false;
  if (calTop < 0 || calTop > 4095 || calBottom < 0 || calBottom > 4095) return false;
  return abs(calRight - calLeft) > 1000 && abs(calBottom - calTop) > 1000;
}

// Load the settings from EEPROM. Returns false if there's no valid touch calibration (the
// defaults are kept and calibration should run).
bool loadSettings() {
  EEPROM.get(0, settings);
  if (settings.magic != SETTINGS_MAGIC || settings.checksum != settingsChecksum(settings)) {
    Serial.println("No saved settings, using defaults");
    return false;
  }
  brightness = constrain(settings.brightness, -2, 2);
  contrast = constrain(settings.contrast, -2, 2);
  nextVideoNum = settings.nextVideo > 0 ? settings.nextVideo : 1;
  // not covered by the checksum (and 0 in settings saved by version 1.00): range-check instead
  if (settings.jpegQuality >= 4 && settings.jpegQuality <= 63) jpegQuality = settings.jpegQuality;
  videoSize = (framesize_t)settings.videoSize;  // checked against the camera's sizes in buildVideoSizes()

  long l = calLeft, r = calRight, t = calTop, b = calBottom;
  calLeft = settings.calLeft;
  calRight = settings.calRight;
  calTop = settings.calTop;
  calBottom = settings.calBottom;
  if (touchCalibrationValid()) {
    Serial.printf("Settings loaded: touch L %ld R %ld T %ld B %ld, brightness %d, contrast %d, quality %d, next video %d\n",
                  calLeft, calRight, calTop, calBottom, brightness, contrast, jpegQuality, nextVideoNum);
    return true;
  }
  calLeft = l;
  calRight = r;
  calTop = t;
  calBottom = b;
  Serial.println("No saved touch calibration");
  return false;
}

// Save calibration, video size, JPEG quality, brightness, contrast, and the file counter to EEPROM
void saveSettings() {
  memset(&settings, 0, sizeof(settings));  // so padding bytes are always the same
  settings.magic = SETTINGS_MAGIC;
  settings.calLeft = calLeft;
  settings.calRight = calRight;
  settings.calTop = calTop;
  settings.calBottom = calBottom;
  settings.brightness = brightness;
  settings.contrast = contrast;
  settings.nextVideo = nextVideoNum;
  settings.checksum = settingsChecksum(settings);
  settings.jpegQuality = jpegQuality;
  settings.videoSize = videoSize;
  EEPROM.put(0, settings);
  if (EEPROM.commit()) {
    Serial.println("Settings saved to EEPROM");
  } else {
    Serial.println("EEPROM save failed");
  }
}

// ===========================
// Touch calibration
// ===========================

// Calibration screen text: title, instruction, and a small step line, centered
void drawCalibrationText(const char *title, const char *line, const char *step) {
  tft.fillScreen(COL_BG);
  printCentered(title, 100, &FreeSans12pt7b, COL_ACCENT);
  tft.drawFastHLine(70, 112, tft.width() - 140, COL_LINE);
  printCentered(line, 140, &FreeSans12pt7b, COL_TEXT);
  if (step[0]) printCentered(step, 165, &FreeSans9pt7b, COL_MUTED);
}

// Draw a crosshair at (X, Y), wait for a press, and return the averaged raw touch reading
void getTouchTarget(int X, int Y, long &rawX, long &rawY) {
  tft.drawCircle(X, Y, 9, COL_ACCENT);
  tft.drawCircle(X, Y, 10, COL_ACCENT);
  tft.drawFastHLine(X - 16, Y, 33, COL_TEXT);
  tft.drawFastVLine(X, Y - 16, 33, COL_TEXT);
  tft.fillCircle(X, Y, 2, COL_ERR);

  // wait for any current press (like the one that started calibration) to end, then a new one
  while (touch.touched()) delay(10);
  delay(200);
  while (!touch.touched()) delay(10);
  delay(50);  // let the reading settle

  long sx = 0, sy = 0;
  int samples = 0;
  while (touch.touched() && samples < 32) {
    TS_Point p = touch.getPoint();
    sx += p.x;
    sy += p.y;
    samples++;
    delay(10);
  }
  if (samples == 0) samples = 1;
  rawX = sx / samples;
  rawY = sy / samples;

  tft.fillCircle(X, Y, 10, COL_OK);  // confirm the tap
  while (touch.touched()) delay(10);
  delay(200);
}

// Tap crosshairs near the top-left and bottom-right corners, work out the raw reading at each
// screen edge, let the user test it by drawing, then save it to EEPROM
void runTouchCalibration() {
  const int W = tft.width(), H = tft.height();
  long x1, y1, x2, y2;
  long oldL = calLeft, oldR = calRight, oldT = calTop, oldB = calBottom;

  Serial.println("Touch calibration started");
  drawCalibrationText("Touch calibration", "Tap the crosshair", "Step 1 of 2");
  getTouchTarget(CAL_MARGIN, CAL_MARGIN, x1, y1);
  drawCalibrationText("Touch calibration", "Tap the crosshair", "Step 2 of 2");
  getTouchTarget(W - CAL_MARGIN, H - CAL_MARGIN, x2, y2);

  // raw counts per pixel times the margin gives the raw value at the true edge
  calLeft = constrain(x1 - ((x2 - x1) * CAL_MARGIN) / (W - 2 * CAL_MARGIN), 0, 4095);
  calRight = constrain(x2 + ((x2 - x1) * CAL_MARGIN) / (W - 2 * CAL_MARGIN), 0, 4095);
  calTop = constrain(y1 - ((y2 - y1) * CAL_MARGIN) / (H - 2 * CAL_MARGIN), 0, 4095);
  calBottom = constrain(y2 + ((y2 - y1) * CAL_MARGIN) / (H - 2 * CAL_MARGIN), 0, 4095);
  Serial.printf("Touch calibration: L %ld  R %ld  T %ld  B %ld\n", calLeft, calRight, calTop, calBottom);

  // Let the user check it: dots should follow the finger. A progress bar counts down 6 s.
  drawCalibrationText("Draw to test", "Dots follow your finger", "");
  const unsigned long TEST_MS = 6000;
  const int bx = 60, bw = W - 120, by = 190;
  tft.fillRoundRect(bx, by, bw, 4, 2, COL_ACCENT);
  unsigned long t0 = millis();
  while (millis() - t0 < TEST_MS) {
    if (touch.touched()) {
      int x, y;
      TS_Point p = touch.getPoint();
      mapTouch(p.x, p.y, x, y);
      tft.fillCircle(x, y, 3, COL_ACCENT);
    }
    int left = bw - bw * (millis() - t0) / TEST_MS;
    tft.fillRect(bx + left, by, bw - left, 4, COL_BG);
    delay(10);
  }

  if (touchCalibrationValid()) {
    saveSettings();
    drawCalibrationText("Calibration saved", "", "");
  } else {
    // taps were too close together: go back to the previous values
    calLeft = oldL;
    calRight = oldR;
    calTop = oldT;
    calBottom = oldB;
    Serial.println("Touch calibration rejected, not saved");
    drawCalibrationText("Calibration failed", "Not saved", "Setup > Calibrate to retry");
  }
  delay(2000);
}

// On the splash screen, give the user a few seconds to tap for touch calibration
bool calibrationRequested() {
  const unsigned long WINDOW_MS = 3000;
  splashStatus("Tap to calibrate touch", COL_TEXT, "or wait to continue");
  const int bx = 60, bw = tft.width() - 120, by = 226;
  tft.fillRoundRect(bx, by, bw, 4, 2, COL_ACCENT);
  unsigned long t0 = millis();
  while (millis() - t0 < WINDOW_MS) {
    if (screenPressed()) return true;
    int left = bw - bw * (millis() - t0) / WINDOW_MS;
    tft.fillRect(bx + left, by, bw - left, 4, COL_BG);
    delay(20);
  }
  return false;
}

// ===========================
// SD card
// The microSD slot uses GPIO 14 (CLK), 15 (CMD), and 2 (DAT0) in 1-bit mode, the same pins as the
// display's SCK, CS, and DC. So the two take turns: release the display's SPI bus, mount the
// card, do the file work, unmount, then re-initialize the display. The display is reset in the
// process, so the caller must redraw the screen afterwards. (1-bit mode leaves GPIO 4, 12, and 13
// free for the touch panel.)
// ===========================

// Release the display's SPI bus and mount the card; on failure the display is restored
bool sdBegin() {
  SPI.end();
  pinMode(TFT_MOSI, INPUT_PULLUP);  // GPIO 13 is the card's DAT3: must be high to start in SD mode
  if (!SD_MMC.begin("/sdcard", true) || SD_MMC.cardType() == CARD_NONE) {
    Serial.println("[SD] No SD card");
    sdEnd();
    return false;
  }
  return true;
}

// Unmount the card and give the pins back to the display (the screen is cleared)
void sdEnd() {
  SD_MMC.end();
  setupDisplay();
}

// First free video number at or after n (the card is mounted)
int findFreeVideoNumber(int n) {
  char path[48];
  while (true) {
    videoPath(n, path, sizeof(path));
    if (!SD_MMC.exists(path)) return n;
    n++;
  }
}

// Boot-time check: puts a status line like "SD card: 14.6 GB free" in info and finds the next
// free video number. Returns true if a card is present.
bool checkSDCard(char *info, size_t infoSize) {
  if (!sdBegin()) {
    strlcpy(info, "No SD card", infoSize);
    return false;
  }
  if (!SD_MMC.exists(VIDEO_FOLDER)) SD_MMC.mkdir(VIDEO_FOLDER);
  nextVideoNum = findFreeVideoNumber(nextVideoNum);
  float freeGB = (SD_MMC.totalBytes() - SD_MMC.usedBytes()) / (1024.0 * 1024.0 * 1024.0);
  snprintf(info, infoSize, "SD card: %.1f GB free", freeGB);
  Serial.printf("[SD] %s, next video %d\n", info, nextVideoNum);
  sdEnd();
  return true;
}

// ===========================
// Recording
// ===========================

// Recording screen: the last preview frame stays on screen with REC, the file name, and STOP on
// top. (The display can't be updated while the card is mounted.)
void drawRecordingScreen(const char *name, bool ready) {
  const Rect &b = BTN_SETUP;
  tft.fillRoundRect(b.x, b.y, b.w, b.h, 8, COL_REC);
  tft.fillCircle(b.x + 17, b.y + b.h / 2, 7, COL_TEXT);
  printAt("REC", b.x + 31, b.y + b.h / 2 + 8, &FreeSans12pt7b, COL_TEXT);

  drawFileLabel(name, COL_TEXT);
  drawStopButton(ready);

  const Rect &n = PANEL_REC_NOTE;
  tft.fillRoundRect(n.x, n.y, n.w, n.h, 8, COL_PANEL);
  printInRect(ready ? "Preview paused while recording" : "Starting...", n, &FreeSans9pt7b, COL_MUTED);
}

// Record a video until STOP is tapped (or 's' is typed, or the card / index is full).
// Frames are captured at videoSize (chosen in Setup) into a queue of frame buffers, and saved in
// order as fast as the SD card allows.
void recordVideo() {
  // The card might have been inserted since the last check
  if (!sdPresent) {
    char info[40];
    sdPresent = checkSDCard(info, sizeof(info));  // clears the screen
    if (!sdPresent) {
      showMessage("No SD card", COL_ERR, "Insert a FAT32 microSD card", "", "", 3000);
      tft.fillScreen(COL_BG);
      enterLive();
      return;
    }
    enterLive();  // the check cleared the screen: put the live view back first
    showCameraFrame();
  }

  // Startup is kept as short as possible so the start of the action isn't missed: draw the
  // recording screen, mount the card and create the file (camera still in preview mode), then
  // switch the camera to the video size and save every frame from the first full-size one.
  // (The camera keeps running, so its exposure and white balance only need a small adjustment.)
  unsigned long tapMs = millis();
  char name[24];
  videoName(nextVideoNum, name, sizeof(name));
  const int w = resolution[videoSize].width, h = resolution[videoSize].height;

  // Hand the shared pins to the SD card. The NOP ends the display's "write pixels" mode, so SD
  // traffic on the shared pins can't paint over the picture.
  drawRecordingScreen(name, true);
  tft.sendCommand(ILI9341_NOP);

  if (!sdBegin()) {  // the display is restarted on failure
    sdPresent = false;
    setPreviewMode();
    showMessage("No SD card", COL_ERR, "Insert a FAT32 microSD card", "", "", 3000);
    tft.fillScreen(COL_BG);
    enterLive();
    return;
  }

  if (!SD_MMC.exists(VIDEO_FOLDER)) SD_MMC.mkdir(VIDEO_FOLDER);
  int num = findFreeVideoNumber(nextVideoNum);
  char path[48];
  videoPath(num, path, sizeof(path));
  videoName(num, name, sizeof(name));
  uint64_t freeBytes = SD_MMC.totalBytes() - SD_MMC.usedBytes();

  File f;
  bool started = false;
  if (freeBytes >= MIN_FREE_BYTES) {
    f = SD_MMC.open(path, FILE_WRITE);
    started = f && mov.begin(f, w, h);
  }
  if (!started) {
    if (f) {
      f.close();
      SD_MMC.remove(path);
    }
    sdEnd();
    setPreviewMode();
    bool full = freeBytes < MIN_FREE_BYTES;
    showMessage(full ? "SD card full" : "Can't create file", COL_ERR, full ? "Free some space on the card" : path, "", "", 3000);
    tft.fillScreen(COL_BG);
    enterLive();
    return;
  }

  setupTouchPinsForRecording();

  // Switch the camera to the video size. Frames captured before the switch (still at the preview
  // size, or half old / half new) are skipped.
  setRecordMode();
  int64_t switchUs = esp_timer_get_time();
  int skipFirst = 1;  // the first full-size frame after the switch can be a mix of both
  Serial.printf("[REC] Recording %s at %dx%d, JPEG quality %d\n", path, w, h, jpegQuality);

  StopReason reason = STOP_TOUCH;
  int64_t t0us = -1;
  unsigned long lastFrameMs = millis();
  int64_t us = 0;  // capture time of the newest frame
  unsigned long lastTouch = 0, lastLog = millis();

  // Timing: how long each frame waited for the camera vs. how long the SD write took
  uint64_t waitUs = 0, writeUs = 0;             // whole recording
  uint32_t maxWriteUs = 0;
  uint64_t winWaitUs = 0, winWriteUs = 0;       // last 2 seconds
  uint32_t winMaxWriteUs = 0, winFrames = 0;

  while (true) {
    int64_t tGet = esp_timer_get_time();
    camera_fb_t *fb = esp_camera_fb_get();
    int64_t tGot = esp_timer_get_time();
    if (fb) {
      lastFrameMs = millis();

      // Capture time from the camera driver (falls back to now if it isn't filled in)
      int64_t capUs = (int64_t)fb->timestamp.tv_sec * 1000000LL + fb->timestamp.tv_usec;
      if (capUs == 0) capUs = esp_timer_get_time();

      bool added = true;
      bool wanted = fb->format == PIXFORMAT_JPEG && fb->width == w && fb->height == h && capUs >= switchUs;
      if (wanted && skipFirst > 0) {
        skipFirst--;
        wanted = false;
      }
      if (wanted) {
        us = capUs;
        if (t0us < 0) {
          t0us = us;
          Serial.printf("[REC] First frame saved %lu ms after REC was tapped\n", millis() - tapMs);
        }
        added = mov.addFrame(fb->buf, fb->len, (uint32_t)((us - t0us) / 1000));
      }
      esp_camera_fb_return(fb);

      if (wanted) {  // timing statistics count saved frames only
        uint32_t wUs = (uint32_t)(tGot - tGet);
        uint32_t sUs = (uint32_t)(esp_timer_get_time() - tGot);
        waitUs += wUs;
        writeUs += sUs;
        winWaitUs += wUs;
        winWriteUs += sUs;
        if (sUs > maxWriteUs) maxWriteUs = sUs;
        if (sUs > winMaxWriteUs) winMaxWriteUs = sUs;
        winFrames++;
      }

      if (!added) {
        reason = mov.failed() ? STOP_WRITE_ERROR : STOP_FULL;
        break;
      }
    } else if (millis() - lastFrameMs > CAMERA_STALL_MS) {
      // No frames for a while (STOP is still checked below in the meantime)
      reason = STOP_CAMERA;
      break;
    }
    if (mov.bytesWritten() + mov.indexBytes() + SD_RESERVE_BYTES >= freeBytes || mov.bytesWritten() >= MAX_VIDEO_BYTES) {
      reason = STOP_FULL;
      break;
    }

    unsigned long now = millis();

    // STOP button (two readings in a row, to ignore noise)
    if (now - lastTouch >= TOUCH_POLL_MS) {
      lastTouch = now;
      int tx, ty;
      if (touchWhileRecording(tx, ty) && inRect(tx, ty, BTN_REC, 16)) {
        delay(10);
        if (touchWhileRecording(tx, ty) && inRect(tx, ty, BTN_REC, 16)) {
          reason = STOP_TOUCH;
          break;
        }
      }
    }

    if (Serial.available()) {
      char c = Serial.read();
      if (c == 's' || c == 'S') {
        reason = STOP_SERIAL;
        break;
      }
    }

    if (now - lastLog >= 2000) {
      uint32_t secs = t0us >= 0 ? (uint32_t)((us - t0us) / 1000000) : 0;
      Serial.printf("[REC] %lu s | %.1f fps saved | camera wait %.1f ms | SD write %.1f ms avg, %lu ms max | %.1f MB\n",
                    (unsigned long)secs, winFrames * 1000.0f / (now - lastLog),
                    winFrames ? winWaitUs / 1000.0f / winFrames : 0, winFrames ? winWriteUs / 1000.0f / winFrames : 0,
                    (unsigned long)(winMaxWriteUs / 1000), mov.bytesWritten() / (1024.0 * 1024.0));
      lastLog = now;
      winWaitUs = winWriteUs = 0;
      winMaxWriteUs = winFrames = 0;
    }
  }

  // Write the index and close the file
  uint32_t frames = mov.frameCount();
  bool saved = mov.finish();
  uint64_t bytes = mov.bytesWritten();
  f.close();
  if (frames == 0) SD_MMC.remove(path);
  if (frames > 0) nextVideoNum = num + 1;

  pinMode(TFT_MOSI, INPUT_PULLUP);
  sdEnd();  // display restarted, screen cleared
  saveSettings();  // remember the file counter
  setPreviewMode();

  // Where did the time go? If frames were dropped the SD card couldn't keep up; if not, the
  // camera's frame rate was the limit.
  uint32_t interval = mov.minFrameIntervalMs();
  float camFps = interval ? 1000.0f / interval : 0;
  uint32_t dropped = mov.droppedEstimate();
  bool sdLimited = dropped > frames / 50;  // more than 2% dropped
  if (frames) {
    Serial.printf("[REC] Per frame: camera wait %.1f ms, SD write %.1f ms avg / %lu ms max. Queue %d buffers.\n",
                  waitUs / 1000.0f / frames, writeUs / 1000.0f / frames, (unsigned long)(maxWriteUs / 1000), recFbCount);
    Serial.printf("[REC] Camera delivered up to %.1f fps; about %lu frames dropped. Limit: %s\n", camFps,
                  (unsigned long)dropped, sdLimited ? "SD card (try a smaller size, higher quality number, or faster card)" : "camera frame rate");
  }

  const char *why = reason == STOP_FULL ? "SD card or video length limit reached" :
                    reason == STOP_WRITE_ERROR ? "SD card write error" :
                    reason == STOP_CAMERA ? "Camera stopped sending frames" : "";
  Serial.printf("[REC] Stopped (%s): %s, %lu frames, %lu ms, %llu bytes, %s\n",
                why[0] ? why : "STOP", path, (unsigned long)frames, (unsigned long)mov.durationMs(),
                (unsigned long long)bytes, saved ? "saved" : "NOT saved");

  // Summary
  // (kept short so each line fits the panel)
  char l1[48], l2[48], l3[48];
  uint32_t ms = mov.durationMs();
  float fps = ms ? frames * 1000.0f / ms : 0;
  snprintf(l1, sizeof(l1), "%lu:%02lu   %dx%d   %.1f fps", (unsigned long)(ms / 60000), (unsigned long)((ms / 1000) % 60), w, h, fps);
  snprintf(l2, sizeof(l2), "%lu frames, %.1f MB", (unsigned long)frames, bytes / (1024.0 * 1024.0));
  if (sdLimited) {
    snprintf(l3, sizeof(l3), "SD too slow, %lu frames lost", (unsigned long)dropped);
  } else {
    snprintf(l3, sizeof(l3), "Camera max %.0f fps, %lu lost", camFps, (unsigned long)dropped);
  }
  if (saved) {
    showMessage(name, COL_OK, l1, l2, why[0] ? why : l3, 6000);
  } else {
    showMessage("Video not saved", COL_ERR, frames ? why : "No frames recorded", l2, "", 5000);
  }

  tft.fillScreen(COL_BG);
  enterLive();
}
