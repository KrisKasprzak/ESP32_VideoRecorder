# ESP32-CAM Video Recorder

A pocket video recorder built from an AI-Thinker ESP32-CAM and a 2.8" touch display. The live camera picture is shown on the screen. Tap **REC** to record a video to the microSD card (at the camera's full resolution by default), then tap **STOP** to save it. No WiFi or cloud is needed.

YouTube Video COMING SOON

## Features

- Live camera preview on a 320x240 touch display
- On-screen **REC / STOP** buttons
- Videos are recorded at the camera's **maximum resolution** (1600x1200 on the OV2640) by default, or a smaller size for more frames per second
- A **frame queue** in PSRAM keeps the camera capturing while the SD card is busy
- Each recording goes to a new file: `/Videos/Video_001.mov`, `Video_002.mov`, ... Existing files are never overwritten.
- **Setup** overlay to change **video size**, **JPEG quality**, **brightness**, and **contrast**, with the live picture still running above it
- On-screen **touch calibration**
- Calibration, video size, JPEG quality, brightness, contrast, and the file counter are saved in **EEPROM**

## Screens

Shown at the display's real size (320x240). The camera pictures are simulated.

| Live camera | Recording |
|---|---|
| ![Live camera preview with Setup, file name, and REC](Images/03a_live_camera.png) | ![Recording: REC badge, file name, and STOP](Images/03b_recording.png) |

https://github.com/KrisKasprzak/ESP32_VideoRecorder/blob/main/Images/03a_live_camera.png

| SD card check at boot | SD card found |
|---|---|
| ![Checking SD card](Images/02a_sd_checking.png) | ![SD card found, free space shown](Images/02b_sd_card_ok.png) |

| Touch calibration, step 1 | Step 2 | Draw to test |
|---|---|---|
| ![Tap the top-left crosshair](Images/01a_calibration_step1.png) | ![Tap the bottom-right crosshair](Images/01b_calibration_step2.png) | ![Dots follow your finger](Images/01c_calibration_draw_test.png) |

## Video format

Videos are **Motion-JPEG in a QuickTime `.mov` file**. The ESP32 has no H.264 encoder, but the camera already produces a JPEG for every frame, so those frames are saved as they arrive. Each frame keeps its real capture time, so playback runs at the right speed even when the frame rate changes.

They play in **VLC**, **QuickTime Player**, **ffmpeg/ffplay**, and most video editors. To convert one to a smaller H.264 MP4 on a PC:

```
ffmpeg -i Video_001.mov -c:v libx264 -crf 23 -pix_fmt yuv420p Video_001.mp4
```

## Frame rate

Two things limit how many frames per second get saved:

1. **The camera.** The OV2640 can only deliver about 15 fps at sizes above 800x600, about 30 fps up to 800x600, and about 60 fps up to 400x296. These are the sensor's own limits, so the ESP32 may get somewhat less.
2. **The SD card.** Through the ESP32-CAM's 1-bit SD interface, big frames (80-200 KB at 1600x1200) can't be written as fast as the camera makes them.

So **video size** (Setup > Size) is the main way to get more frames per second:

| Size | Pixels | Camera limit (OV2640) | Notes |
|---|---|---|---|
| Max | 1600x1200 | ~15 fps | default; SD card is usually the limit |
| 720p | 1280x720 | ~15 fps | smaller frames, so more of them get saved |
| SVGA | 800x600 | ~30 fps | |
| VGA | 640x480 | ~30 fps | |
| CIF | 400x296 | ~60 fps | best for slow motion |
| QVGA | 320x240 | ~60 fps | |

(With an OV5640, Max is 2592x1944 and a 1080p choice appears too.)

Other things that help: a higher JPEG quality number (smaller frames), a fast card (U3 / A1), and formatting the card FAT32 with **64 KB clusters** ("allocation unit size"), which means less file-system work while the video grows.

### Frame queue

The camera runs with a queue of frame buffers in PSRAM (about 7-8, each big enough for a full 1600x1200 frame), handed out oldest first. When the SD card pauses for a moment, which all cards do now and then, the camera keeps filling the queue, and those frames are saved once the card catches up. Frames are only lost when the whole queue is full. The live preview simply skips ahead to the newest frame.

When you tap REC, the sketch mounts the card and creates the file, then switches the camera to the video size without restarting it, so it keeps its exposure and white balance. Recording starts about half a second after the tap. The Serial Monitor shows the exact time ("First frame saved ... ms after REC was tapped"). Brightness may shift slightly in the first fraction of a second while the camera adjusts to the new size.

### Finding the bottleneck

The summary after **STOP** shows the frame rate saved and either **"Camera max N fps"** (the camera was the limit) or **"SD too slow, N frames lost"** (the card was the limit). The Serial Monitor (115200 baud) shows more detail every 2 seconds:

```
[REC] 6 s | 27.5 fps saved | camera wait 31.2 ms | SD write 4.8 ms avg, 95 ms max | 3.1 MB
```

- **camera wait** high, **SD write** low: the camera is the limit. A smaller size raises it.
- **SD write** high, frames lost: the card is the limit. Use a smaller size, a higher quality number, or a faster card.

### Slow motion

The camera can't do high-speed video (240 fps needs a dedicated high-speed sensor, as in phones and action cameras), but CIF or QVGA at up to about 60 fps slowed down 2-4x still looks good:

- **VLC:** *Playback > Speed > Slower* (or press `[`).
- **Make a slow-motion copy with ffmpeg** (4x slower):

  ```
  ffmpeg -i Video_001.mov -vf "setpts=4*PTS" -c:v libx264 -crf 20 -pix_fmt yuv420p Video_001_slow.mp4
  ```

## Hardware

| Part | Notes |
|---|---|
| AI-Thinker ESP32-CAM with OV2640 camera | must have PSRAM (the AI-Thinker board does) |
| ESP32-CAM-MB USB programmer board | for uploading and the Serial Monitor |
| 2.8" ILI9341 SPI TFT with XPT2046 touch (320x240) | |
| microSD card | FAT32, 32 GB or smaller, fast card recommended |

## Wiring

| Display / touch pin | ESP32-CAM |
|---|---|
| VCC | 5V |
| GND | GND |
| CS | GPIO 15 |
| RESET | 3.3V (the sketch uses a software reset) |
| DC | GPIO 2 |
| SDI (MOSI) | GPIO 13 |
| SCK | GPIO 14 |
| LED (backlight) | 3.3V |
| SDO (MISO) | not connected |
| T_CLK | GPIO 14 (shared with SCK) |
| T_DIN | GPIO 13 (shared with SDI) |
| T_DO | GPIO 4 (also the flash LED) |
| T_CS | GPIO 12 |
| T_IRQ | not connected |

**GPIO 12** must be low at power-up or the ESP32 won't boot. If yours won't boot with T_CS connected, burn the flash-voltage fuse once: `espefuse.py set_flash_voltage 3.3V` (permanent).

## Why the screen freezes while recording

The microSD slot and the display share **GPIO 2, 14, and 15**, so only one of them can be used at a time. A video needs the card for the whole recording, so:

- While recording, the screen keeps showing **the last preview frame**, with **REC**, the file name, and **STOP** drawn on top.
- **STOP still works.** Between frames, the sketch briefly takes back the card's clock pin (GPIO 14) and reads the touch controller directly. The card and the display both ignore this.
- Progress is printed to the Serial Monitor every 2 seconds.
- When you stop, the screen comes back and shows a summary (length, resolution, frames, fps, size).

## Software

1. Install the **ESP32 board package**, version 3.x (tested with 3.3.11): https://github.com/espressif/arduino-esp32
2. Install these libraries (*Tools > Manage Libraries*):

   | Library | Link |
   |---|---|
   | Adafruit GFX Library (and Adafruit BusIO) | https://github.com/adafruit/Adafruit-GFX-Library |
   | Adafruit ILI9341 | https://github.com/adafruit/Adafruit_ILI9341 |
   | TJpg_Decoder (Bodmer) | https://github.com/Bodmer/TJpg_Decoder |
   | XPT2046_Touchscreen (Paul Stoffregen) | https://github.com/PaulStoffregen/XPT2046_Touchscreen |

3. Board settings: **AI Thinker ESP32-CAM**, partition scheme **Huge APP (3MB No OTA/1MB SPIFFS)**.
4. Open `ESP32_VideoRecorder.ino` and upload.

## Using it

| Action | Touch | Serial Monitor |
|---|---|---|
| Start recording | **REC** | `r` |
| Stop and save | **STOP** | `s` |
| Video size / JPEG quality / brightness / contrast | **Setup**, then **-** / **+**, then **Done** to save. Size: **-** = smaller, more frames per second. Quality: lower number = sharper, bigger files (recordings only; the preview always uses 12). | |
| Touch calibration | **Setup > Calibrate**, or tap the splash screen during the countdown at boot | `c` |

Touch calibration runs automatically the first time: tap the two crosshairs, then draw on the screen to test it.

Recording also stops on its own if the card is nearly full, the file reaches the 4 GB FAT32 limit, or the frame index is full (100,000 frames, about 5 hours at 5 fps).

## Settings

In the **User settings** section near the top of the sketch:

| Setting | What it does |
|---|---|
| `VIDEO_JPEG_QUALITY` | default JPEG quality, used until you change it in Setup: 4 (best, biggest, slowest) to 63. Higher numbers give more frames per second. |
| `DEFAULT_BRIGHTNESS`, `DEFAULT_CONTRAST` | used until you change them on the Setup screen |
| `CAMERA_SATURATION`, `CAMERA_AE_LEVEL`, `CAMERA_GAIN_CEILING` | other picture settings |
| `CAMERA_MIRROR`, `CAMERA_FLIP` | flip the picture |
| `CAMERA_XCLK_HZ` | camera clock, default 20 MHz. 24 MHz gives about 20% more frames per second (1600x1200: about 15 fps instead of 12.5) but may be unstable on some boards. |

## Picture quality

The OV2640 is a small 2 MP sensor with a fixed-focus lens, so don't expect phone-camera video. What helps most:

1. **Focus the lens.** Many modules come slightly out of focus, with the lens glued in place for distant scenes. Hold the board, carefully break the glue dot, and turn the lens in small steps while watching the live preview (or record short test clips).
2. **JPEG quality** (Setup): 8-10 gives fewer compression artifacts than the default 12, at the cost of bigger frames and fewer frames per second. Values of 4-6 can produce frames too big for the camera's buffer at 1600x1200, which shows up as dropped or broken frames.
3. **Bright, sunny scenes:** the sky blows out easily. Try `CAMERA_AE_LEVEL = -1`, or lower the brightness in Setup.
4. **Dim scenes:** a lower `CAMERA_GAIN_CEILING` (e.g. `GAINCEILING_4X`) gives less noise but a darker picture.

## Troubleshooting

| Problem | Try |
|---|---|
| Video won't play | Use VLC. Videos are only complete after **STOP**: if the power is cut while recording, the file can't be played. |
| "SD card write error" | Use a different or faster card, formatted FAT32. If it keeps happening, add `SDMMC_FREQ_DEFAULT` as the 4th argument of `SD_MMC.begin(...)` in `sdBegin()`. The card then runs at 20 MHz instead of 40 MHz, which is slower but more tolerant of long wires. |
| STOP doesn't respond | Recalibrate (Setup > Calibrate). Typing `s` in the Serial Monitor always works. |
| Picture looks garbled while recording | It's only the frozen preview, the video itself is fine. The screen is fully redrawn after STOP. |
| Live picture freezes | The camera is restarted automatically after 3 seconds without frames (the Serial Monitor says so). If it keeps happening, set *Tools > Core Debug Level* to **Warn**, re-upload, and look for `cam_hal` messages in the Serial Monitor. Also check the 5V supply: the camera and display together need a solid 5V, 1A or more. |
| Garbled live picture | Lower the SPI speed in `setupDisplay()`: `tft.begin(20000000)` |
| Won't boot after wiring the touch panel | see the GPIO 12 note above |

## Files

| File | What it is |
|---|---|
| `ESP32_VideoRecorder.ino` | the sketch: display, touch, Setup, recording |
| `MovWriter.h` | writes the Motion-JPEG `.mov` files |
| `board_config.h`, `camera_pins.h` | camera model and pins (from Espressif's CameraWebServer example) |
| `Images/` | screenshots of the display, used in this README |

## Coming later

Playback of recorded videos on the screen. The `.mov` files keep a simple table of where each frame is and how long it lasts, so a player only has to read that table and draw the JPEG frames one by one.

## License

MIT. See [LICENSE](LICENSE). `camera_pins.h` is from Espressif (Apache License 2.0).
