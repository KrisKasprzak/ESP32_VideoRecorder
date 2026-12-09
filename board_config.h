#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

//
// PSRAM is required: frames are captured at the camera's maximum resolution and the video's
// frame index is kept in PSRAM. The AI-Thinker ESP32-CAM has PSRAM.
//
// Arduino IDE board settings: "AI Thinker ESP32-CAM", partition scheme "Huge APP (3MB No OTA/1MB SPIFFS)".

// ===================
// Select camera model
// ===================
#define CAMERA_MODEL_AI_THINKER  // Has PSRAM
//#define CAMERA_MODEL_WROVER_KIT // Has PSRAM
//#define CAMERA_MODEL_M5STACK_PSRAM // Has PSRAM
#include "camera_pins.h"

// GPIO 4 (flash LED on the AI-Thinker board) is also the touch panel's T_DO line, so the flash
// LED is not used by this sketch.
#undef LED_GPIO_NUM

#endif  // BOARD_CONFIG_H
