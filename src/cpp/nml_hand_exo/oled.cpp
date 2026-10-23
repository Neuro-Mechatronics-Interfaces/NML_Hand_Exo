#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "config.h"
#include "oled.h"

// ---- Animation frames (brain animation for startup - 64x64 mono bitmap) ----
// Auto-generated from https://wokwi.com/animator
#define BRAIN_FRAME_DELAY_MS (42)
#define BRAIN_FRAME_WIDTH    (64)
#define BRAIN_FRAME_HEIGHT   (64)

// Reduced frame set (8 frames shown, original has 24)
const byte PROGMEM brainFrames[][512] = {
  {0,0,0,252,31,128,0,0,0,0,15,254,127,240,0,0,0,0,63,255,255,252,0,0,0,0,120,3,192,30,0,0,0,1,224,3,192,7,0,0,0,1,192,1,128,3,128,0,0,3,128,1,128,1,192,0,0,7,0,1,128,0,224,0,0,15,0,1,128,0,248,0,0,126,0,1,128,0,126,0,0,248,0,1,128,0,31,0,1,224,0,1,128,0,3,128,3,128,0,1,128,0,1,192,7,0,1,129,128,0,0,224,14,0,1,129,128,0,0,112,14,0,1,129,128,0,0,112,12,0,3,129,128,96,0,48,28,0,15,1,128,112,0,56,28,0,254,1,128,112,0,24,24,0,248,1,128,56,0,24,24,0,0,1,128,56,0,24,24,0,0,1,128,30,0,24,24,0,0,1,128,15,128,24,24,0,0,1,128,7,248,24,24,0,0,1,128,1,252,24,24,0,0,1,128,0,0,56,28,0,0,1,128,0,0,56,28,15,192,1,128,0,0,56,12,127,240,1,128,0,0,48,15,249,252,1,128,0,0,112,7,192,30,1,128,0,0,112,7,128,4,1,128,0,0,224,7,0,0,1,128,0,1,224,14,0,0,1,128,0,3,240,28,0,0,1,128,0,7,184,28,0,0,1,128,0,63,56,28,0,0,1,128,7,252,24,24,0,0,1,128,7,224,24,24,0,0,1,128,0,0,24,24,7,128,1,128,0,0,24,28,3,224,1,128,0,0,56,28,0,240,1,128,0,0,56,14,0,56,1,128,0,0,112,7,0,24,1,128,0,0,224,3,192,28,1,128,0,3,224,1,240,12,1,128,0,15,128,0,224,14,1,129,0,7,0,0,224,14,1,129,128,7,0,0,224,14,1,129,128,7,0,0,192,6,1,129,128,3,0,0,192,6,1,129,128,3,0,0,192,0,1,129,192,3,0,0,224,0,1,128,192,7,0,0,96,0,1,128,224,15,0,0,112,0,1,128,120,30,0,0,60,0,1,128,63,252,0,0,31,224,1,128,15,240,0,0,7,224,1,128,14,0,0,0,1,240,1,128,12,0,0,0,0,112,3,192,28,0,0,0,0,56,7,192,120,0,0,0,0,31,255,255,240,0,0,0,0,15,254,127,192,0,0,0,0,1,240,31,0,0,0},
  {0,0,0,248,31,128,0,0,0,0,15,254,127,240,0,0,0,0,63,255,255,252,0,0,0,0,120,3,224,30,0,0,0,1,224,3,192,7,128,0,0,1,192,3,192,3,128,0,0,3,128,1,128,1,192,0,0,7,0,1,128,0,224,0,0,15,0,1,128,0,248,0,0,126,0,1,128,0,126,0,0,248,0,1,128,0,31,0,1,224,0,1,128,0,3,128,3,128,0,1,128,0,1,192,7,0,1,129,128,0,0,224,14,0,1,129,128,0,0,112,14,0,1,129,128,0,0,112,12,0,3,129,128,96,0,48,28,0,15,1,128,112,0,56,28,0,254,1,128,112,0,56,28,0,248,1,128,56,0,24,28,0,0,1,128,56,0,24,24,0,0,1,128,30,0,24,24,0,0,1,128,15,128,24,24,0,0,1,128,3,248,24,28,0,0,1,128,0,252,24,28,0,0,1,128,0,0,56,28,0,0,1,128,0,0,56,12,31,192,1,128,0,0,56,14,127,248,1,128,0,0,48,15,248,252,1,128,0,0,112,7,192,14,1,128,0,0,96,7,128,4,1,128,0,0,224,7,0,0,1,128,0,1,224,14,0,0,1,128,0,3,240,12,0,0,1,128,0,7,176,28,0,0,1,128,0,63,56,28,0,0,1,128,7,252,24,24,0,0,1,128,7,224,24,24,0,0,1,128,0,0,24,24,7,128,1,128,0,0,24,28,3,224,1,128,0,0,56,28,0,240,1,128,0,0,48,14,0,56,1,128,0,0,112,7,0,56,1,128,0,0,224,3,192,28,1,128,0,3,192,1,240,28,1,128,0,15,128,0,224,12,1,129,0,7,0,0,224,14,1,129,128,7,0,0,224,14,1,129,128,7,0,0,192,14,1,129,128,3,0,0,192,6,1,129,128,3,0,0,192,0,1,129,192,3,0,0,224,0,1,129,192,7,0,0,224,0,1,128,224,14,0,0,112,0,1,128,120,30,0,0,60,0,1,128,63,252,0,0,31,224,1,128,31,240,0,0,15,224,1,128,14,0,0,0,1,240,1,128,28,0,0,0,0,48,3,192,60,0,0,0,0,62,7,224,248,0,0,0,0,15,255,127,224,0,0,0,0,7,252,63,128,0,0,0,0,0,96,0,0,0,0},
  {0,0,0,240,15,0,0,0,0,0,15,252,63,240,0,0,0,0,63,254,255,252,0,0,0,0,248,7,224,30,0,0,0,1,224,3,192,7,128,0,0,1,192,3,192,3,128,0,0,3,128,1,128,1,192,0,0,7,0,1,128,0,224,0,0,15,0,1,128,0,248,0,0,126,0,1,128,0,126,0,0,248,0,1,128,0,31,0,1,224,0,1,128,0,3,128,3,128,0,1,128,0,1,192,7,0,1,129,128,0,0,224,6,0,1,129,128,0,0,96,14,0,3,129,128,0,0,112,14,0,3,129,128,96,0,48,12,0,15,1,128,112,0,56,28,0,254,1,128,48,0,56,28,0,248,1,128,56,0,56,28,0,0,1,128,28,0,24,28,0,0,1,128,14,0,24,28,0,0,1,128,7,192,24,28,0,0,1,128,3,248,56,28,0,0,1,128,0,252,56,28,0,0,1,128,0,0,56,12,0,0,1,128,0,0,56,12,31,224,1,128,0,0,56,14,127,248,1,128,0,0,112,7,240,60,1,128,0,0,112,7,192,14,1,128,0,0,96,7,128,4,1,128,0,0,224,7,0,0,1,128,0,1,224,14,0,0,1,128,0,3,240,12,0,0,1,128,0,15,48,12,0,0,1,128,0,126,48,28,0,0,1,128,7,248,56,28,0,0,1,128,7,192,56,28,0,0,1,128,0,0,56,28,7,128,1,128,0,0,56,28,3,192,1,128,0,0,48,12,1,224,1,128,0,0,112,14,0,112,1,128,0,0,96,7,0,56,1,128,0,0,224,3,192,28,1,128,0,3,192,1,240,28,1,128,0,15,128,0,224,12,1,129,0,7,0,0,224,14,1,131,128,7,0,0,224,14,1,129,128,7,0,0,192,14,1,129,128,3,0,0,192,6,1,129,128,3,0,0,192,0,1,129,192,3,0,0,224,0,1,129,192,7,0,0,224,0,1,128,224,14,0,0,112,0,1,128,120,30,0,0,60,0,1,128,63,252,0,0,31,224,1,128,31,240,0,0,15,224,1,128,15,128,0,0,1,240,1,128,28,0,0,0,0,56,3,192,60,0,0,0,0,62,7,240,248,0,0,0,0,15,255,127,224,0,0,0,0,7,252,63,128,0,0,0,0,0,96,0,0,0,0},
  {0,0,0,96,2,0,0,0,0,0,15,248,63,240,0,0,0,0,63,254,127,252,0,0,0,0,248,15,240,63,0,0,0,1,224,7,192,7,0,0,0,3,192,3,192,3,128,0,0,3,128,3,192,1,192,0,0,7,0,1,128,0,224,0,0,31,0,1,128,0,248,0,0,126,0,1,128,0,126,0,0,240,0,1,128,0,31,0,1,224,0,1,128,0,3,128,3,128,0,1,128,0,1,192,3,0,1,129,128,0,0,224,7,0,1,193,128,0,0,96,6,0,3,129,128,0,0,112,14,0,7,129,128,112,0,112,14,0,15,1,128,112,0,48,14,0,254,1,128,48,0,56,12,0,248,1,128,56,0,56,12,0,0,1,128,28,0,56,12,0,0,1,128,14,0,24,12,0,0,1,128,7,192,24,12,0,0,1,128,3,248,56,12,0,0,1,128,0,252,56,12,0,0,1,128,0,0,56,12,1,0,1,128,0,0,56,14,31,224,1,128,0,0,48,14,127,248,1,128,0,0,112,7,240,60,1,128,0,0,112,7,192,14,1,128,0,0,96,7,128,4,1,128,0,0,224,7,0,0,1,128,0,1,224,14,0,0,1,128,0,3,240,12,0,0,1,128,0,15,112,12,0,0,1,128,0,254,48,28,0,0,1,128,7,248,48,28,0,0,1,128,7,192,56,28,0,0,1,128,0,0,56,28,7,0,1,128,0,0,48,12,3,192,1,128,0,0,48,12,1,224,1,128,0,0,112,14,0,112,1,128,0,0,224,7,0,56,1,128,0,1,224,3,192,24,1,128,0,3,192,1,240,28,1,128,0,15,128,0,224,12,1,129,0,7,0,0,224,14,1,131,128,6,0,0,224,14,1,129,128,7,0,0,192,14,1,129,128,3,0,0,192,6,1,129,128,3,0,0,192,0,1,129,192,3,0,0,192,0,1,129,192,7,0,0,224,0,1,128,224,14,0,0,112,0,1,128,248,30,0,0,60,0,1,128,63,252,0,0,31,224,1,128,31,248,0,0,15,224,1,128,15,128,0,0,1,240,1,128,28,0,0,0,0,56,3,192,60,0,0,0,0,30,7,248,248,0,0,0,0,15,255,127,224,0,0,0,0,3,252,63,128,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,64,0,0,0,0,0,0,15,248,31,240,0,0,0,0,63,252,127,252,0,0,0,0,248,15,240,63,0,0,0,1,224,7,224,7,0,0,0,3,192,3,192,3,128,0,0,3,128,3,192,1,192,0,0,7,0,1,128,0,224,0,0,31,0,1,128,0,248,0,0,126,0,1,128,0,126,0,0,240,0,1,128,0,31,0,1,224,0,1,128,0,3,128,3,128,0,1,128,0,1,192,3,128,1,129,128,0,0,224,7,0,1,129,128,0,0,224,7,0,3,129,128,0,0,112,6,0,7,129,128,112,0,112,14,0,31,1,128,112,0,48,14,0,252,1,128,48,0,48,12,0,248,1,128,56,0,56,12,0,0,1,128,28,0,56,12,0,0,1,128,15,0,24,12,0,0,1,128,7,224,56,12,0,0,1,128,1,248,56,12,0,0,1,128,0,124,56,12,0,0,1,128,0,0,56,14,1,0,1,128,0,0,56,14,31,240,1,128,0,0,48,14,127,248,1,128,0,0,112,7,240,28,1,128,0,0,112,7,192,14,1,128,0,0,96,7,128,4,1,128,0,0,224,7,0,0,1,128,0,1,224,14,0,0,1,128,0,7,240,14,0,0,1,128,0,15,112,12,0,0,1,128,0,254,48,28,0,0,1,128,7,248,48,28,0,0,1,128,7,192,48,28,0,0,1,128,0,0,56,28,7,0,1,128,0,0,48,12,3,192,1,128,0,0,48,14,1,224,1,128,0,0,112,14,0,112,1,128,0,0,224,7,0,56,1,128,0,1,224,3,192,24,1,128,0,3,192,1,240,28,1,128,0,15,128,0,224,12,1,129,0,7,0,0,224,12,1,131,128,6,0,0,224,14,1,129,128,7,0,0,192,14,1,129,128,3,0,0,192,6,1,129,128,3,0,0,192,0,1,129,128,3,0,0,192,0,1,129,192,7,0,0,224,0,1,128,224,6,0,0,112,0,1,128,240,30,0,0,56,0,1,128,63,252,0,0,31,224,1,128,31,248,0,0,15,224,1,128,15,128,0,0,1,240,3,128,28,0,0,0,0,56,3,192,60,0,0,0,0,31,7,249,248,0,0,0,0,15,254,127,224,0,0,0,0,3,252,31,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,15,248,31,240,0,0,0,0,63,252,127,252,0,0,0,0,248,30,240,63,0,0,0,1,224,7,224,7,128,0,0,3,192,3,192,3,128,0,0,3,128,3,192,1,192,0,0,7,0,1,128,0,224,0,0,31,0,1,128,0,248,0,0,126,0,1,128,0,126,0,0,240,0,1,128,0,31,0,1,224,0,1,128,0,3,128,3,128,0,1,128,0,1,192,3,128,1,129,128,0,0,224,7,0,1,129,128,0,0,224,7,0,3,129,128,0,0,112,6,0,7,1,128,112,0,112,14,0,31,1,128,112,0,48,14,0,252,1,128,56,0,48,14,0,248,1,128,56,0,56,12,0,0,1,128,28,0,56,12,0,0,1,128,15,0,56,12,0,0,1,128,7,224,56,12,0,0,1,128,1,248,56,12,0,0,1,128,0,124,56,12,0,0,1,128,0,0,56,14,3,128,1,128,0,0,56,14,31,240,1,128,0,0,48,6,127,248,1,128,0,0,112,7,240,28,1,128,0,0,112,7,192,14,1,128,0,0,96,7,128,4,1,128,0,0,224,7,0,0,1,128,0,1,224,14,0,0,1,128,0,7,240,14,0,0,1,128,0,31,112,12,0,0,1,128,0,252,48,28,0,0,1,128,7,240,48,28,0,0,1,128,7,128,48,28,0,0,1,128,0,0,48,12,7,0,1,128,0,0,48,12,3,192,1,128,0,0,112,14,1,224,1,128,0,0,112,14,0,112,1,128,0,0,224,7,0,56,1,128,0,1,192,3,192,56,1,128,0,3,192,1,240,28,1,128,0,15,128,0,224,28,1,129,0,6,0,0,224,12,1,131,128,6,0,0,224,14,1,129,128,7,0,0,192,14,1,129,128,3,0,0,192,6,1,129,128,3,0,0,192,0,1,129,128,3,0,0,192,0,1,129,192,7,0,0,224,0,1,129,192,6,0,0,112,0,1,128,240,30,0,0,120,0,1,128,127,252,0,0,31,224,1,128,31,248,0,0,15,224,1,128,15,192,0,0,1,240,3,128,28,0,0,0,0,56,3,192,60,0,0,0,0,31,15,255,248,0,0,0,0,15,254,127,224,0,0,0,0,3,248,31,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,15,248,31,240,0,0,0,0,63,252,127,252,0,0,0,0,248,30,240,63,0,0,0,1,224,7,224,7,128,0,0,3,192,3,192,3,128,0,0,3,128,3,192,1,192,0,0,7,0,1,128,0,224,0,0,31,0,1,128,0,248,0,0,126,0,1,128,0,126,0,0,240,0,1,128,0,31,0,1,224,0,1,128,0,3,128,3,128,0,1,128,0,1,192,3,128,1,129,128,0,0,224,7,0,1,129,128,0,0,224,7,0,3,129,128,0,0,112,6,0,7,1,128,112,0,112,6,0,31,1,128,112,0,48,14,0,252,1,128,56,0,48,14,0,248,1,128,56,0,56,14,0,0,1,128,28,0,56,14,0,0,1,128,15,0,56,14,0,0,1,128,7,224,56,14,0,0,1,128,1,248,56,14,0,0,1,128,0,124,56,14,0,0,1,128,0,0,56,14,3,128,1,128,0,0,56,14,31,240,1,128,0,0,48,6,127,248,1,128,0,0,112,7,240,28,1,128,0,0,112,7,192,14,1,128,0,0,96,7,128,4,1,128,0,0,224,7,0,0,1,128,0,1,224,14,0,0,1,128,0,7,240,14,0,0,1,128,0,31,112,12,0,0,1,128,0,252,48,12,0,0,1,128,7,240,48,28,0,0,1,128,7,128,48,12,0,0,1,128,0,0,48,12,7,0,1,128,0,0,48,12,3,192,1,128,0,0,112,14,1,224,1,128,0,0,112,14,0,112,1,128,0,0,224,7,0,56,1,128,0,1,192,3,192,56,1,128,0,3,192,1,240,28,1,128,0,7,128,0,224,28,1,129,0,6,0,0,224,12,1,131,128,6,0,0,224,14,1,129,128,7,0,0,192,14,1,129,128,3,0,0,192,6,1,129,128,3,0,0,192,0,1,129,128,7,0,0,192,0,1,129,192,7,0,0,224,0,1,129,192,7,0,0,112,0,1,128,240,14,0,0,120,0,1,128,127,252,0,0,31,224,1,128,31,248,0,0,15,224,1,128,15,192,0,0,3,240,3,128,28,0,0,0,0,56,3,192,60,0,0,0,0,31,15,255,248,0,0,0,0,15,254,127,224,0,0,0,0,3,248,31,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,248,31,128,0,0,0,0,15,254,127,240,0,0,0,0,63,255,255,252,0,0,0,0,120,3,192,30,0,0,0,1,224,3,192,7,0,0,0,1,192,1,128,3,128,0,0,3,128,1,128,1,192,0,0,7,0,1,128,0,224,0,0,15,0,1,128,0,248,0,0,126,0,1,128,0,126,0,0,248,0,1,128,0,31,0,1,224,0,1,128,0,3,128,3,128,0,1,128,0,1,192,7,0,1,129,128,0,0,224,14,0,1,129,128,0,0,112,14,0,1,129,128,0,0,112,12,0,3,129,128,96,0,48,28,0,15,1,128,112,0,56,28,0,254,1,128,112,0,24,24,0,248,1,128,56,0,24,24,0,0,1,128,56,0,24,24,0,0,1,128,30,0,24,24,0,0,1,128,15,128,24,24,0,0,1,128,7,248,24,24,0,0,1,128,1,252,24,24,0,0,1,128,0,0,56,28,0,0,1,128,0,0,56,28,15,192,1,128,0,0,56,12,127,240,1,128,0,0,48,15,249,252,1,128,0,0,112,7,192,30,1,128,0,0,112,7,128,4,1,128,0,0,224,7,0,0,1,128,0,1,224,14,0,0,1,128,0,3,240,28,0,0,1,128,0,7,184,28,0,0,1,128,0,63,56,28,0,0,1,128,7,252,24,24,0,0,1,128,7,224,24,24,0,0,1,128,0,0,24,24,7,128,1,128,0,0,24,28,3,224,1,128,0,0,56,28,0,240,1,128,0,0,56,14,0,56,1,128,0,0,112,7,0,24,1,128,0,0,224,3,192,28,1,128,0,3,224,1,240,12,1,128,0,15,128,0,224,14,1,129,0,7,0,0,224,14,1,129,128,7,0,0,224,14,1,129,128,7,0,0,192,6,1,129,128,3,0,0,192,6,1,129,128,3,0,0,192,0,1,129,192,3,0,0,224,0,1,128,192,7,0,0,96,0,1,128,224,15,0,0,112,0,1,128,120,30,0,0,60,0,1,128,63,252,0,0,31,224,1,128,15,240,0,0,7,224,1,128,14,0,0,0,1,240,1,128,12,0,0,0,0,112,3,192,28,0,0,0,0,56,7,192,120,0,0,0,0,31,255,255,240,0,0,0,0,15,254,127,192,0,0,0,0,1,240,31,0,0,0}
};

// ---- Internal state ----
static bool sEnabled = OLED_ENABLED_DEFAULT;
static uint8_t sAddr = 0;
static bool sInitialized = false;

static Adafruit_SSD1306 sDisplay(OLED_SCREEN_WIDTH, OLED_SCREEN_HEIGHT, &Wire, -1);

static ExoState sState = EXO_READY;
static ExoState sLastPainted = static_cast<ExoState>(0xFF);
static uint32_t sNextAllowedMs = 0;
static uint32_t sStartupCompleteMs = 0;
static bool sRemoteMenuVisible = false;
static bool sRemoteMenuDirty = false;
static String sRemoteTitle;
static String sRemoteLine1;
static String sRemoteLine2;
static String sRemoteLine3;
static bool sRemoteBluetoothLive = false;
static bool sBluetoothActivityVisible = false;
static bool sBluetoothActivityDirty = false;
static uint32_t sBluetoothActivityUntilMs = 0;
static String sBluetoothActivityText;
static constexpr uint32_t OLED_BT_ACTIVITY_MS = 900;

// ---- Helpers ----
static bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

static uint8_t detectOledAddr() {
  // Try primary address first (0x3C for 128x32, 0x3D for 128x64)
  if (i2cPresent(OLED_I2C_ADDR_PRIMARY)) return OLED_I2C_ADDR_PRIMARY;
  if (i2cPresent(OLED_I2C_ADDR_ALT))     return OLED_I2C_ADDR_ALT;
  return 0;
}

const __FlashStringHelper* oledGetStateText(ExoState s) {
  switch (s) {
    case EXO_READY:         return F("READY");
    case EXO_INDEX_PINCH:   return F("INDEX PINCH");
    case EXO_MIDDLE_PINCH:  return F("MIDDLE PINCH");
    case EXO_RING_PINCH:    return F("RING PINCH");
    case EXO_KEYGRIP_OPEN:  return F("KEYGRIP OPEN");
    case EXO_KEYGRIP_CLOSE: return F("KEYGRIP CLOSE");
    case EXO_GRASP_OPEN:    return F("-- REST --");
    case EXO_GRASP_CLOSE:   return F("GRASP CLOSE");
    case EXO_THUMB_FLEX:    return F("THUMB FLEX");
    case EXO_THUMB_EXTEND:  return F("THUMB EXT");
    case EXO_THUMB_REST:    return F("THUMB REST");
    case EXO_INDEX_FLEX:    return F("INDEX FLEX");
    case EXO_INDEX_EXTEND:  return F("INDEX EXT");
    case EXO_INDEX_REST:    return F("INDEX REST");
    case EXO_MIDDLE_FLEX:   return F("MID FLEX");
    case EXO_MIDDLE_EXTEND: return F("MID EXT");
    case EXO_MIDDLE_REST:   return F("MID REST");
    case EXO_RING_FLEX:     return F("RING FLEX");
    case EXO_RING_EXTEND:   return F("RING EXT");
    case EXO_RING_REST:     return F("RING REST");
    case EXO_PINKY_FLEX:    return F("PINKY FLEX");
    case EXO_PINKY_EXTEND:  return F("PINKY EXT");
    case EXO_PINKY_REST:    return F("PINKY REST");
    case EXO_WRIST_FLEX:    return F("WRIST FLEX");
    case EXO_WRIST_EXTEND:  return F("WRIST EXT");
    case EXO_WRIST_REST:    return F("WRIST REST");
    case EXO_RAD_FLEX:      return F("RAD FLEX");
    case EXO_RAD_EXTEND:    return F("RAD EXT");
    case EXO_RAD_REST:      return F("RAD REST");
    default:                return F("UNKNOWN");
  }
}

// Draw text optimized for 128x64 SSD1306 display
static void oledDisplayText(const String& text) {
  sDisplay.clearDisplay();
  sDisplay.setTextSize(2);  // 2x scale fits better on 128x64
  sDisplay.setTextColor(SSD1306_WHITE);
  sDisplay.setFont(NULL);   // Use default font

  // Split text and center vertically
  int16_t x1, y1;
  uint16_t w, h;
  sDisplay.getTextBounds(text, 0, 0, &x1, &y1, &w, &h);

  int16_t x = (OLED_SCREEN_WIDTH - (int)w) / 2;
  int16_t y = (OLED_SCREEN_HEIGHT - (int)h) / 2;
  if (x < 0) x = 0;
  if (y < 0) y = 0;

  sDisplay.setCursor(x, y);
  sDisplay.println(text);
  sDisplay.display();
}

static void oledDisplayRemoteMenu() {
  sDisplay.clearDisplay();
  sDisplay.setTextSize(1);
  sDisplay.setTextColor(SSD1306_WHITE);
  sDisplay.setFont(NULL);
  // The ordinary menu uses the first row for the previous item. This removes
  // the redundant REMOTE header and keeps the three-item scroll window
  // together: previous, selected, next. Other remote pages retain a short
  // title because their first row is not a navigation item.
  const bool navigationPage = sRemoteTitle == F("REMOTE");
  if (navigationPage) {
    sDisplay.setCursor(0, 0);
    sDisplay.println(sRemoteLine1);
    sDisplay.setCursor(0, 8);
    sDisplay.println(sRemoteLine2);
    sDisplay.setCursor(0, 16);
    sDisplay.println(sRemoteLine3);
  } else {
    sDisplay.setCursor(0, 0);
    sDisplay.println(sRemoteTitle);
    sDisplay.setCursor(0, 8);
    sDisplay.println(sRemoteLine1);
    sDisplay.setCursor(0, 16);
    sDisplay.println(sRemoteLine2);
    sDisplay.setCursor(0, 24);
    sDisplay.println(sRemoteLine3);
  }
  if (sRemoteBluetoothLive) {
    // Compact Bluetooth rune, inset from the right edge so an enclosure lip
    // cannot hide its outer stroke or the adjacent menu text.
    const int16_t x = OLED_SCREEN_WIDTH - 16;
    const int16_t y = 1;
    sDisplay.drawLine(x + 3, y, x + 3, y + 10, SSD1306_WHITE);
    sDisplay.drawLine(x + 3, y, x + 8, y + 4, SSD1306_WHITE);
    sDisplay.drawLine(x + 8, y + 4, x + 3, y + 6, SSD1306_WHITE);
    sDisplay.drawLine(x + 3, y + 5, x + 8, y + 8, SSD1306_WHITE);
    sDisplay.drawLine(x + 8, y + 8, x + 3, y + 10, SSD1306_WHITE);
  }
  sDisplay.display();
}

static void oledDisplayBluetoothActivity() {
  sDisplay.clearDisplay();
  sDisplay.setTextSize(1);
  sDisplay.setTextColor(SSD1306_WHITE);
  sDisplay.setFont(NULL);
  sDisplay.setCursor(0, 0);
  sDisplay.println(F("BT RX"));
  sDisplay.setCursor(0, 8);
  // Keep the diagnostic focused on the command prefix. A valid heartbeat
  // therefore reads "remote:heart"; the trailing semicolon/newline cannot
  // obscure the useful character payload.
  sDisplay.println(sBluetoothActivityText.substring(0, 12));
  sDisplay.setCursor(0, 16);
  sDisplay.println(F("Serial3 input observed"));
  sDisplay.setCursor(0, 24);
  sDisplay.println(F("parsing..."));
  sDisplay.display();
}

// ---- Public API ----
bool oledInit() {
  if (!sEnabled) return false;

  // Initialize I2C
  Wire.begin();
  Wire.setClock(400000);

  // Detect OLED address with timeout
  const uint32_t detectStart = millis();
  sAddr = detectOledAddr();

  if (sAddr == 0) {
    // Device not found on I2C bus
    sEnabled = false;
    return false;
  }

  // Initialize display with timeout protection
  const uint32_t t0 = millis();
  const uint32_t MAX_INIT_MS = 200;  // Increased timeout for robustness

  if (!sDisplay.begin(SSD1306_SWITCHCAPVCC, sAddr)) {
    sEnabled = false;
    return false;
  }

  // Check if initialization took too long
  if ((millis() - t0) > MAX_INIT_MS) {
    sEnabled = false;
    return false;
  }

  // Configure display for 128x64 full-screen text
  sDisplay.clearDisplay();
  sDisplay.setTextSize(2);        // 2x text size for readability
  sDisplay.setTextColor(SSD1306_WHITE);
  sDisplay.setFont(NULL);         // Use default monospace font
  sDisplay.cp437(true);           // Use full 256 char 'Code Page 437' font
  sDisplay.display();

  sInitialized = true;
  sLastPainted = static_cast<ExoState>(0xFF);  // Force first paint
  sNextAllowedMs = 0;
  sStartupCompleteMs = 0;

  return true;
}

void oledSetEnabled(bool enabled) {
  if (enabled == sEnabled) return;
  sEnabled = enabled;
  if (sEnabled) {
    if (!oledInit()) {
      sEnabled = false;
    }
  }
}

bool oledEnabled() {
  return sEnabled && sInitialized;
}

void oledSetState(ExoState s) {
  sState = s;
  // Only paint after startup sequence completes
  if (millis() < sStartupCompleteMs) {
    return;  // Still in startup animation
  }
}

void oledShowRemoteMenu(const String& title, const String& line1,
                        const String& line2, const String& line3,
                        bool bluetoothLive) {
  sRemoteTitle = title;
  sRemoteLine1 = line1;
  sRemoteLine2 = line2;
  sRemoteLine3 = line3;
  sRemoteBluetoothLive = bluetoothLive;
  sRemoteMenuVisible = true;
  sRemoteMenuDirty = true;

  // The normal loop will render this on its next OLED tick.  Render here as
  // well when possible so a Bluetooth command cannot be acknowledged before
  // the menu is visible, and so the remote path does not depend on another
  // state update waking the display renderer.
  const uint32_t now = millis();
  if (oledEnabled() && !sBluetoothActivityVisible && now >= sStartupCompleteMs &&
      (int32_t)(now - sNextAllowedMs) >= 0) {
    oledDisplayRemoteMenu();
    sRemoteMenuDirty = false;
    sNextAllowedMs = now + OLED_UPDATE_PERIOD_MS;
  }
}

void oledShowAssistFocus(const String& title, const String& line1,
                         const String& line2, const String& line3,
                         bool bluetoothLive) {
  // The focused diagnostic uses the same compact four-line renderer as the
  // remote menu. Keeping one renderer preserves the Bluetooth glyph and the
  // OLED rate limiter while allowing the remote state machine to swap in live
  // Assist content without doing display work from the motor-control loop.
  oledShowRemoteMenu(title, line1, line2, line3, bluetoothLive);
}

void oledShowBluetoothActivity(const String& message) {
  if (!oledEnabled()) return;

  const uint32_t now = millis();
  if (sBluetoothActivityVisible && sBluetoothActivityText == message &&
      (int32_t)(now - sBluetoothActivityUntilMs) < 0) {
    return;
  }

  sBluetoothActivityText = message;
  sBluetoothActivityVisible = true;
  sBluetoothActivityDirty = true;
  sBluetoothActivityUntilMs = now + OLED_BT_ACTIVITY_MS;

  if (now >= sStartupCompleteMs) {
    oledDisplayBluetoothActivity();
    sBluetoothActivityDirty = false;
    sNextAllowedMs = now + OLED_UPDATE_PERIOD_MS;
  }
}

bool oledRemoteMenuVisible() {
  return oledEnabled() && sRemoteMenuVisible;
}

void oledHideRemoteMenu() {
  sRemoteMenuVisible = false;
  sRemoteMenuDirty = false;
  sLastPainted = static_cast<ExoState>(0xFF);
}

ExoState oledGetState() {
  return sState;
}

void oledStartupAnimation() {
  if (!sEnabled || !sInitialized) return;

  const uint32_t animDuration = 2500;  // 2.5 seconds of animation
  const uint32_t holdReadyDuration = 800;  // Hold "READY" for 0.8 seconds
  const uint32_t totalStartup = animDuration + holdReadyDuration;

  const uint32_t startTime = millis();
  uint32_t elapsed = 0;
  uint8_t frameIndex = 0;
  const uint8_t frameCount = sizeof(brainFrames) / sizeof(brainFrames[0]);

  // Play animation frames for animDuration
  while (elapsed < totalStartup) {
    elapsed = millis() - startTime;

    if (elapsed < animDuration) {
      // Show brain animation frames
      frameIndex = (elapsed / BRAIN_FRAME_DELAY_MS) % frameCount;
      sDisplay.clearDisplay();

      // Center the 64x64 brain animation on 128x64 display
      int offsetX = (OLED_SCREEN_WIDTH - BRAIN_FRAME_WIDTH) / 2;
      int offsetY = (OLED_SCREEN_HEIGHT - BRAIN_FRAME_HEIGHT) / 2;

      sDisplay.drawBitmap(offsetX, offsetY, brainFrames[frameIndex],
                          BRAIN_FRAME_WIDTH, BRAIN_FRAME_HEIGHT, SSD1306_WHITE);
      sDisplay.display();
    } else {
      // Show "READY" message after animation
      oledDisplayText(String(oledGetStateText(EXO_READY)));
    }

    delay(BRAIN_FRAME_DELAY_MS);
  }

  sStartupCompleteMs = millis();
  sLastPainted = static_cast<ExoState>(0xFF);  // Force paint of new state
}

void oledTick() {
  if (!sEnabled || !sInitialized) return;

  // Skip updates during startup animation
  if (millis() < sStartupCompleteMs) return;

  const uint32_t now = millis();
  if (sBluetoothActivityVisible &&
      (int32_t)(now - sBluetoothActivityUntilMs) >= 0) {
    sBluetoothActivityVisible = false;
    sBluetoothActivityDirty = false;
    if (sRemoteMenuVisible) sRemoteMenuDirty = true;
    else sLastPainted = static_cast<ExoState>(0xFF);
  }
  if (now < sNextAllowedMs) return;

  if (sBluetoothActivityVisible) {
    if (sBluetoothActivityDirty) {
      oledDisplayBluetoothActivity();
      sBluetoothActivityDirty = false;
    }
  } else if (sRemoteMenuVisible) {
    if (sRemoteMenuDirty) {
      oledDisplayRemoteMenu();
      sRemoteMenuDirty = false;
    }
  } else if (sState != sLastPainted) {
    // Render new state with appropriately sized text
    String txt = String(oledGetStateText(sState));
    oledDisplayText(txt);
    sLastPainted = sState;
  }

  sNextAllowedMs = now + OLED_UPDATE_PERIOD_MS;
}
