#include "SensorDisplay.h"
#include <Adafruit_SSD1306.h>
#include <Adafruit_SH110X.h>
#include <new>

namespace {
constexpr uint8_t WIDTH = 128;
constexpr uint8_t HEIGHT = 64;
constexpr uint8_t ROWS = HEIGHT / 8;
constexpr uint8_t COLUMNS = WIDTH / 6;
constexpr uint32_t BUS_SPEED = 100000;

Adafruit_SSD1306 *ssd = nullptr;
Adafruit_SH1106G *sh = nullptr;
TwoWire *displayBus = nullptr;
uint8_t displayAddress = 0;
bool isReady = false;
const char *lastError = "OFF";

bool acknowledges() {
  if (!displayBus) return false;
  displayBus->beginTransmission(displayAddress);
  return displayBus->endTransmission() == 0;
}

void releaseResources() {
  // Delete through the concrete types so both libraries release their buffers.
  // Neither destructor shuts down the caller-owned I2C bus.
  delete ssd;
  ssd = nullptr;
  delete sh;
  sh = nullptr;
  displayBus = nullptr;
  displayAddress = 0;
  isReady = false;
}

bool fail(const char *message) {
  releaseResources();
  lastError = message;
  return false;
}

Adafruit_GFX *graphics() {
  return ssd ? static_cast<Adafruit_GFX *>(ssd)
             : static_cast<Adafruit_GFX *>(sh);
}

void openEye(Adafruit_GFX &gfx, int16_t centerX, int8_t gaze) {
  gfx.fillRoundRect(centerX - 21, 11, 42, 42, 14, 1);
  gfx.fillCircle(centerX + gaze, 31, 10, 0);
  // A small reflected highlight keeps the black pupil friendly and readable.
  gfx.fillCircle(centerX + gaze - 3, 27, 3, 1);
  gfx.drawPixel(centerX + gaze + 4, 35, 1);
}

void happyEye(Adafruit_GFX &gfx, int16_t centerX, int8_t gaze) {
  // A rounded inverted-U eyelid, drawn with overlapping small circles.
  for (int16_t dx = -18; dx <= 18; ++dx)
    gfx.fillCircle(centerX + gaze + dx, 24 + dx * dx / 36, 2, 1);
}
}

namespace SensorDisplay {
bool begin(TwoWire &bus, Driver driver, uint8_t address) {
  end();
  if (address != 0x3C && address != 0x3D)
    return fail("OLED address must be 0x3C or 0x3D.");
  if (driver != Driver::SSD1306 && driver != Driver::SH1106)
    return fail("Select SSD1306 or SH1106 explicitly.");

  displayBus = &bus;
  displayAddress = address;
  if (!acknowledges()) return fail("OLED did not acknowledge its address.");

  if (driver == Driver::SSD1306) {
    ssd = new (std::nothrow) Adafruit_SSD1306(
        WIDTH, HEIGHT, &bus, -1, BUS_SPEED, BUS_SPEED);
    if (!ssd) return fail("Not enough memory for OLED driver.");
    if (!ssd->begin(SSD1306_SWITCHCAPVCC, address, false, false))
      return fail("SSD1306 initialization failed.");
  } else {
    sh = new (std::nothrow) Adafruit_SH1106G(
        WIDTH, HEIGHT, &bus, -1, BUS_SPEED, BUS_SPEED);
    if (!sh) return fail("Not enough memory for OLED driver.");
    // This library begins the supplied auxiliary bus internally. Its pin
    // assignment is retained; the primary Wire/PCA9685 bus is never used.
    if (!sh->begin(address, false))
      return fail("SH1106 initialization failed.");
  }
  if (!acknowledges()) return fail("OLED disconnected during initialization.");

  Adafruit_GFX *gfx = graphics();
  gfx->setFont(nullptr);
  gfx->setTextSize(1);
  gfx->setTextWrap(false);
  gfx->setTextColor(1);
  isReady = true;
  lastError = "none";
  return showLines(nullptr, 0); // Clear the library splash before reporting ready.
}

void end() {
  if (isReady && acknowledges()) {
    // Both controllers use 0xAE for display off. No bus reset/end is needed.
    displayBus->beginTransmission(displayAddress);
    displayBus->write(static_cast<uint8_t>(0x00));
    displayBus->write(static_cast<uint8_t>(0xAE));
    displayBus->endTransmission();
  }
  releaseResources();
  lastError = "OFF";
}

bool ready() { return isReady; }
const char *error() { return lastError; }

bool showLines(const char *const lines[], uint8_t count) {
  if (!isReady) return false;
  if (count && !lines) return fail("OLED text array is missing.");
  if (!acknowledges()) return fail("OLED disconnected before update.");
  if (ssd) ssd->clearDisplay();
  else sh->clearDisplay();

  Adafruit_GFX *gfx = graphics();
  for (uint8_t row = 0; row < count && row < ROWS; ++row) {
    if (!lines[row]) continue;
    gfx->setCursor(0, row * 8);
    for (uint8_t col = 0; col < COLUMNS && lines[row][col]; ++col) {
      uint8_t ch = static_cast<uint8_t>(lines[row][col]);
      if (ch == '\r' || ch == '\n') break;
      if (ch < 32 || ch > 126) ch = '?';
      gfx->write(ch);
    }
  }
  if (ssd) ssd->display();
  else sh->display();
  // The libraries' display() calls return void. This detects a lost device,
  // but cannot verify controller identity, every transmitted byte, or pixels.
  if (!acknowledges()) return fail("OLED disconnected during update.");
  lastError = "none";
  return true;
}

bool showEyes(EyeExpression expression, int8_t gaze) {
  if (!isReady) return false;
  if (!acknowledges()) return fail("OLED disconnected before update.");
  if (ssd) ssd->clearDisplay();
  else sh->clearDisplay();

  if (gaze < -5) gaze = -5;
  if (gaze > 5) gaze = 5;
  Adafruit_GFX &gfx = *graphics();
  switch (expression) {
    case EyeExpression::OPEN:
      openEye(gfx, 32, gaze);
      openEye(gfx, 96, gaze);
      break;
    case EyeExpression::BLINK:
      gfx.fillRoundRect(11 + gaze, 31, 42, 5, 2, 1);
      gfx.fillRoundRect(75 + gaze, 31, 42, 5, 2, 1);
      break;
    case EyeExpression::HAPPY:
      happyEye(gfx, 32, gaze);
      happyEye(gfx, 96, gaze);
      break;
    case EyeExpression::WINK:
      openEye(gfx, 32, gaze);
      happyEye(gfx, 96, gaze);
      break;
    default:
      return fail("Unknown OLED eye expression.");
  }
  if (ssd) ssd->display();
  else sh->display();
  if (!acknowledges()) return fail("OLED disconnected during update.");
  lastError = "none";
  return true;
}
}
