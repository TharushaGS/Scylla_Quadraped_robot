#include "Console.h"
#include "SensorChecks.h"
#include "Corridor.h"
#include "I2cDiagnostics.h"
#include "RobotConfig.h"
#include "RobotState.h"
#include "ServoDriver.h"
#include "DistanceSensors.h"
#include "DistanceCalibration.h"
#include "IrSettings.h"
#include "SensorDisplay.h"
#include "ColorDetection.h"
#include "LineFollower.h"
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_TCS34725.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace SensorChecks {
namespace {
TwoWire auxiliaryWire(COLOR_SDA_PIN, COLOR_SCL_PIN);
Adafruit_TCS34725 color(TCS34725_INTEGRATIONTIME_50MS, TCS34725_GAIN_4X);
bool auxiliaryStarted = false, initialized = false, watching = false;
bool colorPresent = false, colorValid = false, batteryEnabled = false;
const char *colorState = "not initialized";
uint16_t red = 0, green = 0, blue = 0, clear = 0;
uint16_t irRaw[8] = {}, whiteRef[8] = {}, blackRef[8] = {};
bool irLogic[8] = {}, haveWhite = false, haveBlack = false;
bool buttonRaw = false, buttonPressed = false;
enum class Gesture { Released, Pressing, Cycling, IgnoreUntilRelease };
Gesture gesture = Gesture::Released;
unsigned selectedTask = 0;
uint32_t gestureSince = 0;
bool menuVisible = false;
uint32_t buttonChangedAt = 0, sampledAt = 0, printedAt = 0, displayedAt = 0;
uint16_t batteryRaw = 0;
uint32_t batteryMv = 0;
bool eyesMode = false, waveFaceActive = false, irRawMode = false;
uint32_t eyesEpoch = 0;
int lastEyeFrame = -1;
enum class Report { None, Color, Snapshot, Wall };
Report requested = Report::None;
bool lampOn = false;
bool measuringBall = false;
unsigned colorSamples = 0;
uint32_t lightSince = 0, colorReadAt = 0, reportSince = 0;

void setLamp(bool on) {
  if (lampOn == on) return;
  lampOn = on;
  digitalWrite(COLOR_LED_CONTROL_PIN, on == COLOR_LED_ACTIVE_HIGH ? HIGH : LOW);
  if (on) { lightSince = millis(); colorSamples = 0; }
}

bool drawEyes(SensorDisplay::EyeExpression expression, int8_t gaze = 0) {
  if (SensorDisplay::showEyes(expression, gaze)) return true;
  Console.print("OLED: "); Console.println(SensorDisplay::error());
  return false;
}

void idleEyes(bool force = false) {
  if (!SensorDisplay::ready()) return;
  const uint32_t phase = uint32_t(millis() - eyesEpoch) % 6000;
  const int gazeStep = phase / 1500;
  const int8_t gazes[] = {0, 3, 0, -3};
  const bool blink = phase >= 2800 && phase < 3000;
  const int frame = gazeStep * 2 + (blink ? 1 : 0);
  if (force || frame != lastEyeFrame) {
    lastEyeFrame = frame;
    drawEyes(blink ? SensorDisplay::EyeExpression::BLINK : SensorDisplay::EyeExpression::OPEN,
             gazes[gazeStep]);
  }
}

void ensureAuxiliaryBus() {
  if (auxiliaryStarted) return;
  auxiliaryWire.begin();
  auxiliaryWire.setClock(I2C_CLOCK_HZ);
  auxiliaryStarted = true;
}

bool outputsOff() {
  bool active = ServoDriver::gripperEnabled();
  for (int leg = 0; leg < 4; ++leg)
    for (int joint = 0; joint < 3; ++joint)
      active |= ServoDriver::legEnabled(leg, joint);
  return !active;
}

bool requireOutputsOff() {
  if (outputsOff()) return true;
  Console.println("Support the body and send OFF before sensor/scan/OLED initialization.");
  return false;
}

bool colorRead(uint8_t commandByte, uint8_t *data, size_t length) {
  auxiliaryWire.beginTransmission(COLOR_ADDRESS);
  auxiliaryWire.write(commandByte);
  if (auxiliaryWire.endTransmission(false) != 0) return false;
  if (auxiliaryWire.requestFrom(COLOR_ADDRESS, length, true) != length) return false;
  for (size_t i = 0; i < length; ++i) data[i] = auxiliaryWire.read();
  return true;
}

void readColor() {
  colorValid = false;
  if (!colorPresent) return;
  uint8_t enable = 0, status = 0, values[8];
  if (!colorRead(0x80 | TCS34725_ENABLE, &enable, 1) ||
      !colorRead(0x80 | TCS34725_STATUS, &status, 1)) {
    colorPresent = false; colorState = "I2C error; SENSORS INIT"; return;
  }
  if ((enable & 3) != 3) {
    colorPresent = false; colorState = "reset/disabled; SENSORS INIT"; return;
  }
  if (!(status & 1)) { colorState = "waiting for integration"; return; }
  // Auto-increment burst of C/R/G/B registers. Unlike getRawData(), no 50 ms delay.
  if (!colorRead(0xA0 | TCS34725_CDATAL, values, sizeof(values))) {
    colorPresent = false; colorState = "I2C error; SENSORS INIT"; return;
  }
  clear = values[0] | (uint16_t(values[1]) << 8);
  red   = values[2] | (uint16_t(values[3]) << 8);
  green = values[4] | (uint16_t(values[5]) << 8);
  blue  = values[6] | (uint16_t(values[7]) << 8);
  colorValid = true;
  colorState = (clear >= 21000 || red >= 21000 || green >= 21000 || blue >= 21000)
    ? "SATURATED: reduce illumination" : "raw RGBC";
}

void updateButton() {
  const bool pressed = digitalRead(USER_BUTTON_PIN) == LOW;
  if (pressed != buttonRaw) { buttonRaw = pressed; buttonChangedAt = millis(); }
  if ((uint32_t)(millis() - buttonChangedAt) >= BUTTON_DEBOUNCE_MS)
    buttonPressed = buttonRaw;
}

constexpr unsigned READINGS_OPTION = 5;
void openButtonReadings();

void showSelection() {
  const char *choices[READINGS_OPTION] = {"1: Tasks 1 2 3 4", "2: Tasks 2 3 4", "3: Tasks 3 4", "4: Task 4", "5: OLED readings"};
  const char *choice = choices[selectedTask-1];
  Console.print("Button selection "); Console.println(choice);
  if (!SensorDisplay::ready() && outputsOff()) {
    ensureAuxiliaryBus();
    SensorDisplay::begin(auxiliaryWire, SensorDisplay::Driver::SH1106, 0x3C);
    auxiliaryWire.setClock(I2C_CLOCK_HZ);
  }
  if (SensorDisplay::ready()) {
    const char *lines[] = {"BUTTON MENU", choice, "Hold to cycle", selectedTask == READINGS_OPTION ? "Tap to view" : "Tap to prepare"};
    SensorDisplay::showLines(lines,4);
  }
}

void selectWithButton() {
  if (busy || LineFollower::active()) {
    if (buttonRaw || buttonPressed) gesture = Gesture::IgnoreUntilRelease;
    menuVisible = false;
    selectedTask = 0;
    return;
  }
  if (gesture == Gesture::IgnoreUntilRelease) {
    if (!buttonPressed && !buttonRaw) gesture = Gesture::Released;
    return;
  }
  if (buttonPressed) {
    if (gesture == Gesture::Released) {
      gesture = Gesture::Pressing;
      gestureSince = millis();
    } else if (buttonRaw && millis() - gestureSince >= 1000) {
      selectedTask = selectedTask % READINGS_OPTION + 1;
      gesture = Gesture::Cycling;
      gestureSince = millis();
      menuVisible = true;
      showSelection();
    }
    return;
  }
  const bool tapped = gesture == Gesture::Pressing;
  gesture = Gesture::Released;
  if (tapped && selectedTask) {
    const unsigned task = selectedTask;
    selectedTask = 0;
    menuVisible = false;
    lastEyeFrame = -1;
    if (task == READINGS_OPTION) openButtonReadings();
    else LineFollower::startButtonSequence(task);
  }
}

void readInputs() {
  analogReadResolution(12);
  for (int i = 0; i < 8; ++i) {
    // analogRead configures analog mode; restore digital mode for the logic sample.
    pinMode(IR_SENSOR_PINS[i], INPUT);
    irLogic[i] = digitalRead(IR_SENSOR_PINS[i]) == HIGH;
    irRaw[i] = analogRead(IR_SENSOR_PINS[i]);
  }
  if (batteryEnabled) {
    batteryRaw = analogRead(BATTERY_SENSE_PIN);
    batteryMv = (uint32_t)lroundf(batteryRaw * (ADC_REFERENCE_VOLTS * 1000.0f / 4095.0f) *
      (BATTERY_DIVIDER_TOP_OHMS + BATTERY_DIVIDER_BOTTOM_OHMS) / BATTERY_DIVIDER_BOTTOM_OHMS);
  }
}

char surfaceLabel(int index) {
  return irRaw[index] > IrSettings::threshold() ? 'B' : 'W';
}

int blackScore(int index) {
  if (!haveWhite || !haveBlack) return -1;
  const int span = int(blackRef[index]) - int(whiteRef[index]);
  if (abs(span) < IR_MIN_CONTRAST_COUNTS) return -1;
  int score = (int(irRaw[index]) - int(whiteRef[index])) * 1000 / span;
  if (score < 0) score = 0;
  if (score > 1000) score = 1000;
  return score;
}

void sample() {
  readInputs();
  updateButton();
  sampledAt = millis();
}

// Keep one result per element so mixed colours at a junction stay visible.
void printTapeReading() {
  Console.print("TAPE D1..D8 (ADC/label):");
  for (int i = 0; i < 8; ++i) {
    Console.print(' '); Console.print(irRaw[i]); Console.print('/');
    Console.print(IrSettings::name(IrSettings::classify(irRaw[i])));
  }
  Console.println();
}

void printTapeBand(IrSettings::Tape color) {
  const auto b = IrSettings::band(color);
  Console.print("TAPE "); Console.print(IrSettings::name(color));
  if (!b.configured) { Console.println(" UNSET"); return; }
  Console.print(" ADC="); Console.print(b.low); Console.print(".."); Console.print(b.high);
  if (!IrSettings::usable(color)) Console.print(" (no unique readings below black cutoff)");
  Console.println();
}

bool parseAdc(const char *word, unsigned &value) {
  const size_t length = strlen(word);
  if (!length || length > 4 || strspn(word, "0123456789") != length) return false;
  value = unsigned(strtoul(word, nullptr, 10));
  return value <= 4095;
}

void tapeCommand(int n, char *words[]) {
  if (n == 1) { readInputs(); printTapeReading(); return; }
  if (n == 2 && (!strcmp(words[1], "LIMITS") || !strcmp(words[1], "RESET"))) {
    if (!strcmp(words[1], "RESET")) IrSettings::clearBands();
    Console.print("TAPE black above ADC="); Console.println(IrSettings::threshold());
    for (auto color : IrSettings::colors) printTapeBand(color);
    return;
  }
  if (n == 5 && !strcmp(words[1], "SET")) {
    const auto color = IrSettings::parseTape(words[2]);
    unsigned low, high;
    if (parseAdc(words[3], low) && parseAdc(words[4], high) && IrSettings::setBand(color, low, high)) {
      printTapeBand(color);
      return;
    }
  }
  Console.println("Use TAPE SET RED|GREEN|YELLOW <min ADC> <max ADC>, 0..4095 with min <= max.");
}

void printSnapshot() {
  Console.println("--- Sensor readings (not movement commands) ---");
  if (!initialized) Console.println("I2C sensors not initialized: support robot, OFF, then SENSORS INIT.");
  Console.print("IR D1..D8 ADC 0..4095: ");
  for (int i = 0; i < 8; ++i) { Console.print(irRaw[i]); Console.print(' '); }
  Console.print("\nIR surface D1..D8 (B=black, W=white; ADC > ");
  Console.print(IrSettings::threshold()); Console.print(" = B): ");
  for (int i = 0; i < 8; ++i) { Console.print(surfaceLabel(i)); Console.print(' '); }
  Console.print("\nIR logic (not calibrated black/white): ");
  for (int i = 0; i < 8; ++i) Console.print(irLogic[i] ? '1' : '0');
  Console.print("\nIR black score 0..1000 (- = uncalibrated/low contrast): ");
  for (int i = 0; i < 8; ++i) {
    int score = blackScore(i);
    if (score < 0) Console.print('-'); else Console.print(score);
    Console.print(' ');
  }
  Console.println();
  const char *names[] = {"FRONT", "LEFT", "RIGHT"};
  for (int i = 0; i < 3; ++i) {
    const auto &r = DistanceSensors::reading(i);
    Console.print("ToF "); Console.print(names[i]); Console.print(": ");
    if (initialized && r.valid && (uint32_t)(millis()-r.updatedAtMs) <= SENSOR_STALE_MS) {
      const auto corrected = DistanceCalibration::correct(i, r.millimeters);
      Console.print(corrected.millimeters); Console.print(" mm corrected; raw=");
      Console.print(r.millimeters); Console.print(" mm");
      if (corrected.extrapolated) Console.print("; ESTIMATE outside measured calibration range");
    } else Console.print(initialized ? r.state : "not initialized");
    if (initialized && r.present) { Console.print(" (status "); Console.print(r.rangeStatus); Console.print(')'); }
    Console.println();
  }
  Console.print("Color: ");
  if (colorValid) {
    Console.print("R="); Console.print(red); Console.print(" G="); Console.print(green);
    Console.print(" B="); Console.print(blue); Console.print(" C="); Console.print(clear);
    Console.print("; ");
  }
  Console.println(colorState);
  const auto detected=ColorDetection::reading(millis());
  Console.print("Detected color: "); Console.print(detected.label);
  Console.print("; "); Console.println(detected.reason);
  printTapeReading();
  Console.print("Button PE3: "); Console.print(buttonPressed ? "PRESSED" : "RELEASED");
  Console.println(" (hold to select, tap to prepare, tap again to start)");
  Console.print("Battery: ");
  if (!batteryEnabled) Console.println("disabled; connect verified divider before BATTERY ON");
  else {
    Console.print(batteryMv / 1000.0f, 2); Console.print(" V estimated; ADC=");
    Console.println(batteryRaw);
  }
  Console.print("OLED: "); Console.println(SensorDisplay::ready() ? "enabled (verify screen visually)" : SensorDisplay::error());
}

void displayRawIr() {
  char text[8][24] = {};
  snprintf(text[0], sizeof(text[0]), "IR RAW B>%u", unsigned(IrSettings::threshold()));
  for (int row = 0; row < 4; ++row)
    snprintf(text[row+1], sizeof(text[row+1]), "D%d:%4u D%d:%4u", row*2+1,
             unsigned(irRaw[row*2]), row*2+2, unsigned(irRaw[row*2+1]));
  char distances[3][8];
  for (int i = 0; i < 3; ++i) {
    const auto &r = DistanceSensors::reading(i);
    if (initialized && r.valid && uint32_t(millis()-r.updatedAtMs) <= SENSOR_STALE_MS) {
      const auto corrected = DistanceCalibration::correct(i, r.millimeters);
      snprintf(distances[i], sizeof(distances[i]), "%u%s", unsigned(corrected.millimeters),
               corrected.extrapolated ? "*" : "");
    } else snprintf(distances[i], sizeof(distances[i]), "--");
  }
  snprintf(text[5], sizeof(text[5]), "F:%s L:%s mm", distances[0], distances[1]);
  snprintf(text[6], sizeof(text[6]), "R:%s mm *est", distances[2]);
  char bits[9];
  for (int i = 0; i < 8; ++i) bits[i] = surfaceLabel(i);
  bits[8] = 0;
  snprintf(text[7], sizeof(text[7]), "B/W:%s", bits);
  const char *lines[8];
  for (int row = 0; row < 8; ++row) lines[row] = text[row];
  if (!SensorDisplay::showLines(lines, 8)) {
    Console.print("OLED: "); Console.println(SensorDisplay::error());
  }
}

void displaySnapshot() {
  if (!SensorDisplay::ready()) return;
  if (irRawMode) { displayRawIr(); return; }
  char text[8][24] = {};
  snprintf(text[0], sizeof(text[0]), "VoltVision SENSOR TEST");
  const char *names[] = {"Front", "Left", "Right"};
  for (int i = 0; i < 3; ++i) {
    const auto &r = DistanceSensors::reading(i);
    
    if (initialized && r.valid && (uint32_t)(millis()-r.updatedAtMs) <= SENSOR_STALE_MS) {
      const auto corrected = DistanceCalibration::correct(i, r.millimeters);
      snprintf(text[i+1], sizeof(text[i+1]), "%s:%u mm%s", names[i], unsigned(corrected.millimeters),
               corrected.extrapolated ? "*" : "");
    } else snprintf(text[i+1], sizeof(text[i+1]), "%s: --", names[i]);
  }
  if (colorValid) {
    snprintf(text[4], sizeof(text[4]), "Color: %s", ColorDetection::reading(millis()).label);
    snprintf(text[5], sizeof(text[5]), "R%u G%u B%u", unsigned(red), unsigned(green), unsigned(blue));
  } else snprintf(text[4], sizeof(text[4]), "Color: --");
  char bits[9];
  for (int i = 0; i < 8; ++i) bits[i] = surfaceLabel(i);
  bits[8] = 0;
  snprintf(text[6], sizeof(text[6]), "IR B/W %s", bits);
  if (batteryEnabled)
    snprintf(text[7], sizeof(text[7]), "BTN:%s BAT:%lu.%02lu", buttonPressed ? "ON" : "OFF",
             (unsigned long)(batteryMv/1000), (unsigned long)((batteryMv%1000)/10));
  else snprintf(text[7], sizeof(text[7]), "Button: %s", buttonPressed ? "PRESSED" : "RELEASED");
  const char *lines[8];
  for (int i = 0; i < 8; ++i) lines[i] = text[i];
  if (!SensorDisplay::showLines(lines, 8)) {
    Console.print("OLED: "); Console.println(SensorDisplay::error());
  }
}

void printWatch() {
  // Fits a 9600-baud HC-05 link at two reports/second. Full detail: SENSORS.
  Console.print("DATA IR=");
  for(int i=0;i<8;++i) Console.print(surfaceLabel(i));
  Console.print(" IRRAW=");
  for(int i=0;i<8;++i) { if(i) Console.print(','); Console.print(irRaw[i]); }
  Console.print(" THR="); Console.print(IrSettings::threshold());
  Console.print(" TOF=");
  for(int i=0;i<3;++i) {
    if(i) Console.print(',');
    const auto &r=DistanceSensors::reading(i);
    if(initialized && r.valid && (uint32_t)(millis()-r.updatedAtMs)<=SENSOR_STALE_MS) {
      const auto corrected = DistanceCalibration::correct(i, r.millimeters);
      Console.print(corrected.millimeters);
      if(corrected.extrapolated) Console.print('*');
    } else Console.print("NA");
  }
  Console.print(" TOFRAW=");
  for(int i=0;i<3;++i) {
    if(i) Console.print(',');
    const auto &r=DistanceSensors::reading(i);
    if(initialized && r.valid && uint32_t(millis()-r.updatedAtMs)<=SENSOR_STALE_MS) Console.print(r.millimeters);
    else Console.print("NA");
  }
  Console.print(" COLOR="); Console.print(ColorDetection::reading(millis()).label);
  Console.print(" RGBC=");
  if(colorValid) {
    Console.print(red); Console.print(','); Console.print(green); Console.print(',');
    Console.print(blue); Console.print(','); Console.print(clear);
  } else Console.print("NA");
  Console.print(" TAPE=");
  for (int i = 0; i < 8; ++i) Console.print(IrSettings::name(IrSettings::classify(irRaw[i]))[0]);
  Console.print(" BTN="); Console.println(buttonPressed ? 1 : 0);
}

void printWall() {
  const char *names[]={"FRONT","LEFT","RIGHT"};
  Console.print("Wall proximity threshold: "); Console.print(WALL_DETECT_MM);
  Console.println(" mm (detects an object; cannot distinguish a wall).");
  for(int i=0;i<3;++i) {
    const auto &r=DistanceSensors::reading(i);
    Console.print(names[i]); Console.print(": ");
    if(initialized && r.valid && (uint32_t)(millis()-r.updatedAtMs)<=SENSOR_STALE_MS) {
      const auto corrected = DistanceCalibration::correct(i, r.millimeters);
      Console.print(corrected.millimeters); Console.print(" mm corrected; raw=");
      Console.print(r.millimeters); Console.print(" mm; ");
      if (corrected.extrapolated) Console.print("ESTIMATE outside measured range; ");
      Console.println(corrected.millimeters<=WALL_DETECT_MM ? "WALL/OBJECT NEAR" : "CLEAR BEYOND THRESHOLD");
    } else Console.println("UNKNOWN: no fresh valid distance");
  }
}

void scanBus(TwoWire &bus, const char *name) {
  Console.println(name);
  unsigned int found = 0, errors = 0;
  unsigned int errorCodes[6] = {};
  if (&bus == &Wire) I2cDiagnostics::primary("before scan");
  for (uint8_t address = 8; address < 120; ++address) {
    bus.beginTransmission(address);
    const uint8_t status = bus.endTransmission();
    if (status == 0) {
      char hex[5]; snprintf(hex, sizeof(hex), "0x%02X", address);
      Console.print(hex); Console.print(' '); ++found;
    } else if (status != 2) { ++errors; ++errorCodes[status < 5 ? status : 5]; }
  }
  Console.print("\nDevices responding: "); Console.println(found);
  if (errors) {
    Console.print("Bus errors: "); Console.println(errors);
    for (unsigned int code = 1; code < 6; ++code) if (errorCodes[code]) {
      Console.print("  Wire code "); Console.print(code);
      if (code == 5) Console.print("+");
      Console.print(": "); Console.println(errorCodes[code]);
    }
    if (&bus == &Wire) I2cDiagnostics::primary("after failed scan");
  }
}

void finishReport() {
  if (requested == Report::Snapshot) { sample(); printSnapshot(); }
  if (requested == Report::Wall) printWall();
  if (requested == Report::Color) {
    const auto r = ColorDetection::reading(millis());
    Console.print("COLOR "); Console.print(r.label); Console.print(": "); Console.println(r.reason);
  }
  requested = Report::None;
}

void requestReport(Report report) {
  if (requested != Report::None) {
    Console.println("Sensor reading in progress; retry after the report.");
    return;
  }
  requested = report;
  reportSince = millis();
  if (!initialized) { finishReport(); return; }
  if (report != Report::Wall && colorPresent) {
    setLamp(false);
    setLamp(true);
    ColorDetection::reset();
  }
}

void initSensors() {
  pauseDiagnostics();
  ColorDetection::reset();
  ensureAuxiliaryBus();
  Console.println("Initializing sensors; servo outputs remain off...");
  DistanceSensors::begin();
  // DistanceSensors owns primary-bus setup. Do not reconfigure it immediately
  // after the last ToF transaction; the auxiliary bus is independent.
  colorValid = false;
  colorPresent = color.begin(COLOR_ADDRESS, &auxiliaryWire);
  auxiliaryWire.setClock(I2C_CLOCK_HZ);
  colorState = colorPresent ? "waiting for integration" : "not found at I2C2 0x29";
  I2cDiagnostics::primary("after color init; before first sample");
  initialized = true;
  requestReport(Report::Snapshot);
}

void openButtonReadings() {
  if (!SensorDisplay::ready()) return;
  if (!initialized && outputsOff()) {
    initSensors();
    pauseDiagnostics();
  }
  eyesMode = false;
  irRawMode = true;
  sample();
  displaySnapshot();
  displayedAt = millis();
}
} // namespace

void begin() {
  // Safe local pin setup only. No bus scan, sensor reset or display startup.
  initialized = false; watching = false; batteryEnabled = false;
  requested = Report::None;
  lampOn = false;
  digitalWrite(COLOR_LED_CONTROL_PIN, COLOR_LED_ACTIVE_HIGH ? LOW : HIGH);
  pinMode(COLOR_LED_CONTROL_PIN, OUTPUT);
  irRawMode = false; IrSettings::reset();
  eyesMode = false; waveFaceActive = false; eyesEpoch = millis(); lastEyeFrame = -1;
  colorPresent = false; colorValid = false; colorState = "not initialized";
  haveWhite = false; haveBlack = false;
  ColorDetection::reset();
  pinMode(USER_BUTTON_PIN, INPUT_PULLUP);
  buttonRaw = digitalRead(USER_BUTTON_PIN) == LOW;
  gesture = buttonRaw ? Gesture::IgnoreUntilRelease : Gesture::Released;
  selectedTask = 0;
  menuVisible = false;
  buttonPressed = false; buttonChangedAt = millis();
  analogReadResolution(12);
  for (uint32_t pin : IR_SENSOR_PINS) pinMode(pin, INPUT);
  sampledAt = printedAt = displayedAt = millis();
}

bool courseFrontRange(uint16_t &mm, uint32_t &sampleTime) {
  if (!initialized) return false;
  DistanceSensors::poll(true);
  const auto &r = DistanceSensors::reading(0);
  if (!r.valid || uint32_t(millis() - r.updatedAtMs) > SENSOR_STALE_MS) return false;
  mm = DistanceCalibration::correct(0, r.millimeters).millimeters;
  sampleTime = r.updatedAtMs;
  return true;
}

static Corridor::Range corridorRange(uint8_t index) {
  using Corridor::State;
  const auto &r = DistanceSensors::reading(index);
  Corridor::Range result{State::Wait, 0, r.updatedAtMs, false, r.millimeters, r.rangeStatus, r.state};
  if (!initialized || !r.present) result.state = State::Fault;
  else if (uint32_t(millis() - r.updatedAtMs) <= SENSOR_STALE_MS) {
    if (r.valid) {
      result.state = State::Range;
      result.mm = DistanceCalibration::correct(index, r.millimeters).millimeters;
    } else if (r.rangeStatus == 2) result.state = State::NoTarget;
    else if (r.rangeStatus == 3 || r.rangeStatus == 5) result.state = State::Fault;
    else result.phaseError = r.rangeStatus == 4;
  }
  return result;
}

void corridorRanges(Corridor::Frame &frame) {
  if (initialized) DistanceSensors::poll();
  frame = {corridorRange(0), corridorRange(1), corridorRange(2)};
}

void pauseDiagnostics() {
  requested = Report::None;
  if (!measuringBall) setLamp(false);
}

void beginBallColor() {
  setLamp(false);
  ColorDetection::reset();
  measuringBall = colorPresent;
  if (measuringBall) setLamp(true);
}

bool taskButtonPressed() {
  updateButton();
  if (buttonPressed) gesture = Gesture::IgnoreUntilRelease;
  return buttonPressed;
}

void clearButtonSelection() {
  selectedTask = 0;
  menuVisible = false;
  gesture = buttonRaw || buttonPressed ? Gesture::IgnoreUntilRelease : Gesture::Released;
}

bool prepareTaskSensors(unsigned firstTask, bool needColor) {
  auto ready = [&]() {
    if (!initialized || (needColor && !colorPresent)) return false;
    if (firstTask == 4) return true;
    return DistanceSensors::reading(1).present && DistanceSensors::reading(2).present &&
           (firstTask != 1 || DistanceSensors::reading(0).present);
  };
  if (ready()) return true;
  if (!requireOutputsOff()) return false;
  initSensors();
  pauseDiagnostics();
  if (ready()) return true;
  Console.print("Setup initialized="); Console.print(initialized);
  Console.print(" color_present="); Console.print(colorPresent);
  for (unsigned i=0;i<3;++i) {
    const auto &r = DistanceSensors::reading(i);
    Console.print(i==0 ? " FRONT=" : i==1 ? " LEFT=" : " RIGHT="); Console.print(r.state);
    Console.print(" status="); Console.print(unsigned(r.rangeStatus));
  }
  Console.println();
  return false;
}

void buttonMessage(const char *title, const char *detail) {
  menuVisible = !LineFollower::active();
  Console.print(title); Console.print(" - "); Console.println(detail);
  if (SensorDisplay::ready()) {
    const char *lines[] = {title, detail};
    SensorDisplay::showLines(lines, 2);
  }
  lastEyeFrame = -1;
  displayedAt = millis();
}

const char *pollBallColor() {
  const auto now = millis();
  if (!measuringBall || !colorPresent) return "UNKNOWN";
  if (now - lightSince < 110 || (colorSamples && now - colorReadAt < 60)) return nullptr;
  readColor();
  ColorDetection::update(red, green, blue, clear, colorValid, now);
  colorReadAt = now;
  ++colorSamples;
  const auto result = ColorDetection::reading(now);
  return result.valid ? result.label : nullptr;
}

void printBallColorReading() {
  Console.print("Color state="); Console.print(colorState);
  Console.print(" present="); Console.print(colorPresent);
  Console.print(" valid="); Console.print(colorValid);
  Console.print(" samples="); Console.print(colorSamples);
  if (colorSamples && colorValid) {
    Console.print(" R="); Console.print(red); Console.print(" G="); Console.print(green);
    Console.print(" B="); Console.print(blue); Console.print(" C="); Console.print(clear);
    Console.print(" sample_ms="); Console.print(colorReadAt);
  }
  Console.println();
}

void endBallColor() {
  if (measuringBall) setLamp(false);
  measuringBall = false;
}

void update() {
  updateButton();
  selectWithButton();
  if (busy || LineFollower::active()) { pauseDiagnostics(); return; }
  const bool dataPage = SensorDisplay::ready() && !eyesMode;
  if (initialized && (watching || dataPage || requested == Report::Wall || requested == Report::Snapshot))
    DistanceSensors::poll();
  const uint32_t now = millis();
  const bool colorRequested = requested == Report::Color || requested == Report::Snapshot;
  const bool colorStream = watching || (dataPage && !irRawMode);
  if (colorPresent && (colorRequested || colorStream)) {
    if (!lampOn && !colorRequested && now - colorReadAt >= SENSOR_REPORT_INTERVAL_MS) setLamp(true);
    // Two 50 ms integration periods allow a full exposure after illumination.
    if (lampOn && now - lightSince >= 110 && (!colorSamples || now - colorReadAt >= 60)) {
      readColor();
      ColorDetection::update(red,green,blue,clear,colorValid,now);
      colorReadAt = now;
      ++colorSamples;
      if (!colorRequested || colorSamples >= 3 || !colorValid) setLamp(false);
    }
  } else setLamp(false);
  if (requested != Report::None) {
    const bool colorDone = !colorRequested || !colorPresent || (!lampOn && colorSamples > 0);
    // Three ToFs are serviced in rotation. Allow a fresh ranging period
    // after draining any interrupt left pending while diagnostics were idle.
    if (colorDone && (requested == Report::Color || now - reportSince >= 240)) finishReport();
  }
  if ((uint32_t)(millis()-sampledAt) >= SENSOR_SAMPLE_INTERVAL_MS &&
      (watching || dataPage)) sample();
  if (watching && (uint32_t)(millis()-printedAt) >= SENSOR_REPORT_INTERVAL_MS) {
    printedAt = millis(); printWatch();
  }
  if (menuVisible) return;
  if (SensorDisplay::ready() && eyesMode) idleEyes();
  else if (SensorDisplay::ready() && (uint32_t)(millis()-displayedAt) >= SENSOR_REPORT_INTERVAL_MS) {
    displayedAt = millis(); displaySnapshot();
  }
}

void beginWaveEyes() {
  waveFaceActive = SensorDisplay::ready();
  if (!waveFaceActive) {
    Console.println("WAVE: OLED is off; gesture continues. Initialize OLED SH1106 before HOME for eyes.");
    return;
  }
  drawEyes(SensorDisplay::EyeExpression::OPEN);
}

void waveEyes(uint8_t frame) {
  if (!waveFaceActive || !SensorDisplay::ready()) return;
  // Called after a foot target is reached, never inside servo interpolation.
  drawEyes(frame == 2 ? SensorDisplay::EyeExpression::WINK : SensorDisplay::EyeExpression::HAPPY,
           frame == 2 ? -3 : 3);
}

void endWaveEyes() {
  const bool wasActive = waveFaceActive;
  waveFaceActive = false;
  if (!wasActive || !SensorDisplay::ready()) return;
  if (eyesMode) { eyesEpoch = millis(); idleEyes(true); }
  else { sample(); displaySnapshot(); }
  displayedAt = millis();
}

void printHelp() {
  Console.println("SCAN          : scan both I2C buses; servos must be OFF");
  Console.println("SENSORS INIT  : reset/address ToFs and start color sensor; servos must be OFF");
  Console.println("SENSORS       : show IR, distance, raw RGBC, button and optional battery readings");
  Console.println("WATCH ON/OFF  : compact DATA stream every 500 ms; SENSORS for full readings");
  Console.println("COLOR / WALL  : RGB classification / wall-object proximity with distances");
  Console.println("TAPE / TAPE LIMITS / TAPE RESET: IR ADC/label D1..D8, current bands or clear all bands");
  Console.println("TAPE SET RED|GREEN|YELLOW <min ADC> <max ADC>: inclusive 0..4095, RAM");
  Console.print("IR surface: ADC > "); Console.print(IrSettings::threshold());
  Console.println(" = black, otherwise white; no calibration needed.");
  Console.println("IR THRESHOLD [0..4095] : read/set black threshold in RAM; ADC > threshold is black");
  Console.println("IR WHITE / IR BLACK / IR RESET : optional score references; do not change B/W threshold");
  Console.println("ToF distances corrected from measured points; raw also reported. * = estimate beyond calibration.");
  Console.println("OLED SSD1306 / OLED SH1106 [0x3C or 0x3D] : 128x64 display; servos OFF");
  Console.println("OLED EYES / OLED DATA / OLED IR : eyes / readings / raw IR + corrected ToF; idle only");
  Console.println("OLED OFF      : disable screen updates");
  Console.println("BATTERY ON/OFF: optional PC0 divider reading (never connect raw LiPo)");
}

bool command(int n, char *words[]) {
  if (n < 1 || !words || !words[0]) return false;
  const char *cmd = words[0];
  const bool recognized = !strcmp(cmd, "SCAN") || !strcmp(cmd, "SENSORS") ||
    !strcmp(cmd, "WATCH") || !strcmp(cmd, "IR") || !strcmp(cmd, "BATTERY") || !strcmp(cmd, "OLED") ||
    !strcmp(cmd,"COLOR") || !strcmp(cmd,"WALL") || !strcmp(cmd,"TAPE");
  if (recognized && busy) {
    Console.println("Busy: sensor command ignored until movement finishes.");
    return true;
  }
  if (!strcmp(cmd, "TAPE")) { tapeCommand(n, words); return true; }
  if (!strcmp(cmd, "SCAN")) {
    if (n != 1) Console.println("Use SCAN.");
    else if (requireOutputsOff()) {
      ensureAuxiliaryBus();
      scanBus(Wire, "I2C1 PB9/PB8: PCA=0x40; ToFs=0x30/31/32 after INIT");
      scanBus(auxiliaryWire, "I2C2 PB11/PB10: color=0x29; OLED usually=0x3C or 0x3D");
      Console.println("Before INIT, ToFs share 0x29; one ACK does not count the sensors.");
    }
    return true;
  }
  if (!strcmp(cmd, "SENSORS")) {
    if (n == 1) requestReport(Report::Snapshot);
    else if (n == 2 && !strcmp(words[1], "INIT")) { if (requireOutputsOff()) initSensors(); }
    else Console.println("Use SENSORS or SENSORS INIT.");
    return true;
  }
  if(!strcmp(cmd,"COLOR") || !strcmp(cmd,"WALL")) {
    if(n!=1) { Console.println("Use COLOR or WALL without arguments."); return true; }
    requestReport(!strcmp(cmd,"WALL") ? Report::Wall : Report::Color);
    return true;
  }
  if (!strcmp(cmd, "WATCH")) {
    if (n != 2 || (strcmp(words[1], "ON") && strcmp(words[1], "OFF")))
      Console.println("Use WATCH ON or WATCH OFF.");
    else {
      watching = !strcmp(words[1], "ON");
      printedAt = millis();
      Console.println(watching ? "Sensor stream ON; pauses during movement." : "Sensor stream OFF.");
      if (watching) { sample(); printWatch(); }
    }
    return true;
  }
  if (!strcmp(cmd, "IR")) {
    if (n >= 2 && !strcmp(words[1], "THRESHOLD")) {
      if (n == 3) {
        const char *value = words[2];
        if (!*value || strspn(value, "0123456789") != strlen(value)) {
          Console.println("Use IR THRESHOLD <whole number 0..4095>."); return true;
        }
        const unsigned long parsed = strtoul(value, nullptr, 10);
        if (parsed > 4095 || !IrSettings::setThreshold(uint16_t(parsed))) {
          Console.println("Use IR THRESHOLD <whole number 0..4095>."); return true;
        }
      } else if (n != 2) {
        Console.println("Use IR THRESHOLD or IR THRESHOLD <0..4095>."); return true;
      }
      Console.print("IR THRESHOLD "); Console.print(IrSettings::threshold());
      Console.print("; ADC > threshold is BLACK; otherwise WHITE. RAM only; reset restores ");
      Console.print(IR_BLACK_THRESHOLD_ADC); Console.println('.');
      // Only refresh an already initialized display. Never reset a bus or change servos.
      if (irRawMode && SensorDisplay::ready()) { sample(); displaySnapshot(); displayedAt = millis(); }
      return true;
    }
    if (n != 2) { Console.println("Use IR WHITE, IR BLACK or IR RESET."); return true; }
    if (!strcmp(words[1], "RESET")) { haveWhite = haveBlack = false; Console.println("IR references cleared."); }
    else if (!strcmp(words[1], "WHITE") || !strcmp(words[1], "BLACK")) {
      readInputs();
      const bool white = !strcmp(words[1], "WHITE");
      memcpy(white ? whiteRef : blackRef, irRaw, sizeof(irRaw));
      if (white) haveWhite = true; else haveBlack = true;
      Console.println(white ? "White reference saved in RAM." : "Black reference saved in RAM.");
      Console.println("Each capture requires ALL eight sensors over the named surface at operating height.");
      if (haveWhite && haveBlack) {
        Console.print("Low-contrast channels: ");
        bool any = false;
        for (int i = 0; i < 8; ++i) if (abs(int(whiteRef[i])-int(blackRef[i])) < IR_MIN_CONTRAST_COUNTS) {
          Console.print(i+1); Console.print(' '); any = true;
        }
        if (!any) Console.print("none");
        Console.println();
      }
    } else Console.println("Use IR WHITE, IR BLACK or IR RESET.");
    return true;
  }
  if (!strcmp(cmd, "BATTERY")) {
    if (n != 2 || (strcmp(words[1], "ON") && strcmp(words[1], "OFF")))
      Console.println("Use BATTERY ON or BATTERY OFF.");
    else {
      batteryEnabled = !strcmp(words[1], "ON");
      Console.println(batteryEnabled ? "Battery ADC enabled: PC0 must use the documented divider." : "Battery ADC disabled.");
    }
    return true;
  }
  if (!strcmp(cmd, "OLED")) {
    clearButtonSelection();
    if (n == 2 && !strcmp(words[1], "OFF")) {
      irRawMode = false; eyesMode = waveFaceActive = false;
      SensorDisplay::end(); Console.println("OLED disabled."); return true;
    }
    if (n == 2 && (!strcmp(words[1], "EYES") || !strcmp(words[1], "DATA") || !strcmp(words[1], "IR"))) {
      if (!SensorDisplay::ready()) {
        Console.println("Initialize OLED SH1106 with outputs OFF before selecting EYES, DATA or IR. Then HOME may remain active.");
        return true;
      }
      eyesMode = !strcmp(words[1], "EYES");
      irRawMode = !strcmp(words[1], "IR");
      if (eyesMode) { eyesEpoch = millis(); idleEyes(true); }
      else { sample(); displaySnapshot(); }
      displayedAt = millis();
      if (SensorDisplay::ready()) Console.println(eyesMode ? "OLED: eyes mode." : (irRawMode ? "OLED: raw IR + corrected ToF mode; * = extrapolated estimate." : "OLED: sensor readings mode."));
      return true;
    }
    const bool ssd = n >= 2 && !strcmp(words[1], "SSD1306");
    const bool sh = n >= 2 && !strcmp(words[1], "SH1106");
    uint8_t address = 0x3C;
    if (n == 3) {
      if (!strcmp(words[2], "0X3C")) address = 0x3C;
      else if (!strcmp(words[2], "0X3D")) address = 0x3D;
      else { Console.println("OLED address must be 0x3C or 0x3D."); return true; }
    }
    if ((!ssd && !sh) || (n != 2 && n != 3)) {
      Console.println("Use OLED SH1106/SSD1306 [0x3C/0x3D], OLED EYES, OLED DATA, OLED IR, or OLED OFF."); return true;
    }
    if (!requireOutputsOff()) return true;
    ensureAuxiliaryBus();
    if (SensorDisplay::begin(auxiliaryWire, ssd ? SensorDisplay::Driver::SSD1306 : SensorDisplay::Driver::SH1106, address)) {
      irRawMode = false; eyesMode = waveFaceActive = false;
      auxiliaryWire.setClock(I2C_CLOCK_HZ); sample(); displaySnapshot();
      Console.println("OLED initialized. Verify text visually; ACK does not identify the controller.");
    } else { Console.print("OLED: "); Console.println(SensorDisplay::error()); }
    return true;
  }
  return false;
}
void readIr(uint16_t values[8]) {
  analogReadResolution(12);
  for(int i=0;i<8;++i) { irRaw[i]=analogRead(IR_SENSOR_PINS[i]); values[i]=irRaw[i]; }
}
} // namespace SensorChecks
