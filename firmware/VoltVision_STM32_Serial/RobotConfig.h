#pragma once
#include <Arduino.h>
#include <math.h>

// Wiring: VCC=3.3V; external regulated servo power to V+; all grounds common.
// OE must be wired to PD5. See README for the additional reset-state pull-up.
constexpr uint8_t PCA_ADDRESS = 0x40;
constexpr uint32_t PCA_SDA_PIN = PB9;
constexpr uint32_t PCA_SCL_PIN = PB8;
constexpr uint32_t PCA_OE_PIN = PD5;
constexpr uint32_t I2C_CLOCK_HZ = 100000;
constexpr float SERVO_FREQUENCY_HZ = 50.0f;
// Measured 2026-09-30 on this PCA board: period 17524 us at prescale 121.
// (121 + 1) * 4096 * 1000000 / 17524 = 28515863.958 Hz. See PCA_CALIBRATION.md.
constexpr uint32_t PCA_OSCILLATOR_HZ = 28515864UL;
constexpr uint32_t DRIVER_CHECK_INTERVAL_MS = 250;
// HC-05 data UART. These former direct-servo pins are free with PCA9685 output.
constexpr uint32_t BT_RX_PIN = PA10; // HC-05 TXD -> STM32 PA10
constexpr uint32_t BT_TX_PIN = PA9;  // STM32 PA9 -> HC-05 RXD (3.3 V logic)
constexpr uint32_t BT_BAUD = 9600;   // must match the module's configured data baud
constexpr uint16_t WALL_DETECT_MM = 200; // demo proximity threshold, not object identity

// Component assignments used by the explicit Serial Monitor sensor checks.
// Three VL53L0X modules share I2C1 with the PCA9685. Array order: FRONT, LEFT, RIGHT.
// Hold all XSHUT low, release/init one sensor at a time, assign these 7-bit
// addresses after each sensor starts. Repeat the sequence after sensor reset.
constexpr uint32_t TOF_SDA_PIN = PCA_SDA_PIN;
constexpr uint32_t TOF_SCL_PIN = PCA_SCL_PIN;
constexpr uint32_t TOF_XSHUT_PINS[3] = {PD0, PD1, PD2};
constexpr uint8_t TOF_ADDRESSES[3] = {0x30, 0x31, 0x32};

// Color sensor on a SEPARATE I2C2 bus: it and a booting ToF both use 0x29.
// SensorChecks owns the shared auxiliary TwoWire for color and OLED.
constexpr uint32_t COLOR_SDA_PIN = PB11;
constexpr uint32_t COLOR_SCL_PIN = PB10;
constexpr uint8_t COLOR_ADDRESS = 0x29;
constexpr uint32_t COLOR_INTERRUPT_PIN = PD3; // optional; leave disconnected for polling
constexpr uint32_t COLOR_LED_CONTROL_PIN = PD4;
constexpr bool COLOR_LED_ACTIVE_HIGH = true;

// Four-pin 128x64 I2C OLED confirmed; SSD1306/SH1106 selected from Serial Monitor.
// Share the color sensor's I2C2 object. No automatic display initialization.
constexpr uint32_t OLED_SDA_PIN = COLOR_SDA_PIN;
constexpr uint32_t OLED_SCL_PIN = COLOR_SCL_PIN;

// IR outputs in connector order D1..D8 -> PA0..PA7.
// Confirm physical left/right order during calibration; reverse this array if needed.
// D1..D8 labels do not prove digital output: diagnostics sample ADC and logic.
// Every incoming IR signal must be compatible with the STM32's 3.3 V domain.
constexpr uint32_t IR_SENSOR_PINS[8] = {PA0, PA1, PA2, PA3, PA4, PA5, PA6, PA7};

constexpr uint32_t BATTERY_SENSE_PIN = PC0; // optional ADC; VOLTAGE DIVIDER REQUIRED
constexpr uint32_t USER_BUTTON_PIN = PE3; // momentary task button to GND
constexpr uint32_t START_BUTTON_PIN = USER_BUTTON_PIN; // same button, not a second input
constexpr uint32_t STOP_BUTTON_PIN = PE4; // reserved software stop, not a power emergency stop
constexpr uint32_t BUTTON_DEBOUNCE_MS = 35;
constexpr uint32_t SENSOR_SAMPLE_INTERVAL_MS = 100;
constexpr uint32_t SENSOR_REPORT_INTERVAL_MS = 500;
constexpr uint32_t SENSOR_STALE_MS = 1000;
constexpr int IR_MIN_CONTRAST_COUNTS = 64;
// User-selected startup threshold. ADC >3500 is black; <=3500 is white.
// IR THRESHOLD can override this in RAM; restart restores this default.
constexpr uint16_t IR_BLACK_THRESHOLD_ADC = 3500;
constexpr float ADC_REFERENCE_VOLTS = 3.3f; // approximate VDDA; calibrate if measuring voltage
constexpr float BATTERY_DIVIDER_TOP_OHMS = 10000.0f;
constexpr float BATTERY_DIVIDER_BOTTOM_OHMS = 3300.0f;

// Physical order: FL, FR, BL, BR; joints: COXA, FEMUR, TIBIA.
const uint8_t servo_channel[4][3] = {{0,1,2}, {3,4,5}, {6,7,8}, {9,10,11}};
const char *const leg_name[4] = {"FL", "FR", "BL", "BR"};
const char *const joint_name[3] = {"Coxa", "Femur", "Tibia"};
// Preserve original model indices FR, BR, FL, BL and translate only at outputs.
const uint8_t model_to_physical[4] = {1,3,0,2};

// Gripper stays off until GRIP <angle>. Provisional limits; calibrate unloaded.
constexpr uint8_t GRIPPER_CHANNEL = 12;
constexpr float GRIPPER_MIN_ANGLE = 5;
constexpr float GRIPPER_MAX_ANGLE = 175;
constexpr float GRIPPER_DEFAULT_OPEN_ANGLE = 140;
constexpr float GRIPPER_DEFAULT_CLOSE_ANGLE = 30;
constexpr int GRIPPER_MIN_US = 1000;
constexpr int GRIPPER_MAX_US = 2000;

// Approved standing HOME commands with this PCA oscillator/pulse mapping.
// 2026-11-20: only BL femur changed from the October standing reference.
// Physical order FL, FR, BL, BR / C, F, T. All gait deltas use this reference.
const float calibrated_home[4][3] = {
  {90.0f, 126.0f, 121.0f},
  {122.8285446f, 60.0142365f, 59.012619f},
  {90.0f, 62.0f, 69.0f},
  {57.1714554f, 124.0f, 120.987381f}
};
constexpr float HOME_MATCH_TOLERANCE_DEG = 0.02f; // permits two-decimal PC exports
// Reverse changes the direction of gait deltas around the calibrated reference.
const bool servo_reverse[4][3] = {
  {false, false, false}, {false, false, false},
  {false, false, false}, {false, false, false}
};
const float servo_min_angle[4][3] = {
  {10, 10, 10}, {10, 10, 10}, {10, 10, 10}, {10, 10, 10}
};
const float servo_max_angle[4][3] = {
  {170, 170, 170}, {170, 170, 170}, {170, 170, 170}, {170, 170, 170}
};
// Preserve the original Servo library's angle-to-pulse mapping (not calibrated mechanical endpoints).
// Do not widen these limits to make a faulty or obstructed servo turn.
const int SERVO_MIN_US = 544;
const int SERVO_MAX_US = 2400;
const uint32_t MOTION_INTERVAL_MS = 20;
const uint32_t PHASE_TIMEOUT_MS = 15000;


// Robot geometry and original trajectory constants (millimetres).
const float length_a = 55;
const float length_b = 77.5;
const float length_c = 27.5;
const float length_side = 71;
const float z_absolute = -28;

const float z_default = -50, z_up = -30, z_boot = -45;
constexpr int PICK_APPROACH_HEIGHT_MM = 20;
constexpr int PICK_RETREAT_HEIGHT_MM = 30;
constexpr int MAX_PICK_HEIGHT_MM = 30; // Model rise above standing HOME.
// SIT is now only a 5 mm body drop to preserve more IR-array clearance.
constexpr float WAVE_BODY_SHIFT_MM = 10;
constexpr float WAVE_LIFT_MM = 12;
constexpr float WAVE_SWEEP_MM = 6;
constexpr float LEG_TEST_LIFT_MM = 5;
constexpr float SHAKE_LIFT_MM = 8;
constexpr float SHAKE_BOB_MM = 4;
constexpr float DANCE_SWAY_MM = 5;
constexpr float DANCE_RISE_MM = 3;
const float x_default = 62, x_offset = 0;
const float y_start = 0, y_step = 40;
constexpr float forward_push_mm = 20.0f;
const float y_default = x_default;

// Smaller per-frame travel for commissioning the loaded, calibrated robot.
const float spot_turn_speed = 2;
const float leg_move_speed = 4;
const float body_move_speed = 2;
const float stand_seat_speed = 1;
constexpr float MIN_SPEED_MULTIPLIER = 0.1f;
constexpr float MAX_SPEED_MULTIPLIER = 2.0f;
constexpr float DEFAULT_SPEED_MULTIPLIER = 0.75f;
//functions' parameter
const float KEEP = 255;
//define PI for calculation
const float pi = 3.1415926;

//temp length
const float temp_a = sqrt(pow(2 * x_default + length_side, 2) + pow(y_step, 2));
const float temp_b = 2 * (y_start + y_step) + length_side;
const float temp_c = sqrt(pow(2 * x_default + length_side, 2) + pow(2 * y_start + y_step + length_side, 2));
const float temp_alpha = acos((pow(temp_a, 2) + pow(temp_b, 2) - pow(temp_c, 2)) / 2 / temp_a / temp_b);
//site for turn
const float turn_x1 = (temp_a - length_side) / 2;
const float turn_y1 = y_start + y_step / 2;
const float turn_x0 = turn_x1 - temp_b * cos(temp_alpha);
const float turn_y0 = temp_b * sin(temp_alpha) - turn_y1 - length_side;



