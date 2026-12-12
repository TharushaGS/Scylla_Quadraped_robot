#include "Console.h"
#include "SerialCommands.h"
#include "RobotConfig.h"
#include "RobotState.h"
#include "Motion.h"
#include "ServoDriver.h"
#include "Gripper.h"
#include "SensorChecks.h"
#include "LineFollower.h"
#include "ManualHome.h"
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

namespace {
char input_line[80];
size_t input_length = 0;
bool input_overflow = false;
constexpr uint8_t BLUETOOTH_SOURCE = 1;

void print_height() {
  if (!robot_initialized) Console.println("Send HOME first to establish modeled height.");
  else {
    Console.print("Commanded body height above standing (mm): ");
    Console.println(z_default - site_now[0][2], 1);
  }
}
}

void print_help() {
  Console.println("\nVoltVision STM32 + PCA9685 - no automatic movement at startup");
  Console.println("HELP / STATUS : show commands / commanded state");
  Console.println("CAL BEGIN/STATUS: adjust all 12 joints; editing locks gaits");
  Console.println("CAL MOVE BR F 120 / CAL STEP BR F -1: retain other joints; 10..170 degrees");
  Console.println("CAL SAVE: capture all 12 active joints as HOME (RAM; console saves PC file)");
  Console.println("CAL DEFAULT: select calibrated firmware HOME without movement; next HOME enables gaits");
  Console.println("HOME          : activate standing pose; gripper releases (MOVES ROBOT)");
  Console.println("HOMESEQ [ms]  : standing HOME one servo at a time; default 500, range 100..2000 ms. Support body!");
  Console.println("GRIP 90 / GRIP OFF : gripper angle 5..175 / release (channel 12)");
  Console.println("GRIP SET OPEN 140 / GRIP SET CLOSE 30 : override defaults in RAM; no movement");
  Console.println("GRIP OPEN / GRIP CLOSE : move to saved preset; OPEN releases ball, OFF only disables pulses");
  Console.println("STAND / SIT   : calibrated standing / shallow 5 mm body drop; check IR clearance");
  Console.println("HEIGHT / HEIGHT <0..30>: read / move to picking height in whole mm above standing HOME.");
  Console.println("APPROACH <1..5>: one manual forward stroke at HEIGHT 20, in commanded mm.");
  Console.println("LIFT FL/FR/BL/BR: one foot lifts 5 mm and returns; support body for this test");
  Console.println("F 1 / B 1     : forward / backward, 1..10 source gait cycles");
  Console.println("At HEIGHT 20, F 1 takes one straight pickup stroke (40 mm commanded).");
  Console.println("F <count> <steering %>: -100 left, 0 straight, +100 right; e.g. F 1 -25.");
  Console.println("L 1 / R 1     : turn left / right, 1..10 source gait cycles");
  Console.println("WAVE 1        : small front-foot wave + eyes on an initialized OLED; returns to stand");
  Console.println("SHAKE 1 / DANCE 1 : small paw bob / standing sway; both return to starting stance");
  Console.print("SPEED 0.75 / SPEED 2 : multiplier 0.1..2; default "); Console.println(DEFAULT_SPEED_MULTIPLIER, 2);
  Console.println("ANGLE FL C 90 : ONE servo, raw angle 60..120; all other channels disabled");
  Console.println("               Legs FL FR BL BR; joints C F T. HOME needed afterwards.");
  Console.println("STOP or !     : interrupt and hold last commanded angles; HOME required");
  Console.println("OFF           : detach all servos (robot may collapse); power stays on");
  SensorChecks::printHelp();
  Console.println("CORRIDOR START / STOP / STATUS; CORRIDOR FRONT 1..250 mm; CORRIDOR GAP 1..40 counts.");
  Console.println("LINE DELIVER starts Task 4; LINE STATUS shows the stored ball color; LINE STOP holds.");
  Console.println("CORRIDOR COURSE (Tasks 2+3) / PUSH (Task 3); side-guided with front stop off. ALIGN or CLEAR 0..18 counts.");
  Console.println("LINE START/STOP/STATUS; LINE POLARITY WHITE/BLACK; LINE REVERSE ON/OFF");
  Console.println("LINE GRID <route>: take S/L/R at successive junctions; final X stops (1..24 symbols).");
  Console.println("LINE CROSS 1..32: straight crossing clearance limit, default 15. LINE TARGET WHITE|BLACK|RED|GREEN|YELLOW.");
  Console.println("LINE SNAKE: start on black facing the white stripe. LINE FOUND <1..7> reports the occupied site.");
  Console.println("LINE ALIGN 0..9 (default 4); LINE ENDSTEPS <north> [west] (1..32); LINE BALLMM 0..250 (default 10, 0=manual).");
  Console.println("LINE START requires standing HOME (or STAND after SIT). PING every second keeps its 5-second lease alive.");
  Console.println("HC-05 PA10 RX / PA9 TX at configured BT_BAUD (default 9600). Newline commands.");
}

void print_status() {
  Console.print("PCA9685: ");
  Console.println(ServoDriver::ready() ? "READY" : ServoDriver::error());
  Console.println("SDA PB9 / SCL PB8 / OE PD5; legs channels 0..11, gripper 12.");
  Console.print("State: ");
  Console.println(busy ? "BUSY" : (robot_initialized ? "READY" : "HOME REQUIRED"));
  if (ManualHome::gaitLocked()) Console.println("Custom pose/calibration: gaits locked. CAL STATUS for joint values.");
  if (robot_initialized && !busy) print_height();
  Console.print("Speed multiplier: "); Console.println(speed_multiple, 2);
  Console.println("Last commanded angles, C/F/T; '-' means no pulses:");
  for (int leg = 0; leg < 4; ++leg) {
    Console.print(leg_name[leg]); Console.print(": ");
    for (int j = 0; j < 3; ++j) {
      if (ServoDriver::legEnabled(leg, j)) Console.print(last_angle[leg][j], 1);
      else Console.print('-');
      Console.print(' ');
    }
    Console.println();
  }
  Console.print("Gripper: ");
  if (ServoDriver::gripperEnabled()) Console.println(ServoDriver::gripperAngle(), 1);
  else Console.println("OFF");
  print_gripper_presets();
  Console.print("Line following: "); Console.println(LineFollower::active() ? "ACTIVE" : "OFF");
}

bool parse_number(const char *text, float &result) {
  if (!text || !*text) return false;
  char *end = nullptr;
  result = strtof(text, &end);
  return end != text && *end == '\0' && isfinite(result);
}

void process_command(char *line) {
  for (char *p = line; *p; ++p) *p = (char)toupper((unsigned char)*p);
  char *words[8];
  int n = 0;
  char *save = nullptr;
  char *word = strtok_r(line, " \t", &save);
  while (word && n < 8) {
    words[n++] = word;
    word = strtok_r(nullptr, " \t", &save);
  }
  if (!n) return;
  const char *cmd = words[0];
  if(!strcmp(cmd,"PING") && n==1) { LineFollower::heartbeat(BLUETOOTH_SOURCE); return; }
  if (!strcmp(cmd, "STOP") || !strcmp(cmd, "OFF")) {
    SensorChecks::clearButtonSelection();
    stop_motion(!strcmp(cmd, "OFF"));
    return;
  }
  if (word) { Console.println("Too many arguments; command ignored."); return; }
  if (!strcmp(cmd, "HELP") && n == 1) { print_help(); return; }
  if (!strcmp(cmd, "STATUS") && n == 1) { print_status(); return; }
  if (!strcmp(cmd,"CAL") && n==2 && !strcmp(words[1],"STATUS")) { ManualHome::status(); return; }
  if(LineFollower::command(n,words,BLUETOOTH_SOURCE)) return;
  if (busy) { Console.println("Busy: command ignored. STOP or OFF can interrupt."); return; }
  if(LineFollower::active()) {
    Console.println("Line following active: LINE STOP before other commands."); return;
  }
  if (SensorChecks::command(n, words)) return;
  if (ManualHome::command(n,words,BLUETOOTH_SOURCE)) return;
  if (!strcmp(cmd, "HOME") && n == 1) {
    busy = true;
    initialize_robot();
    busy = false;
    return;
  }
  float value;
  if (!strcmp(cmd, "HOMESEQ")) {
    value = 500;
    if (n > 2 || (n == 2 && (!parse_number(words[1], value) ||
        value < 100 || value > 2000 || floorf(value) != value))) {
      Console.println("Use HOMESEQ or HOMESEQ <100..2000 whole milliseconds>."); return;
    }
    busy = true;
    initialize_robot_sequential((uint32_t)value);
    busy = false;
    return;
  }
  if (!strcmp(cmd, "SPEED")) {
    if (n != 2 || !parse_number(words[1], value) ||
        value < MIN_SPEED_MULTIPLIER || value > MAX_SPEED_MULTIPLIER) {
      Console.println("Use SPEED 0.1 through SPEED 2.0."); return;
    }
    speed_multiple = value;
    Console.print("Speed multiplier: "); Console.println(speed_multiple, 2);
    return;
  }
  if (!strcmp(cmd, "ANGLE")) {
    if (ManualHome::gaitLocked()) {
      Console.println("Use CAL MOVE while calibrating; ANGLE releases the other joints."); return;
    }
    if (n != 4 || !parse_number(words[3], value) || value < 60 || value > 120) {
      Console.println("Use ANGLE FL C 90; test angle must be 60..120."); return;
    }
    int leg = -1, joint = -1;
    for (int i = 0; i < 4; ++i) if (!strcmp(words[1], leg_name[i])) leg = i;
    if      (!strcmp(words[2], "C")) joint = 0;
    else if (!strcmp(words[2], "F")) joint = 1;
    else if (!strcmp(words[2], "T")) joint = 2;
    if (leg < 0 || joint < 0) { Console.println("Leg: FL FR BL BR; joint: C F T."); return; }
    if (value < servo_min_angle[leg][joint] || value > servo_max_angle[leg][joint]) {
      Console.println("Angle exceeds this joint's configured limits."); return;
    }
    robot_initialized = false;
    abort_motion = false;
    // Raw output angle, bypasses gait trim/reverse; all other channels go off.
    if (!ServoDriver::ready() && !ServoDriver::begin()) {
      motion_fault(ServoDriver::error());
      return;
    }
    if (!ServoDriver::activateSingle(leg, joint, value)) {
      motion_fault(ServoDriver::error());
      return;
    }
    last_angle[leg][joint] = value;
    Console.print("Commanded "); Console.print(leg_name[leg]);
    Console.print(' '); Console.print(joint_name[joint]);
    Console.print(" to "); Console.println(value, 1);
    return;
  }
  if (!strcmp(cmd, "GRIP")) {
    if (n == 2 && !strcmp(words[1], "OFF")) { release_gripper(); return; }
    if(n==2 && (!strcmp(words[1],"OPEN") || !strcmp(words[1],"CLOSE"))) {
      use_gripper_preset(!strcmp(words[1],"OPEN")); return;
    }
    if(n==4 && !strcmp(words[1],"SET") &&
       (!strcmp(words[2],"OPEN") || !strcmp(words[2],"CLOSE")) && parse_number(words[3],value)) {
      set_gripper_preset(!strcmp(words[2],"OPEN"),value); return;
    }
    if (n != 2 || !parse_number(words[1], value)) {
      Console.println("Use GRIP <5..175>, OPEN, CLOSE, OFF, or GRIP SET OPEN/CLOSE <tested angle>."); return;
    }
    set_gripper_angle(value);
    return;
  }
  Motion motion;
  bool counted = true;
  int count = 1;
  bool lift = !strcmp(cmd, "LIFT");
  if (!strcmp(cmd, "HEIGHT")) {
    if (n == 1) {
      print_height();
      return;
    }
    if (n != 2 || !parse_number(words[1], value) || value < 0 || value > MAX_PICK_HEIGHT_MM || value != floorf(value)) {
      Console.println("Use HEIGHT <0..30 whole mm above standing HOME>."); return;
    }
    motion = M_HEIGHT;
    count = (int)value;
    counted = false;
  }
  else if (!strcmp(cmd, "STAND")) { motion = M_STAND; counted = false; }
  else if (!strcmp(cmd, "APPROACH")) {
    if (n != 2 || !parse_number(words[1], value) || value < 1 || value > 5 || floorf(value) != value) {
      Console.println("Use APPROACH <1..5 whole mm>."); return;
    }
    if (!robot_initialized || abort_motion || site_now[0][2] != z_default - PICK_APPROACH_HEIGHT_MM) {
      Console.println("Send HOME then HEIGHT 20 before manual APPROACH."); return;
    }
    motion = M_APPROACH;
  }
  else if (!strcmp(cmd, "SIT"))   { motion = M_SIT; counted = false; }
  else if (!strcmp(cmd, "F") || !strcmp(cmd, "FORWARD")) motion = M_FORWARD;
  else if (!strcmp(cmd, "B") || !strcmp(cmd, "BACK")) motion = M_BACK;
  else if (!strcmp(cmd, "L") || !strcmp(cmd, "LEFT")) motion = M_LEFT;
  else if (!strcmp(cmd, "R") || !strcmp(cmd, "RIGHT")) motion = M_RIGHT;
  else if (!strcmp(cmd, "WAVE")) motion = M_WAVE;
  else if (!strcmp(cmd, "SHAKE")) motion = M_SHAKE;
  else if (!strcmp(cmd, "DANCE")) motion = M_DANCE;
  else if (lift) {
    int leg = -1;
    if (n == 2) for (int l = 0; l < 4; ++l) if (!strcmp(words[1], leg_name[l])) leg = l;
    if (leg < 0) { Console.println("Use LIFT FL, FR, BL or BR. Support body; one foot lifts 5 mm and returns."); return; }
    motion = static_cast<Motion>(static_cast<int>(M_LIFT_FL) + leg);
    counted = false;
  }
  else { Console.println("Unknown command. Type HELP."); return; }
  float steerPercent = 0;
  if ((!counted && !lift && motion != M_HEIGHT && n != 1) || (counted && n > (motion == M_FORWARD ? 3 : 2))) {
    Console.println("Wrong number of arguments. Type HELP."); return;
  }
  if (counted && n >= 2) {
    if (!parse_number(words[1], value) || value < 1 || value > 10 || floorf(value) != value) {
      Console.println("Count must be a whole number from 1 to 10."); return;
    }
    count = (int)value;
  }
  if (motion == M_FORWARD && n == 3 && (!parse_number(words[2], steerPercent) || fabsf(steerPercent) > 100)) {
    Console.println("Use F <count> <steering percent from -100 to 100>.");
    return;
  }
  if (!robot_initialized || abort_motion) {
    Console.println(ManualHome::gaitLocked()
      ? "Editing/different custom HOME: gaits locked. CAL DEFAULT selects the calibrated reference; then HOME."
      : "Send HOME first; support the robot before activating servos."); return;
  }
  if (motion == M_FORWARD && site_now[0][2] == z_default - PICK_APPROACH_HEIGHT_MM) {
    if (count != 1 || steerPercent != 0) {
      Console.println("Use F 1 for one straight stroke at HEIGHT 20."); return;
    }
    motion = M_PICK_FORWARD;
    count = int(y_step);
  }
  busy = true;
  if (preflight_motion(motion, count, steerPercent)) {
    Console.println("Running. STOP holds; OFF releases.");
    if (motion == M_WAVE) SensorChecks::beginWaveEyes();
    last_motion_ms = millis();
    perform_motion(motion, count, steerPercent);
    if (motion == M_WAVE) SensorChecks::endWaveEyes();
    if (!abort_motion) {
      if (motion == M_HEIGHT) print_height();
      Console.println("Done (commanded motion; actual position is not measured).");
    }
  }
  busy = false;
}

void read_serial() {
  if (busy) SensorChecks::pauseDiagnostics();
  Transport::pump();
  LineFollower::serviceWatchdog();
  unsigned int budget = 80;
  while (budget-- && Transport::available()) {
    char c = (char)Transport::read();
    if (c == '!') {
      SensorChecks::clearButtonSelection();
      stop_motion(false);
      return;
    }
    if (c == '\r' || c == '\n') {
      if (input_overflow) {
        input_length = 0;
        input_overflow = false;
        Console.println("Line too long; discarded. Type HELP.");
      } else if (input_length) {
        char complete[sizeof(input_line)];
        memcpy(complete, input_line, input_length);
        complete[input_length] = '\0';
        // A movement recursively services input. Reset before dispatch so any
        // partial command received during the gait survives its completion.
        input_length = 0;
        process_command(complete);
      }
    } else if (!input_overflow) {
      if (input_length < sizeof(input_line) - 1) input_line[input_length++] = c;
      else { input_overflow = true; input_length = 0; }
    }
  }
  Transport::pump();
}

void discard_pending_commands() {
  input_length = 0;
  input_overflow = false;
  unsigned budget = 256;
  while (budget-- && Transport::available()) Transport::read();
}
