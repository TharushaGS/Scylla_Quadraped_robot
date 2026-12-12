#include "LineFollower.h"
#include "GridFollower.h"
#include "Corridor.h"
#include "Gripper.h"
#include "Console.h"
#include "Motion.h"
#include "RobotConfig.h"
#include "RobotState.h"
#include "SensorChecks.h"
#include "IrSettings.h"
#include "ServoDriver.h"
#include <string.h>
#include <stdlib.h>

namespace LineFollower {
namespace {
constexpr uint32_t HEARTBEAT_TIMEOUT_MS = 5000;
constexpr uint32_t SETTLE_MS = 250;
// Weighted sensor-position units, not ADC counts or millimetres.
// Errors in [-2,+2], including both boundaries, request straight travel.
constexpr float CENTER_LIMIT = 2.0f;
constexpr bool DEFAULT_REVERSED = true;
const int WEIGHTS[8] = {-7, -5, -3, -1, 1, 3, 5, 7};
bool enabled = false, reversed = DEFAULT_REVERSED;
bool logSteps = false;
bool corridorMode = false;
unsigned corridorBendSteps = Corridor::DEFAULT_BEND_STEPS;
unsigned corridorFrontMm = Corridor::DEFAULT_FRONT_MM, corridorGapCounts = Corridor::DEFAULT_GAP_COUNTS;
unsigned pushAlignCounts = Corridor::DEFAULT_PUSH_ALIGN, exitClearCounts = Corridor::DEFAULT_EXIT_CLEAR;
bool reportedPushReturn = false;
uint32_t corridorBoundaryMs = 0;
constexpr uint32_t CORRIDOR_WAIT_MS = 2000;
uint32_t corridorLastUsable[3] = {};
IrSettings::Tape lineTarget = IrSettings::Tape::White;
bool gridMode = false, samplingForward = false, samplingTurn = false, waitingForGridSample = false;
uint32_t lastGridSampleMs = 0;
unsigned turnAlignSteps = GridFollower::DEFAULT_ALIGN_STEPS;
unsigned crossSteps = GridFollower::DEFAULT_CROSS_STEPS;
unsigned endNorth = GridFollower::DEFAULT_END_STEPS, endWest = GridFollower::DEFAULT_END_STEPS;
constexpr unsigned DEFAULT_STAND_MM = 60;
constexpr unsigned MIN_BALL_TRIGGER_MM = 36;
constexpr int RETREAT_COUNTS = 2;
constexpr uint32_t GRIP_SETTLE_MS = 500;
constexpr uint32_t BALL_LOADING_MS = 5000;
enum class Pickup { Idle, Raise, FirstStroke, GripSettle, Retreat, Lower, AboutTurn, BackAfterTurn };
Pickup pickup = Pickup::Idle;
const char *ballColor = "UNKNOWN"; // classifier labels are immutable strings
bool samplingBall = false;
bool sequenceAssumesRed = false;
bool ballDelivered = false;
uint32_t pickupActionEnd = 0;
unsigned ballMm = DEFAULT_STAND_MM;
bool rangeEnabled = false, foundPending = false;
unsigned pendingSite = 0;
uint32_t firstCloseStamp = 0;
constexpr unsigned SCAN_AFTER_STEPS = 13;
constexpr int SCAN_SWING_MM = 8;
constexpr uint32_t SCAN_SETTLE_MS = 200, SCAN_WINDOW_MS = 700;
enum class ScanPose { Idle, Center, Left, Right };
ScanPose scanPose = ScanPose::Idle;
uint32_t scanArrived = 0;
unsigned completedForwards = 0, scannedSite = 0;
int pickupOffsetMm = 0;
bool settleTurn = false;
uint8_t owner = 0;
constexpr uint8_t BUTTON_SOURCE = 2;
unsigned buttonStage = 0;
enum class ButtonPrep { None, Sensors, Home, AwaitStart, AwaitRelease, Begin, LoadBall, GripSettle, ReadColor, Start };
ButtonPrep buttonPrep = ButtonPrep::None;
bool deliveryStripePending = false;
uint32_t stripeSince = 0;
uint32_t lastHeartbeatMs = 0, lastActionMs = 0;

struct Observation {
  char mask[9];
  int count, groups;
  float error;
  const char *problem;
  uint16_t raw[8];
};

Observation observe(IrSettings::Tape target = lineTarget) {
  Observation result{};
  auto &raw = result.raw;
  SensorChecks::readIr(raw);
  int weighted = 0;
  bool previous = false;
  for (int i = 0; i < 8; ++i) {
    if (raw[i] > 4095) result.problem = "invalid IR ADC reading";
    const bool white = raw[i] <= IrSettings::threshold();
    bool line;
    if (target == IrSettings::Tape::White) line = white;
    else if (target == IrSettings::Tape::Black) line = !white;
    else line = IrSettings::classify(raw[i]) == target;
    result.mask[i] = line ? '1' : '0';
    if (line) {
      ++result.count;
      weighted += reversed ? -WEIGHTS[i] : WEIGHTS[i];
      if (!previous) ++result.groups;
    }
    previous = line;
  }
  result.mask[8] = '\0';
  if (result.count) result.error = float(weighted) / result.count;
  return result;
}

const char *classicProblem(const Observation &value) {
  if (value.problem) return value.problem;
  if (!value.count) return "line lost; no search movement";
  if (value.count == 8) return "all sensors see line; junction or broad surface";
  if (value.groups != 1) return "separate line groups; ambiguous track";
  return nullptr;
}

bool standingReady(int height = 0) {
  if (!robot_initialized || abort_motion || !ServoDriver::ready()) return false;
  for (int leg = 0; leg < 4; ++leg) {
    if (!isfinite(site_now[leg][2]) || fabsf(site_now[leg][2] - (z_default - height)) > 0.01f)
      return false;
    for (int joint = 0; joint < 3; ++joint)
      if (!ServoDriver::legEnabled(leg, joint)) return false;
  }
  return true;
}

void halt(const char *reason) {
  const bool wasCorridor = corridorMode;
  const bool local = buttonStage != 0;
  cancel(); // stop_motion also calls cancel; never recurse into halt
  Console.print(wasCorridor ? "CORRIDOR stopped: " : "LINE stopped: "); Console.println(reason);
  stop_motion(false); // hold actual last command; HOME required after interruption
  if (local) SensorChecks::buttonMessage("Sequence stopped", reason);
}

void printIrReading(const Observation &v) {
  Console.print("IR D1..D8 ADC=");
  for (auto adc : v.raw) { Console.print(adc); Console.print(' '); }
  Console.print("mask="); Console.print(v.mask);
  Console.print(" groups="); Console.print(v.groups);
  Console.print(" error="); Console.println(v.error);
}

void haltIr(const char *reason, const Observation &v) {
  halt(reason);
  printIrReading(v);
}

void haltRange(const char *reason, const Corridor::Frame &frame) {
  const uint32_t now = millis();
  halt(reason);
  const Corridor::Range readings[] = {frame.front, frame.left, frame.right};
  for (unsigned i=0;i<3;++i) {
    const auto &r = readings[i];
    Console.print(i==0 ? "ToF FRONT " : i==1 ? "ToF LEFT " : "ToF RIGHT ");
    Console.print(r.detail);
    Console.print(" status="); Console.print(unsigned(r.status));
    if (r.status != 255) { Console.print(" raw_mm="); Console.print(r.rawMm); }
    if (r.state == Corridor::State::Range) { Console.print(" corrected_mm="); Console.print(r.mm); }
    Console.print(" sample_ms="); Console.print(r.stamp);
    Console.print(" age_ms="); Console.println(uint32_t(now-r.stamp));
  }
}

void nextButtonTask(unsigned task) {
  cancel();
  buttonStage = task;
  owner = BUTTON_SOURCE;
  buttonPrep = ButtonPrep::Start;
  enabled = true;
}

bool whole(const char *text, unsigned low, unsigned high, unsigned &out) {
  if (!*text || strspn(text, "0123456789") != strlen(text)) return false;
  const unsigned long value = strtoul(text, nullptr, 10);
  if (value < low || value > high) return false;
  out = (unsigned)value;
  return true;
}

// Only a close return can interrupt search. The caller finishes any gait
// already in progress before lifting the body.
bool confirmTarget(unsigned site, uint16_t mm, uint32_t sample) {
  if (site != pendingSite) {
    pendingSite = site;
    firstCloseStamp = sample;
    return true;
  }
  if (sample == firstCloseStamp) return true;
  pendingSite = 0;
  if (!GridFollower::found(site)) return false; // Junction already passed.
  pickup = Pickup::Raise;
  Console.print("GRID front target found at site "); Console.print(site);
  Console.print(" range_mm="); Console.println(mm);
  return true;
}

bool checkPickupTrigger() {
  if (!rangeEnabled || foundPending) return false;
  const unsigned site = GridFollower::candidate();
  uint16_t mm;
  uint32_t sample;
  if (site && SensorChecks::courseFrontRange(mm, sample) && mm <= ballMm) {
    // The cached distance can still be from a side pose just after recentering.
    if (site != scannedSite || int32_t(sample - scanArrived) > int32_t(SCAN_SETTLE_MS))
      return confirmTarget(site, mm, sample);
  }
  pendingSite = 0;
  return false;
}

bool courseMove(Motion motion, int count, float steering = 0) {
  busy = true;
  const bool checked = preflight_motion(motion, count, steering);
  if (checked && enabled && !abort_motion && robot_initialized)
    perform_motion(motion, count, steering);
  busy = false;
  if (!enabled) return false;
  if (!checked || abort_motion || !robot_initialized) {
    halt("course motion failed validation or execution");
    return false;
  }
  pickupActionEnd = millis();
  return true;
}

namespace Delivery {
enum class Phase { Idle, Outbound, Align, Branch, Released, AboutTurn, Returning, MainExit, CheckBend, Finish };
Phase phase = Phase::Idle, afterTurn;
unsigned crossing, target, remaining, acquireSteps;
constexpr unsigned CROSSING_CLEARANCE_STEPS = 5;
unsigned crossingClearance = 0;
bool armed, pendingMarker, marker, moving;
uint32_t markerSince, releaseAt;
bool missedBranch, possibleRightBend;
Observation finishReading;
unsigned bendAdvance;

void track(Phase next) {
  phase = next;
  if (next == Phase::Idle || next == Phase::Returning) {
    crossingClearance = 0;
    missedBranch = false;
  }
  armed = pendingMarker = marker = moving = false;
  acquireSteps = 0;
}

bool isDeliverySquare(const Observation &v) {
  if (v.count == 8) return true;
  // The blue square can cover a continuous band from D1 through D5 or farther.
  return target == 2 && v.mask[0] == '1' && v.groups == 1 && v.count >= 5;
}

void sample(const Observation &v) {
  if (v.problem) { haltIr(v.problem, v); return; }
  if (marker) return;
  const bool strip = v.groups == 1 && v.count > 0 && v.count <= 4 && fabsf(v.error) <= 3;
  if (phase == Phase::Returning && !v.count) missedBranch = true;
  if (strip) armed = true;
  if (phase != Phase::Branch && crossingClearance) return;
  const bool right = phase == Phase::MainExit && crossing == 3;
  const bool eitherSide = missedBranch && (phase == Phase::Returning || phase == Phase::MainExit);
  const float sideError = eitherSide ? fabsf(v.error) : right ? v.error : -v.error;
  const bool sideBranch = v.count >= 4 && v.count <= 5 && sideError >= 8-v.count;
  const bool wide = phase == Phase::Branch ? isDeliverySquare(v) :
                    v.groups == 1 && (v.count >= 6 || (phase != Phase::Finish && sideBranch));
  // After seeing black on the return, a transverse marking can be the main
  // line even if we never acquired the coloured branch. Ignore the release
  // square immediately after the half-turn until we have seen stripe or black.
  const bool canDetect = armed || (phase == Phase::Returning && missedBranch);
  if (!canDetect || !wide) { pendingMarker = false; return; }
  const bool rightArm = v.count >= 6 || v.error >= 8-v.count;
  if (!pendingMarker) {
    pendingMarker = true;
    markerSince = millis();
    possibleRightBend = rightArm;
  } else {
    possibleRightBend |= rightArm;
    if (millis() - markerSince >= 30) {
      marker = true;
      if (phase == Phase::Finish) finishReading = v;
    }
  }
}

void alignFor(Phase next) {
  phase = Phase::Align;
  afterTurn = next;
  remaining = turnAlignSteps;
}

bool forwardStep(float steering = 0) {
  if (!courseMove(M_FORWARD, 1, steering)) return false;
  if (crossingClearance) --crossingClearance;
  return true;
}

void update() {
  if (!standingReady()) { halt("delivery requires standing stance"); return; }
  if (phase == Phase::Align) {
    if (remaining) {
      if (forwardStep()) --remaining;
    } else if (courseMove(afterTurn == Phase::Finish ? M_RIGHT : M_LEFT, 5)) {
      track(afterTurn);
    }
    return;
  }
  if (phase == Phase::Released) {
    if (millis() - releaseAt >= GRIP_SETTLE_MS && courseMove(M_BACK, 2)) phase = Phase::AboutTurn;
    return;
  }
  if (phase == Phase::AboutTurn) {
    if (courseMove(M_RIGHT, 10)) track(Phase::Returning);
    return;
  }
  const Observation v = observe(IrSettings::Tape::White);
  if (phase == Phase::CheckBend) {
    if (v.problem) { haltIr(v.problem, v); return; }
    // Beyond a T the main stripe continues. Beyond the final L there is black.
    const bool ahead = v.count > 0 && v.count <= 4 && v.groups == 1 && fabsf(v.error) <= 3;
    if (ahead || !v.count) {
      if (!pendingMarker || armed != ahead) {
        pendingMarker = true;
        markerSince = millis();
        armed = ahead;
        return;
      }
      if (millis() - markerSince < 30) return;
      if (ahead) track(Phase::MainExit);
      else {
        alignFor(Phase::Finish);
        remaining = bendAdvance < turnAlignSteps ? turnAlignSteps-bendAdvance : 0;
      }
      return;
    }
    pendingMarker = false;
    if (bendAdvance >= crossSteps) { haltIr("could not clear delivery junction", v); return; }
    if (forwardStep()) ++bendAdvance;
    return;
  }
  sample(v);
  if (!enabled) return;
  if (pendingMarker && !marker) return;
  if (marker) {
    if (phase == Phase::Finish) {
      const bool local = buttonStage != 0;
      cancel();
      printIrReading(finishReading);
      Console.println("Task 4 complete at FINISH stripe.");
      if (local) SensorChecks::buttonMessage("FINISH", "Sequence complete");
      return;
    }
    if (phase == Phase::Branch) {
      // Recheck the square under the stationary array before releasing.
      if (!isDeliverySquare(v)) { pendingMarker = marker = false; return; }
      if (!use_gripper_preset(true)) { halt("delivery gripper open failed"); return; }
      ballDelivered = true;
      phase = Phase::Released;
      releaseAt = millis();
      Console.println("Delivery square reached; gripper open.");
      return;
    }
    crossingClearance = CROSSING_CLEARANCE_STEPS;
    if (phase == Phase::Returning) {
      Console.println(missedBranch ? "Main line found; use junction shapes after left turn." :
                                     "Main line found; use remaining colour branch count.");
      alignFor(Phase::MainExit);
      return;
    }
    if (phase == Phase::MainExit && missedBranch) {
      bendAdvance = 0;
      track(possibleRightBend ? Phase::CheckBend : Phase::MainExit);
      return;
    }
    ++crossing;
    Console.print("Delivery crossing "); Console.println(crossing);
    if (phase == Phase::Outbound && crossing == target) { alignFor(Phase::Branch); return; }
    if (phase == Phase::MainExit && crossing == 4) { alignFor(Phase::Finish); return; }
    track(phase); // clear the current junction before another can count
  }
  if (phase != Phase::Returning && !armed && ++acquireSteps > crossSteps) { haltIr("delivery line not reacquired", v); return; }
  if (phase != Phase::Returning && armed && !v.count) { haltIr("delivery line lost", v); return; }
  const bool followStripe = armed || (phase == Phase::Returning && v.count <= 4);
  const float steer = followStripe && v.groups == 1 ? GridFollower::steeringPercent(v.error,CENTER_LIMIT) : 0;
  moving = true;
  forwardStep(steer);
  moving = false;
}
}

void corridorStatus() {
  Console.print("CORRIDOR "); Console.print(corridorMode ? "ACTIVE" : "OFF");
  Console.print(" phase="); Console.print(Corridor::phaseName());
  Console.print(" forward_counts="); Console.print(Corridor::steps());
  Console.print(" target_left/right_mm=93/93 front_stop_mm="); Console.print(corridorFrontMm);
  Console.print(" gap_limit_counts="); Console.print(corridorGapCounts);
  Console.print(" bend_steps="); Console.print(corridorBendSteps);
  Console.print(" turn_advance="); Console.print(pushAlignCounts);
  Console.print(" exit_clear="); Console.print(exitClearCounts);
  Console.print(" front_guard="); Console.println(Corridor::needsFront() ? "on" : "side-guided run");
}

bool corridorCommand(int n, char *words[], uint8_t source) {
  if (n == 1 || (n == 2 && !strcmp(words[1], "STATUS"))) {
    corridorStatus(); return true;
  }
  if (n == 2 && !strcmp(words[1], "STOP")) {
    if (corridorMode) halt("operator request");
    else Console.println("CORRIDOR is off.");
    return true;
  }
  if (busy || enabled) { Console.println("Stop active movement before configuring or starting CORRIDOR."); return true; }
  if (n == 3 && !strcmp(words[1], "FRONT")) {
    if (!whole(words[2], 1, 250, corridorFrontMm)) Console.println("Use CORRIDOR FRONT 1..250 mm.");
    else corridorStatus();
    return true;
  }
  if (n == 3 && !strcmp(words[1], "BEND")) {
    if (!whole(words[2], 0, 40, corridorBendSteps)) Console.println("Use CORRIDOR BEND 0..40 forward steps.");
    else corridorStatus();
    return true;
  }
  if (n == 3 && !strcmp(words[1], "GAP")) {
    if (!whole(words[2], 1, 40, corridorGapCounts)) Console.println("Use CORRIDOR GAP 1..40 forward counts.");
    else corridorStatus();
    return true;
  }
  if (n == 3 && !strcmp(words[1], "ALIGN")) {
    if (!whole(words[2], 0, 18, pushAlignCounts)) Console.println("Use CORRIDOR ALIGN 0..18 forward counts.");
    else corridorStatus();
    return true;
  }
  if (n == 3 && !strcmp(words[1], "CLEAR")) {
    if (!whole(words[2], 0, 18, exitClearCounts)) Console.println("Use CORRIDOR CLEAR 0..18 forward counts.");
    else corridorStatus();
    return true;
  }
  if (n == 2 && (!strcmp(words[1], "START") || !strcmp(words[1], "COURSE") || !strcmp(words[1], "PUSH"))) {
    if (!standingReady()) { Console.println("CORRIDOR requires standing HOME and all leg outputs enabled."); return true; }
    const auto run = !strcmp(words[1], "PUSH") ? Corridor::Run::PushOnly :
                     !strcmp(words[1], "COURSE") ?
                       (source == BUTTON_SOURCE ? Corridor::Run::OpenEntrance : Corridor::Run::Linked) :
                       Corridor::Run::ArcOnly;
    Corridor::reset(run, pushAlignCounts, exitClearCounts);
    Corridor::configure(corridorFrontMm, corridorGapCounts, source == BUTTON_SOURCE, corridorBendSteps);
    corridorMode = enabled = true;
    reportedPushReturn = false;
    owner = source;
    lastHeartbeatMs = corridorBoundaryMs = millis();
    Console.println(Corridor::needsFront() ? "CORRIDOR started; acquiring both walls at ENTER." :
                    "Side-guided course started. Front obstacle stop disabled for this run.");
    Console.println(Corridor::phaseName());
    return true;
  }
  Console.println("CORRIDOR START / COURSE / PUSH / STATUS / STOP / FRONT <mm> / BEND|GAP|ALIGN|CLEAR <counts>");
  return true;
}

void readCorridorFrame(Corridor::Frame &frame) {
  SensorChecks::corridorRanges(frame);
  // During L 5 and exit acquisition the left beam sweeps the open side of the box.
  // Only a fresh optical phase error carries this flag. Stale samples still wait.
  const auto phase = Corridor::phase();
  if (phase == Corridor::Phase::EntryGap ||
      (buttonStage && (phase == Corridor::Phase::ApproachArc || phase == Corridor::Phase::ExitLane))) {
    if (frame.left.phaseError) frame.left.state = Corridor::State::NoTarget;
    if (frame.right.phaseError) frame.right.state = Corridor::State::NoTarget;
  }
  if ((phase == Corridor::Phase::Turn || phase == Corridor::Phase::AcquireExit) && frame.left.phaseError)
    frame.left.state = Corridor::State::NoTarget;
}

void updateCorridor() {
  if (!standingReady()) { halt("standing stance lost"); return; }
  Corridor::Frame frame;
  readCorridorFrame(frame);
  const char *why = nullptr;
  if (Corridor::unsafe(frame, why)) { haltRange(why, frame); return; }
  if (buttonStage && Corridor::phase() == Corridor::Phase::ExitLane) {
    const auto stripe = observe(IrSettings::Tape::White);
    if (stripe.problem) { haltIr(stripe.problem, stripe); return; }
    if (stripe.groups == 1 && stripe.count <= 4) {
      if (!deliveryStripePending) { deliveryStripePending = true; stripeSince = millis(); }
      else if (millis() - stripeSince >= 30) {
        nextButtonTask(4); // Handoff retains the grip and Task 1 colour.
      }
      return;
    }
    deliveryStripePending = false;
  }
  const bool leftBefore = Corridor::gapLeft(), rightBefore = Corridor::gapRight();
  const auto previousPhase = Corridor::phase();
  // Take each new motion decision from ranges acquired after the last gait.
  for (const auto *r : {&frame.front, &frame.left, &frame.right}) {
    if (r == &frame.front && !Corridor::needsFront()) continue;
    if (int32_t(r->stamp - corridorBoundaryMs) <= 0) {
      if (millis() - corridorBoundaryMs >= CORRIDOR_WAIT_MS) {
        const char *reason = r == &frame.left ? "left sample predates gait boundary" :
                             r == &frame.right ? "right sample predates gait boundary" : "front sample predates gait boundary";
        haltRange(reason, frame);
      }
      return;
    }
  }
  const auto d = Corridor::decide(frame);
  if (leftBefore != Corridor::gapLeft()) {
    Console.print(Corridor::gapLeft() ? "CORRIDOR left gap at count " : "CORRIDOR left wall reacquired at count ");
    Console.println(Corridor::steps());
  }
  if (rightBefore != Corridor::gapRight()) {
    Console.print(Corridor::gapRight() ? "CORRIDOR right gap at count " : "CORRIDOR right wall reacquired at count ");
    Console.println(Corridor::steps());
  }
  if (previousPhase != Corridor::phase()) Console.println(Corridor::phaseName());
  if (d.action == Corridor::Action::Stop) { haltRange(d.reason, frame); return; }
  if (d.action == Corridor::Action::Finish) {
    cancel();
    return;
  }
  if (d.action == Corridor::Action::Wait) {
    if (millis() - corridorBoundaryMs >= CORRIDOR_WAIT_MS) haltRange(d.reason, frame);
    return;
  }
  if (Corridor::phase() == Corridor::Phase::Push && !reportedPushReturn &&
      frame.front.state == Corridor::State::Range && frame.front.mm <= corridorFrontMm) {
    Console.println("Task 3 close front return (box or carried load); continuing push.");
    reportedPushReturn = true;
  }
  const bool quarterTurn = d.action == Corridor::Action::QuarterLeft;
  Motion motion = M_FORWARD;
  if (quarterTurn) motion = M_LEFT;
  else if (d.action == Corridor::Action::Back) motion = M_BACK;
  float steering = d.steering;
  if (Corridor::phase() == Corridor::Phase::EntryGap && Corridor::gapLeft() && Corridor::gapRight()) {
    // Use a visible white entrance guideline while both side beams look through the opening.
    const auto stripe = observe(IrSettings::Tape::White);
    if (!classicProblem(stripe))
      steering = GridFollower::steeringPercent(stripe.error, CENTER_LIMIT);
  }
  corridorLastUsable[0] = frame.front.stamp;
  corridorLastUsable[1] = frame.left.stamp;
  corridorLastUsable[2] = frame.right.stamp;
  if (courseMove(motion, quarterTurn ? 5 : 1, steering)) {
    Corridor::completed(d.action);
    if (quarterTurn || motion == M_BACK) Console.println(Corridor::phaseName());
    corridorBoundaryMs = millis();
  }
}

// Keep the feet planted and the grid route paused while sampling each pose.
void updateStandScan() {
  uint16_t mm;
  uint32_t stamp;
  const bool valid = SensorChecks::courseFrontRange(mm, stamp);
  const bool fresh = valid && int32_t(stamp - scanArrived) > int32_t(SCAN_SETTLE_MS);
  if (fresh && mm <= ballMm) {
    confirmTarget(scannedSite, mm, stamp);
    if (pickup == Pickup::Raise) {
      scanPose = ScanPose::Idle;
      return;
    }
  } else {
    pendingSite = 0;
  }

  // A distant forward return means the sensor already sees ahead. A distant
  // side return still leaves the opposite side to check for a closer target.
  if (fresh && mm > ballMm && scanPose == ScanPose::Center) {
    scanPose = ScanPose::Idle;
    return;
  }
  if (uint32_t(millis() - scanArrived) < SCAN_WINDOW_MS) return;
  // Allow one more ranging cycle when the first close sample arrived late.
  if (pendingSite && uint32_t(millis() - firstCloseStamp) < SCAN_SETTLE_MS) return;
  pendingSite = 0; // Confirmations always belong to one stationary pose.
  const int nextOffset = scanPose == ScanPose::Center ? -SCAN_SWING_MM :
                         scanPose == ScanPose::Left ? SCAN_SWING_MM : 0;
  if (!courseMove(M_SCAN_SHIFT, nextOffset - pickupOffsetMm)) return;
  pickupOffsetMm = nextOffset;
  scanArrived = millis();
  scanPose = nextOffset < 0 ? ScanPose::Left : nextOffset > 0 ? ScanPose::Right : ScanPose::Idle;
  if (scanPose == ScanPose::Idle) Console.println("GRID scan centered; resuming route");
}

void updatePickup() {
  const int height = (pickup == Pickup::Raise || pickup == Pickup::AboutTurn || pickup == Pickup::BackAfterTurn) ? 0 :
    (pickup == Pickup::Retreat || pickup == Pickup::Lower ? PICK_RETREAT_HEIGHT_MM : PICK_APPROACH_HEIGHT_MM);
  if (!standingReady(height)) { halt("unexpected stance during pickup"); return; }
  switch (pickup) {
    case Pickup::Raise:
      if (courseMove(M_HEIGHT, PICK_APPROACH_HEIGHT_MM)) {
        pickup = Pickup::FirstStroke;
        Console.println("PICKUP raised; taking one forward step");
      }
      break;
    case Pickup::FirstStroke:
      if (!courseMove(M_PICK_FORWARD, int(y_step))) return;
      if (!use_gripper_preset(false)) { halt("gripper close failed"); return; }
      pickupActionEnd = millis();
      pickup = Pickup::GripSettle;
      SensorChecks::beginBallColor();
      samplingBall = true;
      break;
    case Pickup::GripSettle:
      if (samplingBall) {
        const char *label = SensorChecks::pollBallColor();
        if (!label && millis() - pickupActionEnd < 1500) return;
        ballColor = label ? label : "UNKNOWN";
        sequenceAssumesRed = buttonStage == 1 && !strcmp(ballColor, "UNKNOWN");
        if (sequenceAssumesRed) Console.println("Task 1 ball color unknown; using RED for this sequence.");
        SensorChecks::endBallColor();
        samplingBall = false;
        Console.print("Stored ball color: "); Console.println(ballColor);
      }
      if (uint32_t(millis() - pickupActionEnd) < GRIP_SETTLE_MS) return;
      if (courseMove(M_HEIGHT, PICK_RETREAT_HEIGHT_MM)) pickup = Pickup::Retreat;
      break;
    case Pickup::Retreat:
      Console.println("PICKUP reversing two counts at carrying height");
      if (courseMove(M_BACK, RETREAT_COUNTS)) pickup = Pickup::Lower;
      break;
    case Pickup::Lower:
      if (courseMove(M_HEIGHT, 0)) {
        pickup = Pickup::AboutTurn;
        pickupOffsetMm = 0;
        Console.println("PICKUP standing height restored; turning L 10");
      }
      break;
    case Pickup::AboutTurn:
      if (!courseMove(M_LEFT, 10)) return;
      if (!GridFollower::beginForwardExit()) { halt("pickup exit site was lost"); return; }
      pickup = Pickup::BackAfterTurn;
      Console.println("PICKUP half-turn complete; backing B 1");
      break;
    case Pickup::BackAfterTurn:
      if (!courseMove(M_BACK, 1)) return;
      pickup = Pickup::Idle;
      settleTurn = true;
      lastActionMs = millis();
      Console.println("PICKUP back step complete; checking return junction");
      break;
    case Pickup::Idle: break;
  }
}

void printObservation(const Observation &value) {
  Console.print("LINE target D1..D8="); Console.print(value.mask);
  const char *problem = gridMode ? value.problem : classicProblem(value);
  if (problem) { Console.print("; "); Console.println(problem); }
  else { Console.print("; error="); Console.print(value.error, 2); Console.println(); }
  if (!value.problem && value.groups == 1) {
    Console.print("GRID nominal offset mm="); Console.print(value.error * GridFollower::HALF_PITCH_MM, 2); Console.println();
  }
}

void printStatus() {
  Console.print("LINE "); Console.print(enabled ? "RUNNING" : "OFF");
  Console.print("; polarity="); Console.print(IrSettings::name(lineTarget));
  Console.print("; reverse="); Console.print(reversed ? "ON" : "OFF");
  Console.print("; ADC threshold="); Console.println(IrSettings::threshold());
  Console.println(reversed ? "Order: D1=right, D8=left, viewed facing forward (reverse ON)."
                            : "Order: D1=left, D8=right, viewed facing forward (reverse OFF).");
  if (gridMode) {
    Console.print("GRID route="); Console.print(GridFollower::route());
    Console.print(" junctions="); Console.print(GridFollower::junctions());
    Console.print(" phase="); Console.println(GridFollower::phase());
    Console.print("Ball candidate (0=none): "); Console.println(GridFollower::candidate());
  } else Console.println("Default reverse=ON. Straight within +/-2; forward steering increases toward either outer sensor.");
  Console.print("GRID forward steps before a branch turn="); Console.println(turnAlignSteps);
  Console.print("GRID straight crossing step limit="); Console.println(crossSteps);
  Console.print("END steps north="); Console.print(endNorth); Console.print(" west="); Console.println(endWest);
  Console.print("Ball trigger mm (0=manual)="); Console.println(ballMm);
  if (rangeEnabled) {
    Console.print("Forward counts since junction="); Console.println(completedForwards);
    Console.print("Last checkpoint site="); Console.println(scannedSite);
  }
  Console.print("Step logging="); Console.println(logSteps ? "ON" : "OFF");
  if (!busy) printObservation(observe());
}

void usage() {
  Console.println("LINE DELIVER: run Task 4 from the entry guideline using the stored pickup color.");
  Console.println("LINE STATUS / START / STOP; LINE POLARITY WHITE|BLACK; LINE REVERSE ON|OFF.");
  Console.println("LINE LOG ON|OFF: detailed IR and steering output per step (default OFF).");
  Console.println("LINE TARGET WHITE|BLACK|RED|GREEN|YELLOW; LINE CROSS 1..32 (default 15).");
  Console.println("LINE GRID <route>: one S/L/R per crossing, final X stops. Example: LINE GRID SX.");
  Console.println("LINE SNAKE: start on black facing the first white stripe. LINE FOUND <1..7> selects an occupied site on approach.");
  Console.println("LINE ALIGN 0..9 (default 4); LINE ENDSTEPS <north> [west] (each 1..32); LINE BALLMM 36..250 (default 60 mm, 0=manual).");
}
} // namespace

void reset() {
  cancel();
  ballColor = "UNKNOWN";
  sequenceAssumesRed = false;
  ballDelivered = false;
  corridorBendSteps = Corridor::DEFAULT_BEND_STEPS;
  corridorGapCounts = Corridor::DEFAULT_GAP_COUNTS;
  corridorFrontMm = Corridor::DEFAULT_FRONT_MM;
  pushAlignCounts = Corridor::DEFAULT_PUSH_ALIGN;
  exitClearCounts = Corridor::DEFAULT_EXIT_CLEAR;
  Corridor::reset();
  turnAlignSteps = GridFollower::DEFAULT_ALIGN_STEPS;
  crossSteps = GridFollower::DEFAULT_CROSS_STEPS;
  endNorth = endWest = GridFollower::DEFAULT_END_STEPS;
  ballMm = DEFAULT_STAND_MM;
  logSteps = false;
  reversed = DEFAULT_REVERSED;
  lineTarget = IrSettings::Tape::White;
  owner = 0;
  lastHeartbeatMs = lastActionMs = 0;
}

bool active() { return enabled; }

void startButtonSequence(unsigned firstTask) {
  if (enabled || busy || firstTask < 1 || firstTask > 4) return;
  owner = BUTTON_SOURCE;
  sequenceAssumesRed = false;
  buttonStage = firstTask;
  buttonPrep = ButtonPrep::Sensors;
  enabled = true;
  SensorChecks::buttonMessage("Starting sequence", "Preparing sensors");
}

static void launchButtonTask(unsigned firstTask) {
  // Dispatch through the same checked starts as the console.
  cancel();
  char line[] = "LINE", corridor[] = "CORRIDOR", snake[] = "SNAKE", course[] = "COURSE";
  char push[] = "PUSH", deliver[] = "DELIVER";
  char *mode[] = {snake, course, push, deliver};
  char *words[] = {firstTask == 1 || firstTask == 4 ? line : corridor, mode[firstTask-1]};
  command(2, words, BUTTON_SOURCE);
  if (enabled) {
    buttonStage = firstTask;
    SensorChecks::buttonMessage(mode[firstTask-1], "Press button to stop");
  } else {
    SensorChecks::buttonMessage("Sequence not started", firstTask == 4 && !strcmp(ballColor,"UNKNOWN") ?
                               "Ball color unknown" : "Check setup / ENTER");
  }
}

static void prepareButtonSequence() {
  switch (buttonPrep) {
    case ButtonPrep::Sensors:
      if (!SensorChecks::prepareTaskSensors(buttonStage, true)) {
        cancel();
        SensorChecks::buttonMessage("Sensor setup failed", "Check sensors / OFF");
        return;
      }
      buttonPrep = ButtonPrep::Home;
      break;
    case ButtonPrep::Home: {
      const bool needsHome = !standingReady();
      if (needsHome) {
        busy = true;
        initialize_robot();
        busy = false;
        if (!enabled) return;
        if (!standingReady()) {
          cancel();
          SensorChecks::buttonMessage("HOME failed", "Check console");
          return;
        }
      }
      buttonPrep = ButtonPrep::AwaitStart;
      SensorChecks::buttonMessage("HOME ready", "Tap to start task");
      break;
    }
    case ButtonPrep::AwaitStart:
    case ButtonPrep::AwaitRelease:
      break;
    case ButtonPrep::Begin:
      if (buttonStage > 1) {
        if (!use_gripper_preset(true)) { halt("could not open for loading"); return; }
        ballColor = "UNKNOWN";
        ballDelivered = false;
        SensorChecks::buttonMessage("Place ball in gripper", "Closes in 5 seconds");
        pickupActionEnd = millis();
        buttonPrep = ButtonPrep::LoadBall;
      } else buttonPrep = ButtonPrep::Start;
      break;
    case ButtonPrep::LoadBall:
      if (millis() - pickupActionEnd < BALL_LOADING_MS) return;
      if (!use_gripper_preset(false)) { halt("could not close on preloaded ball"); return; }
      pickupActionEnd = millis();
      buttonPrep = ButtonPrep::GripSettle;
      SensorChecks::buttonMessage("Ball gripped", "Reading ball color");
      break;
    case ButtonPrep::GripSettle:
      if (millis() - pickupActionEnd >= GRIP_SETTLE_MS) {
        SensorChecks::beginBallColor();
        samplingBall = true;
        pickupActionEnd = millis();
        buttonPrep = ButtonPrep::ReadColor;
      }
      break;
    case ButtonPrep::ReadColor: {
      const char *label = SensorChecks::pollBallColor();
      if (!label && millis() - pickupActionEnd < 1500) return;
      SensorChecks::endBallColor();
      samplingBall = false;
      if (!label || !strcmp(label,"UNKNOWN")) { halt("preloaded ball color unknown"); SensorChecks::printBallColorReading(); return; }
      ballColor = label;
      Console.print("Stored preloaded ball color: "); Console.println(ballColor);
      buttonPrep = ButtonPrep::Start;
      break;
    }
    case ButtonPrep::Start: launchButtonTask(buttonStage); break;
    case ButtonPrep::None: break;
  }
}

void cancel() {
  buttonStage = 0;
  buttonPrep = ButtonPrep::None;
  deliveryStripePending = false;
  Delivery::track(Delivery::Phase::Idle);
  if (samplingBall) SensorChecks::endBallColor();
  samplingBall = false;
  corridorMode = false;
  scanPose = ScanPose::Idle;
  completedForwards = scannedSite = 0;
  pickupOffsetMm = 0;
  pickup = Pickup::Idle;
  enabled = false;
  rangeEnabled = foundPending = false;
  pendingSite = 0;
  settleTurn = false;
  gridMode = samplingForward = samplingTurn = waitingForGridSample = false;
  GridFollower::reset();
}

void heartbeat(uint8_t source) {
  if (enabled && source == owner) lastHeartbeatMs = millis();
}

void serviceWatchdog() {
  if (enabled && owner == BUTTON_SOURCE) {
    const bool pressed = SensorChecks::taskButtonPressed();
    if (buttonPrep == ButtonPrep::AwaitStart) {
      if (pressed) buttonPrep = ButtonPrep::AwaitRelease;
    } else if (buttonPrep == ButtonPrep::AwaitRelease) {
      if (!pressed) buttonPrep = ButtonPrep::Begin;
    } else if (pressed) halt("operator button PE3=LOW (debounced)");
  } else if (enabled && uint32_t(millis() - lastHeartbeatMs) >= HEARTBEAT_TIMEOUT_MS)
    halt("no PING from controlling connection for 5 seconds");
}

void sampleGridDuringStep() {
  if (Delivery::moving && !preview) {
    Delivery::sample(observe(IrSettings::Tape::White));
    return;
  }
  if (corridorMode) {
    Corridor::Frame frame;
    readCorridorFrame(frame);
    const char *why = nullptr;
    if (Corridor::unsafe(frame, why)) { haltRange(why, frame); return; }
    const Corridor::Range ranges[] = {frame.front, frame.left, frame.right};
    for (unsigned i = Corridor::needsFront() ? 0 : 1; i < 3; ++i) {
      if (ranges[i].state == Corridor::State::Range || ranges[i].state == Corridor::State::NoTarget)
        corridorLastUsable[i] = ranges[i].stamp;
      if (millis() - corridorLastUsable[i] > CORRIDOR_WAIT_MS) {
        const char *const reasons[] = {"front ToF lost fresh usable readings during movement",
                                       "left ToF lost fresh usable readings during movement",
                                       "right ToF lost fresh usable readings during movement"};
        haltRange(reasons[i], frame); return;
      }
    }
    return;
  }
  if (pickup == Pickup::Retreat) {
    const Observation value = observe();
    if (value.problem) haltIr(value.problem, value);
    return;
  }
  if (!samplingForward && !samplingTurn) return;
  if (pickup == Pickup::Raise) return; // Confirmed during an earlier gait frame.
  checkPickupTrigger();
  if (!samplingForward || pickup != Pickup::Idle || foundPending) return;
  const Observation value = observe();
  if (value.problem) { haltIr(value.problem, value); return; }
  GridFollower::sampleForward(millis(), value.count, value.groups, value.error);
  if (GridFollower::markerOverrun()) haltIr("multiple crossings during one gait", value);
}

bool command(int n, char *words[], uint8_t source) {
  if (n && !strcmp(words[0], "CORRIDOR")) return corridorCommand(n, words, source);
  if (n < 1 || strcmp(words[0], "LINE")) return false;
  if (n == 2 && !strcmp(words[1], "STOP")) {
    halt("operator request");
    return true;
  }
  if (n == 1 || (n == 2 && !strcmp(words[1], "STATUS"))) {
    Console.print("Stored ball color: "); Console.println(buttonStage && sequenceAssumesRed ? "RED (assumed)" : ballColor);
    printStatus();
    return true;
  }
  if (n >= 2 && !strcmp(words[1], "FOUND")) {
    unsigned site;
    if (n == 3 && enabled && pickup == Pickup::Idle && scanPose == ScanPose::Idle && source == owner && whole(words[2], 1, 7, site) && GridFollower::found(site)) {
      foundPending = true;
      pendingSite = 0;
      Console.print("GRID operator marked site "); Console.println(site);
    } else Console.println("Use LINE FOUND 1..7 from the controlling console on approach to that site.");
    return true;
  }
  if (busy) { Console.println("LINE command ignored during movement. LINE STOP can interrupt."); return true; }
  if (enabled) { Console.println("LINE already active; send LINE STOP before changing its mode."); return true; }
  if (n == 2 && !strcmp(words[1], "DELIVER")) {
    if (ballDelivered) { Console.println("Task 4 ball already released."); return true; }
    const char *deliveryColor = source == BUTTON_SOURCE && sequenceAssumesRed ? "RED" : ballColor;
    if (!strcmp(deliveryColor, "UNKNOWN")) { Console.println("Task 4 needs a confirmed Task 1 ball color."); return true; }
    if (!standingReady()) { Console.println("Task 4 requires standing HOME."); return true; }
    const auto entry = observe(IrSettings::Tape::White);
    if (classicProblem(entry) || entry.count > 4) { Console.println("Place IR array on the entry guideline before the first branch."); return true; }
    Delivery::target = !strcmp(deliveryColor,"RED") ? 1 : !strcmp(deliveryColor,"BLUE") ? 2 : 3;
    Delivery::crossing = 0;
    Delivery::track(Delivery::Phase::Outbound);
    enabled = true;
    owner = source;
    lastHeartbeatMs = millis();
    Console.print("Task 4 delivering "); Console.println(deliveryColor);
    return true;
  }
  if (n == 3 && !strcmp(words[1], "LOG") && (!strcmp(words[2], "ON") || !strcmp(words[2], "OFF"))) {
    logSteps = !strcmp(words[2], "ON");
    Console.println(logSteps ? "Step logging ON." : "Step logging OFF.");
    return true;
  }
  if (n == 3 && !strcmp(words[1], "CROSS")) {
    if (!whole(words[2], 1, GridFollower::MAX_CROSS_STEPS, crossSteps))
      Console.println("Use LINE CROSS 1..32.");
    else { Console.print("GRID straight crossing step limit="); Console.println(crossSteps); }
    return true;
  }
  if (n == 3 && !strcmp(words[1], "ALIGN")) {
    if (!whole(words[2], 0, GridFollower::MAX_ALIGN_STEPS, turnAlignSteps)) {
      Console.println("Use LINE ALIGN with one whole number from 0 to 9.");
      return true;
    }
    Console.print("GRID forward steps before a branch turn="); Console.println(turnAlignSteps);
    return true;
  }
  if ((n == 3 || n == 4) && !strcmp(words[1], "ENDSTEPS")) {
    unsigned north, west;
    if (!whole(words[2], 1, GridFollower::MAX_END_STEPS, north) ||
        !whole(words[n-1], 1, GridFollower::MAX_END_STEPS, west)) {
      Console.println("Use LINE ENDSTEPS <north> [west], each 1..32.");
    } else {
      endNorth = north;
      endWest = west;
      Console.print("END steps north="); Console.print(north); Console.print(" west="); Console.println(west);
    }
    return true;
  }
  if (n == 3 && !strcmp(words[1], "BALLMM")) {
    unsigned trigger;
    if (!whole(words[2], 0, 250, trigger) || (trigger && trigger < MIN_BALL_TRIGGER_MM))
      Console.println("Use LINE BALLMM 36..250, or 0 for manual.");
    else { ballMm = trigger; Console.print("Ball trigger mm (0=manual)="); Console.println(ballMm); }
    return true;
  }
  if (n == 3 && !strcmp(words[1], "REVERSE") &&
      (!strcmp(words[2], "ON") || !strcmp(words[2], "OFF"))) {
    reversed = !strcmp(words[2], "ON");
    printStatus();
    return true;
  }
  if (n == 3 && !strcmp(words[1], "POLARITY") &&
      (!strcmp(words[2], "WHITE") || !strcmp(words[2], "BLACK"))) {
    lineTarget = !strcmp(words[2], "WHITE") ? IrSettings::Tape::White : IrSettings::Tape::Black;
    printStatus();
    return true;
  }
  if (n == 3 && !strcmp(words[1], "TARGET")) {
    const auto target = IrSettings::parseTape(words[2]);
    if (target != IrSettings::Tape::White && target != IrSettings::Tape::Black && !IrSettings::usable(target)) {
      Console.println("Select WHITE, BLACK, or a calibrated RED/GREEN/YELLOW IR band. Check TAPE LIMITS.");
      return true;
    }
    lineTarget = target;
    printStatus();
    return true;
  }
  const bool snake = n == 2 && !strcmp(words[1], "SNAKE");
  const bool startGrid = snake || (n == 3 && !strcmp(words[1], "GRID"));
  if (startGrid || (n == 2 && !strcmp(words[1], "START"))) {
    if (!standingReady()) {
      Console.println("LINE requires standing HOME (or STAND after SIT), with all leg outputs enabled.");
      return true;
    }
    if (lineTarget != IrSettings::Tape::White && lineTarget != IrSettings::Tape::Black && !IrSettings::usable(lineTarget)) {
      Console.println("Selected IR tape band is unavailable. Check TAPE LIMITS.");
      return true;
    }
    const bool whiteLine = lineTarget == IrSettings::Tape::White;
    const Observation initial = observe();
    const char *problem = classicProblem(initial);
    if (startGrid && !initial.problem && initial.groups == 1) problem = nullptr;
    if (snake && !initial.problem && whiteLine && initial.count == 0) problem = nullptr;
    if (problem) { Console.print("LINE not started: "); Console.println(problem); printIrReading(initial); return true; }
    if (snake && (!whiteLine || initial.count != 0)) {
      printIrReading(initial);
      Console.println("SNAKE requires WHITE polarity and an empty black START square.");
      return true;
    }
    if (startGrid && !(snake ? GridFollower::startSnake(turnAlignSteps, endNorth, endWest, crossSteps) :
                              GridFollower::start(words[2], turnAlignSteps, crossSteps))) {
      Console.println("Invalid GRID route. Use S/L/R followed by X, up to 24 symbols including X.");
      return true;
    }
    gridMode = startGrid;
    if (snake) {
      if (!use_gripper_preset(true)) { halt("could not open gripper for Task 1"); return true; }
      ballColor = "UNKNOWN";
      ballDelivered = false;
    }
    rangeEnabled = snake && ballMm;
    foundPending = false;
    if (snake) GridFollower::sampleForward(millis(), initial.count, initial.groups, initial.error);
    waitingForGridSample = false;
    settleTurn = false;
    pendingSite = 0;
    owner = source;
    lastHeartbeatMs = millis(); // same-port PING must continue at least every 5 seconds
    lastActionMs = millis() - SETTLE_MS;
    enabled = true;
    if (gridMode) { Console.print("GRID started, route="); Console.println(GridFollower::route()); }
    else Console.println("LINE started: one gait cycle per decision; controlling connection must send PING every second.");
    return true;
  }
  usage();
  return true;
}

void update() {
  if (!enabled || busy) return;
  serviceWatchdog();
  if (!enabled) return;
  if (buttonPrep != ButtonPrep::None) { prepareButtonSequence(); return; }
  if (corridorMode) { updateCorridor(); return; }
  if (Delivery::phase != Delivery::Phase::Idle) { Delivery::update(); return; }
  if (pickup != Pickup::Idle) { updatePickup(); return; }
  if (!standingReady()) { halt("robot is no longer ready at standing height"); return; }
  if (scanPose != ScanPose::Idle) { updateStandScan(); return; }
  if (settleTurn && uint32_t(millis() - lastActionMs) < SETTLE_MS) return;
  if (waitingForGridSample && uint32_t(millis() - lastGridSampleMs) < 30) return;

  const Observation position = observe();
  const char *problem = gridMode ? position.problem : classicProblem(position);
  if (problem) { haltIr(problem, position); return; }
  if (rangeEnabled && !foundPending && completedForwards >= SCAN_AFTER_STEPS &&
      position.groups == 1 && position.count <= 3) {
    const unsigned site = GridFollower::scanSite();
    if (site && scannedSite != site) {
      scannedSite = site;
      scanPose = ScanPose::Center;
      scanArrived = millis();
      pendingSite = 0;
      Console.print("GRID stand scan at site "); Console.println(site);
      updateStandScan();
      return;
    }
  }
  Motion motion = M_FORWARD;
  int gaitCount = 1;
  float steerPercent = 0;
  const char *action = "FORWARD";
  const char *turnReason = nullptr;
  if (checkPickupTrigger()) return;
  if (gridMode) {
    foundPending = false;
    lastGridSampleMs = millis();
    const auto junctionBefore = GridFollower::junctions();
    const auto candidateBefore = GridFollower::candidate();
    const auto decision = GridFollower::decide(lastGridSampleMs, position.count, position.groups, position.error);
    const auto candidate = GridFollower::candidate();
    const bool enteringCandidate = candidate && candidate != candidateBefore;
    if (enteringCandidate) { Console.print("GRID approaching site "); Console.println(candidate); }
    if (GridFollower::junctions() != junctionBefore) {
      completedForwards = 0;
      Console.print("GRID junction "); Console.print(GridFollower::junctions());
      Console.print(" / route "); Console.println(GridFollower::route());
    }
    waitingForGridSample = decision.action == GridFollower::Action::Wait;
    if (waitingForGridSample) return;
    if (decision.finishedOnEndSquare) {
      printIrReading(position);
      if (buttonStage) nextButtonTask(2);
      else {
        cancel();
        Console.println("GRID complete at END. At corridor ENTER, send CORRIDOR START.");
      }
      return;
    }
    if (decision.action == GridFollower::Action::Stop) { haltIr(decision.reason, position); return; }
    if (enteringCandidate && decision.action == GridFollower::Action::Forward && checkPickupTrigger()) return;
    steerPercent = decision.steerPercent;
    gaitCount = decision.gaitCount;
    if (decision.action == GridFollower::Action::Left) { motion = M_LEFT; action = "LEFT"; }
    if (decision.action == GridFollower::Action::Right) { motion = M_RIGHT; action = "RIGHT"; }
    if (decision.action == GridFollower::Action::Back) { motion = M_BACK; action = "BACK"; }
    if (motion != M_FORWARD) turnReason = decision.reason;
  } else {
    steerPercent = GridFollower::steeringPercent(position.error, CENTER_LIMIT);
  }
  if (logSteps) {
    Console.print("LINE target="); Console.print(position.mask);
    Console.print(" error="); Console.print(position.error, 2);
    Console.print(" action="); Console.print(action);
    if (motion == M_FORWARD) { Console.print(" steer_pct="); Console.print(steerPercent, 1); }
    else { Console.print(" count="); Console.print(gaitCount); }
    if (turnReason) { Console.print(" reason="); Console.print(turnReason); }
    Console.println();
  }
  busy = true;
  const bool checked = preflight_motion(motion, gaitCount, steerPercent);
  if (enabled && checked && !abort_motion && robot_initialized && !foundPending) {
    samplingForward = gridMode && (motion == M_FORWARD || motion == M_BACK);
    samplingTurn = gridMode && (motion == M_LEFT || motion == M_RIGHT);
    perform_motion(motion, gaitCount, steerPercent);
    samplingForward = samplingTurn = false;
  }
  busy = false;
  if (!enabled) return; // STOP/OFF/watchdog may interrupt preview or actual gait
  if (!checked || abort_motion || !robot_initialized) {
    halt(checked ? "motion or driver fault" : "gait failed preflight checks");
    return;
  }
  lastActionMs = millis();
  if (gridMode && motion == M_FORWARD && !foundPending) GridFollower::completedForward(gaitCount);
  if (rangeEnabled && GridFollower::junctions() && motion == M_FORWARD && !foundPending)
    completedForwards += gaitCount;
  settleTurn = motion == M_LEFT || motion == M_RIGHT;
}
} // namespace LineFollower
