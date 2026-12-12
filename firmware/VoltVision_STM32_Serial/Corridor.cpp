#include "Corridor.h"
#include <math.h>

namespace Corridor {
namespace {
constexpr unsigned CLOSE_SIDE_MM = 55;
constexpr unsigned GAP_MM = 145;
constexpr unsigned REACQUIRE_MM = 125;
constexpr unsigned EXIT_REACQUIRE_COUNTS = 8;
constexpr float DEADBAND_MM = 4;
constexpr float STEER_PER_MM = 4;
constexpr float ARC_BIAS = -85;

enum class Wall { Unknown, Present, Missing };
struct Boundary {
  Wall known = Wall::Unknown;
  Wall pending = Wall::Unknown;
  unsigned gapStart = 0;

  bool observe(const Range &r, unsigned count) {
    Wall seen = known;
    if (r.state == State::NoTarget || r.mm >= GAP_MM) seen = Wall::Missing;
    else if (r.mm <= REACQUIRE_MM) seen = Wall::Present;
    if (seen == known) { pending = Wall::Unknown; return known != Wall::Unknown; }
    if (pending != seen) { pending = seen; return false; }
    known = seen;
    pending = Wall::Unknown;
    if (known == Wall::Missing) gapStart = count;
    return true;
  }
};
Boundary left, right;
unsigned forwardCount, blindCount, frontLimit = DEFAULT_FRONT_MM, gapLimit = DEFAULT_GAP_COUNTS;
unsigned stepsAfterRightWall = DEFAULT_BEND_STEPS;
unsigned straightAtCount; // Zero until the right wall returns during the bend.
bool entered, afterArc, lastForwardBlind, haveFrame;
uint32_t lastStamp[3];
unsigned driftSteps, driftStepsRemaining;
float lastError;
const char *stopped;
Run runMode;
bool exitOnLine;
Phase stage;
unsigned stageStart, turnAdvance, exitClear, exitLaneStart;
constexpr unsigned PUSH_LIMIT = 55;
constexpr unsigned EXIT_MIN = 20;
constexpr unsigned EXIT_LIMIT = 80;

void enter(Phase next) {
  stage = next;
  stageStart = forwardCount;
}

Decision stop(const char *reason) {
  stopped = reason;
  return {Action::Stop, 0, reason};
}
const char *frameWaitReason(const Frame &frame) {
  const Range readings[] = {frame.front, frame.left, frame.right};
  const char *const unusable[] = {"front range unusable", "left range unusable", "right range unusable"};
  const char *const repeated[] = {"front timestamp repeated", "left timestamp repeated", "right timestamp repeated"};
  for (unsigned i=needsFront() ? 0 : 1; i<3; ++i) {
    if (readings[i].state == State::Wait) return unusable[i];
    if (haveFrame && readings[i].stamp == lastStamp[i]) return repeated[i];
  }
  for (unsigned i=0; i<3; ++i) lastStamp[i] = readings[i].stamp;
  haveFrame = true;
  return nullptr;
}
}

Phase phase() { return stage; }
const char *phaseName() {
  switch (stage) {
    case Phase::ApproachArc: return "Task 2 seeking walls";
    case Phase::Arc: return "Task 2 bend";
    case Phase::Continuation: return "Task 2 continuation";
    case Phase::EntryGap: return "approaching Task 3 push lane";
    case Phase::Push: return "Task 3 push";
    case Phase::Align: return "advancing to turn center";
    case Phase::BackOff: return "backing one step away from box";
    case Phase::Turn: return "left quarter turn";
    case Phase::AcquireExit: return "acquiring exit lane";
    case Phase::ExitLane: return "following exit lane";
    case Phase::ClearExit: return "clearing exit";
    case Phase::Done: return "Task 3 complete";
  }
  return "unknown";
}
bool needsFront() { return runMode == Run::ArcOnly; }
void reset(Run run, unsigned align, unsigned clear) {
  left = {}; right = {};
  stepsAfterRightWall = DEFAULT_BEND_STEPS;
  straightAtCount = 0;
  forwardCount = blindCount = driftStepsRemaining = driftSteps = 0;
  entered = afterArc = lastForwardBlind = haveFrame = false;
  stopped = nullptr;
  frontLimit = DEFAULT_FRONT_MM;
  gapLimit = DEFAULT_GAP_COUNTS;
  lastError = 0;
  runMode = run;
  exitOnLine = false;
  turnAdvance = align;
  exitClear = clear;
  exitLaneStart = 0;
  enter(run == Run::PushOnly ? Phase::EntryGap : run == Run::OpenEntrance ? Phase::ApproachArc : Phase::Arc);
}
void configure(unsigned frontMm, unsigned maxGapCounts, bool seekDeliveryLine, unsigned bendSteps) {
  stepsAfterRightWall = bendSteps;
  exitOnLine = seekDeliveryLine;
  frontLimit = frontMm;
  gapLimit = maxGapCounts;
}
unsigned steps() { return forwardCount; }
bool exited() { return afterArc; }
bool gapLeft() { return left.known == Wall::Missing; }
bool gapRight() { return right.known == Wall::Missing; }

bool unsafe(const Frame &f, const char *&reason) {
  if ((needsFront() && f.front.state == State::Fault) || f.left.state == State::Fault || f.right.state == State::Fault)
    reason = "ToF fault; check SENSORS INIT";
  else if (needsFront() && f.front.state == State::Range && f.front.mm <= frontLimit)
    reason = "front obstacle";
  else return false;
  return true;
}

static Decision courseDecision(const Frame &f) {
  if (stage == Phase::Done) return {Action::Finish, 0, "Task 3 complete"};
  if (stopped) return {Action::Stop, 0, stopped};
  const char *reason = nullptr;
  if (unsafe(f, reason)) return stop(reason);
  if (const char *waiting = frameWaitReason(f)) return {Action::Wait, 0, waiting};
  const bool stableLeft = left.observe(f.left, forwardCount);
  const bool rightWasMissing = gapRight();
  const bool stableRight = right.observe(f.right, forwardCount);
  if (stage == Phase::Arc && entered && !straightAtCount && rightWasMissing && !gapRight())
    straightAtCount = forwardCount + stepsAfterRightWall;
  if (!stableLeft || !stableRight) return {Action::Wait, 0, "confirming walls"};
  if (stage == Phase::ApproachArc) {
    if (gapLeft() || gapRight()) {
      if (forwardCount >= gapLimit) return stop("Task 2 walls not found within entrance allowance");
      return {Action::Forward, 0, "straight approach to Task 2"};
    }
    forwardCount = 0; // The calibrated arc counts begin between the walls.
    enter(Phase::Arc);
  }
  if (!entered) {
    if (stage == Phase::Arc && (gapLeft() || gapRight()))
      return stop("place robot between both walls at Task 2 ENTER");
    entered = true;
  }
  const bool blind = gapLeft() && gapRight();
  if (stage == Phase::Arc && straightAtCount && forwardCount >= straightAtCount) {
    afterArc = true;
    enter(Phase::Continuation);
    blindCount = 0;
    driftStepsRemaining = driftSteps = 0;
  }
  if ((runMode == Run::Linked || runMode == Run::OpenEntrance) && stage == Phase::Continuation) {
    if (blind && (left.gapStart >= stageStart || right.gapStart >= stageStart)) enter(Phase::EntryGap);
  }
  if (stage == Phase::EntryGap) {
    if (!gapLeft() && !gapRight()) enter(Phase::Push);
    else if (forwardCount - stageStart >= gapLimit) return stop("Task 3 push-lane walls not found");
  }
  if (stage == Phase::Push) {
    if (gapLeft() && !gapRight()) enter(Phase::Align);
    else if (blind) return stop("both push-lane walls lost before left turn");
    else if (forwardCount - stageStart >= PUSH_LIMIT) return stop("left opening not found within push limit");
  }
  if (stage == Phase::Align) {
    if (!gapLeft() || gapRight()) return stop("left turn opening lost during alignment");
    if (forwardCount - stageStart >= turnAdvance) enter(Phase::BackOff);
  }
  if (stage == Phase::BackOff) return {Action::Back, 0, "release contact with box"};
  if (stage == Phase::Turn) {
    if (!gapLeft()) return stop("left opening lost after backing; check turn alignment");
    return {Action::QuarterLeft, 0, "left at end of push"};
  }
  if (stage == Phase::AcquireExit) {
    if (!gapLeft() && !gapRight()) enter(Phase::ExitLane);
    else if (forwardCount - stageStart >= gapLimit) return stop("outgoing corridor not acquired");
    else if (gapLeft()) return {Action::Forward, 0, "advancing straight past box"};
  }
  if (stage == Phase::ExitLane) {
    if (exitOnLine) {
      if (forwardCount - exitLaneStart >= EXIT_LIMIT || (blind && blindCount >= gapLimit))
        return stop("Task 4 entry line not found");
    } else if (blind) {
      if (left.gapStart - exitLaneStart < EXIT_MIN || right.gapStart - exitLaneStart < EXIT_MIN)
        return stop("outgoing walls ended too early to confirm EXIT");
      enter(Phase::ClearExit);
    } else if (forwardCount - exitLaneStart >= EXIT_LIMIT) return stop("EXIT not found within travel limit");
  }
  if (stage == Phase::ClearExit) {
    if (!blind) return stop("wall reappeared while clearing EXIT");
    if (forwardCount - stageStart >= exitClear) {
      enter(Phase::Done);
      return {Action::Finish, 0, "Task 3 complete"};
    }
  }
  lastForwardBlind = blind;
  if (blind) {
    driftStepsRemaining = driftSteps = 0;
    if ((stage == Phase::Arc || stage == Phase::Continuation) &&
        blindCount >= (afterArc ? EXIT_REACQUIRE_COUNTS : gapLimit))
      return stop(afterArc ? "continuation wall not found" : "both walls missing beyond gap allowance");
    return {Action::Forward, stage == Phase::Arc ? ARC_BIAS : 0.0f, "bridging opening"};
  }
  blindCount = 0;
  // With a single wall, keep its own calibrated clearance.
  float error = 0;
  if (!gapLeft()) error += WALL_TARGET_MM - f.left.mm;
  if (!gapRight()) error += float(f.right.mm) - WALL_TARGET_MM;
  if (!gapLeft() && !gapRight()) error *= 0.5f;

  // Issue each stroke separately so range checks run between the two.
  if (driftStepsRemaining) return {Action::DriftForward, -100, "outer wall drift"};
  if (stage == Phase::Arc && error < -10 && error <= lastError + 1) ++driftSteps;
  else driftSteps = 0;
  lastError = error;
  if (driftSteps >= 2) {
    driftSteps = 0;
    driftStepsRemaining = 2;
    return {Action::DriftForward, -100, "outer wall drift"};
  }
  const float correction = fabsf(error) <= DEADBAND_MM ? 0 :
    (error - copysignf(DEADBAND_MM, error)) * STEER_PER_MM;
  const float steering = fmaxf(-100, fminf(100, (stage == Phase::Arc ? ARC_BIAS : 0) + correction));
  return {Action::Forward, steering, phaseName()};
}

Decision decide(const Frame &f) {
  Decision d = courseDecision(f);
  if (d.action != Action::Forward && d.action != Action::DriftForward) return d;
  const bool closeLeft = f.left.state == State::Range && f.left.mm <= CLOSE_SIDE_MM;
  const bool closeRight = f.right.state == State::Range && f.right.mm <= CLOSE_SIDE_MM;
  if (!closeLeft && !closeRight) return d;

  // A nearby wall takes priority over bend bias and any pending drift stroke.
  driftSteps = driftStepsRemaining = 0;
  float steering = closeLeft ? 100.0f : -100.0f;
  if (closeLeft && closeRight) {
    const float delta = float(f.right.mm) - f.left.mm;
    steering = fmaxf(-100, fminf(100, delta * STEER_PER_MM));
  }
  return {Action::Forward, steering, "steer away from close side wall"};
}

void completed(Action action) {
  if (action == Action::Back && stage == Phase::BackOff) enter(Phase::Turn);
  if (action == Action::QuarterLeft && stage == Phase::Turn) {
    // The side sensors now face different walls. Acquire both again before arming EXIT.
    left = {}; right = {};
    exitLaneStart = forwardCount;
    enter(Phase::AcquireExit);
  }
  if (action == Action::DriftForward) --driftStepsRemaining;
  else if (action != Action::Forward) return;
  ++forwardCount;
  if (lastForwardBlind) ++blindCount;
}
}
