#pragma once

#include <stdint.h>

namespace Corridor {
enum class State { Wait, Range, NoTarget, Fault };
struct Range {
  State state;
  uint16_t mm;
  uint32_t stamp;
  bool phaseError = false;
  uint16_t rawMm = 0;
  uint8_t status = 255;
  const char *detail = "no sample";
};
struct Frame { Range front, left, right; };
enum class Action { Wait, Forward, Back, DriftForward, QuarterLeft, Finish, Stop };
enum class Run { ArcOnly, Linked, PushOnly, OpenEntrance };
enum class Phase { ApproachArc, Arc, Continuation, EntryGap, Push, Align, BackOff, Turn, AcquireExit, ExitLane, ClearExit, Done };
struct Decision { Action action; float steering; const char *reason; };

constexpr unsigned DEFAULT_BEND_STEPS = 20;
constexpr float WALL_TARGET_MM = 93;
constexpr unsigned DEFAULT_FRONT_MM = 65;
constexpr unsigned DEFAULT_GAP_COUNTS = 20;
constexpr unsigned DEFAULT_PUSH_ALIGN = 8;
constexpr unsigned DEFAULT_EXIT_CLEAR = 5;
void reset(Run run = Run::ArcOnly, unsigned align = DEFAULT_PUSH_ALIGN, unsigned clear = DEFAULT_EXIT_CLEAR);
Phase phase();
const char *phaseName();
bool needsFront();
void configure(unsigned frontMm, unsigned maxGapCounts, bool seekDeliveryLine = false, unsigned bendSteps = DEFAULT_BEND_STEPS);
bool unsafe(const Frame &frame, const char *&reason);
// Call at a gait boundary. Supply a complete new frame for each decision.
Decision decide(const Frame &frame);
// Only successful physical movements contribute to course progress.
void completed(Action action);
unsigned steps();
bool exited();
bool gapLeft();
bool gapRight();
}
