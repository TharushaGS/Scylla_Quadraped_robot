#pragma once

#include <stdint.h>

namespace GridFollower {
// The supplied design assumes a 12.7 mm sensor pitch. Check the physical array.
constexpr float HALF_PITCH_MM = 6.35f;
constexpr float DEADBAND_MM = 9.5f;
constexpr unsigned MAX_ROUTE_LENGTH = 24;
constexpr unsigned DEFAULT_ALIGN_STEPS = 4;
constexpr unsigned MAX_ALIGN_STEPS = 9;
constexpr unsigned DEFAULT_END_STEPS = 8;
constexpr unsigned MAX_END_STEPS = 32;
constexpr unsigned DEFAULT_CROSS_STEPS = 15;
constexpr unsigned MAX_CROSS_STEPS = 32;

enum class Action { Wait, Forward, Back, Left, Right, Stop };
struct Decision {
  Action action;
  const char *reason;
  float steerPercent = 0;
  int gaitCount = 1;
  bool finishedOnEndSquare = false;
};

// Positive errors steer right. The outermost element has weight magnitude 7.
float steeringPercent(float errorUnits, float deadbandUnits);
// S/L/R at successive crossings, X at the destination. X is required and final.
bool start(const char *commands, unsigned alignSteps = 0, unsigned crossSteps = DEFAULT_CROSS_STEPS);
bool startSnake(unsigned alignSteps = DEFAULT_ALIGN_STEPS,
               unsigned northSteps = DEFAULT_END_STEPS, unsigned westSteps = DEFAULT_END_STEPS,
               unsigned crossSteps = DEFAULT_CROSS_STEPS);
// Candidate on the edge currently being approached. A report is latched
// until the next gait boundary and never starts a motion on its own.
unsigned candidate();
// A stationary scan may begin on an armed search edge before its crossing.
unsigned scanSite();
bool found(unsigned site);
// Automatic pickup calls this after the physical half-turn has completed.
bool beginForwardExit();
void reset();
const char *route();
const char *phase();
unsigned junctions();
void completedForward(unsigned count);
bool markerOverrun();

// Capture bars that pass under the array during a forward gait. No motor output.
void sampleForward(uint32_t now, int count, int groups, float errorUnits);
// errorUnits is the signed centroid in half-pitch units (positive to the right).
Decision decide(uint32_t now, int count, int groups, float errorUnits, bool validAdc = true);
}
