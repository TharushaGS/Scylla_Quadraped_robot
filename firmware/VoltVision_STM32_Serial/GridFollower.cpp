#include "GridFollower.h"
#include <math.h>
#include <string.h>

namespace GridFollower {
namespace {
constexpr unsigned MIN_JUNCTION_FORWARD_STEPS = 10;
constexpr unsigned MAX_LOST_STEPS = 14;
constexpr int JUNCTION_TURN_COUNTS = 5; // Operator's quarter-turn calibration.
constexpr int BROAD_COUNT = 6;
constexpr uint32_t CONFIRM_MS = 30;
// Pages 1..8 of Notes_261121_110334. Middle numbers are the seven ball sites.
// Top     8--7--6       START enters east of node 0, facing north.
// Middle  3--4--5       END is west of the spur north of node 8.
// Bottom  2--1--0
enum Heading { North, East, South, West, None };
struct Node { int x, y; Heading missingRoad; };
constexpr Node nodes[] = {
  {2,0,None}, {1,0,South}, {0,0,South}, {0,1,West}, {1,1,None},
  {2,1,East}, {2,2,North}, {1,2,North}, {0,2,None}
};
constexpr int8_t searchNodes[] = {0,1,2,3,4,5,6,7,8,-1};
// First entry on every exit is the junction on the incoming side of the stand.
constexpr int8_t exitNodes[7][8] = {
  {0,5,6,7,8,-1}, {1,4,7,8,-1}, {2,1,4,7,8,-1}, {3,8,-1},
  {4,7,8,-1}, {5,4,3,8,-1}, {6,5,4,3,8,-1}
};
constexpr unsigned MAX_SNAKE_FORWARD_STEPS_PER_EDGE = 32;

struct Confirmation {
  bool pending = false;
  uint32_t since = 0;

  bool observe(uint32_t now) {
    if (!pending) {
      pending = true;
      since = now;
      return false;
    }
    return uint32_t(now - since) >= CONFIRM_MS;
  }
};

enum class Phase { Idle, Acquire, Tracking, Reverse, AcquireReturn, Crossing, Aligning, ConfirmExit, EndSpur, EndSquare, Stopped };
Phase currentPhase = Phase::Idle;
char itinerary[MAX_ROUTE_LENGTH + 1] = {};
unsigned visited = 0, routeIndex = 0;
int courseTSide[MAX_ROUTE_LENGTH] = {};
const int8_t *courseNodes = nullptr;
unsigned foundSite = 0;
unsigned endNorthSteps = DEFAULT_END_STEPS, endWestSteps = DEFAULT_END_STEPS;
unsigned travelSteps = 0;
unsigned returnSweepSteps = 0;
int returnPivotSide = 0;
bool retracingReturnPivot = false;
int lastSide = 0;
unsigned lostSteps = 0, junctionSteps = 0;
unsigned junctionClearance = 0;
unsigned crossingLimit = DEFAULT_CROSS_STEPS;
unsigned edgePivots = 0;
int branchSide = 0;
bool snake = false, approachSeen = false;
int entryMarkerSide = 0;
unsigned edgeSteps = 0;
unsigned turnLead = 0, leadRemaining = 0;
Confirmation broad, narrow;
bool captured = false, clearedAfterCapture = false, overran = false;

Heading headingBetween(int from, int to) {
  if (nodes[to].x != nodes[from].x) return nodes[to].x > nodes[from].x ? East : West;
  return nodes[to].y > nodes[from].y ? North : South;
}

// Derive turns and expected IR patterns from the physical heading at each junction.
void loadCourse(const int8_t *path, Heading heading) {
  courseNodes = path;
  routeIndex = 0;
  unsigned i = 0;
  for (; path[i] >= 0; ++i) {
    const Node &node = nodes[path[i]];
    const int left = (heading + 3) % 4, right = (heading + 1) % 4;
    courseTSide[i] = node.missingRoad == left ? 1 : node.missingRoad == right ? -1 : 0;
    const Heading next = path[i+1] >= 0 ? headingBetween(path[i], path[i+1]) : North;
    itinerary[i] = next == left ? 'L' : next == right ? 'R' : 'S';
    heading = next;
  }
  itinerary[i] = '\0';
}

void clearDetection() {
  broad = {};
  narrow = {};
  captured = clearedAfterCapture = overran = false;
}

void clearSteering() {
  lastSide = 0;
  lostSteps = 0;
  edgePivots = 0;
}

Decision stop(const char *why) {
  currentPhase = Phase::Stopped;
  return {Action::Stop, why};
}

Action turn(int side) { return side < 0 ? Action::Left : Action::Right; }

bool centeredStrip(int count, int groups, float units) {
  return count >= 1 && count <= 3 && groups == 1 && fabsf(units * HALF_PITCH_MM) <= DEADBAND_MM;
}

bool isMarker(int count, int groups, float units, int tSide) {
  if (groups != 1) return false;
  if (count >= BROAD_COUNT) return true;
  // A contiguous run of 4 or 5 touching the expected outermost element
  // reaches the center. Its unsigned mean is 4 or 3 half-pitches, respectively.
  return tSide && (count == 4 || count == 5) && tSide * units >= 8 - count;
}

Decision steer(int count, float offset) {
  // At the edge of the array, another forward stroke can carry the robot
  // past the line. Pivot until it returns to the inner sensors.
  const float magnitude = fabsf(offset);
  if (count && magnitude <= 3 * HALF_PITCH_MM) edgePivots = 0;
  if (edgePivots || (count && magnitude >= 6 * HALF_PITCH_MM)) {
    if (count) lastSide = offset < 0 ? -1 : 1;
    if (edgePivots >= 3) return stop("edge recovery failed after three pivots; check IR order and turn direction");
    ++edgePivots;
    lostSteps = 0;
    return {turn(lastSide), "recover line at array edge"};
  }
  if (count == 0) {
    if (lastSide == 0) return stop("line lost without a known side");
    if (lostSteps >= MAX_LOST_STEPS) return stop("line search exhausted");
    ++lostSteps;
    return {turn(lastSide), "search toward last seen line"};
  }

  lostSteps = 0;
  if (fabsf(offset) > 0.1f) lastSide = offset < 0 ? -1 : 1;
  const float error = offset / HALF_PITCH_MM;
  constexpr float deadband = DEADBAND_MM / HALF_PITCH_MM;
  if (snake && ++edgeSteps > MAX_SNAKE_FORWARD_STEPS_PER_EDGE)
    return stop("expected course junction not found within 32 forward steps");
  return {Action::Forward, "follow line", steeringPercent(error, deadband)};
}

Decision advanceAcross() {
  if (junctionSteps >= crossingLimit) return stop("crossing too wide or no exit");
  ++junctionSteps;
  return {Action::Forward, "cross straight"};
}

Decision followOutgoing(int count, float offset) {
  if (snake && !itinerary[routeIndex]) {
    currentPhase = Phase::EndSpur;
    if (!count || count >= BROAD_COUNT) return stop("lost END spur or unexpected crossing");
    if (travelSteps == endNorthSteps) {
      currentPhase = Phase::EndSquare;
      travelSteps = 0;
      return {Action::Left, "turn into black END square", 0, JUNCTION_TURN_COUNTS};
    }
    Decision decision = steer(count, offset);
    if (decision.action == Action::Forward) ++travelSteps;
    return decision;
  }
  return steer(count, offset);
}

}

float steeringPercent(float errorUnits, float deadbandUnits) {
  const float excess = fabsf(errorUnits) - deadbandUnits;
  if (excess <= 0) return 0;
  const float fullSteeringError = errorUnits < 0 ? 3.0f : 7.0f;
  const float magnitude = fminf(100.0f, 100.0f * excess / (fullSteeringError - deadbandUnits));
  return copysignf(magnitude, errorUnits);
}

void reset() {
  currentPhase = Phase::Idle;
  itinerary[0] = '\0';
  visited = routeIndex = junctionSteps = junctionClearance = 0;
  courseNodes = nullptr;
  foundSite = travelSteps = 0;
  branchSide = 0;
  snake = approachSeen = false;
  entryMarkerSide = 0;
  edgeSteps = 0;
  turnLead = leadRemaining = 0;
  clearSteering();
  clearDetection();
}

bool start(const char *commands, unsigned alignSteps, unsigned crossSteps) {
  if (!commands || alignSteps > MAX_ALIGN_STEPS || !crossSteps || crossSteps > MAX_CROSS_STEPS)
    return false;
  const size_t length = strlen(commands);
  if (length == 0 || length > MAX_ROUTE_LENGTH || commands[length - 1] != 'X') return false;
  for (size_t i = 0; i + 1 < length; ++i)
    if (commands[i] != 'S' && commands[i] != 'L' && commands[i] != 'R') return false;
  reset();
  memcpy(itinerary, commands, length + 1);
  crossingLimit = crossSteps;
  turnLead = alignSteps;
  currentPhase = Phase::Tracking;
  return true;
}

bool startSnake(unsigned alignSteps, unsigned northSteps, unsigned westSteps, unsigned crossSteps) {
  if (alignSteps > MAX_ALIGN_STEPS || !northSteps || northSteps > MAX_END_STEPS ||
      !westSteps || westSteps > MAX_END_STEPS || !crossSteps || crossSteps > MAX_CROSS_STEPS) return false;
  reset();
  turnLead = alignSteps;
  endNorthSteps = northSteps;
  crossingLimit = crossSteps;
  endWestSteps = westSteps;
  snake = true;
  loadCourse(searchNodes, West);
  currentPhase = Phase::Acquire;
  return true;
}

unsigned candidate() {
  if (!snake || courseNodes != searchNodes || currentPhase != Phase::Tracking || !approachSeen)
    return 0;
  const int node = searchNodes[routeIndex];
  return node >= 1 && node <= 7 ? unsigned(node) : 0;
}

unsigned scanSite() {
  // captured stays latched when the array clears or overruns a crossing.
  return foundSite || broad.pending || captured ? 0 : candidate();
}

bool found(unsigned site) {
  if (foundSite || clearedAfterCapture || overran || !site || site != candidate()) return false;
  foundSite = site;
  return true;
}

static bool beginSiteExit(bool turnedAround) {
  if (!foundSite || courseNodes != searchNodes || currentPhase != Phase::Tracking) return false;
  const int site = int(foundSite);
  loadCourse(exitNodes[site-1], turnedAround ? headingBetween(site, site-1) : headingBetween(site-1, site));
  junctionClearance = 0; // The first return junction may already be under the array.
  currentPhase = turnedAround ? Phase::AcquireReturn : Phase::Reverse;
  travelSteps = 0;
  returnSweepSteps = 0;
  returnPivotSide = 0;
  retracingReturnPivot = false;
  edgeSteps = 0;
  approachSeen = false;
  clearDetection();
  clearSteering();
  return true;
}

bool beginForwardExit() { return beginSiteExit(true); }

const char *route() { return itinerary; }
unsigned junctions() { return visited; }
void completedForward(unsigned count) {
  junctionClearance -= count < junctionClearance ? count : junctionClearance;
}
bool markerOverrun() { return overran; }
const char *phase() {
  switch (currentPhase) {
    case Phase::Acquire: return "SEEK START LINE";
    case Phase::Reverse: return "REVERSE TO PREVIOUS JUNCTION";
    case Phase::AcquireReturn: return "ACQUIRE RETURN LINE";
    case Phase::Tracking: return "TRACKING";
    case Phase::Crossing: return "CROSSING";
    case Phase::Aligning: return "ALIGNING";
    case Phase::ConfirmExit: return "CONFIRM EXIT";
    case Phase::EndSpur: return "FOLLOW END SPUR";
    case Phase::EndSquare: return "ENTER BLACK END";
    case Phase::Stopped: return "STOPPED";
    default: return "IDLE";
  }
}

void sampleForward(uint32_t now, int count, int groups, float errorUnits) {
  if (currentPhase == Phase::Acquire) {
    if (count >= 2 && groups == 1) {
      if (broad.observe(now)) captured = true;
    } else broad = {};
    return;
  }
  const bool reversing = currentPhase == Phase::Reverse;
  if (!reversing && currentPhase != Phase::Tracking) return;
  if (reversing && !approachSeen) {
    // Ignore the stand's own broad marking. Arm recognition only after a
    // reverse gait starts and the array actually clears to a narrow strip.
    if (travelSteps && centeredStrip(count, groups, errorUnits)) {
      if (narrow.observe(now)) approachSeen = true;
    } else narrow = {};
    return;
  }
  if (centeredStrip(count, groups, errorUnits)) approachSeen = true;
  if (snake && (!approachSeen || junctionClearance)) return;
  const int side = snake ? courseTSide[routeIndex] : 0;
  if (isMarker(count, groups, errorUnits, side)) {
    narrow = {};
    if (broad.observe(now)) {
      if (!snake && clearedAfterCapture) overran = true;
      captured = true;
    }
  } else {
    broad = {};
    if (captured && count > 0 && groups == 1 && (!snake || count <= 3)) {
      if (narrow.observe(now)) clearedAfterCapture = true;
    } else narrow = {};
  }
}

Decision decide(uint32_t now, int count, int groups, float errorUnits, bool validAdc) {
  if (currentPhase == Phase::Idle || currentPhase == Phase::Stopped)
    return {Action::Stop, "grid inactive"};
  if (!validAdc || count < 0 || count > 8 || groups < 0 || groups > count ||
      (count > 0 && groups == 0) || !isfinite(errorUnits))
    return stop("invalid IR sample");
  beginSiteExit(false); // Manual LINE FOUND bypasses pickup and its physical half-turn.
  const bool splitStripe = snake && groups > 1;
  const bool confirmedMarker = captured && (currentPhase == Phase::Acquire ||
    currentPhase == Phase::Tracking || currentPhase == Phase::Reverse);
  if (splitStripe && !confirmedMarker && currentPhase != Phase::Crossing &&
      currentPhase != Phase::ConfirmExit && currentPhase != Phase::Aligning &&
      currentPhase != Phase::EndSquare) {
    broad = {};
    narrow = {};
    clearSteering();
    if (currentPhase == Phase::EndSpur && travelSteps < endNorthSteps) ++travelSteps;
    return {Action::Forward, "continue straight across split stripe"};
  }
  if (currentPhase == Phase::AcquireReturn) {
    if (isMarker(count, groups, errorUnits, courseTSide[routeIndex])) {
      narrow = {};
      if (!broad.observe(now)) return {Action::Wait, "confirm immediate return junction"};
      captured = approachSeen = true;
      currentPhase = Phase::Tracking;
    } else if (centeredStrip(count, groups, errorUnits)) {
      broad = {};
      if (!narrow.observe(now)) return {Action::Wait, "confirm return line"};
      clearDetection();
      currentPhase = Phase::Tracking;
      approachSeen = true;
    } else {
      narrow = {};
      broad = {};
      if (travelSteps++ >= crossingLimit) return stop("return line not acquired after half-turn");
      if (!count) {
        if (returnPivotSide) {
          if (retracingReturnPivot) return stop("return stripe lost after edge pivot");
          retracingReturnPivot = true;
          return {turn(-returnPivotSide), "return to last visible stripe"};
        }
        // Check one count left of the original heading, then center, then one right.
        if (returnSweepSteps >= 3) return stop("return line not found after left-right search");
        ++returnSweepSteps;
        return {turn(returnSweepSteps == 1 ? -1 : 1), "search for return stripe"};
      }
      if (groups == 1 && count <= 4 && fabsf(errorUnits) > DEADBAND_MM / HALF_PITCH_MM) {
        returnPivotSide = errorUnits < 0 ? -1 : 1;
        retracingReturnPivot = false;
        return {turn(returnPivotSide), "center return stripe"};
      }
      returnPivotSide = 0;
      retracingReturnPivot = false;
      const float steering = groups == 1 && count <= 4 ?
        steeringPercent(errorUnits, DEADBAND_MM / HALF_PITCH_MM) : 0;
      return {Action::Forward, "acquire return line after half-turn", steering};
    }
  }
  const bool reversing = currentPhase == Phase::Reverse;
  const bool atConfirmedJunction = currentPhase == Phase::Crossing || currentPhase == Phase::ConfirmExit ||
                                   (captured && (currentPhase == Phase::Tracking || reversing));
  if (groups > 1 && currentPhase != Phase::Aligning && currentPhase != Phase::EndSquare &&
      !(snake && (atConfirmedJunction || (currentPhase == Phase::Acquire && captured)))) return stop("separate line groups");
  const int side = (currentPhase == Phase::Tracking || reversing) && snake ? courseTSide[routeIndex] : entryMarkerSide;
  const bool wide = isMarker(count, groups, errorUnits, side);
  const float offset = errorUnits * HALF_PITCH_MM;

  if (currentPhase == Phase::EndSpur) return followOutgoing(count, offset);
  if (currentPhase == Phase::EndSquare) {
    if (travelSteps >= endWestSteps) {
      auto end = stop(count ? "END run finished but black square not confirmed" : "END square reached");
      end.finishedOnEndSquare = count == 0;
      return end;
    }
    ++travelSteps;
    return {Action::Forward, "enter black END square"};
  }
  if (currentPhase == Phase::Acquire) {
    sampleForward(now, count, groups, errorUnits);
    if (!captured) {
      if (broad.pending) return {Action::Wait, "confirm START strip"};
      if (travelSteps >= MAX_SNAKE_FORWARD_STEPS_PER_EDGE) return stop("START strip not found");
      ++travelSteps;
      return {Action::Forward, "seek transverse START strip"};
    }
    clearDetection();
    travelSteps = 0;
    branchSide = -1;
    leadRemaining = turnLead;
    currentPhase = Phase::Aligning;
  }
  if (currentPhase == Phase::Tracking || reversing) {
    sampleForward(now, count, groups, errorUnits);
    if (overran) return stop("multiple crossings during one gait");
    if (!captured) {
      if (wide && junctionClearance) return {Action::Forward, "clear previous junction"};
      if (wide && (!snake || approachSeen)) return {Action::Wait, "confirm crossing"};
      if (reversing) {
        if (!count) return stop("lost strip while backing away from stand");
        if (travelSteps >= MAX_SNAKE_FORWARD_STEPS_PER_EDGE) return stop("previous junction not found in reverse");
        ++travelSteps;
        return {Action::Back, "back away along incoming edge"};
      }
      return steer(count, offset);
    }
    entryMarkerSide = side;
    const char command = itinerary[routeIndex++];
    ++visited;
    if (snake) junctionClearance = MIN_JUNCTION_FORWARD_STEPS;
    foundSite = travelSteps = 0;
    edgeSteps = 0;
    approachSeen = false;
    const bool passedMarker = clearedAfterCapture;
    clearDetection();
    clearSteering();
    junctionSteps = 0;
    if (command == 'X') return stop("destination crossing reached");
    if (command == 'L' || command == 'R') {
      currentPhase = Phase::Aligning;
      branchSide = command == 'L' ? -1 : 1;
      leadRemaining = turnLead;
    } else if (passedMarker && !wide && groups == 1) {
      approachSeen = centeredStrip(count, groups, errorUnits);
      return followOutgoing(count, offset); // already crossed in flight
    } else currentPhase = Phase::Crossing;
  }

  if (currentPhase == Phase::Aligning) {
    if (leadRemaining) {
      --leadRemaining;
      return {Action::Forward, "align pivot with crossing"};
    }
    currentPhase = Phase::ConfirmExit;
    return {turn(branchSide), "quarter turn at junction", 0, JUNCTION_TURN_COUNTS};
  }

  // On an angled departure the array can see both the outgoing stripe and
  // a corner of this same junction. Keep moving straight while it clears.
  if (snake && groups > 1 && currentPhase == Phase::ConfirmExit) currentPhase = Phase::Crossing;
  if (currentPhase == Phase::Crossing) {
    if (!count) return stop("no straight exit visible");
    // An isolated strip can emerge off centre. Steer back onto it after
    // confirmation; recognition of the next junction still needs centering.
    if (splitStripe) {
      narrow = {};
      return {Action::Forward, "continue straight across split stripe"};
    }
    if (wide || groups > 1 || (snake && count > 3)) {
      narrow = {};
      return advanceAcross();
    }
    if (!narrow.observe(now)) return {Action::Wait, "confirm crossing exit"};
    clearDetection();
    currentPhase = Phase::Tracking;
    approachSeen = centeredStrip(count, groups, errorUnits);
    return followOutgoing(count, offset);
  }

  // The five-count motion has finished and settled. Treat a single strip
  // as the outgoing line, without consuming a second junction here.
  if (!count || count >= BROAD_COUNT || (snake && count > 3))
    return stop("no clear outgoing line after five-count turn");
  if (!narrow.observe(now)) return {Action::Wait, "confirm outgoing line"};
  clearDetection();
  currentPhase = Phase::Tracking;
  approachSeen = centeredStrip(count, groups, errorUnits);
  return followOutgoing(count, offset);
}
}
