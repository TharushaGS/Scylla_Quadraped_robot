#include "DistanceCalibration.h"

#include <cstddef>

namespace DistanceCalibration {
namespace {

struct Point {
  std::uint16_t raw;
  std::uint16_t actual;
};

// Measurements supplied by the robot team, in millimeters.
constexpr Point front[] = {{70, 90}, {80, 100}, {100, 120}, {120, 140}};
constexpr std::uint16_t frontOffsetMm = 23;
constexpr Point left[] = {{90, 70}, {110, 90}, {135, 110}, {155, 130}};
constexpr Point right[] = {
    {105, 70}, {115, 80}, {127, 90}, {138, 100}, {160, 120}};

struct Table {
  const Point* points;
  std::size_t size;
};

const Table tables[] = {
    {front, sizeof(front) / sizeof(front[0])},
    {left, sizeof(left) / sizeof(left[0])},
    {right, sizeof(right) / sizeof(right[0])}};

}  // namespace

Correction correct(std::uint8_t sensorIndex, std::uint16_t rawMillimeters) {
  if (sensorIndex >= sizeof(tables) / sizeof(tables[0])) {
    return {0, false, false};
  }

  const Table& table = tables[sensorIndex];
  const bool extrapolated = rawMillimeters < table.points[0].raw ||
                            rawMillimeters > table.points[table.size - 1].raw;
  std::size_t lower = 0;
  while (lower + 2 < table.size && rawMillimeters > table.points[lower + 1].raw) {
    ++lower;
  }

  const Point& a = table.points[lower];
  const Point& b = table.points[lower + 1];
  // Signed wide arithmetic prevents subtraction wrap below the first point and
  // overflow at the maximum uint16_t raw input. Round the full value, not just
  // its delta, so negative extrapolation is clamped correctly.
  const std::int64_t span = static_cast<std::int64_t>(b.raw) - a.raw;
  const std::int64_t numerator = static_cast<std::int64_t>(a.actual) * span +
      (static_cast<std::int64_t>(rawMillimeters) - a.raw) *
      (static_cast<std::int64_t>(b.actual) - a.actual);
  if (numerator <= 0) return {0, extrapolated, true};
  const std::int64_t rounded = (numerator + span / 2) / span;
  std::uint16_t mm = rounded >= 65535 ? 65535 : static_cast<std::uint16_t>(rounded);
  if (sensorIndex == 0) mm = mm > frontOffsetMm ? mm - frontOffsetMm : 0;
  return {mm, extrapolated, true};
}

}  // namespace DistanceCalibration
