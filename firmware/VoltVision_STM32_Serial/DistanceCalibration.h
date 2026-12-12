#pragma once

#include <cstdint>

// Empirical range correction; this module does not communicate with sensors.
namespace DistanceCalibration {

struct Correction {
  std::uint16_t millimeters;
  bool extrapolated;
  // True only means a calibration exists for the requested sensor index.
  // The caller must separately verify the sensor's range status and freshness.
  bool valid;
};

// Indices match the robot: 0 = FRONT, 1 = LEFT, 2 = RIGHT.
// Interpolates measured raw-to-actual points, with nearest-mm rounding.
// The front reading also subtracts the 23 mm mounting offset, floored at zero.
// Beyond the measured interval, extends the nearest endpoint segment and sets
// extrapolated. Saturates at 0..65535 mm; extrapolation is not a measured result.
// Invalid sensor indices return {0, false, false}.
// The input is unchanged so callers can retain/report the raw distance as well.
Correction correct(std::uint8_t sensorIndex, std::uint16_t rawMillimeters);

}  // namespace DistanceCalibration
