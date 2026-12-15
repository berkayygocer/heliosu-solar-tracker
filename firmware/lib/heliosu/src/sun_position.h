// Sun position from time and place (NOAA solar calculator equations).
// Accuracy is about 0.01° between 1900 and 2100 — far better than the
// tracker's 1° movement threshold, so no light sensor is needed to find the sun.
#pragma once
#include <stdint.h>

namespace heliosu {

struct SunPosition {
  double azimuthDeg;    // 0 = north, 90 = east, 180 = south, 270 = west
  double elevationDeg;  // above the horizon, refraction-corrected
  double zenithDeg;     // 90 - elevation
};

// unixUtc: seconds since 1970-01-01 00:00 UTC (the DS3231 keeps UTC)
SunPosition sunPosition(int64_t unixUtc, double latitudeDeg, double longitudeDeg);

}  // namespace heliosu
