#include "sun_position.h"
#include <math.h>

namespace heliosu {

static const double kDeg = 180.0 / M_PI;
static const double kRad = M_PI / 180.0;

static double wrap360(double a) {
  a = fmod(a, 360.0);
  return a < 0 ? a + 360.0 : a;
}

SunPosition sunPosition(int64_t unixUtc, double lat, double lon) {
  // Julian day and Julian century
  const double jd = (double)unixUtc / 86400.0 + 2440587.5;
  const double t = (jd - 2451545.0) / 36525.0;

  // Sun's mean longitude, mean anomaly, orbit eccentricity
  const double l0 = wrap360(280.46646 + t * (36000.76983 + t * 0.0003032));
  const double m = 357.52911 + t * (35999.05029 - 0.0001537 * t);
  const double e = 0.016708634 - t * (0.000042037 + 0.0000001267 * t);

  // Equation of centre -> true and apparent longitude
  const double mr = m * kRad;
  const double c = sin(mr) * (1.914602 - t * (0.004817 + 0.000014 * t)) +
                   sin(2 * mr) * (0.019993 - 0.000101 * t) + sin(3 * mr) * 0.000289;
  const double omega = 125.04 - 1934.136 * t;
  const double lambda = l0 + c - 0.00569 - 0.00478 * sin(omega * kRad);

  // Obliquity of the ecliptic and declination
  const double eps0 = 23.0 + (26.0 + (21.448 - t * (46.815 + t * (0.00059 - t * 0.001813))) / 60.0) / 60.0;
  const double eps = (eps0 + 0.00256 * cos(omega * kRad)) * kRad;
  const double decl = asin(sin(eps) * sin(lambda * kRad));

  // Equation of time (minutes)
  const double y = tan(eps / 2) * tan(eps / 2);
  const double l0r = l0 * kRad;
  const double eot = 4.0 * kDeg *
                     (y * sin(2 * l0r) - 2 * e * sin(mr) + 4 * e * y * sin(mr) * cos(2 * l0r) -
                      0.5 * y * y * sin(4 * l0r) - 1.25 * e * e * sin(2 * mr));

  // True solar time and hour angle
  const double minutesUtc = fmod((double)unixUtc, 86400.0) / 60.0;
  double tst = fmod(minutesUtc + eot + 4.0 * lon, 1440.0);
  if (tst < 0) tst += 1440.0;
  double ha = tst / 4.0 - 180.0;

  // Zenith and azimuth
  const double latr = lat * kRad, har = ha * kRad;
  double cz = sin(latr) * sin(decl) + cos(latr) * cos(decl) * cos(har);
  if (cz > 1) cz = 1;
  if (cz < -1) cz = -1;
  const double zen = acos(cz);

  double az;
  const double den = cos(latr) * sin(zen);
  if (fabs(den) < 1e-9) {
    az = 180.0;  // sun at the zenith: azimuth undefined
  } else {
    double ca = (sin(latr) * cos(zen) - sin(decl)) / den;
    if (ca > 1) ca = 1;
    if (ca < -1) ca = -1;
    const double a = acos(ca) * kDeg;
    az = ha > 0 ? wrap360(a + 180.0) : wrap360(540.0 - a);
  }

  // Atmospheric refraction (NOAA approximation)
  const double el = 90.0 - zen * kDeg;
  double refr = 0.0;
  if (el <= 85.0) {
    const double te = tan(el * kRad);
    if (el > 5.0)
      refr = 58.1 / te - 0.07 / (te * te * te) + 0.000086 / pow(te, 5);
    else if (el > -0.575)
      refr = 1735.0 + el * (-518.2 + el * (103.4 + el * (-12.79 + el * 0.711)));
    else
      refr = -20.772 / te;
    refr /= 3600.0;
  }

  SunPosition s;
  s.azimuthDeg = az;
  s.elevationDeg = el + refr;
  s.zenithDeg = 90.0 - s.elevationDeg;
  return s;
}

}  // namespace heliosu
