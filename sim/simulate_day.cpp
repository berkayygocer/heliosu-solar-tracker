// Closed-loop simulation of one summer day, running the real control code
// (the same core library the ESP32 runs) against a simple plant model:
//
//   * drives:   azimuth 0.6 °/s, tilt 1.2 °/s at full duty; the azimuth
//               angle sensor is mounted 2° off — the LDRs must find this
//   * sky:      clear-sky model (Meinel), a cloud from 12:00 to 12:40
//   * wind:     light breeze, a storm from 15:00 to 15:25
//   * battery:  25.6 V 50 Ah LiFePO4, PV 4 × 110 Wp, controller + motors + pump
//   * soil:     loam drying with the sun (ET ≈ 6 mm/day), drip refills it
//
// The plant model is deliberately simple: it is here to exercise the
// control logic, not to predict the energy yield of the real prototype.
//
//   g++ -std=c++17 -O2 -I../firmware/lib/heliosu/src simulate_day.cpp ../firmware/lib/heliosu/src/*.cpp -o simulate_day
//   ./simulate_day > day.csv
#include <math.h>
#include <stdio.h>
#include "heliosu.h"

using namespace heliosu;

static const double D2R = M_PI / 180.0;

// Unit vector from azimuth / elevation (x = east, y = north, z = up)
static void vec(double azDeg, double elDeg, double v[3]) {
  v[0] = cos(elDeg * D2R) * sin(azDeg * D2R);
  v[1] = cos(elDeg * D2R) * cos(azDeg * D2R);
  v[2] = sin(elDeg * D2R);
}
static double angleBetween(const double a[3], const double b[3]) {
  double d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  if (d > 1) d = 1;
  if (d < -1) d = -1;
  return acos(d) / D2R;
}

// Clear-sky irradiance (W/m²): beam normal and diffuse horizontal
static void clearSky(double elDeg, double& dni, double& dhi) {
  if (elDeg <= 0) { dni = dhi = 0; return; }
  const double am = 1.0 / (sin(elDeg * D2R) + 0.50572 * pow(elDeg + 6.07995, -1.6364));
  dni = 1353.0 * pow(0.7, pow(am, 0.678));
  dhi = 0.1 * dni * sin(elDeg * D2R) + 20.0;
}

// Plane-of-array power (W) of the 440 Wp array, 14 % system losses
static double pvPower(double dni, double dhi, double sunAz, double sunEl, double panAz, double panTilt) {
  double s[3], n[3];
  vec(sunAz, sunEl, s);
  vec(panAz, 90.0 - panTilt, n);                     // panel normal
  double cosi = s[0] * n[0] + s[1] * n[1] + s[2] * n[2];
  if (cosi < 0) cosi = 0;
  const double poa = dni * cosi + dhi * (1 + cos(panTilt * D2R)) / 2;
  return 440.0 * poa / 1000.0 * 0.86;
}

int main() {
  TrackerConfig tc;                                  // Davutpaşa, İstanbul
  Tracker tracker(tc);
  AxisConfig azc;  azc.softMinDeg = tc.azMinDeg;   azc.softMaxDeg = tc.azMaxDeg;
  AxisConfig tic;  tic.softMinDeg = tc.tiltMinDeg; tic.softMaxDeg = tc.tiltMaxDeg;
  AxisController azAxis(azc), tiltAxis(tic);
  IrrigationController pump;
  SocEstimator soc;
  WindMeter wind;

  const int64_t start = 1784062800;                  // 2026-07-14 21:00 UTC = 15 July 00:00 local
  const double AZ_SENSOR_OFFSET = 2.0;               // true azimuth = measured + 2°
  double azTrue = 92.0, tilt = 0.0;                  // start: night position
  double socTrue = 38.0, vwc = 0.251;
  soc.setSoc(socTrue);

  double eTrack = 0, eFixed = 0, eMotor = 0, eCtrl = 0, eDump = 0, pumpS = 0;
  double stowStart = -1, stowTime = -1, maxErrTrack = 0, sumErrTrack = 0;
  int nErrTrack = 0;
  Mode prevMode = Mode::Night;
  double inTrackS = 0;

  printf("t_h,sun_az,sun_el,az_target,az_true,tilt_target,tilt,mode,wind_mean,wind_gust,"
         "soc,pv_track_w,pv_fixed_w,vwc,pump,point_err,az_offset\n");

  for (int s = 0; s < 86400; s++) {
    const int64_t t = start + s;
    const double h = s / 3600.0;                      // local time of day

    // --- environment
    double w = 3.0 + 2.0 * sin((h - 9) / 24 * 2 * M_PI) + 0.8 * sin(s * 0.7) + 0.5 * sin(s * 2.3);
    if (h >= 15.0 && h < 15.42) w = 15.5 + 4.5 * sin(s * 0.9) + 1.5 * sin(s * 3.1);
    if (w < 0) w = 0;
    wind.addSpeed(w);

    SunPosition sun = sunPosition(t, tc.latitudeDeg, tc.longitudeDeg);
    double dni, dhi;
    clearSky(sun.elevationDeg, dni, dhi);
    const bool cloud = h >= 12.0 && h < 12.67;
    if (cloud) { dhi = dhi + 0.25 * dni * sin(sun.elevationDeg * D2R); dni *= 0.08; }

    // --- sensors
    TrackerInputs in;
    in.unixUtc = t;
    in.windMean60 = wind.mean60();
    in.windGust3 = wind.gust3();
    in.socPct = soc.soc();
    in.azMeasuredDeg = azTrue - AZ_SENSOR_OFFSET;
    in.tiltMeasuredDeg = tilt;
    in.axisFault = azAxis.fault() != AxisFault::None || tiltAxis.fault() != AxisFault::None;

    // LDR shadow box: reading difference proportional to the pointing error
    const double light = fmin(1.0, (dni + dhi) / 600.0);
    if (light > 0.02) {
      double dAz = azTrue - sun.azimuthDeg;
      double dTilt = tilt - sun.zenithDeg;
      double eEW = fmax(-1.0, fmin(1.0, dAz * cos(sun.elevationDeg * D2R) / tc.ldrDegPerUnit));
      double eTB = fmax(-1.0, fmin(1.0, dTilt / tc.ldrDegPerUnit));
      in.ldr.east = light * (1 + eEW) / 2;   in.ldr.west = light * (1 - eEW) / 2;
      in.ldr.top = light * (1 + eTB) / 2;    in.ldr.bottom = light * (1 - eTB) / 2;
      in.ldr.valid = true;
    }

    // --- control (exactly what the ESP32 runs every second)
    const TrackerOutputs& o = tracker.update(in, 1.0);
    double dAz = 0, dTi = 0;
    if (o.motorsEnabled) {
      dAz = azAxis.update(o.azTargetDeg, in.azMeasuredDeg, in.azMeasuredDeg <= tc.azMinDeg - 1, in.azMeasuredDeg >= tc.azMaxDeg + 1, 1.0);
      dTi = tiltAxis.update(o.tiltTargetDeg, tilt, tilt <= tc.tiltMinDeg - 0.5, tilt >= tc.tiltMaxDeg + 0.5, 1.0);
    }

    const double pvT = pvPower(dni, dhi, sun.azimuthDeg, sun.elevationDeg, azTrue, tilt);
    const double pvF = pvPower(dni, dhi, sun.azimuthDeg, sun.elevationDeg, 180.0, 30.0);  // fixed reference
    const bool pumpOn = o.pumpAllowed && pump.update(vwc, soc.soc(), pvT, t, 1.0);
    if (!o.pumpAllowed) pump.update(0.30, soc.soc(), pvT, t, 1.0);   // keep its timers running

    // --- plant
    azTrue += dAz * 0.6;
    tilt += dTi * 1.2;
    if (tilt < 0) tilt = 0;

    const double pMotor = fabs(dAz) * 24 * 2.5 + fabs(dTi) * 24 * 3.0;
    const double pCtrl = 0.6;                         // ESP32 (modem sleep) + sensors
    const double pPump = pumpOn ? 120.0 : 0.0;
    double pBat = pvT - pMotor - pCtrl - pPump;      // + charging
    if (socTrue >= 100 && pBat > 0) { eDump += pBat / 3600; pBat = 0; }   // MPPT curtails when full
    socTrue = fmin(100, socTrue + pBat / 25.6 / 50.0 / 36.0);
    const double iBat = pBat / 25.6;
    const double vBat = 8 * (3.20 + 0.0015 * socTrue) + iBat * 0.05;   // flat LiFePO4 curve
    soc.update(vBat, iBat, 1.0);

    // soil: evapotranspiration follows the sun, drip adds water
    vwc -= 0.020 / 86400.0 * fmax(0.0, sin(sun.elevationDeg * D2R)) * 3.0;
    if (pumpOn) { vwc += 0.0011 / 60.0; pumpS += 1; }

    // --- bookkeeping
    eTrack += pvT / 3600;  eFixed += pvF / 3600;  eMotor += pMotor / 3600;  eCtrl += pCtrl / 3600;
    double sv[3], nv[3];
    vec(sun.azimuthDeg, sun.elevationDeg, sv);
    vec(azTrue, 90 - tilt, nv);
    const double err = angleBetween(sv, nv);
    inTrackS = o.mode == Mode::Track ? inTrackS + 1 : 0;
    if (o.mode == Mode::Track && inTrackS > 120 && sun.elevationDeg > 10 && !cloud && h > 7) {
      if (!azAxis.moving() && !tiltAxis.moving()) { maxErrTrack = fmax(maxErrTrack, err); sumErrTrack += err; nErrTrack++; }
    }
    if (o.mode == Mode::WindStow && prevMode != Mode::WindStow) stowStart = h;
    if (stowStart >= 0 && stowTime < 0 && tilt <= 1.0) stowTime = (h - stowStart) * 3600;
    prevMode = o.mode;

    if (s % 60 == 0)
      printf("%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%.2f,%.2f,%.2f,%.1f,%.1f,%.4f,%d,%.3f,%.2f\n",
             h, sun.azimuthDeg, sun.elevationDeg, o.azTargetDeg, azTrue, o.tiltTargetDeg, tilt,
             (int)o.mode, in.windMean60, in.windGust3, soc.soc(), pvT, pvF, vwc, pumpOn ? 1 : 0, err, o.azOffsetDeg);
  }

  fprintf(stderr, "energy  tracking %.0f Wh, fixed 30° south %.0f Wh, gain %+.1f %%\n", eTrack, eFixed, (eTrack / eFixed - 1) * 100);
  fprintf(stderr, "self-consumption  motors %.1f Wh + controller %.1f Wh = %.1f Wh/day\n", eMotor, eCtrl, eMotor + eCtrl);
  fprintf(stderr, "pointing error (tracking, settled, clear sky, after 07:00)  mean %.2f°, max %.2f°\n", sumErrTrack / nErrTrack, maxErrTrack);
  fprintf(stderr, "wind stow reached in %.0f s\n", stowTime);
  fprintf(stderr, "pump ran %.0f min, curtailed (battery full) %.0f Wh\n", pumpS / 60, eDump);
  return 0;
}
