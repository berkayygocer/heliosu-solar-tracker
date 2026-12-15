// Unit tests for the HelioSu core library. Runs on a PC:
//   g++ -std=c++17 -O2 -I../firmware/lib/heliosu/src test_core.cpp ../firmware/lib/heliosu/src/*.cpp -o test_core
//   ./test_core
// No test framework needed: CHECK prints the failing line and the run
// exits with a non-zero code if anything failed.
#include <math.h>
#include <stdio.h>
#include "heliosu.h"

using namespace heliosu;

static int g_checks = 0, g_failed = 0;
#define CHECK(cond)                                                       \
  do {                                                                    \
    g_checks++;                                                           \
    if (!(cond)) { g_failed++; printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } \
  } while (0)
#define CHECK_NEAR(a, b, tol) CHECK(fabs((a) - (b)) <= (tol))

static const int64_t T0 = 1784102400;  // 2026-07-15 08:00 UTC = 11:00 in İstanbul

// ---------------------------------------------------------------------
static void test_sun_position() {
  puts("sun position vs pvlib (NREL SPA), Davutpaşa 41.03 N 28.89 E");
  struct Ref { int64_t t; double az, el; };
  const Ref ref[] = {
      {1774000800, 175.480, 48.816},  // 2026-03-20 10:00 UTC
      {1782014400, 70.972, 14.093},   // 2026-06-21 04:00 UTC
      {1782034200, 153.889, 70.844},  // 2026-06-21 09:30 UTC
      {1784124000, 266.109, 38.231},  // 2026-07-15 14:00 UTC
      {1790143200, 111.425, 22.674},  // 2026-09-23 06:00 UTC
      {1797847200, 179.374, 25.563},  // 2026-12-21 10:00 UTC
  };
  for (const Ref& r : ref) {
    SunPosition s = sunPosition(r.t, 41.03, 28.89);
    CHECK_NEAR(s.azimuthDeg, r.az, 0.05);
    CHECK_NEAR(s.elevationDeg, r.el, 0.05);
  }
}

// ---------------------------------------------------------------------
static TrackerInputs daytime() {
  TrackerInputs in;
  in.unixUtc = T0;
  in.socPct = 80;
  in.tiltMeasuredDeg = 5;   // below the stow-test threshold: no weekly test
  return in;
}

static void test_tracker_targets() {
  puts("tracker: targets follow the sun and stay inside the drive ranges");
  Tracker tr;
  TrackerInputs in = daytime();
  const TrackerOutputs& o = tr.update(in, 1);
  CHECK(o.mode == Mode::Track);
  CHECK(o.motorsEnabled);
  CHECK_NEAR(o.azTargetDeg, o.sun.azimuthDeg, 1e-9);
  CHECK_NEAR(o.tiltTargetDeg, o.sun.zenithDeg, 1e-9);

  // Early morning in June: sun azimuth ~ 59° is outside 60–300° -> clamped
  in.unixUtc = 1782010800;  // 2026-06-21 03:00 UTC
  Tracker tr2;
  const TrackerOutputs& o2 = tr2.update(in, 1);
  CHECK(o2.mode == Mode::Track);
  CHECK(o2.azTargetDeg >= 60.0);
  CHECK(o2.tiltTargetDeg <= 80.0);
}

static void test_tracker_night() {
  puts("tracker: night = flat and facing east");
  Tracker tr;
  TrackerInputs in = daytime();
  in.unixUtc = T0 + 12 * 3600;  // 23:00 local
  const TrackerOutputs& o = tr.update(in, 1);
  CHECK(o.mode == Mode::Night);
  CHECK_NEAR(o.tiltTargetDeg, 0, 1e-9);
  CHECK_NEAR(o.azTargetDeg, 90, 1e-9);
}

static void test_wind_stow() {
  puts("tracker: wind stow at 14 m/s (1-min mean), release after 15 min below 9 m/s");
  Tracker tr;
  TrackerInputs in = daytime();
  in.azMeasuredDeg = 150;
  in.windMean60 = 13.9;
  CHECK(tr.update(in, 1).mode == Mode::Track);
  in.windMean60 = 14.0;
  const TrackerOutputs& o = tr.update(in, 1);
  CHECK(o.mode == Mode::WindStow);
  CHECK_NEAR(o.tiltTargetDeg, 0, 1e-9);
  CHECK_NEAR(o.azTargetDeg, 150, 1e-9);   // azimuth is not moved during a stow

  in.windMean60 = 8.0;
  for (int i = 0; i < 15 * 60 - 2; i++) tr.update(in, 1);
  CHECK(tr.out().mode == Mode::WindStow); // not yet 15 min
  in.windMean60 = 10.0;                   // a lull above 9 m/s resets the timer
  tr.update(in, 1);
  in.windMean60 = 8.0;
  for (int i = 0; i < 15 * 60 - 2; i++) tr.update(in, 1);
  CHECK(tr.out().mode == Mode::WindStow);
  for (int i = 0; i < 3; i++) tr.update(in, 1);
  CHECK(tr.out().mode == Mode::Track);
}

static void test_gust_stow() {
  puts("tracker: a 20 m/s gust stows at once, even with a low mean");
  Tracker tr;
  TrackerInputs in = daytime();
  in.windMean60 = 6;
  in.windGust3 = 20.5;
  CHECK(tr.update(in, 1).mode == Mode::WindStow);
}

static void test_low_battery() {
  puts("tracker: low battery holds position and blocks the pump, but wind stow still wins");
  Tracker tr;
  TrackerInputs in = daytime();
  in.socPct = 19;
  const TrackerOutputs& o = tr.update(in, 1);
  CHECK(o.mode == Mode::LowBattery);
  CHECK(!o.motorsEnabled);
  CHECK(!o.pumpAllowed);
  in.socPct = 22;                          // hysteresis: still low until 25 %
  CHECK(tr.update(in, 1).mode == Mode::LowBattery);
  in.windMean60 = 15;
  CHECK(tr.update(in, 1).mode == Mode::WindStow);
  in.windMean60 = 0;
  in.socPct = 26;
  for (int i = 0; i < 15 * 60 + 1; i++) tr.update(in, 1);
  CHECK(tr.out().mode == Mode::Track);
}

static void test_fault() {
  puts("tracker: an axis fault stops everything until it is reset");
  Tracker tr;
  TrackerInputs in = daytime();
  in.axisFault = true;
  CHECK(tr.update(in, 1).mode == Mode::Fault);
  in.axisFault = false;
  CHECK(tr.update(in, 1).mode == Mode::Fault);   // latched
  in.resetFault = true;
  CHECK(tr.update(in, 1).mode == Mode::Track);
}

static void test_ldr_correction() {
  puts("tracker: LDR correction moves the target towards the brighter side, max ±5°");
  Tracker tr;
  TrackerInputs in = daytime();
  tr.update(in, 1);
  in.azMeasuredDeg = tr.out().azTargetDeg;      // panel has reached the target
  in.tiltMeasuredDeg = tr.out().tiltTargetDeg;
  in.ldr.valid = true;
  in.ldr.east = 0.8; in.ldr.west = 0.6;         // east brighter
  in.ldr.top = 0.7;  in.ldr.bottom = 0.7;
  const double azBefore = tr.out().azTargetDeg - tr.out().azOffsetDeg;
  for (int i = 0; i < 60; i++) tr.update(in, 1);
  CHECK(tr.out().azOffsetDeg < 0);              // turned east (smaller azimuth)
  CHECK_NEAR(tr.out().tiltOffsetDeg, 0, 1e-9);  // top = bottom: no tilt change
  CHECK(tr.out().azTargetDeg < azBefore + 1);

  for (int k = 0; k < 20; k++) {                // keep the error: offset saturates
    in.azMeasuredDeg = tr.out().azTargetDeg;
    for (int i = 0; i < 60; i++) tr.update(in, 1);
  }
  CHECK_NEAR(tr.out().azOffsetDeg, -5, 1e-9);

  // Cloudy (dark) sensors are ignored
  Tracker tr2;
  in.ldr.east = 0.15; in.ldr.west = 0.05;
  for (int i = 0; i < 120; i++) tr2.update(in, 1);
  CHECK_NEAR(tr2.out().azOffsetDeg, 0, 1e-9);
}

static void test_stow_test() {
  puts("tracker: weekly stow test runs once in calm weather and is timed");
  Tracker tr;
  TrackerInputs in = daytime();
  in.tiltMeasuredDeg = 40;
  CHECK(tr.update(in, 1).mode == Mode::Track);    // power-up day: no test
  in.unixUtc += 7 * 86400;                        // one week later, same hour
  CHECK(tr.update(in, 1).mode == Mode::StowTest);
  double tilt = 40;
  for (int i = 0; i < 60 && tr.out().mode == Mode::StowTest; i++) {
    tilt -= 1.5;                                 // actuator: 1.5 °/s
    in.tiltMeasuredDeg = tilt;
    tr.update(in, 1);
  }
  CHECK(tr.out().mode == Mode::Track);
  CHECK(tr.lastStowTestPassed());
  CHECK(tr.lastStowTestS() > 20 && tr.lastStowTestS() < 30);
  in.tiltMeasuredDeg = 40;
  in.unixUtc += 3600;                            // one hour later: no new test
  CHECK(tr.update(in, 1).mode == Mode::Track);
}

// ---------------------------------------------------------------------
static AxisConfig tiltAxis() {
  AxisConfig c;
  c.softMinDeg = 0;
  c.softMaxDeg = 80;
  return c;
}

static void test_axis() {
  puts("axis: hysteresis, slow-down, limits, stall");
  AxisController ax(tiltAxis());
  CHECK(ax.update(30.8, 30, false, false, 0.1) == 0);       // inside start band
  CHECK(ax.update(40, 30, false, false, 0.1) == 1.0);        // far: full speed up
  double d = ax.update(40, 38, false, false, 0.1);           // slow zone
  CHECK(d > 0.35 && d < 1.0);
  CHECK(ax.update(40, 39.5, false, false, 0.1) > 0);         // still moving (> stop band)
  CHECK(ax.update(40, 39.8, false, false, 0.1) == 0);        // stopped inside stop band
  CHECK(ax.update(-10, 30, false, false, 0.1) == -1.0);      // target clamped to 0°, down

  AxisController lim(tiltAxis());
  CHECK(lim.update(20, 30, true, false, 0.1) == 0);          // low switch pressed at 30°?
  CHECK(lim.fault() == AxisFault::LimitSwitch);              // sensor and switch disagree

  AxisController stow(tiltAxis());
  CHECK(stow.update(0, 3, true, false, 0.1) == 0);           // stow target, switch pressed
  CHECK(stow.fault() == AxisFault::None);                    // = arrived, not a fault

  AxisController st(tiltAxis());
  for (int i = 0; i < 60; i++) st.update(50, 20, false, false, 0.1);  // no movement 6 s
  CHECK(st.fault() == AxisFault::Stall);
  CHECK(st.update(50, 20, false, false, 0.1) == 0);
  st.clearFault();
  CHECK(st.update(50, 20, false, false, 0.1) != 0);
}

// ---------------------------------------------------------------------
static void test_irrigation() {
  puts("irrigation: soil hysteresis, battery rules, limits");
  IrrigationConfig c;
  IrrigationController ir(c);
  CHECK(!ir.update(0.26, 80, 0, T0, 1));                    // between: stays off
  CHECK(ir.update(0.23, 80, 0, T0, 1));                     // dry: on (battery > 50 %)
  CHECK(ir.update(0.26, 80, 0, T0, 1));                     // refilling: stays on
  CHECK(ir.reason() == PumpReason::On_Refilling);
  CHECK(!ir.update(0.28, 80, 0, T0, 1));                    // refilled: off

  IrrigationController b(c);
  CHECK(!b.update(0.20, 29, 500, T0, 1));                   // < 30 %: never
  CHECK(b.reason() == PumpReason::Off_LowBattery);
  CHECK(!b.update(0.20, 40, 50, T0, 1));                    // 30–50 %: PV too weak
  CHECK(b.reason() == PumpReason::Off_NotEnoughPv);
  CHECK(b.update(0.20, 40, 200, T0, 1));                    // 30–50 %: PV covers the pump

  IrrigationController lim(c);
  int64_t t = T0;
  for (int i = 0; i < 20 * 60; i++) lim.update(0.20, 80, 0, t++, 1);
  CHECK(!lim.update(0.20, 80, 0, t++, 1));                  // 20 min run limit
  CHECK(lim.reason() == PumpReason::Off_RunLimit);
  for (int i = 0; i < 10 * 60 - 5; i++) lim.update(0.20, 80, 0, t++, 1);
  CHECK(!lim.pumpOn());                                      // resting 10 min
  for (int i = 0; i < 10; i++) lim.update(0.20, 80, 0, t++, 1);
  CHECK(lim.pumpOn());

  IrrigationController day(c);
  t = T0;
  for (int i = 0; i < 6 * 3600; i++) day.update(0.20, 80, 0, t++, 1);
  CHECK(day.runTodayS() <= c.dailyMaxRunS + 1);
  CHECK(day.reason() == PumpReason::Off_DailyLimit);

  IrrigationController bad(c);
  CHECK(!bad.update(0.95, 80, 0, T0, 1));                   // impossible reading
  CHECK(bad.reason() == PumpReason::Off_SensorFault);
}

// ---------------------------------------------------------------------
static void test_battery_and_wind() {
  puts("battery: coulomb counting with full/empty correction; wind: mean and gust");
  SocEstimator b;
  b.setSoc(50);
  b.update(26.2, -10, 3600);           // 10 A for 1 h from 50 Ah = -20 %
  CHECK_NEAR(b.soc(), 30, 1e-6);
  b.update(27.8, 1.0, 1);              // 3.475 V/cell, tail current: full
  CHECK_NEAR(b.soc(), 100, 1e-9);
  b.update(23.5, -8, 1);               // 2.94 V/cell under load: nearly empty
  CHECK_NEAR(b.soc(), 5, 1e-9);
  CHECK_NEAR(SocEstimator::socFromCellOcv(3.27), 50, 1e-9);

  WindMeter w(0.667);
  for (int i = 0; i < 57; i++) w.addSpeed(10);
  w.addSpeed(25); w.addSpeed(25); w.addSpeed(25);
  CHECK_NEAR(w.gust3(), 25, 1e-9);
  CHECK_NEAR(w.mean60(), (57 * 10 + 75) / 60.0, 1e-9);
  WindMeter p(0.667);
  p.addSecond(30);
  CHECK_NEAR(p.last(), 20.01, 1e-9);
}

int main() {
  test_sun_position();
  test_tracker_targets();
  test_tracker_night();
  test_wind_stow();
  test_gust_stow();
  test_low_battery();
  test_fault();
  test_ldr_correction();
  test_stow_test();
  test_axis();
  test_irrigation();
  test_battery_and_wind();
  printf("\n%d checks, %d failed\n", g_checks, g_failed);
  return g_failed ? 1 : 0;
}
