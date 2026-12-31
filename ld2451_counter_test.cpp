// Test harness for ld2451_counter.h — synthetic traffic, no hardware.
// Build: g++ -std=c++17 -O2 -o counter_test ld2451_counter_test.cpp && ./counter_test
#include <cstdio>
#include <cmath>
#include <string>
#include <vector>
#include "ld2451_counter.h"

using ld2451_counter::Counter;
using ld2451_counter::Target;

static int failures = 0;
static void check(bool ok, const std::string &what) {
  printf("%s  %s\n", ok ? "PASS" : "FAIL", what.c_str());
  if (!ok) failures++;
}

// A vehicle on the road: starts at d0 m, constant signed speed km/h, angle.
struct Car {
  float d0;
  float speed;  // signed, km/h
  float angle;
  int snr;
};

// Drive the simulation: frames every 500 ms, each car moves until it exits at 2 m.
static Counter run(std::vector<Car> cars, uint32_t dur_ms, int drop_every = 0,
                   std::vector<ld2451_counter::Count> *all = nullptr) {
  Counter c;
  int frame = 0;
  for (uint32_t t = 0; t <= dur_ms; t += 500, frame++) {
    std::vector<Target> tg;
    for (auto &car : cars) {
      float d = car.d0 + (car.speed / 3.6f) * (t / 1000.0f);
      if (d < 2.0f) continue;
      if (drop_every && frame % drop_every == 0) continue;
      Target x;
      x.dist = d;
      x.angle = car.angle;
      x.speed = car.speed;
      x.snr = car.snr;
      tg.push_back(x);
    }
    auto &out = c.update(tg, t);
    if (all) all->insert(all->end(), out.begin(), out.end());
  }
  return c;
}

int main() {
  // A: one car approaching at 50 km/h from 95 m.
  {
    Counter c = run({{95, -50, 0, 120}}, 12000);
    check(c.approaching() == 1 && c.departing() == 0, "A one approaching car -> 1 count");
  }
  // B: two cars 60 m apart, approaching.
  {
    Counter c = run({{95, -50, 0, 120}, {35, -50, 0, 120}}, 14000);
    check(c.approaching() == 2 && c.departing() == 0, "B two approaching cars -> 2 counts");
  }
  // C: one car departing at 45 km/h from 5 m, out to ~100 m.
  {
    Counter c = run({{5, 45, 0, 120}}, 9000);
    check(c.departing() == 1 && c.approaching() == 0, "C one departing car -> 1 count");
  }
  // D: approaching car with every 3rd frame dropped.
  {
    Counter c = run({{95, -50, 0, 120}}, 12000, 3);
    check(c.approaching() == 1, "D approaching with dropouts -> still 1 count");
  }
  // E: pedestrian at 4 km/h -> below min_speed.
  {
    Counter c = run({{60, -4, 0, 120}}, 20000);
    check(c.approaching() == 0, "E pedestrian 4 km/h -> 0 counts");
  }
  // F: car off the road axis (angle 25 deg).
  {
    Counter c = run({{95, -50, 25, 120}}, 12000);
    check(c.approaching() == 0, "F off-axis target (25 deg) -> 0 counts");
  }
  // G: two cars side by side, same distance, different angle.
  {
    Counter c = run({{90, -50, -6, 120}, {90, -50, 6, 120}}, 12000);
    check(c.approaching() == 2, "G two cars side by side -> 2 counts");
  }
  // H: car approaches across the line, stops inside it, then accelerates back out.
  {
    Counter c;
    const float a = 2.0f;          // m/s^2 pull-away
    const float vmax = 50.0f / 3.6f;
    for (uint32_t t = 0; t <= 30000; t += 500) {
      float d, v;
      if (t <= 3200) {
        d = 60.0f - 13.9f * (t / 1000.0f);
        v = -50.0f;
      } else if (t <= 14000) {
        d = 20.0f;
        v = 0.0f;
      } else {
        float s = (t - 14000) / 1000.0f;
        float ta = vmax / a;
        if (s <= ta) { d = 20.0f + 0.5f * a * s * s; v = a * s * 3.6f; }
        else { d = 20.0f + 0.5f * a * ta * ta + vmax * (s - ta); v = 50.0f; }
      }
      std::vector<Target> tg;
      if (v != 0.0f) { Target x; x.dist = d; x.angle = 0; x.speed = v; x.snr = 120; tg.push_back(x); }
      c.update(tg, t);
    }
    check(c.approaching() == 1 && c.departing() == 1, "H stops inside the line, pulls away -> 1 approaching, 1 departing");
  }
  // I: target that appears spontaneously just inside the line (no approach seen).
  {
    Counter c;
    c.update({{95, -50, 0, 120}}, 0);
    c.update({{10, -50, 0, 120}}, 500);   // jumped past the line: new track, born at 10 m
    c.update({{3, -50, 0, 120}}, 1000);
    check(c.approaching() == 0, "I target born past the line -> 0 counts");
  }
  // J: speed accuracy of the recorded value.
  {
    std::vector<ld2451_counter::Count> all;
    run({{95, -50, 0, 120}}, 12000, 0, &all);
    bool ok = all.size() == 1 && std::fabs(all[0].speed + 50.0f) < 0.01f && all[0].approaching;
    check(ok, "J recorded speed is the car's 50 km/h (approaching)");
  }
  // K: fast car, 100 km/h.
  {
    Counter c = run({{98, -100, 0, 120}}, 6000);
    check(c.approaching() == 1, "K car at 100 km/h -> 1 count");
  }
  // L: near-simultaneous cars in opposite directions -> one of each.
  {
    Counter c = run({{60, -50, 0, 120}, {10, 50, 0, 120}}, 12000);
    check(c.approaching() == 1 && c.departing() == 1, "L opposite directions -> 1 + 1");
  }

  printf("\n%s (%d failure%s)\n", failures ? "FAILURES" : "ALL PASS", failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
