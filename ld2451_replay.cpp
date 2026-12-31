// ld2451_replay — run the firmware's counter over a raw LD2451 capture.
//
// Build:  g++ -std=c++17 -O2 -o ld2451-replay ld2451_replay.cpp
// Run:    ./ld2451-replay "../Data/cedar-10/raw/raw-2026-12-31.csv" [--trip 55]
//
// A raw capture (ld2451_raw.h) holds one line per radar target per 250 ms tick —
// the same targets the device's interval lambda feeds the counter — so the counter
// run over it reproduces the counts the device made, and shows what a different
// Config would have counted, without reflashing the board.
//
// Options:
//   --trip M        trip line, metres (default 25, the firmware's default)
//   --min-speed K   km/h (default 8)
//   --max-angle D   degrees (default 12)
//   --timeout S     seconds (default 2)
//   --quiet         summary only, no per-count lines
//   --counts-csv F  also write the counts as epoch,dir,kmh,dist_m,snr to F

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

#include "ld2451_counter.h"

namespace {

struct Opts {
  float trip = 25.0f;
  float min_speed = 8.0f;
  float max_angle = 12.0f;
  float timeout = 2.0f;
  bool quiet = false;
  const char *counts_csv = nullptr;
};

std::string clock_of(int64_t epoch) {
  time_t t = (time_t) epoch;
  struct tm tm;
  localtime_r(&t, &tm);
  char buf[32];
  strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
  return buf;
}

double percentile(std::vector<float> v, double p) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  size_t k = (size_t) ((v.size() - 1) * p);
  return v[k];
}

struct CountAt {
  int64_t epoch;
  ld2451_counter::Count c;
};

// State for one replay: frames accumulate until the (epoch, ms) key changes.
struct Replay {
  explicit Replay(const ld2451_counter::Counter::Config &cfg) : counter(cfg) {}

  ld2451_counter::Counter counter;
  bool have_frame = false;
  int64_t f_epoch = 0;
  uint32_t f_ms = 0;
  bool f_ot1 = false;
  std::vector<ld2451_counter::Target> f_targets;

  bool have_base = false;
  uint32_t prev_ms = 0;
  uint32_t now = 0;       // rebased clock handed to the counter
  int64_t base_epoch = 0;

  int64_t frames = 0, targets = 0, ot1_frames = 0;
  int64_t files_rows = 0;
  std::vector<CountAt> counts;

  void add(int64_t epoch, uint32_t ms, const ld2451_counter::Target &t, bool ot1) {
    targets++;
    if (have_frame && (epoch != f_epoch || ms != f_ms)) flush_frame();
    if (!have_frame) {
      have_frame = true;
      f_epoch = epoch;
      f_ms = ms;
      f_ot1 = ot1;
      f_targets.clear();
    }
    f_targets.push_back(t);
  }

  void flush_frame() {
    if (!have_frame) return;
    if (!have_base) {
      have_base = true;
      prev_ms = f_ms;
      now = 0;
      base_epoch = f_epoch;
    } else {
      now += (uint32_t) (f_ms - prev_ms);   // unsigned: survives the millis() wrap
      prev_ms = f_ms;
    }
    frames++;
    if (f_ot1) ot1_frames++;
    const auto &out = counter.update(f_targets, now);
    for (const auto &c : out) counts.push_back({base_epoch + (int64_t) (now / 1000), c});
    have_frame = false;
  }

  void finish() {
    flush_frame();
    if (have_frame) flush_frame();
  }
};

}  // namespace

int main(int argc, char **argv) {
  Opts o;
  std::vector<const char *> files;
  for (int i = 1; i < argc; i++) {
    const char *a = argv[i];
    auto val = [&](float *dst) {
      if (i + 1 >= argc) { fprintf(stderr, "%s needs a value\n", a); exit(2); }
      *dst = (float) atof(argv[++i]);
    };
    if (!strcmp(a, "--trip")) val(&o.trip);
    else if (!strcmp(a, "--min-speed")) val(&o.min_speed);
    else if (!strcmp(a, "--max-angle")) val(&o.max_angle);
    else if (!strcmp(a, "--timeout")) val(&o.timeout);
    else if (!strcmp(a, "--quiet")) o.quiet = true;
    else if (!strcmp(a, "--counts-csv")) {
      if (i + 1 >= argc) { fprintf(stderr, "--counts-csv needs a path\n"); return 2; }
      o.counts_csv = argv[++i];
    } else if (a[0] == '-') { fprintf(stderr, "unknown option %s\n", a); return 2; }
    else files.push_back(a);
  }
  if (files.empty()) {
    fprintf(stderr, "usage: ld2451-replay FILE... [--trip M] [--min-speed K] "
                    "[--max-angle D] [--timeout S] [--quiet] [--counts-csv F]\n");
    return 2;
  }

  ld2451_counter::Counter::Config cfg;
  cfg.trip_distance = o.trip;
  cfg.min_speed = o.min_speed;
  cfg.max_angle = o.max_angle;
  cfg.track_timeout = o.timeout;
  Replay r(cfg);

  int64_t first_epoch = 0, last_epoch = 0;
  for (const char *path : files) {
    FILE *f = fopen(path, "r");
    if (!f) { fprintf(stderr, "cannot open %s\n", path); return 1; }
    char line[256];
    while (fgets(line, sizeof(line), f)) {
      if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') continue;
      long long epoch = 0;
      unsigned long ms = 0;
      int slot = 0, dist = 0, angle = 0, kmh = 0, snr = 0, ot1 = 0;
      int n = sscanf(line, "%lld,%lu,%d,%d,%d,%d,%d,%d", &epoch, &ms, &slot, &dist,
                     &angle, &kmh, &snr, &ot1);
      if (n < 7) continue;
      if (first_epoch == 0) first_epoch = (int64_t) epoch;
      last_epoch = (int64_t) epoch;
      ld2451_counter::Target t;
      t.dist = (float) dist;
      t.angle = (float) angle;
      t.speed = (float) kmh;
      t.snr = snr;
      r.add((int64_t) epoch, (uint32_t) ms, t, n >= 8 && ot1 != 0);
      r.files_rows++;
    }
    fclose(f);
  }
  r.finish();

  if (!r.have_base) {
    printf("%s: no rows\n", files[0]);
    return 1;
  }

  std::vector<float> appr, dep;
  for (const auto &ca : r.counts) {
    const auto &c = ca.c;
    if (c.approaching) appr.push_back(std::fabs(c.speed));
    else dep.push_back(std::fabs(c.speed));
    if (!o.quiet)
      printf("%s  %-8s %4.0f km/h  %5.1f m  snr %3d\n", clock_of(ca.epoch).c_str(),
             c.approaching ? "approach" : "depart", std::fabs(c.speed), c.dist, c.snr);
  }

  printf("\n%s .. %s  (%.1f min)\n", clock_of(first_epoch).c_str(), clock_of(last_epoch).c_str(),
         (double) (last_epoch - first_epoch) / 60.0);
  printf("%lld frames, %lld targets, ot1 asserted on %lld frames\n", (long long) r.frames,
         (long long) r.targets, (long long) r.ot1_frames);
  printf("config: trip %.0f m, min speed %.0f km/h, max angle %.0f deg, timeout %.1f s\n",
         cfg.trip_distance, cfg.min_speed, cfg.max_angle, cfg.track_timeout);
  printf("counts: %zu approaching, %zu departing\n", appr.size(), dep.size());
  auto line = [](const char *name, std::vector<float> v) {
    if (v.empty()) return;
    double sum = 0;
    for (float x : v) sum += x;
    printf("  %-8s mean %.1f, median %.1f, 85th %.1f, max %.1f km/h\n", name, sum / v.size(),
           percentile(v, 0.5), percentile(v, 0.85), *std::max_element(v.begin(), v.end()));
  };
  line("approach", appr);
  line("depart", dep);

  if (o.counts_csv) {
    FILE *f = fopen(o.counts_csv, "w");
    if (!f) { fprintf(stderr, "cannot write %s\n", o.counts_csv); return 1; }
    fprintf(f, "# epoch,dir,kmh,dist_m,snr\n");
    for (const auto &ca : r.counts)
      fprintf(f, "%lld,%s,%.1f,%.1f,%d\n", (long long) ca.epoch,
              ca.c.approaching ? "approach" : "depart", std::fabs(ca.c.speed), ca.c.dist,
              ca.c.snr);
    fclose(f);
  }
  return 0;
}
