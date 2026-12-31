#pragma once
// LD2451 vehicle counter.
// Turns the ESPHome ld2451 sensor stream (targets: distance, angle, speed, SNR)
// into vehicle events by tracking targets across frames and watching a virtual
// trip line. The module gives no persistent target id, so association is done
// here: predict each track's next distance from its reported speed, then match
// the nearest target. Header-only, no Arduino dependency: testable with g++.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace ld2451_counter {

struct Target {
  float dist = 0.0f;   // metres from the radar
  float angle = 0.0f;  // degrees, 0 = straight ahead
  float speed = 0.0f;  // km/h; negative while approaching the radar
  int snr = 0;
};

struct Count {
  uint32_t ms = 0;     // millis() when the crossing was seen
  float speed = 0.0f;  // km/h, signed as reported (negative = approaching)
  float dist = 0.0f;   // metres, where the crossing was seen
  int snr = 0;
  bool approaching = false;
};

class Counter {
 public:
  struct Config {
    float trip_distance = 25.0f;  // virtual line, metres from the radar
    float min_speed = 8.0f;       // km/h: ignore pedestrians, cyclists
    float max_angle = 12.0f;      // deg: ignore off-road targets
    float track_timeout = 2.0f;   // s without a match before a track is dropped
  };

  Counter() = default;
  explicit Counter(const Config &cfg) : cfg_(cfg) {}

  void set_config(const Config &cfg) { cfg_ = cfg; }
  const Config &config() const { return cfg_; }
  int approaching() const { return n_appr_; }
  int departing() const { return n_dep_; }

  int active_tracks() const {
    int n = 0;
    for (const auto &t : tracks_)
      if (t.active) n++;
    return n;
  }

  // Feed the latest set of targets. Returns the counts produced by this update
  // (normally none).
  const std::vector<Count> &update(const std::vector<Target> &targets, uint32_t now_ms);

 private:
  static constexpr int kMaxTracks = 8;
  static constexpr int kSpeedRing = 5;

  struct Track {
    bool active = false;
    float dist = 0.0f;
    float angle = 0.0f;
    float speed = 0.0f;
    int snr = 0;
    uint32_t last_ms = 0;
    bool counted_appr = false;
    bool counted_dep = false;
    float speeds[kSpeedRing] = {0};
    int n_speeds = 0;
    int next_speed = 0;
  };

  void apply(Track &tr, const Target &t, uint32_t now_ms, std::vector<Count> &out);
  float median_speed(const Track &tr) const;

  Config cfg_;
  Track tracks_[kMaxTracks];
  std::vector<Count> out_;
  bool has_last_ = false;
  uint32_t last_ms_ = 0;
  int n_appr_ = 0;
  int n_dep_ = 0;
};

inline float Counter::median_speed(const Track &tr) const {
  if (tr.n_speeds <= 0) return tr.speed;
  float v[kSpeedRing];
  for (int i = 0; i < tr.n_speeds; i++) v[i] = tr.speeds[i];
  std::sort(v, v + tr.n_speeds);
  return v[tr.n_speeds / 2];
}

inline void Counter::apply(Track &tr, const Target &t, uint32_t now_ms, std::vector<Count> &out) {
  const float old = tr.dist;

  tr.speeds[tr.next_speed] = t.speed;
  tr.next_speed = (tr.next_speed + 1) % kSpeedRing;
  if (tr.n_speeds < kSpeedRing) tr.n_speeds++;

  const float line = cfg_.trip_distance;

  // Crossing towards the radar: approaching.
  if (old > line && t.dist <= line && t.speed < 0.0f && !tr.counted_appr) {
    Count c;
    c.ms = now_ms;
    c.speed = median_speed(tr);
    c.dist = t.dist;
    c.snr = t.snr;
    c.approaching = true;
    out.push_back(c);
    tr.counted_appr = true;
    n_appr_++;
  }

  // Crossing away from the radar: departing.
  if (old < line && t.dist >= line && t.speed > 0.0f && !tr.counted_dep) {
    Count c;
    c.ms = now_ms;
    c.speed = median_speed(tr);
    c.dist = t.dist;
    c.snr = t.snr;
    c.approaching = false;
    out.push_back(c);
    tr.counted_dep = true;
    n_dep_++;
  }

  tr.dist = t.dist;
  tr.angle = t.angle;
  tr.speed = t.speed;
  tr.snr = t.snr;
  tr.last_ms = now_ms;
}

inline const std::vector<Count> &Counter::update(const std::vector<Target> &targets, uint32_t now_ms) {
  out_.clear();

  float dt = 0.0f;
  if (has_last_) {
    int32_t d = int32_t(now_ms - last_ms_);
    if (d > 0) dt = d / 1000.0f;
    if (dt > 3.0f) dt = 3.0f;
  }
  last_ms_ = now_ms;
  has_last_ = true;

  // 1. Filter: keep targets that look like road vehicles on our road.
  std::vector<Target> in;
  in.reserve(targets.size());
  for (const auto &t : targets) {
    if (!std::isfinite(t.dist) || !std::isfinite(t.speed) || !std::isfinite(t.angle)) continue;
    if (t.dist <= 0.0f) continue;
    if (std::fabs(t.speed) < cfg_.min_speed) continue;
    if (std::fabs(t.angle) > cfg_.max_angle) continue;
    in.push_back(t);
  }

  // 2. Expire stale tracks.
  for (auto &tr : tracks_) {
    if (tr.active && now_ms - tr.last_ms > uint32_t(cfg_.track_timeout * 1000.0f)) tr.active = false;
  }

  // 3. Match tracks to targets: all pairs within the gate, closest first.
  struct Pair {
    float cost;
    int tr;
    int tg;
  };
  std::vector<Pair> pairs;
  for (int i = 0; i < kMaxTracks; i++) {
    if (!tracks_[i].active) continue;
    const float pred = tracks_[i].dist + tracks_[i].speed / 3.6f * dt;
    const float gate = 4.0f + 0.6f * std::fabs(tracks_[i].speed) / 3.6f * dt;
    for (int j = 0; j < int(in.size()); j++) {
      const float cost = std::fabs(in[j].dist - pred);
      if (cost <= gate) pairs.push_back({cost, i, j});
    }
  }
  std::sort(pairs.begin(), pairs.end(), [](const Pair &a, const Pair &b) { return a.cost < b.cost; });

  bool tr_used[kMaxTracks] = {false};
  std::vector<bool> tg_used(in.size(), false);
  for (const auto &p : pairs) {
    if (tr_used[p.tr] || tg_used[p.tg]) continue;
    tr_used[p.tr] = true;
    tg_used[p.tg] = true;
    apply(tracks_[p.tr], in[p.tg], now_ms, out_);
  }

  // 4. Unmatched targets start new tracks. A track that is born already past the
  //    line can never be counted as approaching (and vice versa) — that is the
  //    guard against a vehicle being counted twice after a detection dropout.
  for (int j = 0; j < int(in.size()); j++) {
    if (tg_used[j]) continue;
    int slot = -1;
    for (int i = 0; i < kMaxTracks; i++) {
      if (!tracks_[i].active) {
        slot = i;
        break;
      }
    }
    if (slot < 0) continue;
    Track &tr = tracks_[slot];
    tr = Track();
    tr.active = true;
    tr.dist = in[j].dist;
    tr.angle = in[j].angle;
    tr.speed = in[j].speed;
    tr.snr = in[j].snr;
    tr.last_ms = now_ms;
    tr.counted_appr = (tr.dist <= cfg_.trip_distance);
    tr.counted_dep = (tr.dist >= cfg_.trip_distance);
    tr.speeds[0] = tr.speed;
    tr.n_speeds = 1;
    tr.next_speed = 1 % kSpeedRing;
  }

  return out_;
}

}  // namespace ld2451_counter
