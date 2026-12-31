#pragma once
// Raw LD2451 target capture: what the counter was fed, recorded so a capture can be
// replayed through ld2451_counter.h on a laptop (see ld2451_replay.cpp).
//
// One line per radar target per 250 ms tick — the same targets, at the same tick,
// that the interval lambda hands to the counter:
//
//   epoch,ms,slot,dist_m,angle_deg,kmh,snr,ot1
//
//   epoch       Unix seconds from SNTP (rows are only written while the clock is set)
//   ms          millis() at the sample — the replay's time base, since epoch is 1 s
//   slot        radar slot 1..5: which of the five targets it came from, NOT a vehicle
//   dist_m      metres from the radar
//   angle_deg   signed, 0 = straight ahead
//   kmh         signed, negative while approaching (as the ESPHome component reports it)
//   snr         the radar's raw SNR byte
//   ot1         state of the radar's own alarm pin (binary_sensor, delayed_off 1 s)
//
// A tick with no targets writes no lines: a gap in ms is an empty frame.
// Header-only, no Arduino dependency: testable with g++ (ld2451_raw_test.cpp).

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

#include "rool_upload.h"  // rool_upload::trim

namespace ld2451_raw {

// Append one target sample. The radar's own fields are integers (angle deg,
// distance m, speed km/h, SNR), so they are written as integers.
inline void append_row(std::string &buf, int64_t epoch, uint32_t ms, int slot,
                       float dist_m, float angle_deg, float speed_kmh, int snr, bool ot1) {
  char line[96];
  int n = snprintf(line, sizeof(line), "%lld,%lu,%d,%d,%d,%d,%d,%d\n", (long long) epoch,
                   (unsigned long) ms, slot, (int) std::lround(dist_m),
                   (int) std::lround(angle_deg), (int) std::lround(speed_kmh), snr,
                   ot1 ? 1 : 0);
  if (n > 0) buf.append(line, (size_t) n);
}

// Body of one uploaded chunk: a header naming the columns, then the lines.
inline std::string csv_body(const std::string &rows) {
  return std::string("# epoch,ms,slot,dist_m,angle_deg,kmh,snr,ot1\n") + rows;
}

}  // namespace ld2451_raw
