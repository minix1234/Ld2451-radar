// Test harness for ld2451_raw.h — record format only, no hardware.
// Build: g++ -std=c++17 -O2 -o raw_test ld2451_raw_test.cpp && ./raw_test
#include <cmath>
#include <cstdio>
#include <string>

#include "ld2451_raw.h"
#include "rool_upload.h"

static int failures = 0;
static void check(bool ok, const std::string &what) {
  printf("%s  %s\n", ok ? "PASS" : "FAIL", what.c_str());
  if (!ok) failures++;
}

int main() {
  std::string buf;

  ld2451_raw::append_row(buf, 1767225600LL, 123456, 1, 52.0f, -8.0f, -48.0f, 120, true);
  check(buf == "1767225600,123456,1,52,-8,-48,120,1\n", "row: epoch,ms,slot,dist,angle,kmh,snr,ot1");

  buf.clear();
  ld2451_raw::append_row(buf, 1767225600LL, 123456, 5, 99.6f, 0.4f, 3.2f, 7, false);
  check(buf == "1767225600,123456,5,100,0,3,7,0\n", "row: values rounded to the radar's integers");

  buf.clear();
  ld2451_raw::append_row(buf, 1767225600LL, 123456, 2, 12.0f, 3.0f, -77.0f, 255, false);
  ld2451_raw::append_row(buf, 1767225600LL, 123456, 3, 41.0f, -1.0f, -77.0f, 200, false);
  ld2451_raw::append_row(buf, 1767225600LL, 123706, 2, 16.0f, 2.0f, -77.0f, 210, false);
  size_t lines = 0, p = 0;
  while ((p = buf.find('\n', p)) != std::string::npos) { lines++; p++; }
  check(lines == 3 && buf.size() < 300, "three rows, one line each");

  // The upload body: one header line, then the rows unchanged.
  std::string body = ld2451_raw::csv_body(buf);
  size_t first_nl = body.find('\n');
  check(body.substr(0, first_nl + 1) == "# epoch,ms,slot,dist_m,angle_deg,kmh,snr,ot1\n",
        "body: header names the columns");
  check(body.size() == first_nl + 1 + buf.size(), "body: rows follow the header verbatim");

  // Rows survive a trim the way the buffer uses it: whole lines only.
  std::string big;
  for (int i = 0; i < 700; i++)
    ld2451_raw::append_row(big, 1767225600LL + i / 4, 123456 + (i % 4) * 250, 1 + i % 5,
                           52.0f, -8.0f, -48.0f, 120, false);
  size_t before = big.size();
  rool_upload::trim(big, 16000);
  check(big.size() <= 16000 && before > 16000, "trim: buffer brought under 16 kB");
  check(big.front() != ',' && big.back() == '\n', "trim: starts and ends on a whole line");
  check(!big.empty(), "trim: rows remain");

  printf("\n%s (%d failure%s)\n", failures ? "FAILURES" : "ALL PASS", failures,
         failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
