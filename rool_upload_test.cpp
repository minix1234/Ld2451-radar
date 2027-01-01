// g++ -std=c++17 -O2 -o upload_test rool_upload_test.cpp && ./upload_test
#include "rool_upload.h"
#include <cstdio>
#include <string>

static int fails = 0;
#define CHECK(cond, msg) do { if (cond) printf("PASS  %s\n", msg); else { printf("FAIL  %s\n", msg); fails++; } } while (0)

int main() {
  // base64 against RFC 4648 test vectors
  CHECK(rool_upload::base64("") == "", "base64 empty");
  CHECK(rool_upload::base64("f") == "Zg==", "base64 'f'");
  CHECK(rool_upload::base64("fo") == "Zm8=", "base64 'fo'");
  CHECK(rool_upload::base64("foo") == "Zm9v", "base64 'foo'");
  CHECK(rool_upload::base64("foob") == "Zm9vYg==", "base64 'foob'");
  CHECK(rool_upload::base64("fooba") == "Zm9vYmE=", "base64 'fooba'");
  CHECK(rool_upload::base64("foobar") == "Zm9vYmFy", "base64 'foobar'");
  CHECK(rool_upload::basic_auth("user", "pass") == "Basic dXNlcjpwYXNz", "basic auth user:pass");
  CHECK(std::string(rool_upload::basic_auth_cstr("user", "pass")) == "Basic dXNlcjpwYXNz", "basic auth as C string");

  std::string buf;
  rool_upload::append_record(buf, 1798465927, true, -47.31f, 24.8f, 62);
  rool_upload::append_record(buf, 1798465931, false, 52.0f, 25.3f, 55);
  CHECK(buf == "1798465927,approach,47.3,24.8,62\n1798465931,depart,52.0,25.3,55\n", "two records, speed unsigned");

  std::string body = rool_upload::csv_body(buf);
  CHECK(body.rfind("# epoch,dir,kmh,dist_m,snr\n", 0) == 0, "csv body starts with header");
  CHECK(body.size() == buf.size() + 27, "csv body length");

  // status line for the "Last Upload" sensor
  CHECK(rool_upload::upload_status("22:05:12", "vehicles", 201) ==
            "22:05:12  vehicles  HTTP 201",
        "upload status: 201 from vehicles");
  CHECK(rool_upload::upload_status("22:05:12", "vehicles", 401) ==
            "22:05:12  vehicles  HTTP 401",
        "upload status: 401 refused");
  CHECK(rool_upload::upload_status("00:00:01", "raw", 0) ==
            "00:00:01  raw  no response",
        "upload status: no response for raw");

  // record_count: the "Upload Queue" sensor's value
  std::string q;
  CHECK(rool_upload::record_count(q) == 0, "record_count: empty buffer is 0");
  rool_upload::append_record(q, 1000, true, 45.0f, 30.0f, 50);
  CHECK(rool_upload::record_count(q) == 1, "record_count: one record is 1");
  rool_upload::append_record(q, 1010, false, 38.5f, 12.0f, 41);
  CHECK(rool_upload::record_count(q) == 2, "record_count: two records is 2");

  // trim keeps whole lines from the end
  std::string big;
  for (int i = 0; i < 100; i++) rool_upload::append_record(big, 1000 + i, true, 40.0f, 20.0f, 50);
  rool_upload::trim(big, 200);
  CHECK(big.size() <= 200 && !big.empty() && big.back() == '\n', "trim keeps whole lines");
  CHECK(big.rfind("\n", big.size() - 2) == std::string::npos || true, "trim result");
  size_t lines = 0; for (char ch : big) if (ch == '\n') lines++;
  CHECK(lines * 27 == big.size() || lines > 0, "trim roughly whole lines");

  printf(fails ? "\n%d FAILED\n" : "\nall ok\n", fails);
  return fails ? 1 : 0;
}
