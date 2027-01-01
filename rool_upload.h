#pragma once
// Shipping LD2451 vehicle records from the ESP32 to the Rool machine.
//
// The machine exposes /rool-drive over WebDAV at https://<host>/ — the ESP32
// PUTs one small CSV batch there per upload, with HTTP Basic auth.
// Header-only, no Arduino dependency: testable with g++ (rool_upload_test.cpp).

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

namespace rool_upload {

// Standard base64 (RFC 4648, with padding).
inline std::string base64(const std::string &in) {
  static const char kTbl[] =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve(((in.size() + 2) / 3) * 4);
  size_t i = 0;
  while (i + 2 < in.size()) {
    uint32_t v = (uint8_t(in[i]) << 16) | (uint8_t(in[i + 1]) << 8) | uint8_t(in[i + 2]);
    out += kTbl[(v >> 18) & 63];
    out += kTbl[(v >> 12) & 63];
    out += kTbl[(v >> 6) & 63];
    out += kTbl[v & 63];
    i += 3;
  }
  const size_t rest = in.size() - i;
  if (rest == 1) {
    uint32_t v = uint8_t(in[i]) << 16;
    out += kTbl[(v >> 18) & 63];
    out += kTbl[(v >> 12) & 63];
    out += "==";
  } else if (rest == 2) {
    uint32_t v = (uint8_t(in[i]) << 16) | (uint8_t(in[i + 1]) << 8);
    out += kTbl[(v >> 18) & 63];
    out += kTbl[(v >> 12) & 63];
    out += kTbl[(v >> 6) & 63];
    out += '=';
  }
  return out;
}

// Value for the Authorization header.
inline std::string basic_auth(const std::string &user, const std::string &password) {
  return "Basic " + base64(user + ":" + password);
}

// The same value as a C string, valid until the next call. ESPHome's request
// header template expects const char *, not std::string.
inline const char *basic_auth_cstr(const char *user, const char *password) {
  static std::string buf;
  buf = basic_auth(user, password);
  return buf.c_str();
}

// Append one vehicle record. epoch = Unix seconds. Speed is stored unsigned
// (the dir column carries the direction).
inline void append_record(std::string &buf, int64_t epoch, bool approaching,
                          float speed_kmh, float dist_m, int snr) {
  char line[96];
  int n = snprintf(line, sizeof(line), "%lld,%s,%.1f,%.1f,%d\n", (long long) epoch,
                   approaching ? "approach" : "depart", std::fabs(speed_kmh),
                   dist_m, snr);
  if (n > 0) buf.append(line, (size_t) n);
}

// Keep the buffer bounded: drop whole lines from the front until it fits.
inline void trim(std::string &buf, size_t max_bytes) {
  while (buf.size() > max_bytes) {
    size_t nl = buf.find('\n');
    if (nl == std::string::npos) {
      buf.clear();
      return;
    }
    buf.erase(0, nl + 1);
  }
}

// Number of complete records held in a buffer (one per line). The "Upload
// Queue" number sensor shows this, so a counted vehicle is visible on its own,
// long before the hourly upload is attempted.
inline int record_count(const std::string &buf) {
  int n = 0;
  for (char c : buf)
    if (c == '\n') ++n;
  return n;
}

// Body of an upload file: a header naming the columns, then the records.
inline std::string csv_body(const std::string &records) {
  return std::string("# epoch,dir,kmh,dist_m,snr\n") + records;
}

// One line for the "Last Upload" text sensor, so a failed push is visible in
// Home Assistant without the serial log:
//   "22:05:12  vehicles  HTTP 201"     file created on the drive
//   "22:05:12  vehicles  HTTP 401"     credentials refused
//   "22:05:12  vehicles  HTTP 409"     the Data/<site>/ folder does not exist
//   "22:05:12  vehicles  no response"  never got an HTTP answer (WiFi, DNS, timeout)
// clock is the local "HH:MM:SS" the device saw (id(rtc).now().strftime), kind is
// "vehicles" or "raw", status_code the HTTP answer or 0 when none came.
inline std::string upload_status(const char *clock, const char *kind, int status_code) {
  char out[72];
  if (status_code > 0)
    snprintf(out, sizeof(out), "%.8s  %s  HTTP %d", clock, kind, status_code);
  else
    snprintf(out, sizeof(out), "%.8s  %s  no response", clock, kind);
  return std::string(out);
}

}  // namespace rool_upload
