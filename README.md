# HLK-LD2451 road traffic monitor — ESPHome firmware

ESPHome firmware for a Hi-Link **HLK-LD2451** 24 GHz vehicle radar on an ESP32
(NodeMCU-32S, ESP-IDF). The radar reports up to five moving vehicles per frame
(range, angle, Doppler speed, SNR); this firmware tracks them, counts each one as
it crosses a virtual trip line, and uploads every count over HTTPS to a WebDAV
drive as a CSV row. A switch turns on **raw capture** — every target at 4 Hz — for
replaying and tuning the counter offline.

## Files

| File | What it is |
|---|---|
| `bootstrap.yaml` | the per-device config to copy: esphome / esp32 / logger / api / ota / wifi / captive_portal, plus the package line |
| `ld2451-radar.yaml` | the package: ESPHome config for the radar, counter, upload, raw capture |
| `ld2451_counter.h` | the tracker: associates targets into tracks and counts line crossings. Header-only, no Arduino/ESPHome dependency |
| `rool_upload.h` | small helpers for the CSV upload buffer (line append, trim, basic auth) |
| `ld2451_raw.h` | the raw-capture CSV writer |
| `ld2451_counter_test.cpp` | 12 synthetic-traffic tests for the counter (plain g++, no framework) |
| `rool_upload_test.cpp`, `ld2451_raw_test.cpp` | tests for the two helpers |
| `ld2451_replay.cpp` | runs the counter over a recorded raw capture, with any trip line / thresholds |
| `secrets.yaml.example` | the secrets the config needs — copy to `secrets.yaml` |

## Build

The device config is a short file — copy `bootstrap.yaml` to `<device-name>.yaml`,
put `secrets.yaml` (WiFi, API key, OTA password, WebDAV user/password — see
`secrets.yaml.example`) beside it, and run `esphome run <device-name>.yaml`:

```yaml
substitutions:
  device_name: radar-cedar
  friendly_name: Radar Cedar Street
  site: cedar-10

packages:
  base: github://minix1234/Ld2451-radar/ld2451-radar.yaml@main

esphome:
  name: ${device_name}
  friendly_name: ${friendly_name}

esp32:
  board: esp32dev
  framework:
    type: esp-idf

logger:
  level: INFO
  baud_rate: 115200

api:
  encryption:
    key: !secret api_encryption_key

ota:
  - platform: esphome
    password: !secret ota_password

wifi:
  ssid: !secret wifi_ssid
  password: !secret wifi_password
  ap:
    ssid: "${device_name} Fallback"

captive_portal:
```

### What lives where

The **bootstrap** (your file) holds the device: `esphome` name, `esp32`
board/framework, `logger`, `api`, `ota`, `wifi`, `captive_portal` — and the
per-site substitutions below. All of them are needed; without `esp32` ESPHome
stops with "Platform missing".

The **package** holds the radar: `uart`, the `ld2451` component, the tracker
lambda and globals, the sensors, the Raw Capture switch, the WebDAV upload and
`time`. It also carries `esphome: includes:` for the three headers — ESPHome
merges that into your `esphome:` block, so your `name:` and its `includes:` both
survive. `!secret` values in the package come from your own `secrets.yaml`, so
this repository holds no credentials — and no machine address either: the upload
host is `!secret webdav_host` (the WebDAV endpoint's host, e.g.
`your-machine.files.rool.cloud`), beside `webdav_user` and `webdav_password`.

`device_name` sets the ESPHome device name and the fallback access point
(`<device_name> Fallback`).

### Per-site settings

The package declares every per-site value as a substitution with a default; set
the ones that differ in your own config:

| Substitution | Default | Meaning |
|---|---|---|
| `trip_distance` | `"25"` | the virtual count line, metres from the radar |
| `min_speed` | `"8"` | km/h, slower targets ignored |
| `max_angle` | `"12"` | degrees off the boresight |
| `track_timeout` | `"2"` | seconds unseen before a track is dropped |
| `timezone` | `America/Toronto` | timestamps in the uploaded CSV |
| `site` | `cedar-10` | folder under `Data/` the uploads go to — also the site id in the map app's `site.json` |
| `device_name`, `friendly_name` | — | ESPHome identity and the fallback AP prefix (bootstrap only) |

```yaml
substitutions:
  device_name: radar-north
  trip_distance: "55"
  min_speed: "12"
```

Anything else merges the ordinary ESPHome way: a top-level key in your file
replaces the package's (e.g. add `time:` for a different SNTP server), and list
entries append — add your own `sensor:` items freely, or change a package one by
id:

```yaml
sensor:
  - id: !extend raw_rows_sensor
    update_interval: 60s
  - id: !remove vehicles_departing_unused
```

The package is fetched by git and cached under `<config>/.esphome/packages/`;
`refresh:` (default 1 day) sets how often it is re-fetched — use
`refresh: always` while editing.

Or simply clone the repo and run ESPHome in it.

## Where the uploads go

Both uploads land in the firmware's WebDAV folder, one folder per site:

| | |
|---|---|
| vehicle batches | `/HLK-LD2451 Radar/Data/<site>/ld2451-radar-<YYYYMMDD-HHMMSS>.csv` |
| raw capture chunks | `/HLK-LD2451 Radar/Data/<site>/raw/ld2451-raw-<YYYYMMDD-HHMMSS>.csv` |

`<site>` is the substitution above — lowercase letters, digits and hyphens only
(it is part of a URL). One site folder per radar, so two locations never share
a file. The folders `Data/<site>/` and `Data/<site>/raw/` must exist before the
first upload: WebDAV PUT cannot create a folder, and a PUT into a missing one
gets a 409 — the buffer is kept and retried, so nothing is lost, it just waits
until the folder appears.

### Checking an upload from Home Assistant

The **Last Upload** text sensor carries the outcome of the most recent attempt:

| Value | Meaning |
|---|---|
| `22:05:12  vehicles  HTTP 201` | file created on the drive |
| `22:05:12  vehicles  HTTP 401` | credentials refused — check `webdav_user` / `webdav_password` |
| `22:05:12  vehicles  HTTP 409` | `Data/<site>/` (or `raw/`) does not exist |
| `22:05:12  vehicles  no response` | no HTTP answer at all — WiFi, DNS or the 10 s timeout; the buffer was kept |

`vehicles` is the hourly vehicle batch, `raw` a raw-capture chunk. At boot it
reads `waiting: no upload attempted yet`.

**It only changes when an upload is attempted**, and an attempt needs all of:
a vehicle counted (`Upload Queue` > 0), the clock set (SNTP), and the hour tick
(`interval: 1h`, first one an hour after boot). So a device that has seen no
traffic, or one that booted minutes ago, shows `waiting` and that is correct —
not a failed upload.

**Upload Queue** is the number sensor to look at first: it is published every
30 s and counts vehicles buffered for the next upload, so it moves when a car
is counted. If it stays 0 with traffic on the road, nothing is reaching the
counter — check `Last Vehicle`, `Vehicles Approaching`, the `Target n` sensors
and the `[counter]` / `[ld2451]` log lines, not the upload.

The upload outcomes are also logged at INFO on the `upload` and `raw` tags
(`esphome logs`).

## How the counter works

`ld2451_counter.h` pairs the radar's five unlabelled target slots from frame to
frame. For each active track it keeps the last distance, angle and speed, and a
five-deep speed history whose median is reported. A vehicle is counted when its
track crosses `trip_distance` in the direction it is moving:

| Setting | Default | Meaning |
|---|---|---|
| `trip_distance` | 25 m | the virtual line, measured from the radar |
| `min_speed` | 8 km/h | slower targets (walkers, cyclists) are ignored |
| `max_angle` | 12° | targets this far off the boresight are ignored |
| `track_timeout` | 2 s | a track unseen this long is dropped |

Defaults are the header's; the device config constructs `Counter` with its own
`Config` block in the interval lambda.

## Raw capture and replay

Turn on the **Raw Capture** switch: every 250 ms tick then writes one row per
radar target (`epoch,ms,slot,dist_m,angle_deg,kmh,snr,ot1`), uploaded in chunks.

```bash
g++ -std=c++17 -O2 -o ld2451-replay ld2451_replay.cpp
./ld2451-replay raw-2026-12-31.csv --trip 55      # what would a 55 m line have counted?
```

## Tests

```bash
./run-tests.sh            # the three C++ test programs (g++ -std=c++17)
esphome config ld2451-radar.yaml   # needs a secrets.yaml
```

CI runs both on every push.
