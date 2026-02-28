# SDR-Based ADS-B Receiver — Raw I/Q to Flight Data

A fully custom ADS-B decoder written in C++17 for Windows, built on top of **librtlsdr**. Every layer of the signal processing pipeline — from raw I/Q samples out of a cheap RTL-SDR dongle to decoded aircraft position, altitude, callsign, and velocity — is implemented from scratch without any external signal processing libraries.

Live-decoded flights are served over a built-in HTTP API and visualized on an interactive dark-theme web map centered on any location of your choice.

---

## Demo

<img width="1919" height="847" alt="Ekran görüntüsü 2026-02-28 153516" src="https://github.com/user-attachments/assets/f0344cc3-651b-4869-bf54-47d22fe57ef0" />

Two real aircraft decoded live over Sakarya, Turkey:

<img width="266" height="241" alt="image" src="https://github.com/user-attachments/assets/0f4eb2d1-f2b7-4453-8dbd-1feb7435f650" />

```
[MSG] ICAO:4BAB46 DF:17 TC:11 ALT:2700 m
[MSG] ICAO:4BAB46 DF:17 TC:19 SPD:811 km/h HDG:109°
[MSG] ICAO:4BAB46 DF:17 TC: 4 CS:THY1HL
  4BAB46 THY1HL  ALT:2722   m  SPD:811  km/h  HDG:109  POS:(40.6830,30.2354)
```
<img width="325" height="313" alt="image" src="https://github.com/user-attachments/assets/75c0022d-14f0-4f86-bf53-e8ab6c6538a7" />

---

## Architecture — 7-Layer Pipeline

```
[RTL-SDR Hardware]
       │  USB – raw 8-bit I/Q @ 2 MSPS
       ▼
┌─────────────────────────────────────┐
│  Layer 1 – SDR Acquisition          │  librtlsdr async callback → ring buffer
│  sdr.cpp / sdr.h                    │  CRITICAL_SECTION protected, 64 slots × 16 KB
└──────────────┬──────────────────────┘
               │  uint8_t IQ blocks
               ▼
┌─────────────────────────────────────┐
│  Layer 2 – Magnitude LUT            │  256×256 precomputed table
│  dsp.cpp                            │  mag = √((I−127.4)² + (Q−127.4)²)
└──────────────┬──────────────────────┘
               │  uint8_t magnitude samples
               ▼
┌─────────────────────────────────────┐
│  Layer 3 – Preamble Detection       │  Normalized ratio detector
│  dsp.cpp                            │  HI_avg / LO_avg > 2.0 (signal-strength agnostic)
└──────────────┬──────────────────────┘
               │  candidate frame offsets
               ▼
┌─────────────────────────────────────┐
│  Layer 4 – PPM Demodulation         │  s0 > s1 → bit 1,  s0 < s1 → bit 0
│  dsp.cpp                            │  MSB-first bit packing, 112 bits → 14 bytes
└──────────────┬──────────────────────┘
               │  raw Mode-S bytes
               ▼
┌─────────────────────────────────────┐
│  Layer 5 – Mode-S CRC-24 + Parse    │  Polynomial 0xFFF409
│  adsb.cpp / adsb.h                  │  Callsign (TC 1-4), Altitude (TC 9-18),
│                                     │  Velocity/heading (TC 19), CPR position bits
└──────────────┬──────────────────────┘
               │  ParsedMsg structs
               ▼
┌─────────────────────────────────────┐
│  Layer 6 – CPR Position Decode      │  Global (even+odd pair, <10s) +
│  adsb.cpp                           │  local fallback (single frame + reference)
└──────────────┬──────────────────────┘
               │  lat/lon
               ▼
┌─────────────────────────────────────┐
│  Layer 6b – Aircraft State Table    │  std::unordered_map + std::mutex
│  aircraft.cpp / aircraft.h          │  TTL 60s, CPR state machine per ICAO
└──────────────┬──────────────────────┘
               │
               ▼
┌─────────────────────────────────────┐
│  Layer 7 – HTTP API Server          │  Raw Winsock2, HTTP/1.0
│  api_server.cpp / api_server.h      │  GET /aircraft  GET /aircraft/{ICAO}
│                                     │  GET /stats     GET / (web UI)
└─────────────────────────────────────┘
```

---

## Features

- **Zero external DSP libraries** — magnitude LUT, preamble scoring, PPM demod, CRC-24, and CPR decoding all hand-written
- **Carry-over overlap buffer** — ADS-B frames that span two consecutive SDR blocks are never dropped
- **Normalized preamble detector** — ratio-based (HI/LO amplitude ratio), works at any signal level regardless of gain setting
- **Full ADS-B decode**: callsign, barometric altitude (Q-code and Gillham/Gray), ground speed + heading, vertical rate, CPR lat/lon
- **Built-in HTTP API** — no external web server needed; serves both JSON data and the web UI from the same socket
- **Interactive web map** — Leaflet.js on CartoDB Dark Matter tiles, no API key required; aircraft icons rotate by heading; altitude-coded colors; range rings; 2-second live refresh

---

## Requirements

| Dependency | Notes |
|---|---|
| RTL-SDR dongle | Any RTL2832U-based device (tested: Generic RTL2832U + R820T tuner) |
| [librtlsdr](https://github.com/osmocom/rtl-sdr) | MSYS2: `pacman -S mingw-w64-x86_64-rtl-sdr` |
| MSYS2 MinGW-w64 | `g++` with C++17 support |
| Windows 10/11 | Uses Winsock2 and Win32 threading |

---

## Build

```bash
# MSYS2 MinGW64 shell
cd FlightRadar
make
```

The Makefile uses `-MMD -MP` for automatic header dependency tracking. Object files go to `build/`.

```bash
make clean   # remove build/ and flightradar.exe
```

---

## Run

```bash
./flightradar.exe
```

```
=== FlightRadar ADS-B Decoder ===
Frekans : 1090 MHz
SR      : 2 MSPS
=================================

[MAIN] Magnitude LUT hazır (65536 girdi).
[API] HTTP sunucu başladı: http://localhost:8080
[API]   → Arayüz : http://localhost:8080/
[SDR] Bulunan cihaz: Generic RTL2832U OEM
[SDR] FC=1090000000 Hz  SR=2000000 SPS  Gain=49.6 dB
[MAIN] SDR asenkron alım başladı. Ctrl+C ile durdurun.

[MSG] ICAO:4BAB46 DF:17 TC:11 ALT:2722 m
[MSG] ICAO:4BAB46 DF:17 TC:19 SPD:811 km/h HDG:109°
[MSG] ICAO:4BAB46 DF:17 TC: 4 CS:THY1HL
[STATS] Blok:1222  Mesaj:29  CRC-OK:2  Uçak:1  MaxMag:24  AvgMag:1.4  RawHit:31552
  4BAB46 THY1HL  ALT:2722   m  SPD:811  km/h  HDG:109  POS:(40.6830,30.2354)
```

Open **http://localhost:8080/** in your browser for the live map.

---

## API Endpoints

| Endpoint | Description |
|---|---|
| `GET /aircraft` | JSON array of all tracked aircraft |
| `GET /aircraft/{ICAO}` | Single aircraft by 6-hex ICAO address |
| `GET /stats` | `{"messages": N, "crc_errors": N}` |
| `GET /` | Web map UI (served from `frontend/index.html`) |

### Example `/aircraft` response

```json
{
  "aircraft": [
    {
      "icao": "4BAB46",
      "callsign": "THY1HL",
      "altitude_ft": 8925,
      "speed_kt": 438,
      "heading_deg": 109,
      "vert_rate_fpm": -64,
      "lat": 40.6748,
      "lon": 30.2669,
      "lat_valid": true,
      "last_seen_ms": 1740744000000
    }
  ]
}
```

---

## Project Structure

```
FlightRadar/
├── Makefile
├── include/
│   ├── sdr.h          # Layer 1 – SDR config, ring buffer struct
│   ├── dsp.h          # Layers 2-4 – magnitude LUT, preamble, demod
│   ├── adsb.h         # Layers 5-6 – Mode-S parse, CPR decode
│   ├── aircraft.h     # Layer 6b – aircraft state table
│   └── api_server.h   # Layer 7 – HTTP server
├── src/
│   ├── main.cpp       # Entry point, decode loop, stats
│   ├── sdr.cpp        # librtlsdr async acquisition
│   ├── dsp.cpp        # Signal processing (no external libs)
│   ├── adsb.cpp       # ADS-B protocol decoder
│   ├── aircraft.cpp   # Aircraft tracking table
│   └── api_server.cpp # HTTP server + JSON serialization
├── frontend/
│   └── index.html     # Single-file Leaflet.js web UI
└── build/             # Object files (generated)
```

---

## Signal Processing Details

### Magnitude LUT
A 256×256 lookup table is precomputed at startup:
```
mag_lut[I][Q] = round(√((I − 127.4)² + (Q − 127.4)²))
```
RTL-SDR outputs unsigned bytes offset by 127 (not 128 — the R820T tuner has a slight DC bias).

### Preamble Detector
ADS-B uses a fixed 16-sample preamble at 2 MSPS: pulses at sample positions 0, 2, 7, 9 are high; positions 1, 3, 4, 5, 6, 8 are low.

Instead of an absolute threshold (which fails when signal amplitude varies), a **normalized ratio check** is used:

```
hi_avg = (mag[0] + mag[2] + mag[7] + mag[9]) / 4
lo_avg = (mag[1] + mag[3] + mag[4] + mag[5] + mag[6] + mag[8]) / 6
accept if: hi_avg > 2.0 × lo_avg
```

This gives consistent detection across the full RTL-SDR gain range.

### CPR Position Decoding
Compact Position Reporting encodes lat/lon into 17-bit values. Two strategies:
- **Global decode**: when both an even and odd frame arrive within 10 seconds — produces absolute position
- **Local decode**: single frame + previously known position as reference — used when the aircraft is already tracked

### CRC-24
ADS-B uses CRC-24 with polynomial `x²⁴ + x²³ + x¹⁰ + x³ + x + 1` (0xFFF409). The last 3 bytes of each Mode-S frame are the CRC. False positive probability: 1 in 16,777,216.

---

## SDR Settings

| Parameter | Value | Notes |
|---|---|---|
| Center frequency | 1090 MHz | ADS-B standard |
| Sample rate | 2 MSPS | Required for correct pulse timing |
| Gain | 49.6 dB | Maximum; needed for weak signals with simple antennas |
| Block size | 16384 bytes | Matches librtlsdr default callback size |

> **Antenna tip:** A simple quarter-wave vertical (6.9 cm wire) or a 1090 MHz coaxial dipole pointed upward works well. Line-of-sight range is typically 100–300 km depending on terrain and aircraft altitude.

---

## License

MIT License — see [LICENSE](LICENSE).

---

## Acknowledgements

- [librtlsdr](https://github.com/osmocom/rtl-sdr) — RTL-SDR hardware interface
- [The 1090 Megahertz Riddle (Junzi Sun)](https://mode-s.org/decode/) — ADS-B protocol reference
- [ICAO Doc 9684](https://www.icao.int/) — Mode-S / ADS-B specification
- [Leaflet.js](https://leafletjs.com/) + [CartoDB](https://carto.com/) — Web map
