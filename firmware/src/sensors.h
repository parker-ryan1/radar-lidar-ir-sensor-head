// Sensor protocols and fusion, with no Arduino dependency so they can be tested on a PC.
#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

// ---------------------------------------------------------------- LD19 lidar
// 47-byte packet: 54 2C, speed, start angle, 12 x (distance, intensity), end angle, time, CRC8
struct LidarPoint { float deg; uint16_t mm; uint8_t intensity; };

class Ld19Parser {
 public:
  static constexpr int POINTS = 12, SIZE = 47;
  LidarPoint points[POINTS];
  float degPerSec = 0;
  uint32_t good = 0, bad = 0;

  // Returns true when a complete valid packet has been decoded into points[].
  bool feed(uint8_t b) {
    buf_[n_++] = b;
    if (n_ < SIZE) { if (!prefixOk()) resync(); return false; }
    if (crc8(buf_, SIZE - 1) != buf_[SIZE - 1]) { bad++; resync(); return false; }
    decode();
    good++;
    n_ = 0;
    return true;
  }

  static uint8_t crc8(const uint8_t* p, size_t n) {  // polynomial 0x4D
    uint8_t c = 0;
    while (n--) {
      c ^= *p++;
      for (int i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x4D) : (uint8_t)(c << 1);
    }
    return c;
  }

 private:
  uint8_t buf_[SIZE];
  int n_ = 0;
  uint16_t u16(int i) const { return (uint16_t)(buf_[i] | (buf_[i + 1] << 8)); }
  bool prefixOk() const { return n_ == 0 || (buf_[0] == 0x54 && (n_ < 2 || buf_[1] == 0x2C)); }
  void resync() {  // slide to the next possible header instead of dropping the whole buffer
    do { n_--; memmove(buf_, buf_ + 1, n_); } while (!prefixOk());
  }
  void decode() {
    degPerSec = u16(2);
    float a = u16(4) / 100.0f, e = u16(42) / 100.0f;
    float span = e - a;
    if (span < 0) span += 360.0f;
    for (int i = 0; i < POINTS; i++) {
      float d = a + span * i / (POINTS - 1);
      points[i] = {d >= 360.0f ? d - 360.0f : d, u16(6 + 3 * i), buf_[8 + 3 * i]};
    }
  }
};

// One revolution, in 1 degree bins, nearest return in each. 0 = nothing seen.
class LidarScan {
 public:
  uint16_t mm[360] = {0};
  // Returns true when a revolution has just finished; mm[] then holds it.
  bool add(const LidarPoint& p, float yawDeg, uint8_t minIntensity) {
    bool done = p.deg < last_ - 180.0f;
    last_ = p.deg;
    if (done) { memcpy(mm, next_, sizeof mm); memset(next_, 0, sizeof next_); }
    if (p.mm && p.intensity >= minIntensity) {
      int b = (int)lroundf(p.deg + yawDeg) % 360;
      if (b < 0) b += 360;
      if (!next_[b] || p.mm < next_[b]) next_[b] = p.mm;
    }
    return done;
  }
 private:
  uint16_t next_[360] = {0};
  float last_ = 0;
};

// ------------------------------------------------------------ HLK-LD2450 radar
// 30-byte frame: AA FF 03 00, 3 x (x, y, speed, gate size), 55 CC
struct RadarTarget { int16_t x, y, cmps; uint16_t gate; bool valid; };

class Ld2450Parser {
 public:
  static constexpr int TARGETS = 3, SIZE = 30;
  RadarTarget targets[TARGETS];
  uint32_t good = 0, bad = 0;

  bool feed(uint8_t b) {
    buf_[n_++] = b;
    if (n_ < SIZE) { if (!prefixOk()) resync(); return false; }
    if (buf_[28] != 0x55 || buf_[29] != 0xCC) { bad++; resync(); return false; }
    for (int i = 0; i < TARGETS; i++) {
      const uint8_t* p = buf_ + 4 + 8 * i;
      targets[i] = {sm(p), sm(p + 2), sm(p + 4), (uint16_t)(p[6] | (p[7] << 8)), false};
      for (int k = 0; k < 8; k++) if (p[k]) targets[i].valid = true;
    }
    good++;
    n_ = 0;
    return true;
  }

 private:
  uint8_t buf_[SIZE];
  int n_ = 0;
  // Not two's complement: top bit 1 = positive, 0 = negative, other 15 bits = size.
  static int16_t sm(const uint8_t* p) {
    int v = p[0] | ((p[1] & 0x7F) << 8);
    return (int16_t)((p[1] & 0x80) ? v : -v);
  }
  bool prefixOk() const {
    static const uint8_t h[4] = {0xAA, 0xFF, 0x03, 0x00};
    return memcmp(buf_, h, n_ < 4 ? n_ : 4) == 0;
  }
  void resync() {
    do { n_--; memmove(buf_, buf_ + 1, n_); } while (!prefixOk());
  }
};

// --------------------------------------------------------------------- Fusion
struct FusedObject {
  float x, y;       // mm, right and forward
  float cmps;       // radar radial speed
  float tempC;      // hottest pixel in that direction, NAN if out of view
  bool lidar, warm; // confirmed by lidar range, by heat
};

struct FusionParams { float azWindow, rangeWindow, hfov, warmAbove; };

inline float azimuthDeg(float x, float y) { return atan2f(x, y) * 57.29578f; }

// thermal: 24 rows x 32 columns in deg C, column 0 = left. Pass nullptr if there is none.
inline FusedObject fuse(const RadarTarget& t, const uint16_t* scan, const float* thermal,
                        float ambientC, const FusionParams& p) {
  FusedObject o = {(float)t.x, (float)t.y, (float)t.cmps, NAN, false, false};
  float az = azimuthDeg(o.x, o.y), range = hypotf(o.x, o.y);

  if (scan) {
    float best = p.rangeWindow;
    int w = (int)p.azWindow, bestMm = 0;
    for (int d = -w; d <= w; d++) {
      int b = (((int)lroundf(az) + d) % 360 + 360) % 360;
      float e = fabsf((float)scan[b] - range);
      if (scan[b] && e < best) { best = e; bestMm = scan[b]; }
    }
    if (bestMm && range > 0) {  // keep radar's bearing, take lidar's better range
      o.x *= bestMm / range;
      o.y *= bestMm / range;
      o.lidar = true;
    }
  }
  if (thermal && fabsf(az) <= p.hfov / 2) {
    int c = (int)((az / p.hfov + 0.5f) * 32);
    for (int k = c - 2; k <= c + 2; k++) {
      if (k < 0 || k > 31) continue;
      for (int r = 0; r < 24; r++) {
        float v = thermal[r * 32 + k];
        if (!isnan(v) && (isnan(o.tempC) || v > o.tempC)) o.tempC = v;
      }
    }
    o.warm = !isnan(o.tempC) && o.tempC > ambientC + p.warmAbove;
  }
  return o;
}
