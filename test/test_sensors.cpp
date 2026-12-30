// PC test: g++ -std=c++17 -Wall -Wextra test_sensors.cpp -o t && ./t
#include <cstdio>
#include <vector>
#include "../firmware/src/sensors.h"
static int fails = 0;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)
static bool near(float a, float b, float t) { return fabsf(a - b) <= t; }

int main() {
  // Worked example in the LD19 manual V2.3, section 3.3
  std::vector<uint8_t> ex = {0x54,0x2C,0x68,0x08,0xAB,0x7E,0xE0,0x00,0xE4,0xDC,0x00,0xE2,0xD9,0x00,0xE5,0xD5,
    0x00,0xE3,0xD3,0x00,0xE4,0xD0,0x00,0xE9,0xCD,0x00,0xE4,0xCA,0x00,0xE2,0xC7,0x00,0xE9,0xC5,0x00,0xE5,0xC2,
    0x00,0xE5,0xC0,0x00,0xE5,0xBE,0x82,0x3A,0x1A,0x50};
  CHECK(ex.size() == 47);
  const uint8_t one[1] = {1}, two[1] = {2}, ff[1] = {0xFF};
  CHECK(Ld19Parser::crc8(one,1) == 0x4D && Ld19Parser::crc8(two,1) == 0x9A && Ld19Parser::crc8(ff,1) == 0xA8);
  Ld19Parser l; int got = 0;
  for (uint8_t b : {0x54, 0x54, 0x2C, 0x00, 0x11}) l.feed(b);  // noise containing a false header
  for (uint8_t b : ex) got += l.feed(b);
  for (uint8_t b : ex) got += l.feed(b);
  CHECK(got == 2);
  CHECK(l.degPerSec == 2152 && l.points[0].mm == 224 && l.points[0].intensity == 228);
  CHECK(near(l.points[0].deg, 324.27f, .01f) && near(l.points[11].deg, 334.70f, .01f) && l.points[1].mm == 220);
  auto broken = ex; broken[10] ^= 1; got = 0; uint32_t bad = l.bad;
  for (uint8_t b : broken) got += l.feed(b);
  CHECK(got == 0 && l.bad > bad);

  // Packet that crosses 360 degrees
  auto wrap = ex; wrap[4] = 35500 & 255; wrap[5] = 35500 >> 8; wrap[42] = 600 & 255; wrap[43] = 600 >> 8;
  wrap[46] = Ld19Parser::crc8(wrap.data(), 46);
  Ld19Parser w; for (uint8_t b : wrap) w.feed(b);
  CHECK(w.good == 1 && near(w.points[0].deg, 355, .01f) && near(w.points[11].deg, 6, .01f) && near(w.points[5].deg, 0, .01f));

  LidarScan s; int revs = 0;
  for (int r = 0; r < 3; r++) for (int d = 0; d < 360; d++) revs += s.add({(float)d, (uint16_t)(1000 + d), 200}, 90, 15);
  CHECK(revs == 2 && s.mm[90] == 1000 && s.mm[0] == 1270);

  // Worked example in the LD2450 manual V1.00, section 6. The manual prints the
  // gate size as 360 mm, but its own bytes 40 01 are 0x0140 = 320.
  std::vector<uint8_t> r = {0xAA,0xFF,0x03,0x00,0x0E,0x03,0xB1,0x86,0x10,0x00,0x40,0x01,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0x55,0xCC};
  Ld2450Parser p; got = 0;
  for (uint8_t b : {0xAA, 0xAA, 0xFF, 0x03}) p.feed(b);
  for (uint8_t b : r) got += p.feed(b);
  CHECK(got == 1);
  CHECK(p.targets[0].valid && p.targets[0].x == -782 && p.targets[0].y == 1713 && p.targets[0].cmps == -16 && p.targets[0].gate == 320);
  CHECK(!p.targets[1].valid && !p.targets[2].valid);

  // Fusion: person 30 deg right at 2 m, lidar says 2.1 m, 33 C at that bearing
  uint16_t mm[360] = {0}; float th[768]; for (float& v : th) v = 21;
  mm[31] = 2100; mm[25] = 3500;
  int col = (int)((30.0f / 110 + .5f) * 32); th[12 * 32 + col] = 33;
  FusionParams fp = {8, 500, 110, 3};
  RadarTarget t = {1000, 1732, 20, 360, true};
  FusedObject o = fuse(t, mm, th, 21, fp);
  CHECK(o.lidar && o.warm && near(hypotf(o.x, o.y), 2100, 2) && near(azimuthDeg(o.x, o.y), 30, .1f) && o.tempC == 33);
  RadarTarget left = {-1000, 1732, 0, 360, true};
  o = fuse(left, mm, th, 21, fp);
  CHECK(!o.lidar && !o.warm && o.x == -1000 && o.tempC == 21);
  o = fuse(t, nullptr, nullptr, NAN, fp);
  CHECK(!o.lidar && !o.warm && isnan(o.tempC));
  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails != 0;
}
