// Radar + lidar + thermal IR sensor head for the ESP32-S3.
// Sends one JSON object per line over USB. "k" says which kind:
//   L lidar scan   {"k":"L","hz":10.0,"d":[360 ranges in mm, by azimuth]}
//   R radar        {"k":"R","t":[[x,y,cm/s],...]}
//   T thermal      {"k":"T","lo":..,"hi":..,"amb":..,"d":[768 values, 0.1 C]}
//   F fused        {"k":"F","o":[[x,y,cm/s,tempC or null,lidar,warm],...]}
//   S status       {"k":"S", packet counts and errors}
#include <Adafruit_MLX90640.h>
#include <Arduino.h>
#include <Wire.h>
#include <algorithm>
#include "config.h"
#include "sensors.h"

static Ld19Parser lidar;
static LidarScan scan;
static Ld2450Parser radar;
static Adafruit_MLX90640 mlx;

static SemaphoreHandle_t thermalLock;
static float thermalShared[768], thermal[768];
static float ambientC = NAN;
static volatile uint32_t thermalSeq = 0, thermalErrors = 0;
static volatile bool thermalOk = false;
static uint32_t thermalSeen = 0, scanMs = 0, thermalMs = 0;
static char line[5200];

// Reading a thermal frame blocks for about 250 ms, so it has its own core.
static void thermalTask(void*) {
  static float f[768];
  for (;;) {
    if (!thermalOk) {
      if (!mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) { thermalErrors = thermalErrors + 1; delay(2000); continue; }
      mlx.setMode(MLX90640_CHESS);
      mlx.setResolution(MLX90640_ADC_18BIT);
      mlx.setRefreshRate(MLX90640_8_HZ);
      thermalOk = true;
    }
    if (mlx.getFrame(f) != 0) { thermalErrors = thermalErrors + 1; delay(20); continue; }
    xSemaphoreTake(thermalLock, portMAX_DELAY);
    for (int r = 0; r < 24; r++)
      for (int c = 0; c < 32; c++)
        thermalShared[r * 32 + c] = f[r * 32 + (THERMAL_FLIP_X ? 31 - c : c)];
    thermalSeq = thermalSeq + 1;
    xSemaphoreGive(thermalLock);
    delay(1);
  }
}

static void sendLidar() {
  int n = snprintf(line, sizeof line, "{\"k\":\"L\",\"hz\":%.1f,\"d\":[", lidar.degPerSec / 360.0f);
  for (int i = 0; i < 360; i++) n += snprintf(line + n, sizeof line - n, i ? ",%u" : "%u", scan.mm[i]);
  snprintf(line + n, sizeof line - n, "]}");
  Serial.println(line);
}

static void sendThermal() {
  static float sorted[768];
  memcpy(sorted, thermal, sizeof sorted);
  for (float& v : sorted) if (isnan(v)) v = -273;  // NaN would break the sort
  std::sort(sorted, sorted + 768);
  ambientC = sorted[384];
  int n = snprintf(line, sizeof line, "{\"k\":\"T\",\"lo\":%.1f,\"hi\":%.1f,\"amb\":%.1f,\"d\":[",
                   sorted[0], sorted[767], ambientC);
  for (int i = 0; i < 768; i++) {
    float v = isnan(thermal[i]) ? ambientC : thermal[i];
    n += snprintf(line + n, sizeof line - n, i ? ",%d" : "%d", (int)lroundf(v * 10));
  }
  snprintf(line + n, sizeof line - n, "]}");
  Serial.println(line);
}

static void sendRadarAndFusion() {
  const FusionParams p = {FUSE_AZ_WINDOW_DEG, FUSE_RANGE_WINDOW_MM, THERMAL_HFOV_DEG, WARM_ABOVE_AMBIENT_C};
  // A sensor that has gone quiet must not keep confirming targets with old data.
  const uint16_t* s = scanMs && millis() - scanMs < 500 ? scan.mm : nullptr;
  const float* th = thermalMs && millis() - thermalMs < 1500 ? thermal : nullptr;
  static char r[200], f[400];
  int a = snprintf(r, sizeof r, "{\"k\":\"R\",\"t\":["), b = snprintf(f, sizeof f, "{\"k\":\"F\",\"o\":[");
  bool first = true;
  for (RadarTarget t : radar.targets) {
    if (!t.valid) continue;
    t.x *= RADAR_X_SIGN;
    const char* sep = first ? "" : ",";
    a += snprintf(r + a, sizeof r - a, "%s[%d,%d,%d]", sep, t.x, t.y, t.cmps);
    FusedObject o = fuse(t, s, th, ambientC, p);
    char temp[12] = "null";
    if (!isnan(o.tempC)) snprintf(temp, sizeof temp, "%.1f", o.tempC);
    b += snprintf(f + b, sizeof f - b, "%s[%.0f,%.0f,%.0f,%s,%d,%d]", sep, o.x, o.y, o.cmps, temp, o.lidar, o.warm);
    first = false;
  }
  Serial.print(r); Serial.println("]}");
  Serial.print(f); Serial.println("]}");
}

void setup() {
  Serial.begin(HOST_BAUD);
  Serial1.setRxBufferSize(4096);  // must come before begin()
  Serial1.begin(230400, SERIAL_8N1, PIN_LIDAR_RX, -1);
  Serial2.setRxBufferSize(1024);
  Serial2.begin(256000, SERIAL_8N1, PIN_RADAR_RX, PIN_RADAR_TX);
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  thermalLock = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(thermalTask, "thermal", 16384, nullptr, 1, nullptr, 0);
}

void loop() {
  while (Serial1.available()) {
    if (!lidar.feed(Serial1.read())) continue;
    bool done = false;
    for (const LidarPoint& p : lidar.points) done |= scan.add(p, LIDAR_YAW_DEG, LIDAR_MIN_INTENSITY);
    if (done) { scanMs = millis(); sendLidar(); }
  }
  while (Serial2.available())
    if (radar.feed(Serial2.read())) sendRadarAndFusion();

  if (thermalSeq != thermalSeen) {
    xSemaphoreTake(thermalLock, portMAX_DELAY);
    memcpy(thermal, thermalShared, sizeof thermal);
    thermalSeen = thermalSeq;
    xSemaphoreGive(thermalLock);
    thermalMs = millis();
    sendThermal();
  }
  static uint32_t last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    Serial.printf("{\"k\":\"S\",\"lidar\":[%lu,%lu],\"radar\":[%lu,%lu],\"thermal\":[%lu,%lu]}\n",
                  (unsigned long)lidar.good, (unsigned long)lidar.bad, (unsigned long)radar.good,
                  (unsigned long)radar.bad, (unsigned long)thermalSeq, (unsigned long)thermalErrors);
  }
  delay(1);
}
