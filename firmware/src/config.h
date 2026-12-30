// Pins and calibration. Everything you may need to change is in this file.
#pragma once

// ---- Pins (ESP32-S3-DevKitC-1) ----
constexpr int PIN_LIDAR_RX = 16;  // <- LD19 pin 1 (Tx)
constexpr int PIN_RADAR_RX = 18;  // <- LD2450 Tx
constexpr int PIN_RADAR_TX = 17;  // -> LD2450 Rx
constexpr int PIN_SDA = 8;        // MLX90640 SDA
constexpr int PIN_SCL = 9;        // MLX90640 SCL

constexpr unsigned long HOST_BAUD = 921600;

// ---- Alignment ----
// All sensors are converted to one frame: x = right, y = forward, in mm.
// Azimuth is degrees clockwise from forward, seen from above.
//
// CALIBRATE THESE ONCE. Stand 1.5 m in front, then step to the head's right,
// and change them until all three sensors agree in the viewer.
constexpr float LIDAR_YAW_DEG = 0.0f;   // added to the lidar's own angle: try 0, 90, 180, 270
constexpr int RADAR_X_SIGN = 1;         // set to -1 if the radar is mirrored left/right
constexpr bool THERMAL_FLIP_X = false;  // set true if the thermal image is mirrored

constexpr float THERMAL_HFOV_DEG = 110.0f;  // 110 for Adafruit 4469, 55 for 4407

// ---- Fusion ----
constexpr float FUSE_AZ_WINDOW_DEG = 8.0f;     // how far apart radar and lidar bearings may be
constexpr float FUSE_RANGE_WINDOW_MM = 500.0f; // how far apart their ranges may be
constexpr float WARM_ABOVE_AMBIENT_C = 3.0f;   // hotter than the scene median by this = warm
constexpr uint8_t LIDAR_MIN_INTENSITY = 15;    // drops weak, noisy returns
