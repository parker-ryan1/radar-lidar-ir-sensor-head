# Radar + lidar + thermal IR sensor head

![The sensor head](images/sensor-head.png)

Three sensors, one ESP32-S3, one USB cable. The firmware tracks up to three moving people or objects,
corrects their range with the lidar, and adds a temperature from the thermal array.

3D model: https://claude.ai/artifact/Jbp1KBav8hD1QWM1vPHRT8

## Parts

| Part | Job | View |
|---|---|---|
| LDROBOT LD19 (also sold as D300) | 2D lidar | 360 deg, 0.02 to 12 m |
| Hi-Link HLK-LD2450 | 24 GHz radar | +/-60 deg, to 6 m, moving targets |
| Adafruit 4469 (MLX90640, 110 deg) | 32 x 24 thermal IR array | 110 x 70 deg |
| ESP32-S3-DevKitC-1 | controller | |

## Wiring (unplug USB first)

| From | To ESP32-S3 |
|---|---|
| Lidar 1 Tx | GPIO16 |
| Lidar 2 PWM | GND (the manual requires this for its built-in 10 Hz speed control) |
| Lidar 3 GND | GND |
| Lidar 4 P5V | 5V |
| Radar 5V / GND | 5V / GND |
| Radar Tx | GPIO18 |
| Radar Rx | GPIO17 |
| Thermal VIN / GND | 3V3 / GND |
| Thermal SDA / SCL | GPIO8 / GPIO9 |

The lidar draws about 180 mA and the radar needs a supply good for 200 mA, plus the ESP32. Use a USB port
or charger rated 1 A or more. The lidar needs at least 4.5 V: measure it at its plug while running.

## Flash

Install [PlatformIO](https://platformio.org), then in `firmware/`: `pio run -t upload`.
Use the DevKitC port marked UART, for flashing and for the viewer.

## View

    python -m http.server 8123 --bind 127.0.0.1 --directory viewer

Open http://localhost:8123 in Chrome or Edge. **Run demo** needs no hardware.
**Connect sensor head** reads the real one. Close any serial monitor first.

## Calibrate once (`firmware/src/config.h`)

1. Stand 1.5 m straight in front. If the lidar shows you elsewhere, set `LIDAR_YAW_DEG` to 90, 180 or 270.
   Mounted as in the model, the arrow on the lidar points to the head's right, so 90 is the first value to try.
   The maker's drawings are ambiguous about which side of the LD19 is zero, so check it.
2. Step to the head's own right. If the radar goes left, set `RADAR_X_SIGN` to -1.
   If the thermal image goes left, set `THERMAL_FLIP_X` to true.

## Limits

- The lidar sees one flat slice at its own height. The radar and thermal array see above and below it.
- The radar loses people who stay perfectly still.
- Resin blocks thermal IR, so the thermal port must stay open. Never cover it with plastic or glass.
- Do not paint the radar window with metallic paint.
- This is a hobby sensor. Do not use it as a safety device, alone or in a machine.

## Test

In `test/`: `g++ -std=gnu++17 -Wall -Wextra test_sensors.cpp -o t && ./t`
The parsers are checked against the worked examples in both makers' manuals.

## Sources

- LD19 manual V2.3: https://elecrow.com/download/product/SLD06360F/LD19_Development%20Manual_V2.3.pdf
- LD19 dimensions: https://www.waveshare.com/wiki/DTOF_LIDAR_LD19
- LD2450 manual V1.00: https://www.elemon.com.ar/images/productos/hojas-de-datos/radar-modulos/hlk-ld2450.pdf
- MLX90640 board: https://learn.adafruit.com/adafruit-mlx90640-ir-thermal-camera/downloads
- ESP32-S3-DevKitC-1 pins: https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s3/esp32-s3-devkitc-1/user_guide_v1.1.html

## About this copy

Design only: nothing has been built or tested. Have someone qualified check the design before you build or use it.

The claude.ai design link above is private to the owner. The same design is in `3d-builds/` as plain text (Partdown), and in `sensor-head.step` for any CAD program.

## Licence

No licence has been chosen yet. You can view this, but copying or reusing it needs the owner's permission.
