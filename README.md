# Octavia

**PCB Cupid Hardware Hackathon 4.0 · KCT Coimbatore** (Track: Retrofit and Revive, Predictive Maintenance for Industrial Machinery)

Octavia is a compact module that tracks a machine's vibration and magnetic-field signature to catch changes like bearing wear or poor lubrication, demonstrated here on a fan.

## Reason for making this

CNC machines, PCB manufacturing lines and other rotating equipment rarely fail all at once. A worn bearing, a dry joint, a misaligned shaft or a tired motor first shows up as a small change in how the machine vibrates. It also changes the magnetic field around the motor and the heat it gives off. Most machines already on factory floors have no sensors to notice this. Teams are left choosing between fixed-interval servicing, which wastes parts and downtime on healthy machines, and fixing things after they break, which costs far more.

Octavia is a low-cost retrofit for that gap. It mounts on an existing machine without rewiring or modifying it. It first learns what the machine's normal vibration and magnetic signature look like. It then flags a gradual drift away from that baseline as an early maintenance alert, before the drift becomes a breakdown. We demonstrate it on a fan: a small rotating machine with a motor and bearings, where wear and lubrication faults show up the same way.

## Hardware used

| Part | Purpose | Interface / pin(s) | Reference |
|------|---------|--------------------|-----------|
| PCB Cupid GLYPH C6 (ESP32-C6) | Main controller, WiFi | n/a | |
| MPU6050 (6-axis, 0x68 / 0x69) | Accelerometer + gyroscope (vibration) | I2C: SDA 4, SCL 5 | [Register map](https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf) |
| QMC6309 | 3-axis magnetometer (magnetic signature, heading) | I2C: SDA 4, SCL 5 | [PCB Cupid docs](https://learn.pcbcupid.com/documentation/modules/g-sense/qmc6309-magnetometer) |
| DS18B20 | Temperature probe | OneWire: pin 14 | [Datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/ds18b20.pdf), [ESP32 example](https://github.com/DavidAntliff/esp32-ds18b20-example) |
| SSD1306 0.96" OLED (0x3C / 0x3D) | Local display | I2C: SDA 4, SCL 5 | [SSD1306 datasheet](https://cdn-shop.adafruit.com/datasheets/SSD1306.pdf) |
| RGB LED (common anode) | Status: green normal, red alarm | PWM: R 18, G 19, B 20 | |
| Buzzer | Audible alarm | pin 21 | |
| Custom PCB | Carrier board for the modules above | KiCad, see below | |
| 3D-printed enclosure | Housing | see `3D/` | |

## Code locations

| Path | Contents |
|------|----------|
| `firmware/HH_Predictive_Maintenance_v4/HH_Predictive_Maintenance_v4.ino` | Firmware (Arduino, ESP32-C6) |
| `firmware/HH_Predictive_Maintenance_v4/secrets.h.example` | WiFi / UDP target template (copy to `secrets.h`) |
| `firmware/HH_Predictive_Maintenance_v4/hh_telemetry_viewer_*_layout.txt` | Telemetry Viewer dashboards (serial and UDP) |
| `PCB/Octavia/Octavia/Octavia.kicad_pro` | KiCad schematic and PCB |
| `PCB/Octavia/Octavia/Export/OctaviaPCB/` | Gerbers and drill files for fabrication |
| `PCB/Octavia/Octavia/output.step`, `output.stl` | 3D model of the board |
| `PCB/Octavia/imports/` | Third-party symbols and footprints (OLED modules) |
| `3D/`, `docs/`, `PCB/*.jpeg` | Photos |

## Implementation details

**Sensing.** The firmware is non-blocking: each sensor has its own service function, called from `loop()` at its own rate:
- MPU6050 every 100 ms
- QMC6309 every 200 ms
- DS18B20 once per second, with a 750 ms conversion

**Vibration.** The sketch computes acceleration magnitude `|a|` from the MPU6050. Deviation is `| |a| - 9.81 m/s² |`. A deviation of `MPU_ACCEL_DEVIATION_MPS2` (default 3.0 m/s²) or more raises the vibration alarm.

**Temperature.** The DS18B20 reads at 12-bit resolution. `TEMP_WARNING_C` (default 60 °C) or above raises the temperature alarm.

**Heading.** The QMC6309 raw X/Y values are corrected with the hard-iron offsets and magnetic declination. They are then smoothed with an exponential filter (α = 0.2).

**Alarms.** Either alarm turns the RGB LED red and pulses the buzzer (200 ms on per second). Otherwise the LED stays green. Each alarm can be disabled with `ENABLE_TEMP_ALARM` / `ENABLE_MPU_ALARM`.

**Fault tolerance.** On boot, the OLED and MPU are found by probing their possible I2C addresses. A sensor that fails 3 reads in a row (`MAX_CONSECUTIVE_FAILS`) is disabled, and the rest keep running. The CSV carries a validity bitmask, so the viewer can tell a missing sensor from a real zero.

**Display.** The OLED rotates three pages every 10 s:
1. Environment: temperature, heading
2. MPU6050: accel and gyro
3. Alert status

**Telemetry.** The sketch sends a CSV row at 10 Hz. Columns are `ax, ay, az, gx, gy, gz, heading, tempC, magX, magY, magZ, validMask`. Rows go out over USB serial (115200 baud) and, with `UDP_ENABLED = true`, over WiFi UDP to port 8080 on the PC set in `secrets.h`. In [Telemetry Viewer](https://github.com/farrellf/TelemetryViewer), load the matching layout file.

### Build and flash

1. Install the libraries: Adafruit GFX, Adafruit SSD1306, Adafruit Unified Sensor, OneWire, DallasTemperature, LVGL, PCBCUPID_QMC6309.
2. Copy `secrets.h.example` to `secrets.h` and fill in your SSID, password and PC IP. To use serial only, set `UDP_ENABLED = false`.
3. Select the ESP32-C6 board and flash `HH_Predictive_Maintenance_v4.ino`.

## Training process

<!-- TODO (team) -->

## Screenshots

| PCB | Enclosure | ESP32-C6 |
|-----|-----------|----------|
| ![PCB](PCB/WhatsApp%20Image%202026-12-17%20at%2017.54.53.jpeg) | ![3D print](3D/3dprint.jpeg) | ![ESP32-C6](docs/esp32-c6.jpeg) |

![PCB](PCB/WhatsApp%20Image%202026-12-17%20at%2017.54.53%20(1).jpeg)
![PCB](PCB/WhatsApp%20Image%202026-12-17%20at%2018.16.09.jpeg)

> TODO (team): add a Telemetry Viewer screenshot and photos of the OLED pages.

## Team video

> TODO (team): add the video link here.

## Releases

- `v2.0.1`: serial-only firmware (common-anode LED fix on `v2.0.0`)
- `v3.0.1`: UDP telemetry firmware (common-anode LED fix on `v3.0.0`)
- `main`: v4, both modes in one sketch (`UDP_ENABLED` switch)
