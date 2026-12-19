# Octavia

**PCB Cupid Hardware Hackathon 4.0 · KCT Coimbatore** (Track: Retrofit and Revive, Predictive Maintenance for Industrial Machinery)

Octavia is a compact retrofit module for industrial motors and shop-floor machinery, such as CNC spindles, pumps, conveyors and PCB production equipment. It also fits any other rotating equipment. It tracks the machine's vibration and magnetic-field signature, and an ML model classifies that signature to spot faults like bearing wear, poor lubrication or misalignment, then warns before they turn into breakdowns. We tested it on fans.

## Reason for making this

CNC machines, PCB manufacturing lines and other rotating equipment rarely fail all at once. A worn bearing, a dry joint, a misaligned shaft or a tired motor first shows up as a small change in how the machine vibrates. It also changes the magnetic field around the motor and the heat it gives off. Most machines already on factory floors have no sensors to notice this. Teams are left choosing between fixed-interval servicing, which wastes parts and downtime on healthy machines, and fixing things after they break, which costs far more.

Octavia is a low-cost retrofit for that gap. It mounts on an existing machine without rewiring or modifying it. A neural network trained on the machine's own vibration and magnetic data learns what each normal operating state looks like. When the live signature stops matching, Octavia raises an early maintenance alert, before the fault becomes a breakdown. Industrial motors on the shop floor are the main target. We tested on fans because a fan is a small rotating machine with a motor and bearings, and wear and lubrication faults show up in its signature the same way.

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
| Octagonal enclosure | Housing: 3D-printed or laser-cut 3 mm acrylic | see `3D/octagon_enclosure/` | |

## Code locations

| Path | Contents |
|------|----------|
| `firmware/HH_Predictive_Maintenance_v5/HH_Predictive_Maintenance_v5.ino` | Firmware (Arduino, ESP32-C6) |
| `firmware/HH_Predictive_Maintenance_v5/OctaviaUI.eez-project` | OLED UI design (EEZ Studio, LVGL 9, Flow) |
| `firmware/HH_Predictive_Maintenance_v5/src/ui/` | Code generated from the EEZ project (compiled with the sketch) |
| `firmware/HH_Predictive_Maintenance_v5/secrets.h.example` | WiFi / UDP target template (copy to `secrets.h`) |
| `firmware/HH_Predictive_Maintenance_v5/hh_telemetry_viewer_*_layout.txt` | Telemetry Viewer dashboards (serial and UDP) |
| `PCB/Octavia/Octavia/Octavia.kicad_pro` | KiCad schematic and PCB |
| `PCB/Octavia/Octavia/Export/OctaviaPCB/` | Gerbers and drill files for fabrication |
| `PCB/Octavia/Octavia/output.step`, `output.stl` | 3D model of the board |
| `PCB/Octavia/imports/` | Third-party symbols and footprints (OLED modules) |
| `3D/octagon_enclosure/enclosure_source.py` | CadQuery script that generates every enclosure file below |
| `3D/octagon_enclosure/base_3dprint.stl`, `lid_3dprint.stl` | 3D-print enclosure (base + lid) |
| `3D/octagon_enclosure/enclosure_3d_assembly.step` | Assembled enclosure for CAD |
| `3D/octagon_enclosure/lasercut_3mm_acrylic.dxf`, `.svg` | Laser-cut version, 3 mm acrylic (red = cut, blue = engrave) |
| `docs/ml-pipeline.png` | ML training pipeline |
| `docs/gallery/` | Build, test and Edge Impulse screenshots |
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

**Display.** The SSD1306 is driven by [LVGL 9](https://lvgl.io/).
- **Rendering:** LVGL draws in 1-bit colour (`LV_COLOR_FORMAT_I1`). The flush callback converts each frame to the SSD1306's column layout with `lv_draw_i1_convert_to_vtiled` and sends it over I2C.
- **UI:** it comes from [EEZ Studio](https://www.envox.eu/studio/).
  - **Source:** `OctaviaUI.eez-project` is a 128 × 64 Flow project. It builds into `src/ui/`, which Arduino compiles with the sketch, so re-exporting from EEZ is all it takes.
  - **Startup and refresh:** the firmware calls `ui_init()` at boot. Each pass through `loop()` it calls `ui_tick()` and `lv_timer_handler()`.
  - **Values:** every 500 ms the firmware writes four Flow global variables:

    | Variable | Value |
    |---|---|
    | `fan_state` | `"on"` / `"off"`, from vibration (`FAN_ON_DEVIATION_MPS2`) |
    | `hw_state` | `"ok"` if the MPU6050, QMC6309 and DS18B20 all respond, else `"err"` |
    | `temp_val` | DS18B20 temperature in °C |
    | `mag_magnetometer` | Magnetic field magnitude in µT (hard-iron corrected) |

  - **Placeholder:** without `src/ui/`, the sketch still builds and shows a placeholder.

**Telemetry.** The sketch sends a CSV row at 10 Hz. Columns are `ax, ay, az, gx, gy, gz, heading, tempC, magX, magY, magZ, validMask`. Rows go out over USB serial (115200 baud) and, with `UDP_ENABLED = true`, over WiFi UDP to port 8080 on every address in `UDP_HOSTS` (`secrets.h`), e.g. a LAN PC and a public IP or relay. In [Telemetry Viewer](https://github.com/farrellf/TelemetryViewer), load the matching layout file.

**Enclosure.** It's an octagon sized to the PCB, generated from `enclosure_source.py` in two variants.
- **3D print:** a base and a lid.
  - **Base:** 2 mm walls, standoffs for the PCB, a USB slot, wire slots in the four diagonal walls, and two mounting ears (4.3 mm holes) for fixing it to the machine.
  - **Lid:** an OLED window with a chamfered bezel, a buzzer grille, a hole for the RGB LED, and an engraved vibration waveform.
- **Laser cut:** the same layout from one 208 × 185 mm sheet of 3 mm acrylic, with 0.15 mm kerf compensation.
  - **Pieces:** top and bottom plates, eight tabbed wall panels (USB, wire-slot and plain), and 28 standoff washers.
  - **Assembly:** the wall panels slot into the plates.

### Build and flash

1. Install the libraries: Adafruit Unified Sensor, OneWire, DallasTemperature, LVGL 9 (with `lv_conf.h`, `LV_DRAW_SW_SUPPORT_I1 1`), PCBCUPID_QMC6309.
2. Copy `secrets.h.example` to `secrets.h` and fill in your SSID, password and the receiver IPs in `UDP_HOSTS`. To use serial only, set `UDP_ENABLED = false`.
3. To change the OLED UI, edit `OctaviaUI.eez-project` in EEZ Studio and build it. The output goes to `src/ui/`.
4. Select the ESP32-C6 board, set **Partition Scheme → No OTA (2MB APP/2MB SPIFFS)**, and flash `HH_Predictive_Maintenance_v5.ino`. LVGL makes the sketch too big for the default 1.2 MB app partition.

## Training process

![ML pipeline](docs/ml-pipeline.png)

The model was built in [Edge Impulse](https://edgeimpulse.com/).

**Data**
- **Acquire:** the accelerometer, gyroscope and magnetometer (9 axes) were sampled at 200 Hz while the fan ran. That gave 46 min 30 s of data in total.
- **Label:** each recording is tagged with the fan's state: `off`, `speed1`, `speed2` or `speed3`.
- **Split:** the data was divided into training and test sets: 3975 windows for training and 954 windows for testing.

**Model**
- **Features:** spectral analysis on 4-second windows, after a 6th-order high-pass filter at 3 Hz. The filter removes gravity and slow drift, so the features capture the vibration spectrum of each axis.
- **Train:** a neural-network classifier on the spectral features.
- **Validate:** 20% of the training data was held out for validation.
  - float32 model: 100% validation accuracy.
  - int8-quantized model: 99.7% validation accuracy, 0.01 loss.

**Evaluate**
- **Test:** on unseen test recordings, all four classes were classified correctly (100% accuracy, F1 = 1.00).
- **Live check:** live classification ran on the real fan. A `speed3` recording was classified as `speed3` with 0.96 to 0.99 confidence across its windows.

The int8 model is 37.2 KB of flash and 35.2 KB of RAM, and inference takes about 113 ms. Those are Edge Impulse's estimates for its Cortex-M4F reference target, so it fits comfortably on a microcontroller.

## Screenshots

### System flow

```mermaid
flowchart LR
    subgraph Sensors["Sensors on the machine"]
        MPU["MPU6050<br/>accel + gyro"]
        QMC["QMC6309<br/>magnetometer"]
        DS["DS18B20<br/>temperature"]
    end
    MPU --> MCU
    QMC --> MCU
    DS --> MCU
    MCU["GLYPH C6<br/>ESP32-C6"]

    subgraph Train["Training (Edge Impulse)"]
        ACQ["Acquire<br/>9 axes @ 200 Hz"] --> LAB["Label<br/>off / speed1-3"] --> FEAT["Spectral features<br/>4 s windows, 3 Hz HPF"] --> NN["Neural network<br/>int8, 99.7% val"]
    end
    MCU -- "recordings" --> ACQ

    subgraph Run["Running on the machine"]
        CLS{"State matches<br/>normal?"}
        OK["Green LED<br/>OLED UI"]
        ALERT["Red LED + buzzer<br/>OLED UI"]
        CLS -- yes --> OK
        CLS -- no --> ALERT
    end
    NN -- "deployed model" --> CLS
    MCU -- "live window" --> CLS
    MCU -- "CSV over serial / UDP" --> TV["Telemetry Viewer"]
```

### Hardware and testing

| PCB | Octavia, assembled | Octavia, lid open |
|---|---|---|
| ![PCB](docs/gallery/pcb.jpg) | ![Octavia assembled](docs/gallery/octavia-assembled.jpg) | ![Octavia lid open](docs/gallery/octavia-open.jpg) |

| Enclosure 3D render: assembled, base, lid (as printed) | Laser-cut layout (3 mm acrylic) |
|---|---|
| ![Enclosure 3D render](3D/3d_preview.png) | ![Laser-cut layout](3D/laser_preview.png) |

| Octavia mounted on the test fan | Test bench |
|---|---|
| ![Fan mounted](docs/gallery/fan-mounted.jpg) | ![Test bench](docs/gallery/test-bench.jpg) |

### Model data collection and training

| Data collection (46 min 30 s, 81/19 split) | Spectral features |
|---|---|
| ![Data acquisition](docs/gallery/ei-data-acquisition.jpg) | ![Spectral features](docs/gallery/ei-spectral-features.jpg) |

| Training graphs | Test results (100%) |
|---|---|
| ![Training graphs](docs/gallery/ei-training-graphs.jpg) | ![Test results](docs/gallery/ei-test-results.jpg) |

### Model outputs

| Live: fan off, classified `off` | Live: fan at speed 3, classified `speed3` |
|---|---|
| ![Live off](docs/gallery/ei-live-off.jpg) | ![Live speed3](docs/gallery/ei-live-speed3.jpg) |

### Telemetry Viewer

<!-- TODO (team): save a screenshot as docs/gallery/telemetry-viewer.png and uncomment the next line -->
<!-- ![Telemetry Viewer dashboard](docs/gallery/telemetry-viewer.png) -->

Live dashboard in [Telemetry Viewer](https://github.com/farrellf/TelemetryViewer), streaming Octavia's CSV at 10 Hz. Each chart shows the last 100 samples (10 s):

| Chart | Datasets |
|---|---|
| Acceleration | AccelX, AccelY, AccelZ |
| Gyroscope | GyroX, GyroY, GyroZ |
| Temperature | Temp (DS18B20) |
| Heading | Heading (QMC6309, filtered) |
| Magnetic field | MagX, MagY, MagZ |

To reproduce it, open Telemetry Viewer and import the layout that matches how the board is connected:
- `hh_telemetry_viewer_serial_layout.txt` for USB serial, at 115200 baud.
- `hh_telemetry_viewer_udp_layout.txt` for WiFi, over UDP port 8080.

Both files are in `firmware/HH_Predictive_Maintenance_v5/`.

## Team video

[Watch the Octavia team video on Google Drive](https://drive.google.com/file/d/1EEWpMUiIL98RLacNqIiDL0lrAtKjaHKi/view?usp=sharing)

## Releases

- `v2.0.1`: serial-only firmware (common-anode LED fix on `v2.0.0`)
- `v3.0.1`: UDP telemetry firmware (common-anode LED fix on `v3.0.0`)
- `v3.0.2`: `v3.0.1` with UDP telemetry to multiple hosts (`UDP_HOSTS`)
- `v4.0.0`: serial and UDP in one sketch (`UDP_ENABLED` switch), Adafruit SSD1306 pages on the OLED
- `v4.0.1`: `v4.0.0` with UDP telemetry to multiple hosts (`UDP_HOSTS`)
- `v5.0.0`: v4 with the OLED driven by LVGL and an EEZ Studio (Flow) UI
- `v5.0.1`: v5.0.0 with the unscii 16 font on the OLED UI
- `v5.0.2`: v5 with grayscale OLED rendering (fixes missing/thin pixels), unscii 8 font and `UDP_HOSTS`
- `v5.0.3`: `v5.0.2` with the temperature label moved to its EEZ project position (no longer clipped)
- `main`: latest development, currently the same as `v5.0.3`
