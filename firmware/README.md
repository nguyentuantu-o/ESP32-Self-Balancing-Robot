# ESP32 Self-Balancing Robot

An educational two-wheel self-balancing robot built around an ESP32 and an MPU6050. The project is a practical way to study embedded timing, sensor fusion, feedback control, motor driving, PCB design, and 3D mechanical design.

## Learning Goals

- Implement a complementary filter to estimate the robot's roll angle from accelerometer and gyroscope data.
- Schedule a repeatable 100 Hz control loop using elapsed microseconds.
- Tune an inner balance PID loop until the robot can balance upright.
- Add an outer encoder-based position loop to reduce wheel drift and hold the robot near its armed position.
- Design a PCB for the power, sensor, motor-driver, and encoder connections.
- Design and iterate the chassis and mounts using 3D CAD and 3D printing.

## Control Architecture

The firmware uses two cascaded control loops:

1. **Inner balance loop:** The MPU6050 complementary filter estimates roll. The inner PID controller compares the estimated roll with the requested roll angle and drives both motors through the TB6612FNG. The inner gains can be changed live from the web tuner; values changed in the browser are not saved across reset.
2. **Outer position loop:** The firmware averages the left and right encoder counts to estimate forward or backward travel. It also estimates wheel velocity from count changes over the control-loop time step. The position controller adds a bounded correction to the inner loop's roll target. Its setpoint is reset to zero when the robot auto-arms, so the standing location at that time becomes the hold position.

The loop runs at 100 Hz (`SAMPLE_TIME_US = 10000`). It is scheduled with `micros()` in the main loop; it is not currently implemented as a hardware timer interrupt. The complementary filter uses `ALPHA = 0.98`.

## Bill of Materials

| ID / Part | Name | Quantity | Description |
|---|---|---:|---|
| ESP32 DevKit V1 | ESP32 development board | 1 | Main controller; 3.3 V logic |
| MPU6050 | 6-axis IMU module | 1 | Accelerometer and gyroscope over I2C |
| TB6612FNG | Dual H-bridge motor driver | 1 | Drives the two DC motors |
| MP1584 | Adjustable buck converter | 1 | Steps the battery voltage down for the logic supply; set and verify the output before connecting the ESP32 |
| 18650 Li-ion cells | 2-cell battery pack | 2 cells | 7.4 V nominal for a 2S pack; 8.4 V when fully charged. Use suitable 2S protection and charging hardware. |
| Electrolytic capacitor | Bulk supply capacitor | 1 | Specified as “100 mf”; verify the part marking. If the intended value is 100 µF, record it as 100 µF. |
| Ceramic capacitor | Bypass capacitor | 3 | 100 nF each |
| Geared DC motor with encoder | Drive motor | 2 | Exact motor and encoder model not recorded |
| Wheel | Drive wheel | 2 | 44 mm diameter |

The motors, wheels, and encoder details above describe the hardware needed by the firmware; their exact part numbers were not provided. Add connectors, switches, wiring, battery holder/protection, chassis hardware, and PCB-specific components to the BOM when their selections are finalized.

## Wiring Reference

Pin assignments are defined in `include/config.h`.

| Signal | ESP32 pin |
|---|---:|
| MPU6050 SDA | GPIO 21 |
| MPU6050 SCL | GPIO 22 |
| Left motor AIN1 / AIN2 / PWMA | GPIO 17 / 16 / 14 |
| Right motor BIN1 / BIN2 / PWMB | GPIO 5 / 18 / 33 |
| Left encoder A / B | GPIO 19 / 23 |
| Right encoder A / B | GPIO 32 / 27 |

Connect the motor supply to the TB6612FNG motor-voltage input and the regulated logic supply to the appropriate board inputs. Verify the exact module pin labels and voltage limits before powering the assembly. Keep motor current wiring separate from sensitive IMU wiring where practical, and share a common ground.

## Firmware Setup

1. Open this directory in VS Code with PlatformIO installed.
2. Set a private Wi-Fi AP name and password in `src/web_tune.cpp`. Do not commit personal Wi-Fi credentials.
3. Build and upload the `esp32doit-devkit-v1` PlatformIO environment.
4. Connect to the ESP32 access point. The web server address is printed to the serial monitor; it is normally `http://192.168.4.1/`.
5. Open the web page to adjust the **inner balance PID** and view live position-control telemetry.

The web tuner changes the inner PID gains in RAM only. The outer position-loop gains are constants near the top of `src/encoder.cpp`; rebuild and upload to change them.

## Tuning Workflow

Tune the loops in this order:

1. **Balance first:** Keep the outer position correction disabled or very small. Tune the inner loop until the robot can balance reliably near its upright angle.
2. **Hold position second:** Enable the encoder position loop with a small correction limit. Tune position response while watching position, velocity, correction, roll, target roll, and inner output on the web page.
3. **Test disturbances gradually:** Begin with gentle pushes in a safe area. Increase the position correction authority only after confirming that it returns toward the setpoint without growing oscillations.

Encoder position is currently measured in counts. With a 44 mm wheel and 700 counts per wheel revolution, one count is approximately 0.197 mm. This conversion is valid only if 700 is the measured count value for one complete wheel revolution, including any gearbox ratio.

## PID Tuning Tracker

This table records controller values visible in historical source commits. It is a source-history snapshot, not a complete log of every value tested through the web interface. Web-tuned inner gains are volatile and were not automatically written into Git commits.

| Date | Commit | Stage | Inner balance gains (Kp / Ki / Kd) | Outer position gains (Kp / Ki / Kd) | Result / Notes |
|---|---|---|---|---|---|
| 2026-10-12 | `cbdcdaa` | Initial PD balance controller | `7 / 0 / 1` | — | Initial proportional and gyro-rate derivative controller; gains marked as not yet tuned in source. |
| 2026-10-20 | `93e6430` | Inner-loop tuning milestone | `16 / 100 / 0.8` | — | Commit message: “can stand succesfully”. The web tuner was added for live inner-loop gain changes. |
| 2026-11-24 | `a6973e1`, `708269c` | Encoder-loop experiment and revert | `16 / 100 / 0.8` | Experimental; not retained by the revert | Encoder control and web telemetry were tried, then reverted. |
| 2026-12-18 | `2d5270d` | Encoder position hold and live telemetry | `16 / 100 / 0.8` | `0.1 / 0.0000004 / 1.0`, correction limit `±0.5°` | Added the outer position controller and web telemetry. These are the committed source values at that point; continue recording hardware-tested values in the table below. |

### Current Hardware Test Log

Add one row for each meaningful tuning change. Record the robot condition and observed behavior, not only the gain values.

| Date | Loop | Kp | Ki | Kd | Output / correction limit | Test and result |
|---|---|---:|---:|---:|---|---|
| — | — | — | — | — | — | Add your next test here |

## Serial Commands

| Command | Action |
|---|---|
| `x` | Disable the motors and cancel auto-arm |
| `s` | Enable auto-arm; the robot arms when it is within the allowed angle |
| `e` | Toggle encoder count monitoring while the motors are disabled |

## Safety Notes

- Secure the robot or keep it over a clear, soft test area during tuning.
- Keep hands clear of wheels and linkages when the motors are enabled.
- Be ready to send `x` through the serial monitor or disconnect motor power if the robot accelerates unexpectedly.
- Check battery polarity, cell protection, regulator output, and motor-driver wiring before powering the robot.
