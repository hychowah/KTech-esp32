# KTech

`KTech` is a standalone ESP32 Arduino library for KTech CAN motors built directly on the ESP-IDF TWAI driver. It is designed to live in its own repository so a consumer project can install it with `lib_deps` instead of copying motor code into the application.

## Scope

- Native ESP32 TWAI transport based on `driver/twai.h`
- KTech motor protocol encoding and response parsing
- Explicit motor configuration and status snapshots
- Non-blocking `poll()` loop for periodic status requests and inbound frame processing
- Optional FreeRTOS auto-polling task layered on top of `poll()`

What stays outside this library by default:

- Valve-specific homing logic
- Percentage-to-angle conversion for a particular mechanism
- Full application orchestration, UI policy, ESP-NOW, and other device-specific coordination

The library now also offers an optional RTOS helper task for teams that want the old "motor owns its own polling loop" behavior. It is optional so the library still works in simple `loop()`-driven sketches and in systems where the application wants to own scheduling itself.

## Repository Layout

```text
KTech/
  include/
  src/
  examples/
  library.json
  README.md
```

## Examples

- `examples/BasicMotorControl` shows the simplest manual `poll()` integration.
- `examples/AutoPollMotorControl` shows the optional FreeRTOS auto-polling task.

## Install From PlatformIO

Once this folder is published as its own Git repository, a consumer project can add it directly to `platformio.ini`:

```ini
lib_deps =
  https://github.com/hychowah/KTech-esp32.git#main
```

If you later publish to the PlatformIO registry, replace the Git URL with the package reference.

## Minimal Usage

```cpp
#include <Arduino.h>
#include <KTechMotor.h>

KTech::TwaiTransport twai;
KTech::KTechMotor motor;

void setup() {
    KTech::TwaiConfig twaiConfig;
    twaiConfig.txPin = 6;
    twaiConfig.rxPin = 5;
    twaiConfig.bitrate = 1000000;

    if (!twai.begin(twaiConfig)) {
        return;
    }

    KTech::MotorConfig motorConfig;
    motorConfig.motorId = 1;
    motorConfig.gearRatio = 36;
    motorConfig.defaultPositionMotorRpm = 1200;
    motorConfig.speedControlLimitOutputRpm = 100;

    if (motor.begin(motorConfig, twai) != KTech::Result::Ok) {
        return;
    }

    motor.enable();
}

void loop() {
  motor.poll();
}
```

## Optional RTOS Auto-Polling

If you prefer the polling model you used in the receiver project, start the built-in FreeRTOS task after `begin()`:

```cpp
KTech::AutoPollTaskConfig taskConfig;
taskConfig.intervalMs = 1;
taskConfig.stackSize = 4096;
taskConfig.priority = 1;

motor.startAutoPollingTask(taskConfig);
```

Use this mode when you want the library to own periodic RX/status polling. Keep using manual `poll()` when your application already has a task model and you want all scheduling to stay at the application layer.

See `examples/AutoPollMotorControl` for a complete sketch using this mode.

## Motor API Notes

- `moveToOutputAngleCentidegrees()` uses output-side centidegrees and a motor-shaft RPM limit.
- `setOutputSpeedRpm()` uses output-side RPM and applies the configured gear ratio internally.
- `getStatus()` returns the latest decoded telemetry snapshot.
- `MotorStatus::voltageCentivolts` stores the raw status voltage in centivolts, so divide by `100.0f` to get volts.
- `poll()` is still the core primitive. The RTOS helper task simply calls it automatically at a fixed interval.
- `startAutoPollingTask()` is optional and keeps compatibility with task-based designs like your current receiver implementation.

## Current Release State

This is the first standalone scaffold. Before publishing it as a public dependency, complete these checks on hardware:

- TWAI bring-up on the target ESP32 board
- periodic status polling and disconnect detection
- enable/disable and speed commands
- multi-turn position commands for the intended gear ratio
