# KTech

`KTech` is a standalone ESP32 Arduino library for KTech CAN motors built directly on the ESP-IDF TWAI driver. It is designed to live in its own repository so a consumer project can install it with `lib_deps` instead of copying motor code into the application.

## Scope

- Native ESP32 TWAI transport based on `driver/twai.h`
- KTech motor protocol encoding and response parsing
- Shared `KTechBus` manager for multiple motors on one CAN bus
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
- `examples/MultiMotorSharedBus` shows two motors with different IDs and gear ratios sharing one CAN bus safely.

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

Important distinction:

- `AutoPollTaskConfig.intervalMs` controls how often the RTOS task wakes up and calls `poll()`.
- `MotorConfig.pollIntervals.*` controls how often `poll()` actually sends each status request on the CAN bus.

Example:

```cpp
KTech::MotorConfig motorConfig;
motorConfig.pollIntervals.status1Ms = 200;
motorConfig.pollIntervals.status2Ms = 200;
motorConfig.pollIntervals.singleTurnMs = 1000;
motorConfig.pollIntervals.multiTurnMs = 50;

KTech::AutoPollTaskConfig taskConfig;
taskConfig.intervalMs = 1;
```

In that setup, the background task runs every 1 ms, but the library still only sends:

- `ReadStatus1` every 200 ms
- `ReadStatus2` every 200 ms
- `ReadSingleTurnAngle` every 1000 ms
- `ReadMultiTurnAngle` every 50 ms

Use this mode when you want the library to own periodic RX/status polling. Keep using manual `poll()` when your application already has a task model and you want all scheduling to stay at the application layer.

See `examples/AutoPollMotorControl` for a complete sketch using this mode.

## Multiple Motors On One Bus

For more than one motor on the same CAN bus, use `KTechBus` as the shared bus owner.
It reads the TWAI RX queue once, dispatches frames to registered motors by CAN ID, and runs each motor's outgoing poll schedule without letting motor instances steal each other's frames.
The current bus manager supports up to 8 registered motors on the same `TwaiTransport`.

Single-motor usage can still call `motor.poll()` directly.
Multi-motor usage should call `bus.poll()` or `bus.startAutoPollingTask(...)` instead.

```cpp
#include <KTechBus.h>

KTech::TwaiTransport twai;
KTech::KTechBus bus;
KTech::KTechMotor motorA;
KTech::KTechMotor motorB;

void setup() {
  // Initialize TWAI and both motors first.
  bus.begin(twai);
  bus.registerMotor(motorA);
  bus.registerMotor(motorB);
}

void loop() {
  bus.poll();
}
```

If you want background polling for the shared bus, start the task on the bus rather than on each motor:

```cpp
KTech::AutoPollTaskConfig taskConfig;
taskConfig.intervalMs = 1;
taskConfig.stackSize = 4096;
taskConfig.priority = 1;

bus.startAutoPollingTask(taskConfig);
```

Registration rules for shared-bus mode:

- Call `motor.begin(...)` first for each motor, then `bus.begin(...)`, then `bus.registerMotor(...)`.
- All registered motors must use the same `TwaiTransport` instance.
- Do not start a per-motor auto-poll task before registering that motor to the bus.
- When a motor is registered to `KTechBus`, direct `motor.poll()` and per-motor `startAutoPollingTask()` are intentionally rejected to prevent shared-bus RX conflicts.

## Motor API Notes

- `moveToOutputAngleCentidegrees()` uses output-side centidegrees and a motor-shaft RPM limit.
- `setOutputSpeedRpm()` uses output-side RPM and applies the configured gear ratio internally.
- `getStatus()` returns the latest decoded telemetry snapshot.
- `MotorStatus::voltageCentivolts` stores the raw status voltage in centivolts, so divide by `100.0f` to get volts.
- `poll()` is still the core primitive. The RTOS helper task simply calls it automatically at a fixed interval.
- `AutoPollTaskConfig.intervalMs` is task frequency, not CAN request frequency.
- `startAutoPollingTask()` is optional and keeps compatibility with task-based designs like your current receiver implementation.

## Current Release State

This is the first standalone scaffold. Before publishing it as a public dependency, complete these checks on hardware:

- TWAI bring-up on the target ESP32 board
- periodic status polling and disconnect detection
- enable/disable and speed commands
- multi-turn position commands for the intended gear ratio
