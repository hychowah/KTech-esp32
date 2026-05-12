#include <Arduino.h>
#include <KTechMotor.h>

// RTOS auto-poll example.
// The library owns a background FreeRTOS task that calls motor.poll().

namespace {

constexpr int kCanTxPin = 6;
constexpr int kCanRxPin = 5;
constexpr uint32_t kStatusPrintIntervalMs = 1000;
constexpr uint32_t kMoveDelayMs = 3000;

KTech::TwaiTransport twaiTransport;
KTech::KTechMotor motor;

const char* resultToString(KTech::Result result) {
    switch (result) {
        case KTech::Result::Ok:
            return "Ok";
        case KTech::Result::InvalidConfig:
            return "InvalidConfig";
        case KTech::Result::NotInitialized:
            return "NotInitialized";
        case KTech::Result::InvalidArgument:
            return "InvalidArgument";
        case KTech::Result::TransportError:
            return "TransportError";
        case KTech::Result::DriverError:
            return "DriverError";
        case KTech::Result::Timeout:
            return "Timeout";
        default:
            return "Unknown";
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(1000);

    KTech::TwaiConfig twaiConfig;
    twaiConfig.txPin = kCanTxPin;
    twaiConfig.rxPin = kCanRxPin;
    twaiConfig.bitrate = 1000000;

    if (!twaiTransport.begin(twaiConfig)) {
        Serial.println("Failed to initialize TWAI transport");
        return;
    }

    KTech::MotorConfig motorConfig;
    motorConfig.motorId = 1;
    motorConfig.gearRatio = 36;
    motorConfig.defaultPositionMotorRpm = 1200;
    motorConfig.speedControlLimitOutputRpm = 100;
    motorConfig.pollIntervals.status1Ms = 200;
    motorConfig.pollIntervals.status2Ms = 200;
    motorConfig.pollIntervals.singleTurnMs = 1000;
    motorConfig.pollIntervals.multiTurnMs = 50;

    const KTech::Result beginResult = motor.begin(motorConfig, twaiTransport);
    if (beginResult != KTech::Result::Ok) {
        Serial.printf("Motor init failed: %s\n", resultToString(beginResult));
        return;
    }

    KTech::AutoPollTaskConfig taskConfig;
    // Task wake interval: how often the background task calls motor.poll().
    // This is separate from motorConfig.pollIntervals above.
    taskConfig.intervalMs = 1;
    taskConfig.stackSize = 4096;
    taskConfig.priority = 1;

    const KTech::Result taskResult = motor.startAutoPollingTask(taskConfig);
    Serial.printf("Auto poll task result: %s\n", resultToString(taskResult));

    const KTech::Result enableResult = motor.enable();
    Serial.printf("Enable result: %s\n", resultToString(enableResult));
}

void loop() {
    static uint32_t lastStatusPrintMs = 0;
    static bool moveIssued = false;

    const uint32_t nowMs = millis();
    if (!moveIssued && nowMs >= kMoveDelayMs) {
        moveIssued = true;
        const KTech::Result moveResult = motor.moveToOutputAngleCentidegrees(18000, 1200);
        Serial.printf("Move result: %s\n", resultToString(moveResult));
    }

    if (nowMs - lastStatusPrintMs >= kStatusPrintIntervalMs) {
        lastStatusPrintMs = nowMs;
        const KTech::MotorStatus status = motor.getStatus();
        Serial.printf(
            "autopoll=%s connected=%s enabled=%s angle=%lld cdeg rpm=%ld temp=%dC error=%u\n",
            motor.isAutoPollingTaskRunning() ? "yes" : "no",
            status.connected ? "yes" : "no",
            status.enabled ? "yes" : "no",
            status.multiTurnAngleCentidegrees,
            static_cast<long>(status.rpm),
            static_cast<int>(status.temperatureCelsius),
            static_cast<unsigned>(status.errorState));
    }

    delay(5);
}