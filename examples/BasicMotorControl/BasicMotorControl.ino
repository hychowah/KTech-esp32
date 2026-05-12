#include <Arduino.h>
#include <KTechMotor.h>

// Manual polling example.
// The application owns scheduling and calls motor.poll() from loop().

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

    const KTech::Result beginResult = motor.begin(motorConfig, twaiTransport);
    if (beginResult != KTech::Result::Ok) {
        Serial.printf("Motor init failed: %s\n", resultToString(beginResult));
        return;
    }

    const KTech::Result enableResult = motor.enable();
    Serial.printf("Enable result: %s\n", resultToString(enableResult));
}

void loop() {
    static uint32_t lastStatusPrintMs = 0;
    static bool moveIssued = false;

    const KTech::Result pollResult = motor.poll();
    if (pollResult != KTech::Result::Ok) {
        Serial.printf("poll() returned %s\n", resultToString(pollResult));
    }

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
            "connected=%s enabled=%s angle=%lld cdeg rpm=%ld temp=%dC error=%u\n",
            status.connected ? "yes" : "no",
            status.enabled ? "yes" : "no",
            status.multiTurnAngleCentidegrees,
            static_cast<long>(status.rpm),
            static_cast<int>(status.temperatureCelsius),
            static_cast<unsigned>(status.errorState));
    }

    delay(5);
}