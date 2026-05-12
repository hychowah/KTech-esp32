#include <Arduino.h>
#include <KTechBus.h>

namespace {

constexpr int kCanTxPin = 6;
constexpr int kCanRxPin = 5;
constexpr uint32_t kStatusPrintIntervalMs = 1000;

KTech::TwaiTransport twaiTransport;
KTech::KTechBus bus;
KTech::KTechMotor paintMotor;
KTech::KTechMotor valveMotor;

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

    KTech::MotorConfig paintMotorConfig;
    paintMotorConfig.motorId = 1;
    paintMotorConfig.gearRatio = 36;
    paintMotorConfig.defaultPositionMotorRpm = 1200;
    paintMotorConfig.speedControlLimitOutputRpm = 100;

    KTech::MotorConfig valveMotorConfig;
    valveMotorConfig.motorId = 2;
    valveMotorConfig.gearRatio = 100;
    valveMotorConfig.defaultPositionMotorRpm = 800;
    valveMotorConfig.speedControlLimitOutputRpm = 60;

    Serial.printf("paint motor begin: %s\n", resultToString(paintMotor.begin(paintMotorConfig, twaiTransport)));
    Serial.printf("valve motor begin: %s\n", resultToString(valveMotor.begin(valveMotorConfig, twaiTransport)));
    Serial.printf("bus begin: %s\n", resultToString(bus.begin(twaiTransport)));
    Serial.printf("register paint motor: %s\n", resultToString(bus.registerMotor(paintMotor)));
    Serial.printf("register valve motor: %s\n", resultToString(bus.registerMotor(valveMotor)));

    Serial.printf("paint enable: %s\n", resultToString(paintMotor.enable()));
    Serial.printf("valve enable: %s\n", resultToString(valveMotor.enable()));
}

void loop() {
    static uint32_t lastStatusPrintMs = 0;

    const KTech::Result pollResult = bus.poll();
    if (pollResult != KTech::Result::Ok) {
        Serial.printf("bus.poll() returned %s\n", resultToString(pollResult));
    }

    const uint32_t nowMs = millis();
    if (nowMs - lastStatusPrintMs >= kStatusPrintIntervalMs) {
        lastStatusPrintMs = nowMs;

        const KTech::MotorStatus paintStatus = paintMotor.getStatus();
        const KTech::MotorStatus valveStatus = valveMotor.getStatus();

        Serial.printf(
            "paint[id=1 gear=36] connected=%s rpm=%ld angle=%lld cdeg\n",
            paintStatus.connected ? "yes" : "no",
            static_cast<long>(paintStatus.rpm),
            paintStatus.multiTurnAngleCentidegrees);
        Serial.printf(
            "valve[id=2 gear=100] connected=%s rpm=%ld angle=%lld cdeg\n",
            valveStatus.connected ? "yes" : "no",
            static_cast<long>(valveStatus.rpm),
            valveStatus.multiTurnAngleCentidegrees);
    }

    delay(5);
}