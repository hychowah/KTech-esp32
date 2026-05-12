#ifndef KTECH_TYPES_H
#define KTECH_TYPES_H

#include <Arduino.h>
#include <driver/twai.h>
#include <freertos/FreeRTOS.h>
#include <stdint.h>
#include <string.h>

namespace KTech {

constexpr uint8_t kMaxCanDataLength = 8;
constexpr uint32_t kDefaultCanIdPrefix = 0x140;

enum class Result : uint8_t {
    Ok = 0,
    InvalidConfig,
    NotInitialized,
    InvalidArgument,
    TransportError,
    DriverError,
    Timeout
};

enum class Command : uint8_t {
    ReadStatus1 = 0x9A,
    ClearError = 0x9B,
    ReadStatus2 = 0x9C,
    ReadStatus3 = 0x9D,
    EnableMotor = 0x88,
    DisableMotor = 0x81,
    ReadMultiTurnAngle = 0x92,
    ReadSingleTurnAngle = 0x94,
    SetDegree = 0x95,
    TorqueControl = 0xA1,
    VelocityControl = 0xA2,
    VelocityControlWithTorqueLimit = 0xA3,
    MoveMultiTurn = 0xA4,
    MoveSingleTurn = 0xA6,
    ReadSettings = 0xB0,
    WriteSettings = 0xB1
};

enum class ControlParameter : uint8_t {
    TorqueLimit = 10,
    AccelerationLimit = 12,
    SpeedLimit = 14
};

enum class PollTarget : uint8_t {
    None = 0,
    Status1,
    Status2,
    SingleTurnAngle,
    MultiTurnAngle
};

struct CanFrame {
    uint32_t identifier = 0;
    uint8_t length = kMaxCanDataLength;
    bool extended = false;
    bool remote = false;
    uint8_t data[kMaxCanDataLength] = {0};
};

inline twai_message_t toTwaiMessage(const CanFrame& frame) {
    twai_message_t message = {};
    message.identifier = frame.identifier;
    message.extd = frame.extended;
    message.rtr = frame.remote;
    message.data_length_code = frame.length;
    memcpy(message.data, frame.data, kMaxCanDataLength);
    return message;
}

inline CanFrame fromTwaiMessage(const twai_message_t& message) {
    CanFrame frame;
    frame.identifier = message.identifier;
    frame.extended = message.extd;
    frame.remote = message.rtr;
    frame.length = message.data_length_code;
    memcpy(frame.data, message.data, kMaxCanDataLength);
    return frame;
}

struct PollIntervals {
    // Protocol request cadence in milliseconds.
    // These values control how often KTechMotor asks the motor for each type of status.
    // They do not control how often the RTOS auto-poll task wakes up.
    uint32_t status1Ms = 200;
    uint32_t status2Ms = 200;
    uint32_t singleTurnMs = 1000;
    uint32_t multiTurnMs = 50;
};

struct AutoPollTaskConfig {
    // RTOS task wake interval in milliseconds.
    // This controls how often the background task calls KTechMotor::poll().
    // The actual CAN request cadence still comes from MotorConfig::pollIntervals.
    uint32_t intervalMs = 1;
    uint32_t stackSize = 4096;
    UBaseType_t priority = 1;
    BaseType_t coreId = tskNO_AFFINITY;
};

struct TwaiConfig {
    int txPin = -1;
    int rxPin = -1;
    uint32_t bitrate = 1000000;
    uint32_t txQueueLength = 10;
    uint32_t rxQueueLength = 10;
    twai_mode_t mode = TWAI_MODE_NORMAL;
};

struct TwaiStatus {
    bool ready = false;
    bool busOff = false;
    bool recovering = false;
    bool errorPassive = false;
    uint32_t txErrorCounter = 0;
    uint32_t rxErrorCounter = 0;
    uint32_t messagesToTx = 0;
    uint32_t messagesToRx = 0;
    uint32_t txFailedCount = 0;
    uint32_t rxMissedCount = 0;
};

struct MotorConfig {
    uint8_t motorId = 1;
    uint8_t gearRatio = 1;
    uint16_t defaultPositionMotorRpm = 1200;
    int32_t speedControlLimitOutputRpm = 3000;
    uint32_t canIdPrefix = kDefaultCanIdPrefix;
    uint32_t connectionTimeoutMs = 500;
    // Per-request protocol timing.
    // Example: multiTurnMs = 50 means ask for multi-turn angle every 50 ms.
    PollIntervals pollIntervals;
};

struct MotorStatus {
    bool configured = false;
    bool connected = false;
    bool enabled = false;
    uint8_t errorState = 0;
    int16_t encoderValue = 0;
    int32_t singleTurnAngleCentidegrees = 0;
    int64_t multiTurnAngleCentidegrees = 0;
    uint16_t voltageCentivolts = 0;
    int16_t currentMilliamps = 0;
    int16_t iq = 0;
    int32_t rpm = 0;
    int16_t temperatureCelsius = 0;
    uint32_t lastUpdateMs = 0;
};

}  // namespace KTech

#endif