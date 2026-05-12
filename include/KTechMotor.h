#ifndef KTECH_MOTOR_H
#define KTECH_MOTOR_H

#include <Arduino.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <stdint.h>

#include "KTechTwaiTransport.h"
#include "KTechTypes.h"

namespace KTech {

class KTechBus;

class KTechMotor {
public:
    KTechMotor() = default;
    ~KTechMotor();

    Result begin(const MotorConfig& config, TwaiTransport& transport);
    void end();

    bool isInitialized() const;
    bool isConnected();
    uint32_t millisSinceLastMessage() const;
    bool isAutoPollingTaskRunning() const;

    const MotorConfig& getConfig() const;
    MotorStatus getStatus();

    Result poll();
    bool processIncomingFrame(const CanFrame& frame);
    Result startAutoPollingTask(const AutoPollTaskConfig& config = AutoPollTaskConfig{});
    void stopAutoPollingTask(uint32_t waitTimeoutMs = 100);

    Result enable();
    Result disable();
    Result clearError();
    Result requestStatus1();
    Result requestStatus2();
    Result requestSingleTurnAngle();
    Result requestMultiTurnAngle();
    Result setZeroPosition();
    Result setAccelerationLimit(uint32_t accelerationLimit);

    Result moveToOutputAngleCentidegrees(int32_t targetAngleCentidegrees, uint16_t motorRpmLimit = 0);
    Result moveSingleTurnMotorAngleCentidegrees(int32_t targetAngleCentidegrees, uint16_t motorRpmLimit = 0);
    Result setOutputSpeedRpm(int32_t outputRpm);

private:
    friend class KTechBus;

    static void autoPollingTaskEntry(void* context);

    Result sendCommandFrame(const CanFrame& frame);
    Result pollLocked(bool receiveIncomingFrames);
    bool createCommandFrame(Command command, CanFrame& frame) const;
    bool buildNextPollFrame(uint32_t nowMs, CanFrame& frame);
    bool processIncomingFrameLocked(const CanFrame& frame);
    void refreshConnectionState(uint32_t nowMs);

    uint16_t resolvePositionMotorRpm(uint16_t motorRpmLimit) const;
    int32_t clampOutputSpeedRpm(int32_t outputRpm) const;
    int32_t outputAngleToMotorAngle(int32_t outputAngleCentidegrees) const;
    int32_t outputRpmToMotorRpm(int32_t outputRpm) const;

    TwaiTransport* transport_ = nullptr;
    MotorConfig config_;
    MotorStatus status_;
    SemaphoreHandle_t mutex_ = nullptr;
    TaskHandle_t autoPollTaskHandle_ = nullptr;
    volatile bool autoPollingEnabled_ = false;
    AutoPollTaskConfig autoPollTaskConfig_;
    bool isManagedByBus_ = false;

    uint32_t status1RequestMs_ = 0;
    uint32_t status2RequestMs_ = 0;
    uint32_t singleTurnRequestMs_ = 0;
    uint32_t multiTurnRequestMs_ = 0;
};

}  // namespace KTech

#endif