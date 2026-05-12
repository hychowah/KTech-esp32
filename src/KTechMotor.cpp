#include "KTechMotor.h"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

namespace KTech {

namespace {

constexpr uint32_t kProtocolVelocityScale = 6;
constexpr uint32_t kVelocityControlScale = 100;

int32_t signExtend24(uint32_t value) {
    if ((value & 0x00800000UL) != 0U) {
        value |= 0xFF000000UL;
    }
    return static_cast<int32_t>(value);
}

class MotorLock {
public:
    explicit MotorLock(SemaphoreHandle_t mutex, TickType_t timeoutTicks = portMAX_DELAY)
        : mutex_(mutex), locked_(mutex != nullptr && xSemaphoreTakeRecursive(mutex, timeoutTicks) == pdTRUE) {}

    ~MotorLock() {
        if (locked_) {
            xSemaphoreGiveRecursive(mutex_);
        }
    }

    bool locked() const {
        return locked_;
    }

private:
    SemaphoreHandle_t mutex_;
    bool locked_;
};

}  // namespace

KTechMotor::~KTechMotor() {
    end();
    if (mutex_ != nullptr) {
        vSemaphoreDelete(mutex_);
        mutex_ = nullptr;
    }
}

Result KTechMotor::begin(const MotorConfig& config, TwaiTransport& transport) {
    if (config.motorId == 0 || config.gearRatio == 0 || config.connectionTimeoutMs == 0) {
        return Result::InvalidConfig;
    }
    if (config.defaultPositionMotorRpm == 0) {
        return Result::InvalidConfig;
    }
    if (mutex_ == nullptr) {
        mutex_ = xSemaphoreCreateRecursiveMutex();
        if (mutex_ == nullptr) {
            return Result::DriverError;
        }
    }

    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }

    config_ = config;
    transport_ = &transport;
    status_ = MotorStatus{};
    status_.configured = true;
    isManagedByBus_ = false;
    return Result::Ok;
}

void KTechMotor::end() {
    stopAutoPollingTask();

    if (mutex_ == nullptr) {
        transport_ = nullptr;
        config_ = MotorConfig{};
        status_ = MotorStatus{};
        status1RequestMs_ = 0;
        status2RequestMs_ = 0;
        singleTurnRequestMs_ = 0;
        multiTurnRequestMs_ = 0;
        return;
    }

    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return;
    }

    transport_ = nullptr;
    config_ = MotorConfig{};
    status_ = MotorStatus{};
    status1RequestMs_ = 0;
    status2RequestMs_ = 0;
    singleTurnRequestMs_ = 0;
    multiTurnRequestMs_ = 0;
    autoPollTaskConfig_ = AutoPollTaskConfig{};
    isManagedByBus_ = false;
}

bool KTechMotor::isInitialized() const {
    return transport_ != nullptr && status_.configured;
}

bool KTechMotor::isConnected() {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return false;
    }
    refreshConnectionState(millis());
    return status_.connected;
}

uint32_t KTechMotor::millisSinceLastMessage() const {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return UINT32_MAX;
    }
    if (status_.lastUpdateMs == 0) {
        return UINT32_MAX;
    }
    return millis() - status_.lastUpdateMs;
}

bool KTechMotor::isAutoPollingTaskRunning() const {
    return autoPollTaskHandle_ != nullptr;
}

const MotorConfig& KTechMotor::getConfig() const {
    return config_;
}

MotorStatus KTechMotor::getStatus() {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return MotorStatus{};
    }
    refreshConnectionState(millis());
    return status_;
}

Result KTechMotor::poll() {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }
    if (isManagedByBus_) {
        return Result::InvalidArgument;
    }
    return pollLocked(true);
}

Result KTechMotor::pollLocked(bool receiveIncomingFrames) {
    if (!isInitialized()) {
        return Result::NotInitialized;
    }
    if (!transport_->isReady()) {
        return Result::NotInitialized;
    }

    if (receiveIncomingFrames) {
        CanFrame incomingFrame;
        while (transport_->receive(incomingFrame, 0)) {
            processIncomingFrameLocked(incomingFrame);
        }
    }

    CanFrame pollFrame;
    const uint32_t nowMs = millis();
    if (buildNextPollFrame(nowMs, pollFrame)) {
        const Result result = sendCommandFrame(pollFrame);
        if (result != Result::Ok) {
            return result;
        }
    }

    refreshConnectionState(nowMs);
    return Result::Ok;
}

bool KTechMotor::processIncomingFrame(const CanFrame& frame) {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return false;
    }
    return processIncomingFrameLocked(frame);
}

bool KTechMotor::processIncomingFrameLocked(const CanFrame& frame) {
    if (!isInitialized()) {
        return false;
    }

    if (frame.identifier != config_.canIdPrefix + config_.motorId || frame.length < 1) {
        return false;
    }

    status_.lastUpdateMs = millis();
    status_.connected = true;

    switch (static_cast<Command>(frame.data[0])) {
        case Command::ReadStatus1:
            status_.temperatureCelsius = frame.data[1];
            status_.voltageCentivolts = static_cast<uint16_t>(frame.data[2] | (frame.data[3] << 8));
            status_.currentMilliamps = static_cast<int16_t>(frame.data[4] | (frame.data[5] << 8));
            status_.enabled = frame.data[6] != 0;
            status_.errorState = frame.data[7];
            return true;

        case Command::ReadStatus2: {
            status_.temperatureCelsius = frame.data[1];
            status_.iq = static_cast<int16_t>(frame.data[2] | (frame.data[3] << 8));
            const int16_t motorDps = static_cast<int16_t>(frame.data[4] | (frame.data[5] << 8));
            status_.rpm = static_cast<int32_t>(motorDps / static_cast<int16_t>(kProtocolVelocityScale * config_.gearRatio));
            status_.encoderValue = static_cast<int16_t>(frame.data[6] | (frame.data[7] << 8));
            return true;
        }

        case Command::ReadMultiTurnAngle: {
            const uint32_t lowPart =
                static_cast<uint32_t>(frame.data[1]) |
                (static_cast<uint32_t>(frame.data[2]) << 8) |
                (static_cast<uint32_t>(frame.data[3]) << 16) |
                (static_cast<uint32_t>(frame.data[4]) << 24);
            const uint32_t upper24 =
                static_cast<uint32_t>(frame.data[5]) |
                (static_cast<uint32_t>(frame.data[6]) << 8) |
                (static_cast<uint32_t>(frame.data[7]) << 16);
            const int64_t motorAngle =
                (static_cast<int64_t>(signExtend24(upper24)) << 32) |
                static_cast<int64_t>(lowPart);
            status_.multiTurnAngleCentidegrees = motorAngle / config_.gearRatio;
            return true;
        }

        case Command::ReadSingleTurnAngle: {
            const int32_t motorAngle =
                static_cast<int32_t>(frame.data[4]) |
                (static_cast<int32_t>(frame.data[5]) << 8) |
                (static_cast<int32_t>(frame.data[6]) << 16) |
                (static_cast<int32_t>(frame.data[7]) << 24);
            status_.singleTurnAngleCentidegrees = motorAngle / config_.gearRatio;
            return true;
        }

        case Command::ClearError:
            status_.errorState = 0;
            return true;

        default:
            return false;
    }
}

Result KTechMotor::startAutoPollingTask(const AutoPollTaskConfig& config) {
    if (!isInitialized()) {
        return Result::NotInitialized;
    }
    if (!transport_->isReady()) {
        return Result::NotInitialized;
    }
    if (isManagedByBus_) {
        return Result::InvalidArgument;
    }
    if (config.intervalMs == 0 || config.stackSize < 2048) {
        return Result::InvalidArgument;
    }

    if (autoPollTaskHandle_ != nullptr) {
        return Result::Ok;
    }

    autoPollTaskConfig_ = config;
    autoPollingEnabled_ = true;

    const BaseType_t created = xTaskCreatePinnedToCore(
        autoPollingTaskEntry,
        "KTechPoll",
        autoPollTaskConfig_.stackSize,
        this,
        autoPollTaskConfig_.priority,
        &autoPollTaskHandle_,
        autoPollTaskConfig_.coreId);

    if (created != pdPASS) {
        autoPollingEnabled_ = false;
        autoPollTaskHandle_ = nullptr;
        return Result::DriverError;
    }

    return Result::Ok;
}

void KTechMotor::stopAutoPollingTask(uint32_t waitTimeoutMs) {
    autoPollingEnabled_ = false;

    if (autoPollTaskHandle_ == nullptr) {
        return;
    }

    const uint32_t startMs = millis();
    while (autoPollTaskHandle_ != nullptr && (millis() - startMs) < waitTimeoutMs) {
        delay(1);
    }

    if (autoPollTaskHandle_ != nullptr) {
        vTaskDelete(autoPollTaskHandle_);
        autoPollTaskHandle_ = nullptr;
    }
}

Result KTechMotor::enable() {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }
    CanFrame frame;
    if (!createCommandFrame(Command::EnableMotor, frame)) {
        return Result::NotInitialized;
    }
    return sendCommandFrame(frame);
}

Result KTechMotor::disable() {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }
    CanFrame frame;
    if (!createCommandFrame(Command::DisableMotor, frame)) {
        return Result::NotInitialized;
    }
    return sendCommandFrame(frame);
}

Result KTechMotor::clearError() {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }
    CanFrame frame;
    if (!createCommandFrame(Command::ClearError, frame)) {
        return Result::NotInitialized;
    }
    return sendCommandFrame(frame);
}

Result KTechMotor::requestStatus1() {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }
    CanFrame frame;
    if (!createCommandFrame(Command::ReadStatus1, frame)) {
        return Result::NotInitialized;
    }
    return sendCommandFrame(frame);
}

Result KTechMotor::requestStatus2() {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }
    CanFrame frame;
    if (!createCommandFrame(Command::ReadStatus2, frame)) {
        return Result::NotInitialized;
    }
    return sendCommandFrame(frame);
}

Result KTechMotor::requestSingleTurnAngle() {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }
    CanFrame frame;
    if (!createCommandFrame(Command::ReadSingleTurnAngle, frame)) {
        return Result::NotInitialized;
    }
    return sendCommandFrame(frame);
}

Result KTechMotor::requestMultiTurnAngle() {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }
    CanFrame frame;
    if (!createCommandFrame(Command::ReadMultiTurnAngle, frame)) {
        return Result::NotInitialized;
    }
    return sendCommandFrame(frame);
}

Result KTechMotor::setZeroPosition() {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }

    CanFrame frame;
    if (!createCommandFrame(Command::SetDegree, frame)) {
        return Result::NotInitialized;
    }

    frame.data[4] = 0;
    frame.data[5] = 0;
    frame.data[6] = 0;
    frame.data[7] = 0;
    return sendCommandFrame(frame);
}

Result KTechMotor::setAccelerationLimit(uint32_t accelerationLimit) {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }
    CanFrame frame;
    if (!createCommandFrame(Command::WriteSettings, frame)) {
        return Result::NotInitialized;
    }

    frame.data[1] = static_cast<uint8_t>(ControlParameter::AccelerationLimit);
    frame.data[4] = static_cast<uint8_t>(accelerationLimit & 0xFF);
    frame.data[5] = static_cast<uint8_t>((accelerationLimit >> 8) & 0xFF);
    frame.data[6] = static_cast<uint8_t>((accelerationLimit >> 16) & 0xFF);
    frame.data[7] = static_cast<uint8_t>((accelerationLimit >> 24) & 0xFF);
    return sendCommandFrame(frame);
}

Result KTechMotor::moveToOutputAngleCentidegrees(int32_t targetAngleCentidegrees, uint16_t motorRpmLimit) {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }
    CanFrame frame;
    if (!createCommandFrame(Command::MoveMultiTurn, frame)) {
        return Result::NotInitialized;
    }

    const uint16_t resolvedMotorRpm = resolvePositionMotorRpm(motorRpmLimit);
    const uint32_t protocolDps = static_cast<uint32_t>(resolvedMotorRpm) * kProtocolVelocityScale;
    if (protocolDps > 0xFFFFU) {
        return Result::InvalidArgument;
    }

    const int32_t motorAngle = outputAngleToMotorAngle(targetAngleCentidegrees);
    frame.data[2] = static_cast<uint8_t>(protocolDps & 0xFF);
    frame.data[3] = static_cast<uint8_t>((protocolDps >> 8) & 0xFF);
    frame.data[4] = static_cast<uint8_t>(motorAngle & 0xFF);
    frame.data[5] = static_cast<uint8_t>((motorAngle >> 8) & 0xFF);
    frame.data[6] = static_cast<uint8_t>((motorAngle >> 16) & 0xFF);
    frame.data[7] = static_cast<uint8_t>((motorAngle >> 24) & 0xFF);
    return sendCommandFrame(frame);
}

Result KTechMotor::moveSingleTurnMotorAngleCentidegrees(int32_t targetAngleCentidegrees, uint16_t motorRpmLimit) {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }
    CanFrame frame;
    if (!createCommandFrame(Command::MoveSingleTurn, frame)) {
        return Result::NotInitialized;
    }

    const uint16_t resolvedMotorRpm = resolvePositionMotorRpm(motorRpmLimit);
    const uint32_t protocolDps = static_cast<uint32_t>(resolvedMotorRpm) * kProtocolVelocityScale;
    if (protocolDps > 0xFFFFU) {
        return Result::InvalidArgument;
    }

    frame.data[2] = static_cast<uint8_t>(protocolDps & 0xFF);
    frame.data[3] = static_cast<uint8_t>((protocolDps >> 8) & 0xFF);
    frame.data[4] = static_cast<uint8_t>(targetAngleCentidegrees & 0xFF);
    frame.data[5] = static_cast<uint8_t>((targetAngleCentidegrees >> 8) & 0xFF);
    frame.data[6] = static_cast<uint8_t>((targetAngleCentidegrees >> 16) & 0xFF);
    frame.data[7] = static_cast<uint8_t>((targetAngleCentidegrees >> 24) & 0xFF);
    return sendCommandFrame(frame);
}

Result KTechMotor::setOutputSpeedRpm(int32_t outputRpm) {
    MotorLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }
    CanFrame frame;
    if (!createCommandFrame(Command::VelocityControl, frame)) {
        return Result::NotInitialized;
    }

    const int32_t clampedOutputRpm = clampOutputSpeedRpm(outputRpm);
    const int32_t motorRpm = outputRpmToMotorRpm(clampedOutputRpm);
    const int32_t protocolDps = motorRpm * static_cast<int32_t>(kProtocolVelocityScale * kVelocityControlScale);

    frame.data[4] = static_cast<uint8_t>(protocolDps & 0xFF);
    frame.data[5] = static_cast<uint8_t>((protocolDps >> 8) & 0xFF);
    frame.data[6] = static_cast<uint8_t>((protocolDps >> 16) & 0xFF);
    frame.data[7] = static_cast<uint8_t>((protocolDps >> 24) & 0xFF);
    return sendCommandFrame(frame);
}

Result KTechMotor::sendCommandFrame(const CanFrame& frame) {
    if (!isInitialized()) {
        return Result::NotInitialized;
    }
    return transport_->send(frame, 0);
}

void KTechMotor::autoPollingTaskEntry(void* context) {
    auto* motor = static_cast<KTechMotor*>(context);
    while (motor->autoPollingEnabled_) {
        motor->poll();
        vTaskDelay(pdMS_TO_TICKS(motor->autoPollTaskConfig_.intervalMs));
    }

    motor->autoPollTaskHandle_ = nullptr;
    vTaskDelete(nullptr);
}

bool KTechMotor::createCommandFrame(Command command, CanFrame& frame) const {
    if (!isInitialized()) {
        return false;
    }

    frame = CanFrame{};
    frame.identifier = config_.canIdPrefix + config_.motorId;
    frame.length = kMaxCanDataLength;
    frame.data[0] = static_cast<uint8_t>(command);
    return true;
}

bool KTechMotor::buildNextPollFrame(uint32_t nowMs, CanFrame& frame) {
    if (nowMs - status1RequestMs_ >= config_.pollIntervals.status1Ms) {
        status1RequestMs_ = nowMs;
        return createCommandFrame(Command::ReadStatus1, frame);
    }
    if (nowMs - status2RequestMs_ >= config_.pollIntervals.status2Ms) {
        status2RequestMs_ = nowMs;
        return createCommandFrame(Command::ReadStatus2, frame);
    }
    if (nowMs - multiTurnRequestMs_ >= config_.pollIntervals.multiTurnMs) {
        multiTurnRequestMs_ = nowMs;
        return createCommandFrame(Command::ReadMultiTurnAngle, frame);
    }
    if (nowMs - singleTurnRequestMs_ >= config_.pollIntervals.singleTurnMs) {
        singleTurnRequestMs_ = nowMs;
        return createCommandFrame(Command::ReadSingleTurnAngle, frame);
    }
    return false;
}

void KTechMotor::refreshConnectionState(uint32_t nowMs) {
    if (status_.lastUpdateMs == 0) {
        status_.connected = false;
        return;
    }

    status_.connected = (nowMs - status_.lastUpdateMs) <= config_.connectionTimeoutMs;
}

uint16_t KTechMotor::resolvePositionMotorRpm(uint16_t motorRpmLimit) const {
    if (motorRpmLimit != 0) {
        return motorRpmLimit;
    }
    return config_.defaultPositionMotorRpm;
}

int32_t KTechMotor::clampOutputSpeedRpm(int32_t outputRpm) const {
    if (outputRpm > config_.speedControlLimitOutputRpm) {
        return config_.speedControlLimitOutputRpm;
    }
    if (outputRpm < -config_.speedControlLimitOutputRpm) {
        return -config_.speedControlLimitOutputRpm;
    }
    return outputRpm;
}

int32_t KTechMotor::outputAngleToMotorAngle(int32_t outputAngleCentidegrees) const {
    return outputAngleCentidegrees * config_.gearRatio;
}

int32_t KTechMotor::outputRpmToMotorRpm(int32_t outputRpm) const {
    return outputRpm * config_.gearRatio;
}

}  // namespace KTech