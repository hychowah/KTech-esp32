#include "KTechBus.h"

#include <freertos/FreeRTOS.h>

namespace KTech {

namespace {

class BusLock {
public:
    explicit BusLock(SemaphoreHandle_t mutex, TickType_t timeoutTicks = portMAX_DELAY)
        : mutex_(mutex), locked_(mutex != nullptr && xSemaphoreTakeRecursive(mutex, timeoutTicks) == pdTRUE) {}

    ~BusLock() {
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

KTechBus::~KTechBus() {
    end();
    if (mutex_ != nullptr) {
        vSemaphoreDelete(mutex_);
        mutex_ = nullptr;
    }
}

Result KTechBus::begin(TwaiTransport& transport) {
    if (mutex_ == nullptr) {
        mutex_ = xSemaphoreCreateRecursiveMutex();
        if (mutex_ == nullptr) {
            return Result::DriverError;
        }
    }

    BusLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }

    transport_ = &transport;
    return Result::Ok;
}

void KTechBus::end() {
    stopAutoPollingTask();

    if (mutex_ == nullptr) {
        transport_ = nullptr;
        motorCount_ = 0;
        return;
    }

    BusLock lock(mutex_);
    if (!lock.locked()) {
        return;
    }

    for (size_t index = 0; index < motorCount_; ++index) {
        if (motors_[index] != nullptr) {
            motors_[index]->isManagedByBus_ = false;
            motors_[index] = nullptr;
        }
    }
    motorCount_ = 0;
    transport_ = nullptr;
    autoPollTaskConfig_ = AutoPollTaskConfig{};
}

bool KTechBus::isInitialized() const {
    return transport_ != nullptr;
}

bool KTechBus::isAutoPollingTaskRunning() const {
    return autoPollTaskHandle_ != nullptr;
}

Result KTechBus::registerMotor(KTechMotor& motor) {
    if (!isInitialized()) {
        return Result::NotInitialized;
    }
    if (!motor.isInitialized() || motor.transport_ != transport_) {
        return Result::InvalidArgument;
    }
    if (motor.isAutoPollingTaskRunning()) {
        return Result::InvalidArgument;
    }

    BusLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }

    for (size_t index = 0; index < motorCount_; ++index) {
        if (motors_[index] == &motor) {
            return Result::Ok;
        }
    }

    if (motorCount_ >= kMaxMotors) {
        return Result::InvalidArgument;
    }

    motors_[motorCount_++] = &motor;
    motor.isManagedByBus_ = true;
    return Result::Ok;
}

bool KTechBus::unregisterMotor(KTechMotor& motor) {
    BusLock lock(mutex_);
    if (!lock.locked()) {
        return false;
    }

    for (size_t index = 0; index < motorCount_; ++index) {
        if (motors_[index] != &motor) {
            continue;
        }

        motors_[index]->isManagedByBus_ = false;
        for (size_t shift = index + 1; shift < motorCount_; ++shift) {
            motors_[shift - 1] = motors_[shift];
        }
        motors_[motorCount_ - 1] = nullptr;
        --motorCount_;
        return true;
    }

    return false;
}

Result KTechBus::poll() {
    BusLock lock(mutex_);
    if (!lock.locked()) {
        return Result::DriverError;
    }
    if (!isInitialized()) {
        return Result::NotInitialized;
    }
    if (!transport_->isReady()) {
        return Result::NotInitialized;
    }

    CanFrame frame;
    while (transport_->receive(frame, 0)) {
        for (size_t index = 0; index < motorCount_; ++index) {
            if (motors_[index] != nullptr && motors_[index]->processIncomingFrame(frame)) {
                break;
            }
        }
    }

    for (size_t index = 0; index < motorCount_; ++index) {
        KTechMotor* motor = motors_[index];
        if (motor == nullptr || motor->mutex_ == nullptr) {
            continue;
        }

        if (xSemaphoreTakeRecursive(motor->mutex_, portMAX_DELAY) == pdTRUE) {
            motor->pollLocked(false);
            xSemaphoreGiveRecursive(motor->mutex_);
        }
    }

    return Result::Ok;
}

Result KTechBus::startAutoPollingTask(const AutoPollTaskConfig& config) {
    if (!isInitialized()) {
        return Result::NotInitialized;
    }
    if (!transport_->isReady()) {
        return Result::NotInitialized;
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
        "KTechBusPoll",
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

void KTechBus::stopAutoPollingTask(uint32_t waitTimeoutMs) {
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

void KTechBus::autoPollingTaskEntry(void* context) {
    auto* bus = static_cast<KTechBus*>(context);
    while (bus->autoPollingEnabled_) {
        bus->poll();
        vTaskDelay(pdMS_TO_TICKS(bus->autoPollTaskConfig_.intervalMs));
    }

    bus->autoPollTaskHandle_ = nullptr;
    vTaskDelete(nullptr);
}

}  // namespace KTech