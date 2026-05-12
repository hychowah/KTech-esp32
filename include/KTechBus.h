#ifndef KTECH_BUS_H
#define KTECH_BUS_H

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <stddef.h>

#include "KTechMotor.h"
#include "KTechTypes.h"

namespace KTech {

class KTechBus {
public:
    static constexpr size_t kMaxMotors = 8;

    KTechBus() = default;
    ~KTechBus();

    Result begin(TwaiTransport& transport);
    void end();

    bool isInitialized() const;
    bool isAutoPollingTaskRunning() const;

    Result registerMotor(KTechMotor& motor);
    bool unregisterMotor(KTechMotor& motor);

    Result poll();
    Result startAutoPollingTask(const AutoPollTaskConfig& config = AutoPollTaskConfig{});
    void stopAutoPollingTask(uint32_t waitTimeoutMs = 100);

private:
    static void autoPollingTaskEntry(void* context);

    TwaiTransport* transport_ = nullptr;
    SemaphoreHandle_t mutex_ = nullptr;
    TaskHandle_t autoPollTaskHandle_ = nullptr;
    volatile bool autoPollingEnabled_ = false;
    AutoPollTaskConfig autoPollTaskConfig_;
    KTechMotor* motors_[kMaxMotors] = {};
    size_t motorCount_ = 0;
};

}  // namespace KTech

#endif