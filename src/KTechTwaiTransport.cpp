#include "KTechTwaiTransport.h"

#include <driver/gpio.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>

namespace KTech {

namespace {

Result mapDriverResult(esp_err_t err) {
    if (err == ESP_OK) {
        return Result::Ok;
    }
    if (err == ESP_ERR_TIMEOUT) {
        return Result::Timeout;
    }
    if (err == ESP_ERR_INVALID_STATE) {
        return Result::DriverError;
    }
    return Result::TransportError;
}

}  // namespace

bool TwaiTransport::begin(const TwaiConfig& config) {
    if (config.txPin < 0 || config.rxPin < 0 || config.txQueueLength == 0 || config.rxQueueLength == 0) {
        return false;
    }

    if (ready_) {
        end();
    }

    twai_general_config_t generalConfig = TWAI_GENERAL_CONFIG_DEFAULT(
        static_cast<gpio_num_t>(config.txPin),
        static_cast<gpio_num_t>(config.rxPin),
        config.mode);
    generalConfig.tx_queue_len = config.txQueueLength;
    generalConfig.rx_queue_len = config.rxQueueLength;

    const twai_timing_config_t timingConfig = buildTimingConfig(config.bitrate);
    const twai_filter_config_t filterConfig = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&generalConfig, &timingConfig, &filterConfig) != ESP_OK) {
        return false;
    }

    if (twai_start() != ESP_OK) {
        twai_driver_uninstall();
        return false;
    }

    config_ = config;
    ready_ = true;
    return true;
}

void TwaiTransport::end() {
    if (!ready_) {
        return;
    }

    twai_stop();
    twai_driver_uninstall();
    ready_ = false;
}

bool TwaiTransport::isReady() const {
    return ready_;
}

Result TwaiTransport::send(const CanFrame& frame, uint32_t timeoutMs) {
    if (!ready_) {
        return Result::NotInitialized;
    }

    const twai_message_t message = toTwaiMessage(frame);
    return mapDriverResult(twai_transmit(&message, pdMS_TO_TICKS(timeoutMs)));
}

bool TwaiTransport::receive(CanFrame& frame, uint32_t timeoutMs) {
    if (!ready_) {
        return false;
    }

    twai_message_t message = {};
    if (twai_receive(&message, pdMS_TO_TICKS(timeoutMs)) != ESP_OK) {
        return false;
    }

    frame = fromTwaiMessage(message);
    return true;
}

TwaiStatus TwaiTransport::getStatus() const {
    TwaiStatus status;
    status.ready = ready_;

    if (!ready_) {
        return status;
    }

    twai_status_info_t info = {};
    if (twai_get_status_info(&info) != ESP_OK) {
        return status;
    }

    status.busOff = info.state == TWAI_STATE_BUS_OFF;
    status.recovering = info.state == TWAI_STATE_RECOVERING;
    status.errorPassive = info.state == TWAI_STATE_STOPPED;
    status.txErrorCounter = info.tx_error_counter;
    status.rxErrorCounter = info.rx_error_counter;
    status.messagesToTx = info.msgs_to_tx;
    status.messagesToRx = info.msgs_to_rx;
    status.txFailedCount = info.tx_failed_count;
    status.rxMissedCount = info.rx_missed_count;
    return status;
}

twai_timing_config_t TwaiTransport::buildTimingConfig(uint32_t bitrate) {
    switch (bitrate) {
        case 25000:
            return TWAI_TIMING_CONFIG_25KBITS();
        case 50000:
            return TWAI_TIMING_CONFIG_50KBITS();
        case 100000:
            return TWAI_TIMING_CONFIG_100KBITS();
        case 125000:
            return TWAI_TIMING_CONFIG_125KBITS();
        case 250000:
            return TWAI_TIMING_CONFIG_250KBITS();
        case 500000:
            return TWAI_TIMING_CONFIG_500KBITS();
        case 800000:
            return TWAI_TIMING_CONFIG_800KBITS();
        case 1000000:
        default:
            return TWAI_TIMING_CONFIG_1MBITS();
    }
}

}  // namespace KTech