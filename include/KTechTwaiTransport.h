#ifndef KTECH_TWAI_TRANSPORT_H
#define KTECH_TWAI_TRANSPORT_H

#include <driver/twai.h>
#include <stdint.h>

#include "KTechTypes.h"

namespace KTech {

class TwaiTransport {
public:
    TwaiTransport() = default;

    bool begin(const TwaiConfig& config);
    void end();

    bool isReady() const;
    Result send(const CanFrame& frame, uint32_t timeoutMs = 0);
    bool receive(CanFrame& frame, uint32_t timeoutMs = 0);
    TwaiStatus getStatus() const;

private:
    static twai_timing_config_t buildTimingConfig(uint32_t bitrate);

    bool ready_ = false;
    TwaiConfig config_;
};

}  // namespace KTech

#endif