#pragma once

#include <cstdint>
#include <optional>

namespace rollio::realsense {

enum class DeviceTimestampStatus {
    Accepted,
    Duplicate,
    OutOfOrder,
};

struct DeviceTimestampResult {
    DeviceTimestampStatus status;
    std::uint64_t extended_us;
    std::uint32_t delta_us;
    bool wrapped;
};

class DeviceTimestampUnwrapper {
public:
    [[nodiscard]] auto update(std::uint32_t raw_us) -> DeviceTimestampResult {
        if (!last_raw_us_.has_value()) {
            last_raw_us_ = raw_us;
            extended_us_ = raw_us;
            return {DeviceTimestampStatus::Accepted, extended_us_, 0, false};
        }

        const auto previous_raw_us = *last_raw_us_;
        const auto delta_us = static_cast<std::uint32_t>(raw_us - previous_raw_us);
        if (delta_us == 0) {
            return {DeviceTimestampStatus::Duplicate, extended_us_, delta_us, false};
        }
        if (delta_us >= half_range_) {
            return {DeviceTimestampStatus::OutOfOrder, extended_us_, delta_us, false};
        }

        last_raw_us_ = raw_us;
        extended_us_ += delta_us;
        return {DeviceTimestampStatus::Accepted, extended_us_, delta_us,
                raw_us < previous_raw_us};
    }

    [[nodiscard]] auto last_raw_us() const -> std::optional<std::uint32_t> {
        return last_raw_us_;
    }

private:
    static constexpr std::uint32_t half_range_ = std::uint32_t{1} << 31U;
    std::optional<std::uint32_t> last_raw_us_;
    std::uint64_t extended_us_{0};
};

}  // namespace rollio::realsense
