#pragma once

#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <locale>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>

namespace rollio::realsense {

inline auto monotonic_us_now() -> int64_t {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

struct FrameDelivery {
    int64_t monotonic_us{0};
    int64_t system_us{0};
    int64_t clock_read_span_us{0};
    int64_t wait_us{0};
};

// SDK wait_for_frames return time, NOT exposure time or USB arrival time.
inline auto capture_delivery(int64_t wait_start_us) -> FrameDelivery {
    const auto before = monotonic_us_now();
    const auto system = std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::system_clock::now().time_since_epoch())
                            .count();
    const auto after = monotonic_us_now();
    return {before, system, after - before, before - wait_start_us};
}

struct ClockMapping {
    bool initialized_now{false};
    bool refreshed{false};
    int64_t offset_before_us{0};
    int64_t offset_after_us{0};
    int64_t anchor_system_us{0};
    int64_t anchor_device_us{0};
};

// Preserve the existing hard re-anchor every 5 s. Host processing latency
// and wall-clock adjustments can both move this offset; diagnostics expose
// the exact anchor used, without substituting a separately sampled clock.
class HardwareClockOffset {
public:
    explicit HardwareClockOffset(std::chrono::microseconds refresh_period)
        : refresh_period_us_(refresh_period.count()) {}

    // Translate a device hardware-clock timestamp (microseconds) into
    // UNIX-epoch microseconds, refreshing the underlying offset if the
    // device-time gap since the last refresh exceeds the configured
    // window. Thread-affine: the realsense pipeline is single-threaded
    // and dispatches to every sink from the same loop, so we don't add
    // a mutex here.
    auto to_unix_us(int64_t device_us, ClockMapping* diagnostic = nullptr) -> int64_t {
        const auto previous_offset = offset_us_;
        const bool initializing = !initialized_;
        const bool refresh =
            initializing || device_us - last_refresh_device_us_ >= refresh_period_us_;
        if (!initialized_) {
            anchor_unix_us_ = host_unix_us_now();
            offset_us_ = anchor_unix_us_ - device_us;
            initialized_ = true;
            last_refresh_device_us_ = device_us;
        } else if (device_us - last_refresh_device_us_ >= refresh_period_us_) {
            anchor_unix_us_ = host_unix_us_now();
            offset_us_ = anchor_unix_us_ - device_us;
            last_refresh_device_us_ = device_us;
        }
        if (diagnostic != nullptr) {
            *diagnostic = {initializing, refresh,         previous_offset,
                           offset_us_,   anchor_unix_us_, last_refresh_device_us_};
        }
        return device_us + offset_us_;
    }

private:
    static auto host_unix_us_now() -> int64_t {
        return std::chrono::duration_cast<std::chrono::microseconds>(
                   std::chrono::system_clock::now().time_since_epoch())
            .count();
    }

    int64_t refresh_period_us_;
    bool initialized_{false};
    int64_t offset_us_{0};
    int64_t anchor_unix_us_{0};
    int64_t last_refresh_device_us_{0};
};

struct TimingRow {
    uint64_t sdk_frame_number{0};
    int64_t sdk_timestamp_us{0};
    int timestamp_domain{0};
    const char* source{"metadata"};
    const char* disposition{"published"};
    std::optional<int64_t> raw_device_us;
    std::optional<int64_t> device_us;
    std::optional<int64_t> device_delta_us;
    FrameDelivery delivery;
    std::optional<ClockMapping> mapping;
    std::optional<int64_t> mapped_unix_us;
    std::optional<uint64_t> published_us;
    uint64_t previous_published_us{0};
    std::optional<uint64_t> published_index;
    uint64_t duplicate_drops{0};
    uint64_t out_of_order_drops{0};
    uint64_t wraps{0};
    uint64_t clamps{0};
    int64_t clamp_adjustment_us{0};
    int64_t processing_end_monotonic_us{0};
};

class TimingCsv {
public:
    TimingCsv(const std::string& directory, const std::string& identity) {
        if (directory.empty())
            return;
        std::filesystem::create_directories(directory);
        auto safe = identity;
        for (auto& c : safe) {
            if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                  c == '-' || c == '_'))
                c = '_';
        }
        // Exclusive creation: never truncate a previous test's log.
        auto pattern = (std::filesystem::path(directory) /
                        (safe + "-" + std::to_string(getpid()) + "-XXXXXX.csv"))
                           .string();
        const int fd = mkstemps(pattern.data(), 4);
        if (fd < 0)
            throw std::runtime_error("cannot create camera timing CSV in " + directory);
        file_ = fdopen(fd, "w");
        if (!file_) {
            close(fd);
            throw std::runtime_error("cannot open camera timing CSV " + pattern);
        }
        path_ = pattern;
        setvbuf(file_, buffer_.data(), _IOFBF, buffer_.size());
        const char* header =
            "sdk_frame_number,sdk_timestamp_us,timestamp_domain,timestamp_source,disposition,"
            "raw_device_us,device_us,device_delta_us,delivery_monotonic_us,delivery_system_us,"
            "clock_read_span_us,wait_for_frames_us,clock_initialized,offset_refreshed,"
            "offset_before_us,offset_after_us,anchor_system_us,anchor_device_us,"
            "mapped_unix_us,published_us,previous_published_us,published_index,"
            "duplicate_drops,out_of_order_drops,wraps,clamps,clamp_adjustment_us,"
            "processing_end_monotonic_us,previous_log_write_us\n";
        if (fputs(header, file_) < 0 || fflush(file_) != 0) {
            fclose(file_);
            file_ = nullptr;
            throw std::runtime_error("cannot write camera timing CSV " + path_);
        }
        last_flush_us_ = monotonic_us_now();
        std::cerr << "rollio-device-realsense: timing CSV enabled: " << path_ << '\n';
    }
    TimingCsv(const TimingCsv&) = delete;
    auto operator=(const TimingCsv&) -> TimingCsv& = delete;
    ~TimingCsv() {
        if (file_ && fclose(file_) != 0)
            std::cerr << "rollio-device-realsense: timing CSV close failed: " << path_ << '\n';
    }
    [[nodiscard]] auto enabled() const -> bool {
        return file_ != nullptr;
    }
    [[nodiscard]] auto path() const -> const std::string& {
        return path_;
    }
    static auto directory_from_env() -> std::string {
        // Common camera switch; legacy RealSense switch remains compatible.
        const char* value = std::getenv("ROLLIO_CAMERA_TIMING_LOG_DIR");
        if (value != nullptr)
            return value;
        value = std::getenv("ROLLIO_REALSENSE_TIMING_LOG_DIR");
        return value ? value : "";
    }
    void write(const TimingRow& row) {
        if (!enabled())
            return;
        const auto start = monotonic_us_now();
        std::ostringstream out;
        out.imbue(std::locale::classic());
        bool first = true;
        auto field = [&](const auto& value) {
            if (!first)
                out << ',';
            first = false;
            append(out, value);
        };
        field(row.sdk_frame_number);
        field(row.sdk_timestamp_us);
        field(row.timestamp_domain);
        field(row.source);
        field(row.disposition);
        field(row.raw_device_us);
        field(row.device_us);
        field(row.device_delta_us);
        field(row.delivery.monotonic_us);
        field(row.delivery.system_us);
        field(row.delivery.clock_read_span_us);
        field(row.delivery.wait_us);
        if (row.mapping) {
            const auto& m = *row.mapping;
            field(m.initialized_now);
            field(m.refreshed);
            field(m.offset_before_us);
            field(m.offset_after_us);
            field(m.anchor_system_us);
            field(m.anchor_device_us);
        } else {
            for (int i = 0; i < 6; ++i)
                field("");
        }
        field(row.mapped_unix_us);
        field(row.published_us);
        field(row.previous_published_us);
        field(row.published_index);
        field(row.duplicate_drops);
        field(row.out_of_order_drops);
        field(row.wraps);
        field(row.clamps);
        field(row.clamp_adjustment_us);
        field(row.processing_end_monotonic_us);
        field(previous_write_us_);
        out << '\n';
        const auto line = out.str();
        bool failed = fwrite(line.data(), 1, line.size(), file_) != line.size();
        const auto now = monotonic_us_now();
        if (now - last_flush_us_ >= 1000000) {
            failed = fflush(file_) != 0 || failed;
            last_flush_us_ = now;
        }
        if (failed) {
            std::cerr
                << "rollio-device-realsense: ERROR timing CSV write failed; logging disabled: "
                << path_ << '\n';
            fclose(file_);
            file_ = nullptr;
        }
        previous_write_us_ = monotonic_us_now() - start;
    }

private:
    template <typename T>
    static void append(std::ostream& out, const T& value) {
        out << value;
    }
    template <typename T>
    static void append(std::ostream& out, const std::optional<T>& value) {
        if (value)
            out << *value;
    }
    std::array<char, 65536> buffer_{};
    FILE* file_{nullptr};
    std::string path_;
    int64_t last_flush_us_{0};
    int64_t previous_write_us_{0};
};

}  // namespace rollio::realsense
