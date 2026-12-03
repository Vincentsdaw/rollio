#pragma once

#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <iostream>
#include <locale>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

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
    return {before + (after - before) / 2, system, after - before, before - wait_start_us};
}

struct ClockMapping {
    bool initialized_now{false};
    bool refreshed{false};
    int64_t offset_before_us{0};
    int64_t offset_after_us{0};
    int64_t anchor_system_us{0};
    int64_t anchor_device_us{0};
    bool ready{false};
    int64_t candidate_offset_us{0};
    int64_t target_offset_us{0};
    int64_t correction_us{0};
    int64_t residual_us{0};
    int64_t delivery_excess_us{0};
    bool sample_rejected{false};
    int64_t system_step_us{0};
    size_t window_samples{0};
};

// Device -> steady clock, followed by a fixed steady -> UNIX epoch bridge.
// A lower-decile delivery offset estimates the low-latency envelope, not
// exposure time: fixed transport latency is unobservable from these samples.
// Thread-affine. One update per delivered frameset keeps other channels from
// weighting the estimator twice or mixing sink processing time into the fit.
class HardwareClockOffset {
public:
    // Empty during the first second (at least 8 delivery samples). Nothing
    // is published until the initial calibration is based on multiple frames.
    auto to_unix_us(int64_t device_us, const FrameDelivery& delivery,
                    ClockMapping* diagnostic = nullptr,
                    bool observe = true) -> std::optional<int64_t> {
        ClockMapping snapshot;
        snapshot.offset_before_us = initialized_ ? unix_offset_us() : 0;
        if (!initialized_) {
            if (!observe || delivery.clock_read_span_us > 1000) {
                snapshot.sample_rejected = observe;
                if (diagnostic)
                    *diagnostic = snapshot;
                return std::nullopt;
            }
            epoch_offset_us_ = delivery.system_us - delivery.monotonic_us;
            offset_us_ = static_cast<double>(delivery.monotonic_us - device_us);
            target_offset_us_ = static_cast<int64_t>(offset_us_);
            first_delivery_us_ = delivery.monotonic_us;
            initialized_ = true;
            snapshot.initialized_now = true;
        }
        snapshot.system_step_us = delivery.system_us - delivery.monotonic_us - epoch_offset_us_;
        snapshot.candidate_offset_us = delivery.monotonic_us - device_us + epoch_offset_us_;
        // Other robot/camera streams still use wall time. Continuing across a
        // large wall-clock step would silently put them in different epochs.
        if (delivery.clock_read_span_us <= 1000 && std::abs(snapshot.system_step_us) > 10000) {
            if (diagnostic)
                *diagnostic = snapshot;
            throw std::runtime_error(
                "host wall/steady clock offset changed by >10 ms; restart capture to recalibrate "
                "camera timestamps");
        }
        if (observe && (!last_delivery_us_ || delivery.monotonic_us != *last_delivery_us_)) {
            if (last_delivery_us_ &&
                (delivery.monotonic_us < *last_delivery_us_ || device_us <= last_device_us_)) {
                throw std::runtime_error(
                    "camera/host clock reset or regressed; restart capture to recalibrate "
                    "timestamps");
            }
            const int64_t elapsed = last_delivery_us_ ? device_us - last_device_us_ : 0;
            const int64_t candidate = delivery.monotonic_us - device_us;
            // Ignore delayed clock reads and positive delivery outliers once
            // calibrated. They indicate scheduling/queue delay, not drift.
            snapshot.sample_rejected = delivery.clock_read_span_us > 1000 ||
                                       (ready_ && candidate > target_offset_us_ + 20000);
            while (!samples_.empty() && delivery.monotonic_us - samples_.front().time_us > 5000000)
                samples_.pop_front();
            if (!snapshot.sample_rejected) {
                samples_.push_back({delivery.monotonic_us, candidate, device_us});
                // Also bound memory at very high input rates.
                if (samples_.size() > 2048)
                    samples_.pop_front();
            }
            if (samples_.size() >= 8) {
                std::vector<Sample> ordered(samples_.begin(), samples_.end());
                const auto index = ordered.size() / 10;
                std::nth_element(
                    ordered.begin(), ordered.begin() + index, ordered.end(),
                    [](const auto& a, const auto& b) { return a.offset_us < b.offset_us; });
                const auto& anchor = ordered[index];
                target_offset_us_ = anchor.offset_us;
                anchor_device_us_ = anchor.device_us;
                anchor_unix_us_ = anchor.time_us + epoch_offset_us_;
                if (!ready_ && delivery.monotonic_us - first_delivery_us_ >= 1000000) {
                    offset_us_ = static_cast<double>(target_offset_us_);
                    ready_ = true;
                }
            }
            if (ready_ && elapsed > 0) {
                // ~1 s low-pass response, capped at 5% of device elapsed time
                // (and 5 ms after a long gap). This catches startup queue
                // settling without collapsing a 33 ms frame interval to 1 us.
                const auto step = static_cast<double>(std::min<int64_t>(elapsed, 100000));
                const auto correction = (static_cast<double>(target_offset_us_) - offset_us_) *
                                        step / (1000000.0 + step);
                offset_us_ += std::clamp(correction, -step * 0.05, step * 0.05);
            }
            snapshot.refreshed = true;
            last_device_us_ = device_us;
            last_delivery_us_ = delivery.monotonic_us;
        }
        snapshot.ready = ready_;
        snapshot.offset_after_us = unix_offset_us();
        snapshot.anchor_system_us = anchor_unix_us_;
        snapshot.anchor_device_us = anchor_device_us_;
        snapshot.target_offset_us = target_offset_us_ + epoch_offset_us_;
        snapshot.correction_us = snapshot.offset_after_us - snapshot.offset_before_us;
        snapshot.residual_us = snapshot.target_offset_us - snapshot.offset_after_us;
        snapshot.delivery_excess_us = snapshot.candidate_offset_us - snapshot.target_offset_us;
        snapshot.window_samples = samples_.size();
        if (diagnostic)
            *diagnostic = snapshot;
        if (!ready_)
            return std::nullopt;
        return device_us + snapshot.offset_after_us;
    }

private:
    struct Sample {
        int64_t time_us;
        int64_t offset_us;
        int64_t device_us;
    };
    auto unix_offset_us() const -> int64_t {
        return epoch_offset_us_ + static_cast<int64_t>(std::llround(offset_us_));
    }
    bool initialized_{false};
    bool ready_{false};
    double offset_us_{0};
    int64_t target_offset_us_{0};
    int64_t epoch_offset_us_{0};
    int64_t first_delivery_us_{0};
    std::optional<int64_t> last_delivery_us_;
    int64_t last_device_us_{0};
    int64_t anchor_unix_us_{0};
    int64_t anchor_device_us_{0};
    std::deque<Sample> samples_;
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
            "processing_end_monotonic_us,previous_log_write_us,"
            "mapping_ready,candidate_offset_us,target_offset_us,correction_us,mapping_residual_us,"
            "delivery_excess_us,clock_sample_rejected,system_step_us,window_samples,mapping_"
            "method\n";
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
        if (row.mapping) {
            const auto& m = *row.mapping;
            field(m.ready);
            field(m.candidate_offset_us);
            field(m.target_offset_us);
            field(m.correction_us);
            field(m.residual_us);
            field(m.delivery_excess_us);
            field(m.sample_rejected);
            field(m.system_step_us);
            field(m.window_samples);
        } else {
            for (int i = 0; i < 9; ++i)
                field("");
        }
        field("steady_window_slew_v1");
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
