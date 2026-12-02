#include "../src/timing_diagnostics.hpp"

#include <fstream>
#include <map>
#include <vector>

using namespace rollio::realsense;

static void require(bool condition, const char* message) {
    if (!condition)
        throw std::runtime_error(message);
}

static auto split(const std::string& line) -> std::vector<std::string> {
    std::vector<std::string> fields;
    std::istringstream stream(line);
    std::string value;
    while (std::getline(stream, value, ','))
        fields.push_back(value);
    return fields;
}

// Tests remain in the existing CTest target; no camera, CAN or live IPC is opened.
static auto delivery_at(int64_t monotonic) -> FrameDelivery {
    return {monotonic, monotonic + 1700000000000000LL, 10, 33333};
}

static void run_mapping_tests() {
    constexpr int64_t step = 33333;
    constexpr int64_t offset = 100000000;
    HardwareClockOffset clock;
    ClockMapping mapping;
    auto uncertain_start = delivery_at(1000000 + offset);
    uncertain_start.clock_read_span_us = 50000;
    uncertain_start.system_us += 20000;
    require(!clock.to_unix_us(1000000, uncertain_start, &mapping) && mapping.sample_rejected,
            "uncertain initial epoch bridge accepted");
    require(!clock.to_unix_us(999500, delivery_at(1000000 + offset), &mapping, false),
            "secondary channel initialized shared mapping");
    std::optional<int64_t> previous;
    int64_t previous_device = 0;
    int64_t last_host = 0;
    size_t rejected = 0;
    // Five-second boundary spikes plus a gradual 420 ms queue drain, as in
    // the saved field capture. Host delivery always remains monotonic.
    for (int64_t i = 0; i < 3600; ++i) {
        const auto device = 1000000 + i * step;
        const int64_t settling = std::clamp<int64_t>(i - 300, 0, 1500) * 280;
        const auto delay = i == 150 || i == 300 ? 185000 : 0;
        const auto host = std::max(last_host + 100, device + offset - settling + delay);
        const auto mapped = clock.to_unix_us(device, delivery_at(host), &mapping);
        if (i < 31)
            require(!mapped, "published during initial one-second calibration");
        if (mapped) {
            require(*mapped == device + mapping.offset_after_us, "mapping diagnostic mismatch");
            if (previous) {
                const auto gap = *mapped - *previous;
                const auto delta = device - previous_device;
                require(gap >= delta * 95 / 100 - 1 && gap <= delta * 105 / 100 + 1,
                        "correction collapsed or stretched frame cadence");
            }
            // A second channel in the same frameset must not update the fit.
            ClockMapping secondary;
            const auto other = clock.to_unix_us(device - 500, delivery_at(host), &secondary);
            require(other && *other == *mapped - 500 && !secondary.refreshed,
                    "same frameset calibrated more than once");
            previous = mapped;
            previous_device = device;
        }
        rejected += mapping.sample_rejected;
        last_host = host;
    }
    require(rejected > 0, "delivery latency outliers were not rejected");
    require(std::abs(mapping.residual_us) < 1000, "mapping did not settle after queue drain");
    ClockMapping secondary;
    require(
        clock.to_unix_us(previous_device - step, delivery_at(last_host + 100), &secondary, false)
                .has_value() &&
            !secondary.refreshed,
        "a secondary stream changed the shared clock fit");
    // Signed crystal drift for 20 minutes: never lock the initial offset forever.
    for (const int64_t ppm : {-200, 200}) {
        HardwareClockOffset drifting;
        ClockMapping drift;
        for (int64_t i = 0; i < 36000; ++i) {
            const auto device = 2000000 + i * step;
            const auto host = device + offset + (i * step * ppm) / 1000000;
            const auto mapped = drifting.to_unix_us(device, delivery_at(host), &drift);
            if (mapped && i > 300)
                require(std::abs(*mapped - delivery_at(host).system_us) < 5000,
                        "device drift accumulated instead of being tracked");
        }
    }
    // Incompatible wall-clock changes must not silently split robot/camera time bases.
    bool failed = false;
    try {
        auto jumped = delivery_at(last_host + step);
        jumped.system_us += 100000;
        clock.to_unix_us(previous_device + step, jumped);
    } catch (const std::runtime_error&) {
        failed = true;
    }
    require(failed, "wall-clock step silently accepted");
    failed = false;
    try {
        clock.to_unix_us(previous_device - step, delivery_at(last_host + step));
    } catch (const std::runtime_error&) {
        failed = true;
    }
    require(failed, "device clock reset silently accepted");
    // A large sampling bracket must not contaminate the estimator.
    auto slow_read = delivery_at(last_host + step);
    slow_read.clock_read_span_us = 50000;
    slow_read.system_us += 20000;
    clock.to_unix_us(previous_device + step, slow_read, &mapping);
    require(mapping.sample_rejected, "uncertain host clock sample accepted");
}

// Optional replay of an existing diagnostic CSV through the exact production
// mapper. Invoked by the normal build.py test entry using an environment path.
static void replay_saved_csv_if_requested() {
    const auto* path = std::getenv("ROLLIO_REALSENSE_TIMING_REPLAY");
    if (!path || !*path)
        return;
    std::ifstream input(path);
    require(input.is_open(), "cannot open requested timing replay CSV");
    std::string line;
    std::getline(input, line);
    const auto header = split(line);
    std::map<std::string, size_t> columns;
    for (size_t i = 0; i < header.size(); ++i)
        columns[header[i]] = i;
    HardwareClockOffset clock;
    std::optional<int64_t> previous;
    int64_t previous_device = 0;
    int64_t min_gap = INT64_MAX, max_gap = 0, last_residual = 0, max_residual = 0;
    int64_t first_delivery = 0, last_settling = 0;
    size_t frames = 0, warmup = 0, settling = 0;
    while (std::getline(input, line)) {
        const auto fields = split(line);
        require(fields.size() == header.size(), "replay CSV row width mismatch");
        const auto get = [&](const char* key) -> const std::string& {
            return fields.at(columns.at(key));
        };
        if (get("disposition") != "published" || get("device_us").empty())
            continue;
        const auto device = std::stoll(get("device_us"));
        FrameDelivery delivery{
            std::stoll(get("delivery_monotonic_us")), std::stoll(get("delivery_system_us")),
            std::stoll(get("clock_read_span_us")), std::stoll(get("wait_for_frames_us"))};
        if (!first_delivery)
            first_delivery = delivery.monotonic_us;
        ClockMapping mapping;
        const auto mapped = clock.to_unix_us(device, delivery, &mapping);
        if (!mapped) {
            ++warmup;
            continue;
        }
        if (previous) {
            const int64_t gap = *mapped - *previous;
            const int64_t delta = device - previous_device;
            require(gap >= delta * 95 / 100 - 1 && gap <= delta * 105 / 100 + 1,
                    "saved trace replay violates slew bound");
            min_gap = std::min(min_gap, gap);
            max_gap = std::max(max_gap, gap);
        }
        ++frames;
        settling += std::abs(mapping.residual_us) > 20000;
        if (std::abs(mapping.residual_us) > 20000)
            last_settling = delivery.monotonic_us - first_delivery;
        max_residual = std::max(max_residual, std::abs(mapping.residual_us));
        last_residual = mapping.residual_us;
        previous = mapped;
        previous_device = device;
    }
    require(frames > 0, "replay produced no frames");
    std::cout << "clock replay path=" << path << " frames=" << frames << " warmup=" << warmup
              << " min_gap_us=" << min_gap << " max_gap_us=" << max_gap
              << " settling_frames=" << settling << " last_settling_us=" << last_settling
              << " max_residual_us=" << max_residual << " final_residual_us=" << last_residual
              << '\n';
}

int main() {
    try {
        run_mapping_tests();
        replay_saved_csv_if_requested();
        const auto delivery = capture_delivery(monotonic_us_now());
        require(delivery.wait_us >= 0 && delivery.clock_read_span_us >= 0 && delivery.system_us > 0,
                "invalid host clock snapshot");

        char directory[] = "/tmp/rollio-camera-timing-test-XXXXXX";
        require(mkdtemp(directory) != nullptr, "temporary directory failed");
        struct Cleanup {
            std::filesystem::path path;
            ~Cleanup() {
                std::error_code error;
                std::filesystem::remove_all(path, error);
            }
        } cleanup{directory};
        TimingCsv disabled("", "disabled");
        disabled.write({});
        require(!disabled.enabled() && disabled.path().empty(), "disabled log opened a file");
        std::string path;
        {
            TimingCsv log(directory, "serial/bus/color");
            TimingCsv other(directory, "serial/bus/color");
            path = log.path();
            require(path != other.path(), "log filename collision");
            TimingRow published;
            published.sdk_frame_number = 42;
            published.raw_device_us = 12;
            published.device_us = 4294967308LL;
            published.delivery = delivery;
            published.mapping = ClockMapping{false, true, 100, -500, 4294966808LL, 4294967308LL};
            published.mapped_unix_us = 4294966808LL;
            published.published_us = 4294970001ULL;
            published.previous_published_us = 4294970000ULL;
            published.published_index = 8;
            published.clamp_adjustment_us = 3193;
            published.clamps = 1;
            log.write(published);
            TimingRow duplicate;
            duplicate.sdk_frame_number = 42;
            duplicate.raw_device_us = 12;
            duplicate.disposition = "duplicate";
            duplicate.duplicate_drops = 1;
            log.write(duplicate);
            TimingRow late;
            late.sdk_frame_number = 41;
            late.disposition = "out_of_order";
            late.source = "sdk_fallback";
            late.device_delta_us = -33333;
            late.out_of_order_drops = 1;
            log.write(late);
        }  // Close must flush the buffered tail, even with no 1-second interval.
        std::ifstream input(path);
        std::string line;
        std::getline(input, line);
        const auto header = split(line);
        require(header.size() == 39, "CSV schema changed unexpectedly");
        std::vector<std::map<std::string, std::string>> rows;
        while (std::getline(input, line)) {
            const auto fields = split(line);
            require(fields.size() == header.size(), "CSV header/row length mismatch");
            std::map<std::string, std::string> row;
            for (size_t i = 0; i < header.size(); ++i)
                row[header[i]] = fields[i];
            rows.push_back(row);
        }
        require(rows.size() == 3, "buffered tail lost");
        require(rows[0]["offset_after_us"] == "-500" && rows[0]["published_us"] == "4294970001" &&
                    rows[0]["clamp_adjustment_us"] == "3193",
                "signed/64-bit data corrupted");
        require(rows[0]["mapping_method"] == "steady_window_slew_v1" &&
                    rows[0]["clock_sample_rejected"] == "0",
                "mapping diagnostics missing");
        for (size_t i = 1; i < rows.size(); ++i) {
            require(rows[i]["published_us"].empty() && rows[i]["mapped_unix_us"].empty() &&
                        rows[i]["offset_refreshed"].empty() && rows[i]["published_index"].empty(),
                    "dropped frame has fabricated mapping or publication");
        }
        require(rows[1]["disposition"] == "duplicate" && rows[2]["device_delta_us"] == "-33333",
                "drop diagnostics corrupted");
        bool threw = false;
        try {
            TimingCsv impossible(path, "invalid-directory");
        } catch (const std::exception&) {
            threw = true;
        }
        require(threw, "invalid log path silently ignored");
        std::cout << "camera timing offline tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
