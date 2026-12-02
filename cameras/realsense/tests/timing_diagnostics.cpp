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

int main() {
    try {
        // A diagnostic snapshot must report the EXACT offset used, including
        // hard refreshes that move mapped time backward in this synthetic run.
        HardwareClockOffset clock(std::chrono::seconds(5));
        ClockMapping first, before, refreshed, after;
        const int64_t device = 100000;
        const auto a = clock.to_unix_us(device, &first);
        require(first.initialized_now && first.refreshed, "initial anchor missing");
        require(a == first.anchor_system_us && first.anchor_device_us == device,
                "initial anchor differs from mapped value");
        const auto b = clock.to_unix_us(device + 4999999, &before);
        require(!before.refreshed && b - a == 4999999, "refresh occurred too early");
        const auto c = clock.to_unix_us(device + 5000000, &refreshed);
        require(refreshed.refreshed && !refreshed.initialized_now, "refresh missing");
        require(refreshed.offset_before_us == first.offset_after_us &&
                    c == refreshed.anchor_system_us &&
                    c == device + 5000000 + refreshed.offset_after_us,
                "refresh diagnostic differs from actual mapping");
        const auto d = clock.to_unix_us(device + 5033333, &after);
        require(!after.refreshed && d - c == 33333, "post-refresh cadence changed");
        require(clock.to_unix_us(device + 5066666) - d == 33333,
                "disabled diagnostic changes mapping");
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
        require(header.size() == 29, "CSV schema changed unexpectedly");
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
