#pragma once

#include <cstdint>
#include <deque>
#include <string>
#include <vector>

namespace fil::devices { class Dbc; }

namespace fil::gui {

struct CanTraffic;

struct PlotPoint {
    std::uint64_t time_ns;
    double value;
    std::uint64_t sequence;
};

class SignalHistory {
public:
    static constexpr std::uint64_t span_ns = 10'000'000'000U;

    void add(PlotPoint point);
    [[nodiscard]] const PlotPoint* latest() const;
    [[nodiscard]] std::vector<PlotPoint> slice(std::uint64_t start_ns, std::uint64_t end_ns) const;

private:
    // Keep short spikes as well as the start and end of each 20 ms bucket.
    struct Bucket {
        PlotPoint first;
        PlotPoint minimum;
        PlotPoint maximum;
        PlotPoint last;
    };
    std::deque<Bucket> buckets_;
};

struct CanSignalKey {
    std::string bus;
    std::string source;
    std::uint32_t id;
    bool extended;
    bool transmit;
    std::string signal;

    bool operator==(const CanSignalKey&) const = default;
};

struct CanSignalPlot {
    CanSignalKey key;
    std::string message;
    std::string unit;
    SignalHistory history;

    void observe(const CanTraffic& frame, const devices::Dbc& database);
};

} // namespace fil::gui
