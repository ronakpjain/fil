#include "signal_plot.hpp"

#include "monitor.hpp"

#include "fil/devices/dbc.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace fil::gui {

void SignalHistory::add(PlotPoint point) {
    constexpr std::uint64_t bucket_ns = 20'000'000U;
    if (!std::isfinite(point.value)) return;
    if (!buckets_.empty()) {
        auto& previous = buckets_.back();
        if (point.time_ns < previous.last.time_ns) return;
        if (point.time_ns / bucket_ns == previous.first.time_ns / bucket_ns) {
            previous.last = point;
            if (point.value < previous.minimum.value) previous.minimum = point;
            if (point.value > previous.maximum.value) previous.maximum = point;
            return;
        }
    }
    while (!buckets_.empty() && point.time_ns - buckets_.front().last.time_ns > span_ns) {
        buckets_.pop_front();
    }
    buckets_.push_back({point, point, point, point});
}

const PlotPoint* SignalHistory::latest() const {
    return buckets_.empty() ? nullptr : &buckets_.back().last;
}

std::vector<PlotPoint> SignalHistory::slice(std::uint64_t start_ns, std::uint64_t end_ns) const {
    std::vector<PlotPoint> points;
    for (const auto& bucket : buckets_) {
        if (bucket.last.time_ns < start_ns) continue;
        if (bucket.first.time_ns > end_ns) break;
        std::array envelope{bucket.first, bucket.minimum, bucket.maximum, bucket.last};
        std::ranges::sort(envelope, {}, &PlotPoint::sequence);
        for (const auto& point : envelope) {
            if (point.time_ns >= start_ns && point.time_ns <= end_ns
                && (points.empty() || point.sequence != points.back().sequence)) {
                points.push_back(point);
            }
        }
    }
    return points;
}

void CanSignalPlot::observe(const CanTraffic& frame, const devices::Dbc& database) {
    if (!frame.payload || frame.payload->id != key.id || frame.payload->extended != key.extended
        || frame.transmit != key.transmit || frame.bus != key.bus || frame.source != key.source) return;
    const auto physical = database.physicalValue(key.id, key.extended, frame.payload->data, key.signal);
    if (physical) history.add({frame.time_ns, *physical, frame.sequence});
}

} // namespace fil::gui
