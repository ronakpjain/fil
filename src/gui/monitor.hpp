#pragma once

#include "fil/sim/trace.hpp"

#include <array>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fil::gui {

enum class PaneKind { gpio, adc, can };

struct Pane {
    PaneKind kind;
    bool visible;
};

struct PaneLayout {
    std::array<Pane, 3> order{{{PaneKind::gpio, true}, {PaneKind::adc, true}, {PaneKind::can, true}}};
    bool stacked{false};

    [[nodiscard]] static PaneLayout load();
    void save() const;
    [[nodiscard]] bool shows(PaneKind kind) const;
};

struct AdcPoint {
    std::uint64_t time_ns;
    std::uint16_t value;
};

struct CanTraffic {
    bool transmit;
    bool fd;
    std::uint64_t time_ns;
    std::uint64_t sequence;
    std::string id;
    std::string length;
    std::string data;
    std::string source;
    std::optional<sim::CanTraceFrame> payload;
    std::string bus;
};

using TraceFields = std::vector<sim::TraceField>;

class MonitorHistory {
public:
    // Returns the newly stored CAN frame, if any. Its reference is valid for immediate use.
    const CanTraffic* observe(std::uint64_t now, std::uint64_t sequence, std::string_view source,
                              std::string_view type, const TraceFields& fields);
    [[nodiscard]] const std::deque<AdcPoint>& adc(const std::string& source, std::size_t channel) const;
    [[nodiscard]] const std::deque<CanTraffic>& can(const std::string& bus) const;

private:
    std::map<std::pair<std::string, std::size_t>, std::deque<AdcPoint>> adc_;
    std::map<std::string, std::deque<CanTraffic>> can_;
};

} // namespace fil::gui
