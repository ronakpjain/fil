#include "monitor.hpp"

#include "preferences.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <fstream>
#include <optional>
#include <stdexcept>

namespace fil::gui {
namespace {

constexpr std::string_view pane_names[]{"gpio", "adc", "can"};

std::optional<unsigned> number(std::string_view text) {
    if (text.empty()) return std::nullopt;
    unsigned value = 0U;
    const auto parsed = std::from_chars(text.data(), text.data() + text.size(), value);
    if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size()) return std::nullopt;
    return value;
}

std::string hexData(std::string_view data) {
    std::string formatted;
    unsigned digits = 0;
    for (const char byte : data) {
        const auto character = static_cast<unsigned char>(byte);
        if (std::isspace(character)) continue;
        if (digits != 0U && digits % 2U == 0U) formatted += ' ';
        formatted += static_cast<char>(std::toupper(character));
        ++digits;
    }
    return formatted;
}

} // namespace

PaneLayout PaneLayout::load() {
    const auto directory = preferenceDirectory();
    if (directory.empty()) return {};
    std::ifstream input(directory / "panes");
    PaneLayout layout;
    std::string version;
    if (!(input >> version >> layout.stacked) || version != "v1") return {};
    std::array<bool, 3> seen{};
    for (auto& entry : layout.order) {
        std::string name;
        if (!(input >> name >> entry.visible)) return {};
        const auto match = std::ranges::find(pane_names, name);
        if (match == std::end(pane_names)) return {};
        const auto index = static_cast<std::size_t>(match - std::begin(pane_names));
        if (seen[index]) return {};
        seen[index] = true;
        entry.kind = static_cast<PaneKind>(index);
    }
    return layout;
}

void PaneLayout::save() const {
    const auto directory = preferenceDirectory();
    if (directory.empty()) throw std::runtime_error("Set HOME or XDG_CONFIG_HOME to save the layout");
    replacePreferenceFile(directory / "panes", [&](std::ostream& output) {
        output << "v1 " << stacked << '\n';
        for (const auto& pane : order) {
            output << pane_names[static_cast<std::size_t>(pane.kind)] << ' ' << pane.visible << '\n';
        }
    });
}

bool PaneLayout::shows(PaneKind kind) const {
    return std::ranges::any_of(order, [kind](const Pane& pane) { return pane.kind == kind && pane.visible; });
}

const CanTraffic* MonitorHistory::observe(std::uint64_t now, std::uint64_t sequence,
                                         std::string_view source, std::string_view type,
                                         const TraceFields& fields) {
    const auto field = [&](std::string_view key) -> std::string_view {
        const auto match = std::ranges::find(fields, key, &TraceFields::value_type::first);
        return match == fields.end() ? std::string_view{} : match->second;
    };
    if (type == "adc_sample") {
        const auto channel = number(field("channel"));
        const auto value = number(field("value"));
        if (!channel || *channel >= 20U || !value || *value > 4095U) return nullptr;
        const auto key = std::pair{std::string(source), static_cast<std::size_t>(*channel)};
        if (adc_.size() >= 4096U && !adc_.contains(key)) return nullptr;
        auto& samples = adc_[key];
        const AdcPoint point{now, static_cast<std::uint16_t>(*value)};
        constexpr std::uint64_t bucket_ns = 20'000'000U;
        if (!samples.empty() && now < samples.back().time_ns) return nullptr;
        if (!samples.empty() && now / bucket_ns == samples.back().time_ns / bucket_ns) {
            samples.back() = point;
        } else {
            if (samples.size() == 180U) samples.pop_front();
            samples.push_back(point);
        }
    } else if (type == "can_tx" || type == "can_rx") {
        const auto bus = std::string(field("bus"));
        if (bus.empty() || field("id").empty()) return nullptr;
        if (can_.size() >= 256U && !can_.contains(bus)) return nullptr;
        auto& frames = can_[bus];
        if (frames.size() == 512U) frames.pop_front();
        frames.push_back({type == "can_tx", field("fd") == "true", now, sequence,
                          std::string(field("id")), std::string(field("length")),
                          hexData(field("data")), std::string(source), sim::parseCanTraceFrame(fields), bus});
        return &frames.back();
    }
    return nullptr;
}

const std::deque<AdcPoint>& MonitorHistory::adc(const std::string& source, std::size_t channel) const {
    static const std::deque<AdcPoint> empty;
    const auto found = adc_.find({source, channel});
    return found == adc_.end() ? empty : found->second;
}

const std::deque<CanTraffic>& MonitorHistory::can(const std::string& bus) const {
    static const std::deque<CanTraffic> empty;
    const auto found = can_.find(bus);
    return found == can_.end() ? empty : found->second;
}

} // namespace fil::gui
