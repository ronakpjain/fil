#include "can_log.hpp"

#include "fil/devices/dbc.hpp"

#include <algorithm>
#include <array>
#include <charconv>

namespace fil::gui {
namespace {

char lower(char value) {
    return value >= 'A' && value <= 'Z' ? static_cast<char>(value - 'A' + 'a') : value;
}

bool contains(std::string_view text, std::string_view query) {
    return !std::ranges::search(text, query, [](char lhs, char rhs) {
        return lower(lhs) == lower(rhs);
    }).empty();
}

std::optional<std::uint32_t> hexId(std::string_view text) {
    if (text.starts_with("0x") || text.starts_with("0X")) text.remove_prefix(2);
    if (text.empty()) return std::nullopt;
    std::uint32_t id = 0;
    const auto result = std::from_chars(text.data(), text.data() + text.size(), id, 16);
    if (result.ec != std::errc{} || result.ptr != text.data() + text.size() || id > 0x1fffffffU) {
        return std::nullopt;
    }
    return id;
}

void appendCsvField(std::string& output, std::string_view field) {
    if (field.find_first_of(",\"\r\n") == std::string_view::npos) {
        output += field;
        return;
    }
    output += '"';
    for (const char character : field) {
        if (character == '"') output += '"';
        output += character;
    }
    output += '"';
}

} // namespace

std::vector<const CanTraffic*> filterCanLog(
    const std::deque<CanTraffic>& frames, CanDirection direction, std::string_view query,
    const devices::Dbc* decoder) {
    const auto first = query.find_first_not_of(" \t");
    query = first == std::string_view::npos
        ? std::string_view{} : query.substr(first, query.find_last_not_of(" \t") - first + 1U);
    const auto id = hexId(query);
    std::vector<const CanTraffic*> rows;
    rows.reserve(frames.size());
    for (const auto& frame : frames) {
        if (direction != CanDirection::all && frame.transmit != (direction == CanDirection::tx)) continue;
        if (query.empty() || (id && frame.payload && frame.payload->id == *id)
            || contains(frame.id, query) || contains(frame.source, query)) {
            rows.push_back(&frame);
        } else if (decoder != nullptr && frame.payload
                   && contains(decoder->messageName(frame.payload->id, frame.payload->extended,
                                                    frame.payload->data.size()), query)) {
            rows.push_back(&frame);
        }
    }
    return rows;
}

std::string canLogCsv(std::string_view bus, std::span<const CanTraffic* const> rows,
                      const devices::Dbc* decoder) {
    std::string csv = "time_ns,bus,direction,source,id,extended,fd,data,message,signals\r\n";
    for (const auto* frame : rows) {
        const auto time = std::to_string(frame->time_ns);
        auto decoded = decoder != nullptr && frame->payload
            ? decoder->decode(frame->payload->id, frame->payload->extended, frame->payload->data)
            : std::nullopt;
        std::string signals;
        if (decoded) {
            for (const auto& signal : decoded->signals) {
                if (!signals.empty()) signals += "; ";
                signals += signal.name + "=" + signal.value;
            }
        }
        const std::array<std::string_view, 10> fields{
            time, bus, frame->transmit ? "TX" : "RX", frame->source, frame->id,
            frame->payload ? (frame->payload->extended ? "true" : "false") : "",
            frame->fd ? "true" : "false", frame->data,
            decoded ? std::string_view(decoded->name) : std::string_view{}, signals
        };
        for (std::size_t index = 0; index < fields.size(); ++index) {
            if (index != 0U) csv += ',';
            appendCsvField(csv, fields[index]);
        }
        csv += "\r\n";
    }
    return csv;
}

} // namespace fil::gui
