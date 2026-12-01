#include "fil/sim/trace.hpp"

#include "fil/devices/can_bus.hpp"

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <ostream>
#include <sstream>
#include <utility>

namespace fil::sim {

std::optional<CanTraceFrame> parseCanTraceFrame(const std::span<const TraceField> fields) {
    const auto field = [&](std::string_view key) -> std::string_view {
        const auto match = std::ranges::find(fields, key, &TraceField::first);
        return match == fields.end() ? std::string_view{} : match->second;
    };
    auto id = field("id");
    const auto dlc = field("dlc");
    const auto data = field("data");
    if (!id.starts_with("0x") || id.size() < 3U || dlc.empty()) return std::nullopt;
    id.remove_prefix(2);
    CanTraceFrame frame;
    frame.extended = field("extended") == "true";
    frame.fd = field("fd") == "true";
    frame.brs = field("brs") == "true";
    const auto identifier = std::from_chars(id.data(), id.data() + id.size(), frame.id, 16);
    const auto length = std::from_chars(dlc.data(), dlc.data() + dlc.size(), frame.dlc);
    if (identifier.ec != std::errc{} || identifier.ptr != id.data() + id.size()
        || frame.id > (frame.extended ? 0x1fffffffU : 0x7ffU)
        || length.ec != std::errc{} || length.ptr != dlc.data() + dlc.size()
        || frame.dlc > (frame.fd ? 15U : 8U)
        || data.size() != devices::dlcToLength(frame.dlc) * 2U) return std::nullopt;
    frame.data.reserve(data.size() / 2U);
    for (std::size_t index = 0; index < data.size(); index += 2U) {
        const char* start = data.data() + index;
        std::uint8_t byte = 0;
        const auto parsed = std::from_chars(start, start + 2, byte, 16);
        if (parsed.ec != std::errc{} || parsed.ptr != start + 2) return std::nullopt;
        frame.data.push_back(byte);
    }
    return frame;
}
namespace {

void writeEscaped(std::ostream& output, const std::string_view text) {
    static constexpr char hexadecimal[] = "0123456789abcdef";
    for (const char character : text) {
        const auto byte = static_cast<std::uint8_t>(character);
        switch (byte) {
        case '"': output << "\\\""; break;
        case '\\': output << "\\\\"; break;
        case '\b': output << "\\b"; break;
        case '\f': output << "\\f"; break;
        case '\n': output << "\\n"; break;
        case '\r': output << "\\r"; break;
        case '\t': output << "\\t"; break;
        default:
            if (byte < 0x20U) {
                output << "\\u00" << hexadecimal[byte >> 4U] << hexadecimal[byte & 0x0fU];
            } else {
                output << static_cast<char>(byte);
            }
            break;
        }
    }
}

std::string booleanText(const bool value) {
    return value ? "true" : "false";
}

} // namespace

namespace {

// Worker threads announce which lane they are running so record() can route
// lane-local events into a per-lane buffer instead of the shared record vector.
thread_local std::size_t g_current_lane = TraceRecorder::coordinator_lane;

} // namespace

void TraceRecorder::setCurrentLane(const std::size_t lane) noexcept {
    g_current_lane = lane;
}

void TraceRecorder::clearCurrentLane() noexcept {
    g_current_lane = coordinator_lane;
}

std::size_t TraceRecorder::currentLane() noexcept {
    return g_current_lane;
}

bool TraceRecorder::passesFilter(const std::string_view type) const noexcept {
    if (allowlist_.empty()) return true;
    return std::find(allowlist_.begin(), allowlist_.end(), type) != allowlist_.end();
}

bool TraceRecorder::records(const std::string_view type) const noexcept {
    return enabled_ && passesFilter(type);
}

void TraceRecorder::beginLaneCapture(const std::size_t lane_count) {
    capture_mode_ = CaptureMode::lane_buffered;
    lane_records_.resize(lane_count);
    for (auto& lane : lane_records_) lane.clear();
}

void TraceRecorder::flushLaneCapture() {
    capture_mode_ = CaptureMode::live;
    std::size_t captured = 0U;
    for (const auto& lane : lane_records_) captured += lane.size();
    std::vector<TraceRecord> pending;
    pending.reserve(captured);
    // lane_records_ is indexed by lane, so appending lanes in order and using a
    // stable sort keeps (lane, per-lane insertion) order for equal timestamps.
    for (auto& lane : lane_records_) {
        for (auto& record : lane) pending.push_back(std::move(record));
        lane.clear();
    }
    std::stable_sort(pending.begin(), pending.end(), [](const TraceRecord& a, const TraceRecord& b) {
        return a.time_ns < b.time_ns;
    });
    for (auto& record : pending) {
        record.sequence = next_sequence_++;
        appendRecord(std::move(record));
    }
}

void TraceRecorder::appendRecord(TraceRecord record) {
    if (retain_records_) {
        records_.push_back(std::move(record));
        if (observer_) {
            // Copy so an observer that recursively appends cannot observe a
            // moved-from element after records_ reallocates.
            const TraceRecord observed = records_.back();
            observer_(observed);
        }
    } else if (observer_) {
        observer_(record);
    }
}

std::uint64_t TraceRecorder::record(
    const SimTimeNs time_ns,
    std::string source,
    std::string type,
    std::vector<TraceField> fields
) {
    if (!enabled_) return next_sequence_;
    if (!passesFilter(type)) {
        // Capture keeps worker threads off the shared sequence counter.
        if (capture_mode_ == CaptureMode::lane_buffered) return next_sequence_;
        return next_sequence_++;
    }
    if (capture_mode_ == CaptureMode::lane_buffered && currentLane() != coordinator_lane
        && currentLane() < lane_records_.size()) {
        lane_records_[currentLane()].push_back(TraceRecord{
            time_ns, 0U, std::move(source), std::move(type), std::move(fields),
        });
        return next_sequence_;
    }
    const std::uint64_t sequence = next_sequence_++;
    appendRecord(TraceRecord{
        time_ns, sequence, std::move(source), std::move(type), std::move(fields),
    });
    return sequence;
}

std::uint64_t TraceRecorder::recordCanFrame(
    const SimTimeNs time_ns,
    std::string source,
    const bool transmit,
    const CanTraceFrame& frame,
    std::string bus,
    std::string origin
) {
    if (!enabled_) return next_sequence_;
    // Skip field formatting for types no consumer selected; record() would
    // discard the formatted fields below, but only after paying for them.
    if (!passesFilter(transmit ? "can_tx" : "can_rx")) {
        if (capture_mode_ == CaptureMode::lane_buffered) return next_sequence_;
        return next_sequence_++;
    }
    std::ostringstream id;
    id << "0x" << std::hex << frame.id;
    std::vector<TraceField> fields{
        {"id", id.str()},
        {"extended", booleanText(frame.extended)},
        {"fd", booleanText(frame.fd)},
        {"brs", booleanText(frame.brs)},
        {"dlc", std::to_string(frame.dlc)},
        {"length", std::to_string(frame.data.size())},
        {"data", hexBytes(frame.data)},
    };
    if (!bus.empty()) fields.emplace_back("bus", std::move(bus));
    if (!origin.empty()) fields.emplace_back("origin", std::move(origin));
    return record(time_ns, std::move(source), transmit ? "can_tx" : "can_rx", std::move(fields));
}

void TraceRecorder::clear() noexcept {
    records_.clear();
    lane_records_.clear();
    capture_mode_ = CaptureMode::live;
    next_sequence_ = 0;
}

void TraceRecorder::writeJsonLines(std::ostream& output) const {
    for (const TraceRecord& record : records_) {
        output << "{\"time_ns\":" << record.time_ns
               << ",\"sequence\":" << record.sequence
               << ",\"source\":\"";
        writeEscaped(output, record.source);
        output << "\",\"type\":\"";
        writeEscaped(output, record.type);
        output << '"';
        for (const auto& [key, value] : record.fields) {
            output << ",\"";
            writeEscaped(output, key);
            output << "\":\"";
            writeEscaped(output, value);
            output << '"';
        }
        output << "}\n";
    }
}

std::string TraceRecorder::jsonLines() const {
    std::ostringstream output;
    writeJsonLines(output);
    return output.str();
}

std::string TraceRecorder::hexBytes(const std::span<const std::uint8_t> bytes) {
    static constexpr char hexadecimal[] = "0123456789abcdef";
    std::string encoded;
    encoded.reserve(bytes.size() * 2U);
    for (const std::uint8_t byte : bytes) {
        encoded.push_back(hexadecimal[byte >> 4U]);
        encoded.push_back(hexadecimal[byte & 0x0fU]);
    }
    return encoded;
}

} // namespace fil::sim
