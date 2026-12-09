#include "fil/sim/trace.hpp"

#include "fil/devices/can_bus.hpp"

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <ostream>
#include <sstream>
#include <utility>

namespace fil::sim {
namespace {

constexpr char kHex[] = "0123456789abcdef";

void writeEscaped(std::ostream& out, const std::string_view text) {
    for (const char ch : text) {
        const auto b = static_cast<std::uint8_t>(ch);
        switch (b) {
        case '"': out << "\\\""; break;
        case '\\': out << "\\\\"; break;
        case '\b': out << "\\b"; break;
        case '\f': out << "\\f"; break;
        case '\n': out << "\\n"; break;
        case '\r': out << "\\r"; break;
        case '\t': out << "\\t"; break;
        default:
            if (b < 0x20U) out << "\\u00" << kHex[b >> 4U] << kHex[b & 0x0fU];
            else out << static_cast<char>(b);
            break;
        }
    }
}

thread_local std::size_t g_current_lane = TraceRecorder::coordinator_lane;

} // namespace

std::optional<CanTraceFrame> parseCanTraceFrame(const std::span<const TraceField> fields) {
    const auto field = [&](std::string_view key) -> std::string_view {
        const auto it = std::ranges::find(fields, key, &TraceField::first);
        return it == fields.end() ? std::string_view{} : it->second;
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
    const auto pid = std::from_chars(id.data(), id.data() + id.size(), frame.id, 16);
    const auto pdlc = std::from_chars(dlc.data(), dlc.data() + dlc.size(), frame.dlc);
    if (pid.ec != std::errc{} || pid.ptr != id.data() + id.size()
        || frame.id > (frame.extended ? 0x1fffffffU : 0x7ffU)
        || pdlc.ec != std::errc{} || pdlc.ptr != dlc.data() + dlc.size()
        || frame.dlc > (frame.fd ? 15U : 8U)
        || data.size() != devices::dlcToLength(frame.dlc) * 2U) return std::nullopt;
    frame.data.reserve(data.size() / 2U);
    for (std::size_t i = 0U; i < data.size(); i += 2U) {
        std::uint8_t byte = 0U;
        const auto p = std::from_chars(data.data() + i, data.data() + i + 2U, byte, 16);
        if (p.ec != std::errc{} || p.ptr != data.data() + i + 2U) return std::nullopt;
        frame.data.push_back(byte);
    }
    return frame;
}

void TraceRecorder::setCurrentLane(const std::size_t lane) noexcept { g_current_lane = lane; }
void TraceRecorder::clearCurrentLane() noexcept { g_current_lane = coordinator_lane; }
std::size_t TraceRecorder::currentLane() noexcept { return g_current_lane; }

bool TraceRecorder::passesFilter(const std::string_view type) const noexcept {
    return allowlist_.empty() || std::find(allowlist_.begin(), allowlist_.end(), type) != allowlist_.end();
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
    if (captured == 0U) return;
    std::vector<TraceRecord> pending;
    pending.reserve(captured);
    for (auto& lane : lane_records_) {
        for (auto& rec : lane) pending.push_back(std::move(rec));
        lane.clear();
    }
    std::stable_sort(pending.begin(), pending.end(),
        [](const TraceRecord& a, const TraceRecord& b) { return a.time_ns < b.time_ns; });
    for (auto& rec : pending) {
        rec.sequence = next_sequence_++;
        appendRecord(std::move(rec));
    }
}

void TraceRecorder::appendRecord(TraceRecord record) {
    if (retain_records_) {
        records_.push_back(std::move(record));
        if (observer_) {
            const TraceRecord copy = records_.back();
            observer_(copy);
        }
    } else if (observer_) {
        observer_(record);
    }
}

std::uint64_t TraceRecorder::record(
    const SimTimeNs time_ns, std::string source, std::string type, std::vector<TraceField> fields) {
    if (!enabled_) return next_sequence_;
    if (!passesFilter(type)) {
        return capture_mode_ == CaptureMode::lane_buffered ? next_sequence_ : next_sequence_++;
    }
    if (capture_mode_ == CaptureMode::lane_buffered && currentLane() != coordinator_lane
        && currentLane() < lane_records_.size()) {
        lane_records_[currentLane()].push_back({time_ns, 0U, std::move(source), std::move(type), std::move(fields)});
        return next_sequence_;
    }
    const std::uint64_t seq = next_sequence_++;
    appendRecord({time_ns, seq, std::move(source), std::move(type), std::move(fields)});
    return seq;
}

std::uint64_t TraceRecorder::recordCanFrame(
    const SimTimeNs time_ns, std::string source, const bool transmit,
    const CanTraceFrame& frame, std::string bus, std::string origin) {
    if (!enabled_) return next_sequence_;
    const char* type = transmit ? "can_tx" : "can_rx";
    if (!passesFilter(type)) {
        return capture_mode_ == CaptureMode::lane_buffered ? next_sequence_ : next_sequence_++;
    }
    std::ostringstream id;
    id << "0x" << std::hex << frame.id;
    std::vector<TraceField> fields{
        {"id", id.str()},
        {"extended", frame.extended ? "true" : "false"},
        {"fd", frame.fd ? "true" : "false"},
        {"brs", frame.brs ? "true" : "false"},
        {"dlc", std::to_string(frame.dlc)},
        {"length", std::to_string(frame.data.size())},
        {"data", hexBytes(frame.data)},
    };
    if (!bus.empty()) fields.emplace_back("bus", std::move(bus));
    if (!origin.empty()) fields.emplace_back("origin", std::move(origin));
    return record(time_ns, std::move(source), type, std::move(fields));
}

void TraceRecorder::clear() noexcept {
    records_.clear();
    lane_records_.clear();
    capture_mode_ = CaptureMode::live;
    next_sequence_ = 0;
}

void TraceRecorder::writeJsonLines(std::ostream& out) const {
    for (const TraceRecord& rec : records_) {
        out << "{\"time_ns\":" << rec.time_ns << ",\"sequence\":" << rec.sequence << ",\"source\":\"";
        writeEscaped(out, rec.source);
        out << "\",\"type\":\"";
        writeEscaped(out, rec.type);
        out << '"';
        for (const auto& [k, v] : rec.fields) {
            out << ",\"";
            writeEscaped(out, k);
            out << "\":\"";
            writeEscaped(out, v);
            out << '"';
        }
        out << "}\n";
    }
}

std::string TraceRecorder::jsonLines() const {
    std::ostringstream out;
    writeJsonLines(out);
    return out.str();
}

std::string TraceRecorder::hexBytes(const std::span<const std::uint8_t> bytes) {
    std::string out;
    out.reserve(bytes.size() * 2U);
    for (const std::uint8_t b : bytes) {
        out.push_back(kHex[b >> 4U]);
        out.push_back(kHex[b & 0x0fU]);
    }
    return out;
}

} // namespace fil::sim
