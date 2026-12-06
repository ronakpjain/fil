#pragma once

/** @file itm.hpp
 *  @brief Deterministic ITM stimulus ports and SWO packet framing.
 *
 * The model is intentionally independent of the board so debug integrations can
 * map the 0xe0000000 stimulus aperture without coupling the tracer to a CPU or
 * peripheral implementation. Writes are timestamped with simulation time and
 * can be coalesced into runs for test assertions and host trace sinks.
 */

#include "fil/common/result.hpp"
#include "fil/mem/memory_bus.hpp"
#include "fil/sim/event_loop.hpp"
#include "fil/sim/trace.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fil::debug {

/** @brief One coalesced ITM stimulus run on a single port. */
struct ItmRun {
    sim::SimTimeNs time_ns{0};          ///< First write timestamp.
    std::uint8_t port{0};               ///< Stimulus port from 0 through 31.
    std::vector<std::uint8_t> bytes;    ///< Coalesced payload bytes.
    std::uint64_t packet_count{0};      ///< Wire packets contributing to this run.

    /** @brief Timestamp in seconds as specified by the debug trace contract. */
    [[nodiscard]] double seconds() const noexcept {
        return static_cast<double>(time_ns) / 1'000'000'000.0;
    }
};

/**
 * @brief In-memory ITM stimulus sink with optional trace recording.
 *
 * Wire framing follows the ARM ITM stimulus packet layout: bits 7:3 carry the
 * port number, bit 2 is clear for software packets, and bits 1:0 select the
 * 1-, 2-, or 4-byte payload. Payloads longer
 * than four bytes are split into consecutive packets; the decoder coalesces
 * them back into one run because they share a port and simulation timestamp.
 * A zero header (sync) and 0x70 (overflow) are accepted and ignored.
 */
class ItmStimulus {
public:
    static constexpr std::uint8_t maximum_port = 31U;
    static constexpr std::size_t maximum_packet_payload = 4U;

    explicit ItmStimulus(
        std::string source = "itm",
        sim::TraceRecorder* trace = nullptr
    ) : source_(std::move(source)), trace_(trace) {}

    /** @brief Replaces the optional trace sink; null disables recording. */
    void setTraceRecorder(sim::TraceRecorder* trace) noexcept { trace_ = trace; }

    /** @brief Gets the trace source used for future records. */
    [[nodiscard]] std::string_view traceSource() const noexcept { return source_; }

    /** @brief Replaces the trace source used for future records. */
    void setTraceSource(std::string source) { source_ = std::move(source); }

    /** @brief Appends one byte to a stimulus port. */
    [[nodiscard]] Result<void> write(
        std::uint8_t port,
        std::uint8_t byte,
        sim::SimTimeNs time_ns
    ) {
        return write(port, std::span<const std::uint8_t>(&byte, 1U), time_ns);
    }

    /** @brief Appends a byte sequence to a stimulus port at one timestamp. */
    [[nodiscard]] Result<void> write(
        std::uint8_t port,
        std::span<const std::uint8_t> bytes,
        sim::SimTimeNs time_ns
    ) {
        if (port > maximum_port) {
            return Error{ErrorCategory::invalid_argument,
                "ITM stimulus port must be in [0, 31]", std::nullopt};
        }
        if (bytes.empty()) return {};
        const std::uint64_t packets = packetCount(bytes.size());
        if (!runs_.empty() && runs_.back().port == port
            && runs_.back().time_ns == time_ns) {
            auto& last = runs_.back();
            last.bytes.insert(last.bytes.end(), bytes.begin(), bytes.end());
            last.packet_count += packets;
        } else {
            runs_.push_back(ItmRun{time_ns, port,
                std::vector<std::uint8_t>(bytes.begin(), bytes.end()), packets});
        }
        if (trace_ != nullptr && trace_->records("itm")) {
            static_cast<void>(trace_->record(time_ns, source_, "itm", {
                {"port", std::to_string(port)},
                {"data", sim::TraceRecorder::hexBytes(bytes)},
                {"length", std::to_string(bytes.size())},
            }));
        }
        return {};
    }

    /** @brief Returns and clears every coalesced run collected so far. */
    [[nodiscard]] std::vector<ItmRun> takeItm() {
        std::vector<ItmRun> taken;
        taken.swap(runs_);
        return taken;
    }

    /** @brief Spec-spelled alias for takeItm(). */
    [[nodiscard]] std::vector<ItmRun> take_itm() { return takeItm(); }

    /** @brief Gets immutable coalesced runs without clearing them. */
    [[nodiscard]] const std::vector<ItmRun>& runs() const noexcept { return runs_; }

    /** @brief Whether no coalesced runs are pending. */
    [[nodiscard]] bool empty() const noexcept { return runs_.empty(); }

    /** @brief Drops every pending run. */
    void clear() noexcept { runs_.clear(); }

    /**
     * @brief Frames payload bytes as one or more ITM stimulus packets.
     *
     * Payload lengths of one through four bytes use their native size code.
     * Longer payloads are split into 4-byte continuation packets followed by a
     * final packet for any remainder. Three-byte remainders are split as 2 + 1
     * because no three-byte ITM payload encoding exists.
     */
    [[nodiscard]] static Result<std::vector<std::uint8_t>> encode(
        std::uint8_t port,
        std::span<const std::uint8_t> bytes
    ) {
        if (port > maximum_port) {
            return Error{ErrorCategory::invalid_argument,
                "ITM stimulus port must be in [0, 31]", std::nullopt};
        }
        std::vector<std::uint8_t> packet;
        packet.reserve(bytes.size() + bytes.size() / 4U + 1U);
        std::size_t offset = 0U;
        while (offset < bytes.size()) {
            std::size_t chunk = std::min<std::size_t>(maximum_packet_payload,
                bytes.size() - offset);
            if (chunk == 3U) chunk = 2U;
            const std::uint8_t size_code = chunk == 4U ? 3U : static_cast<std::uint8_t>(chunk);
            packet.push_back(static_cast<std::uint8_t>((port << 3U) | size_code));
            for (std::size_t index = 0U; index < chunk; ++index) {
                packet.push_back(bytes[offset + index]);
            }
            offset += chunk;
        }
        return packet;
    }

    /**
     * @brief Decodes a contiguous SWO byte stream into stimulus runs.
     * @return Number of input bytes consumed, or a structured framing error.
     */
    [[nodiscard]] Result<std::size_t> decode(
        std::span<const std::uint8_t> bytes,
        sim::SimTimeNs time_ns
    ) {
        std::size_t offset = 0U;
        while (offset < bytes.size()) {
            const std::uint8_t header = bytes[offset++];
            if (header == 0x00U || header == 0x70U) continue; // sync / overflow
            const auto port = static_cast<std::uint8_t>(header >> 3U);
            const auto width = stimulusWidth(header);
            if (width == 0U || port > maximum_port) {
                return Error{ErrorCategory::parse,
                    "malformed ITM stimulus packet header", std::nullopt};
            }
            if (offset + width > bytes.size()) {
                return Error{ErrorCategory::parse,
                    "truncated ITM stimulus packet payload", std::nullopt};
            }
            auto written = write(port, bytes.subspan(offset, width), time_ns);
            if (!written) return written.error();
            offset += width;
        }
        return offset;
    }

private:
    friend class SwoDecoder;

    [[nodiscard]] static constexpr std::size_t stimulusWidth(std::uint8_t header) noexcept {
        if ((header & 4U) != 0U) return 0U; // Hardware packets are outside this decoder.
        const auto size = header & 3U;
        return size == 3U ? 4U : size;
    }

    [[nodiscard]] static std::uint64_t packetCount(const std::size_t size) noexcept {
        std::uint64_t packets = 0U;
        std::size_t remaining = size;
        while (remaining > 0U) {
            std::size_t chunk = std::min<std::size_t>(maximum_packet_payload, remaining);
            if (chunk == 3U) chunk = 2U;
            ++packets;
            remaining -= chunk;
        }
        return packets;
    }

    std::string source_;
    sim::TraceRecorder* trace_{nullptr};
    std::vector<ItmRun> runs_;
};

/**
 * @brief Memory-mapped ITM stimulus aperture for ports 0 through 31.
 *
 * Port N occupies byte offset 4*N. A write emits the access-width low bytes;
 * reads report the FIFO-ready bit. Offsets at or above 0x80 are explicit device
 * faults so an integration reports unsupported ITM registers instead of
 * silently accepting them.
 */
class ItmStimulusPorts final : public mem::MmioDevice {
public:
    static constexpr std::uint32_t aperture_base = 0xe0000000U; ///< ARM ITM stimulus base.
    static constexpr std::uint32_t aperture_size = 0x80U;       ///< Thirty-two 32-bit ports.

    explicit ItmStimulusPorts(
        ItmStimulus& stimulus,
        sim::EventLoop* clock = nullptr,
        std::string name = "itm"
    ) : stimulus_(stimulus), clock_(clock), name_(std::move(name)) {}

    [[nodiscard]] mem::MemoryResult<std::uint64_t> read(
        const std::uint32_t offset,
        const mem::AccessSize size,
        const mem::AccessContext& context
    ) override {
        if (!validAccess(offset, size)) return fault(offset, size, context);
        return std::uint64_t{1U};
    }

    [[nodiscard]] mem::MemoryResult<std::uint64_t> write(
        const std::uint32_t offset,
        const mem::AccessSize size,
        const std::uint64_t value,
        const mem::AccessContext& context
    ) override {
        if (!validAccess(offset, size)) return fault(offset, size, context);
        const auto port = static_cast<std::uint8_t>(offset / 4U);
        std::array<std::uint8_t, 4> bytes{};
        const auto width = static_cast<std::size_t>(size);
        for (std::size_t index = 0U; index < width; ++index) {
            bytes[index] = static_cast<std::uint8_t>(value >> (index * 8U));
        }
        const sim::SimTimeNs now = clock_ == nullptr ? 0U : clock_->now();
        auto emitted = stimulus_.write(port, std::span<const std::uint8_t>(bytes.data(), width), now);
        if (!emitted) {
            return mem::BusFault{mem::BusFaultReason::device_error, offset, size, context,
                name_, emitted.error().message};
        }
        return std::uint64_t{0U};
    }

    [[nodiscard]] std::string_view name() const noexcept override { return name_; }

private:
    [[nodiscard]] static bool validAccess(
        const std::uint32_t offset,
        const mem::AccessSize size
    ) noexcept {
        const auto width = static_cast<std::uint32_t>(size);
        return mem::validAccessSize(size) && width <= ItmStimulus::maximum_packet_payload
            && (offset % 4U) + width <= 4U
            && offset < (static_cast<std::uint32_t>(ItmStimulus::maximum_port) + 1U) * 4U;
    }

    [[nodiscard]] mem::BusFault fault(
        const std::uint32_t offset,
        const mem::AccessSize size,
        const mem::AccessContext& context
    ) const {
        return mem::BusFault{mem::BusFaultReason::device_error, offset, size, context,
            name_, "unsupported ITM stimulus access"};
    }

    ItmStimulus& stimulus_;
    sim::EventLoop* clock_{nullptr};
    std::string name_;
};

/**
 * @brief Incremental SWO byte-stream decoder feeding one ItmStimulus sink.
 *
 * Packet fragments may arrive across calls, matching a transport that delivers
 * SWO bytes in arbitrary chunks. The decoder retains only the incomplete
 * packet, so every completed packet is timestamped with the call that completed
 * it.
 */
class SwoDecoder {
public:
    explicit SwoDecoder(ItmStimulus& sink) : sink_(&sink) {}

    /** @brief Appends transport bytes and decodes every complete packet. */
    [[nodiscard]] Result<std::size_t> push(
        std::span<const std::uint8_t> bytes,
        sim::SimTimeNs time_ns
    ) {
        pending_.insert(pending_.end(), bytes.begin(), bytes.end());
        std::size_t offset = 0U;
        while (offset < pending_.size()) {
            const std::uint8_t header = pending_[offset];
            if (header == 0x00U || header == 0x70U) {
                ++offset;
                continue;
            }
            const auto width = ItmStimulus::stimulusWidth(header);
            if (width == 0U) {
                return Error{ErrorCategory::parse,
                    "malformed ITM stimulus packet header", std::nullopt};
            }
            if (offset + 1U + width > pending_.size()) break;
            auto consumed = sink_->decode(
                std::span<const std::uint8_t>(pending_.data() + offset, 1U + width), time_ns);
            if (!consumed) return consumed.error();
            offset += consumed.value();
        }
        pending_.erase(pending_.begin(), pending_.begin() + static_cast<std::ptrdiff_t>(offset));
        return offset;
    }

    /** @brief Reports how many partial packet bytes are buffered. */
    [[nodiscard]] std::size_t pendingBytes() const noexcept { return pending_.size(); }

    /** @brief Drops any incomplete packet. */
    void clear() noexcept { pending_.clear(); }

private:
    ItmStimulus* sink_;
    std::vector<std::uint8_t> pending_;
};

} // namespace fil::debug
