#pragma once

/** @file network_protocol.hpp
 *  @brief Framing primitives for the serve stream protocol.
 */

#include "fil/common/result.hpp"

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <span>
#include <vector>

namespace fil::cli::network_protocol {
inline constexpr std::size_t header_size = 16U;
inline constexpr std::uint32_t maximum_payload_size = 64U * 1024U;
inline constexpr std::size_t maximum_buffered_size =
    static_cast<std::size_t>(maximum_payload_size) + header_size + 4096U;
inline constexpr std::uint8_t protocol_version = 2U;

enum class MessageKind : std::uint8_t {
    can_inject = 0x01U,
    adc_set = 0x02U,
    gpio_set = 0x03U,
    stop = 0x04U,
    describe = 0x05U,
    gpio_read = 0x06U,
    cpu_read = 0x07U,
    pause = 0x08U,
    resume = 0x09U,
    peripheral_read = 0x0aU,
    hello = 0x80U,
    reply = 0x81U,
    trace = 0x82U,
    end = 0x83U,
    targets = 0x84U,
    gpio_state = 0x85U,
    cpu_state = 0x86U,
    peripheral_state = 0x87U,
};

/** @brief One decoded protocol frame. Unknown message kinds are preserved. */
struct Frame {
    MessageKind kind{MessageKind::stop};
    std::uint32_t request_id{0U};
    std::vector<std::uint8_t> payload;
};

/**
 * @brief Incremental bounded decoder for the fixed-header stdio wire format.
 *
 * Call append() with available bytes, then next() until it returns an empty
 * optional. finish() distinguishes clean EOF from a truncated frame.
 */
class FrameDecoder {
public:
    /** @brief Explicit incremental decode phase. */
    enum class Phase : std::uint8_t {
        header,  ///< Waiting for or validating the 16-byte header.
        payload, ///< Header validated; awaiting payload_size_ payload bytes.
    };

    [[nodiscard]] Result<void> append(std::span<const std::uint8_t> bytes);
    [[nodiscard]] Result<std::optional<Frame>> next();
    [[nodiscard]] Result<void> finish() const;

private:
    std::vector<std::uint8_t> bytes_;
    std::size_t payload_size_{0U};
    Phase phase_{Phase::header};
};

/** @brief Writes one complete frame using protocol_version and flushes the stream. */
[[nodiscard]] Result<void> writeFrame(std::ostream& output, const Frame& frame);
} // namespace fil::cli::network_protocol
