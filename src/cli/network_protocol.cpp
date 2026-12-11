#include "fil/cli/network_protocol.hpp"

#include "fil/common/error.hpp"
#include "fil/common/little_endian.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <ostream>
#include <string>
#include <utility>

namespace fil::cli::network_protocol {
namespace {
constexpr std::array<std::uint8_t, 4U> magic{'F', 'I', 'L', 'N'};

Error parseError(std::string message) { return Error{ErrorCategory::parse, std::move(message), std::nullopt}; }
} // namespace

Result<void> FrameDecoder::append(const std::span<const std::uint8_t> bytes) {
    if (bytes.size() > maximum_buffered_size - bytes_.size()) { return parseError("stdio protocol input buffer exceeds its limit"); }
    bytes_.insert(bytes_.end(), bytes.begin(), bytes.end());
    return {};
}

Result<std::optional<Frame>> FrameDecoder::next() {
    switch (phase_) {
    case Phase::header: {
        if (bytes_.size() < header_size) return std::optional<Frame>{};

        const std::span<const std::uint8_t> view{bytes_};
        if (!std::ranges::equal(view.first(magic.size()), magic)) return parseError("invalid stdio protocol magic");
        if (view[4U] != protocol_version) return parseError("unsupported stdio protocol version");
        if (readLittle<std::uint16_t>(view, 6U) != 0U)
            return parseError("stdio protocol flags must be zero in version 1");

        payload_size_ = readLittle<std::uint32_t>(view, 8U);
        if (payload_size_ > maximum_payload_size) { return parseError("stdio protocol payload exceeds the 64 KiB limit"); }
        phase_ = Phase::payload;
        [[fallthrough]];
    }
    case Phase::payload: {
        const std::size_t frame_size = header_size + payload_size_;
        if (bytes_.size() < frame_size) return std::optional<Frame>{};

        Frame frame;
        frame.kind = static_cast<MessageKind>(bytes_[5U]);
        frame.request_id = readLittle<std::uint32_t>(bytes_, 12U);
        frame.payload.assign(
            bytes_.begin() + static_cast<std::ptrdiff_t>(header_size), bytes_.begin() + static_cast<std::ptrdiff_t>(frame_size) );
        bytes_.erase(bytes_.begin(), bytes_.begin() + static_cast<std::ptrdiff_t>(frame_size));
        payload_size_ = 0U;
        phase_ = Phase::header;
        return std::optional<Frame>{std::move(frame)};
    }
    }
    return std::optional<Frame>{};
}

Result<void> FrameDecoder::finish() const {
    if (phase_ == Phase::payload || !bytes_.empty())
        return parseError("truncated stdio protocol frame at end of input");
    return {};
}

Result<void> writeFrame(std::ostream& output, const Frame& frame) {
    if (frame.payload.size() > maximum_payload_size) {
        return argumentError("stdio protocol payload exceeds the 64 KiB limit");
    }

    std::array<std::uint8_t, header_size> header{};
    std::copy(magic.begin(), magic.end(), header.begin());
    header[4U] = protocol_version;
    header[5U] = static_cast<std::uint8_t>(frame.kind);
    writeLittle<std::uint16_t>(header, 6U, 0U);
    writeLittle<std::uint32_t>(header, 8U, static_cast<std::uint32_t>(frame.payload.size()));
    writeLittle<std::uint32_t>(header, 12U, frame.request_id);

    output.write(reinterpret_cast<const char*>(header.data()),
                 static_cast<std::streamsize>(header.size()));
    if (!frame.payload.empty()) {
        output.write(reinterpret_cast<const char*>(frame.payload.data()),
                     static_cast<std::streamsize>(frame.payload.size()));
    }
    output.flush();
    if (!output) { return Error{ErrorCategory::io, "failed to write stdio protocol frame", std::nullopt}; }
    return {};
}
} // namespace fil::cli::network_protocol
