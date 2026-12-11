#pragma once

#include "fil/debug/gdb_server.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <deque>
#include <initializer_list>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace fil::test {
/** @brief Deterministic scripted RSP transport with automatic packet acks. */
class PacketTransport : public debug::RspTransport {
public:
    /** @brief Queues one well-formed packet for the session to read. */
    void send(const std::string_view payload) {
        std::string frame = "$";
        frame.append(payload);
        frame.push_back('#');
        std::uint8_t checksum = 0U;
        for (const char character : payload)
            checksum = static_cast<std::uint8_t>(checksum + static_cast<std::uint8_t>(character));
        constexpr char digits[] = "0123456789abcdef";
        frame.push_back(digits[checksum >> 4U]);
        frame.push_back(digits[checksum & 0x0fU]);
        sendRaw(frame);
    }

    void sendAll(std::initializer_list<std::string_view> packets) {
        for (const auto packet : packets) send(packet);
    }

    /** @brief Queues raw bytes, such as a corrupt frame or an interrupt. */
    void sendRaw(const std::string_view bytes) {
        for (const char byte : bytes) input_.push_back(static_cast<std::uint8_t>(byte));
    }

    [[nodiscard]] const std::string& output() const noexcept { return output_; }

    std::optional<std::uint8_t> readByte() override {
        if (pending_acks_ > 0U) { --pending_acks_; return static_cast<std::uint8_t>('+'); }
        if (input_.empty()) return std::nullopt;
        const auto byte = input_.front();
        input_.pop_front();
        return byte;
    }

    fil::debug::TransportWait waitForInput(std::chrono::milliseconds) override {
        if (!input_.empty()) return fil::debug::TransportWait::ready;
        return fil::debug::TransportWait::closed;
    }

    bool write(const std::string_view bytes) override { output_.append(bytes); ++pending_acks_; return true; }

protected:
    std::deque<std::uint8_t> input_;

private:
    std::string output_;
    std::size_t pending_acks_{0U};
};

/** @brief Extracts complete reply payloads from recorded transport output. */
inline std::vector<std::string> repliesOf(const std::string& output) {
    std::vector<std::string> replies;
    std::size_t position = 0U;
    while (position < output.size()) {
        if (output[position] != '$') { ++position; continue; }
        const auto hash = output.find('#', position);
        if (hash == std::string::npos) break;
        replies.push_back(output.substr(position + 1U, hash - position - 1U));
        position = hash + 3U;
    }
    return replies;
}

inline void expectReplies(const std::vector<std::string>& replies, std::size_t first,
                          std::initializer_list<std::string_view> expected) {
    for (auto payload : expected) {
        EXPECT_EQ(replies.at(first), payload) << "reply " << first;
        ++first;
    }
}
} // namespace fil::test
