#pragma once

#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace fil::devices {

struct DecodedSignal {
    std::string name;
    std::string value;
    double physical_value{};
    std::string unit;
};

struct DecodedCanMessage {
    std::string name;
    std::vector<DecodedSignal> signals;
};

/** @brief Integer CAN signal definitions loaded from a DBC file. */
class Dbc {
public:
    /** @brief Loads a database or throws with the failing file and line. */
    [[nodiscard]] static Dbc load(const std::filesystem::path& path);
    [[nodiscard]] std::optional<DecodedCanMessage> decode(
        std::uint32_t id, bool extended, std::span<const std::uint8_t> bytes) const;
    /** @brief Name of a matching, complete message; empty for an unknown or short frame. */
    [[nodiscard]] std::string_view messageName(
        std::uint32_t id, bool extended, std::size_t payload_size) const;
    /** @brief Scaled value of one active signal, including signals that have a choice label. */
    [[nodiscard]] std::optional<double> physicalValue(
        std::uint32_t id, bool extended, std::span<const std::uint8_t> bytes,
        std::string_view signal_name) const;

private:
    struct Signal {
        std::string name;
        std::vector<unsigned> bits; // Least to most significant.
        bool signed_value;
        double factor;
        double offset;
        std::string unit;
        bool selector;
        std::optional<std::uint64_t> multiplex_value;
        std::map<std::string, std::string> choices;

        [[nodiscard]] std::uint64_t extract(std::span<const std::uint8_t> bytes) const;
        [[nodiscard]] std::int64_t signedRaw(std::uint64_t raw) const;
        [[nodiscard]] double physical(std::uint64_t raw) const;
        [[nodiscard]] DecodedSignal decode(std::uint64_t raw) const;
    };

    struct Message {
        std::string name;
        unsigned length;
        std::vector<Signal> signals;

        [[nodiscard]] std::uint64_t multiplex(std::span<const std::uint8_t> bytes) const;
    };

    [[nodiscard]] const Message* findMessage(
        std::uint32_t id, bool extended, std::size_t payload_size) const;
    std::map<std::uint32_t, Message> messages_;
};

} // namespace fil::devices
