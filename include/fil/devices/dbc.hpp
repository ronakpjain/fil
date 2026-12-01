#pragma once

#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace fil::devices {

struct DecodedSignal {
    std::string name;
    std::string value;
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
        [[nodiscard]] std::string format(std::uint64_t raw) const;
    };

    struct Message {
        std::string name;
        unsigned length;
        std::vector<Signal> signals;
    };

    std::map<std::uint32_t, Message> messages_;
};

} // namespace fil::devices
