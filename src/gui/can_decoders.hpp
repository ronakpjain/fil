#pragma once

#include "fil/devices/dbc.hpp"

#include <filesystem>
#include <map>
#include <string>
#include <string_view>

namespace fil::gui {

struct CanTraffic;

using CanDecoderPaths = std::map<std::string, std::filesystem::path>;

class CanDecoders {
public:
    void restore(const std::string& network, CanDecoderPaths defaults);
    void configure(const std::string& bus, const std::filesystem::path& path);
    [[nodiscard]] const std::filesystem::path& path(const std::string& bus) const;
    [[nodiscard]] bool loaded(const std::string& bus) const;
    [[nodiscard]] const devices::Dbc* database(const std::string& bus) const;
    [[nodiscard]] std::optional<devices::DecodedCanMessage> decode(
        const std::string& bus, const CanTraffic& frame) const;

private:
    struct Entry {
        std::filesystem::path path;
        std::optional<devices::Dbc> database;
    };
    std::string network_;
    std::map<std::string, Entry> entries_;
};

} // namespace fil::gui
