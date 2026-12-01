#pragma once

#include "monitor.hpp"

#include <deque>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace fil::devices { class Dbc; }

namespace fil::gui {

enum class CanDirection { all, tx, rx };

// Pointers refer to the supplied log; consume them before the next receive or view change.
[[nodiscard]] std::vector<const CanTraffic*> filterCanLog(
    const std::deque<CanTraffic>& frames, CanDirection direction, std::string_view query,
    const devices::Dbc* decoder);

[[nodiscard]] std::string canLogCsv(
    std::string_view bus, std::span<const CanTraffic* const> rows, const devices::Dbc* decoder);

} // namespace fil::gui
