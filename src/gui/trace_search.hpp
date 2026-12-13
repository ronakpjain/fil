#pragma once

#include <algorithm>
#include <string_view>

namespace fil::gui {
// Searchable text columns of one trace row. The views must outlive the match call.
struct TraceText {
    std::string_view source;
    std::string_view type;
    std::string_view label;
    std::string_view fields;
};

namespace detail {
inline char lowerAscii(char value) {
    return value >= 'A' && value <= 'Z' ? static_cast<char>(value - 'A' + 'a') : value;
}

inline bool containsIgnoreCase(std::string_view text, std::string_view query) {
    return !std::ranges::search(text, query, [](char lhs, char rhs) {
                return lowerAscii(lhs) == lowerAscii(rhs);
            }).empty();
}
} // namespace detail

// Trim the surrounding spaces and tabs users often leave in a search box.
[[nodiscard]] inline std::string_view traceSearchQuery(std::string_view query) {
    const auto first = query.find_first_not_of(" \t");
    if (first == std::string_view::npos) return {};
    return query.substr(first, query.find_last_not_of(" \t") - first + 1U);
}

// Case-insensitive substring match; an empty query matches everything.
[[nodiscard]] inline bool traceMatchesText(const TraceText& row, std::string_view query) {
    query = traceSearchQuery(query);
    return query.empty() || detail::containsIgnoreCase(row.source, query) ||
           detail::containsIgnoreCase(row.type, query) || detail::containsIgnoreCase(row.label, query) ||
           detail::containsIgnoreCase(row.fields, query);
}

// Existing trace category filters are type prefixes: "" (all), "adc_", "gpio_" or "can_".
[[nodiscard]] inline bool traceMatchesCategory(std::string_view type, std::string_view category_prefix) {
    return category_prefix.empty() || type.starts_with(category_prefix);
}

// Compose a category filter with free-text search over source, type, label and fields.
[[nodiscard]] inline bool traceMatches(const TraceText& row, std::string_view category_prefix, std::string_view query) {
    return traceMatchesCategory(row.type, category_prefix) && traceMatchesText(row, query);
}
} // namespace fil::gui
