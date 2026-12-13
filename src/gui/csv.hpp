#pragma once

#include <span>
#include <string>
#include <string_view>

namespace fil::gui {
inline void appendCsvRow(std::string& output, std::span<const std::string_view> fields) {
    for (std::size_t index = 0; index < fields.size(); ++index) {
        if (index != 0) output += ',';
        const auto field = fields[index];
        if (field.find_first_of(",\"\r\n") == std::string_view::npos) {
            output += field;
            continue;
        }
        output += '"';
        for (const char character : field) {
            if (character == '"') output += '"';
            output += character;
        }
        output += '"';
    }
    output += "\r\n";
}
} // namespace fil::gui
