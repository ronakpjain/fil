#pragma once

#include <filesystem>
#include <functional>
#include <iosfwd>

namespace fil::gui {

[[nodiscard]] std::filesystem::path preferenceDirectory();
void replacePreferenceFile(const std::filesystem::path& path,
                           const std::function<void(std::ostream&)>& write);

} // namespace fil::gui
