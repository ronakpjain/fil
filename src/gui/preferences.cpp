#include "preferences.hpp"

#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <unistd.h>

namespace fil::gui {

std::filesystem::path preferenceDirectory() {
    if (const char* config = std::getenv("XDG_CONFIG_HOME");
        config != nullptr && std::filesystem::path(config).is_absolute()) {
        return std::filesystem::path(config) / "fil";
    }
    if (const char* home = std::getenv("HOME"); home != nullptr && *home != '\0') {
        return std::filesystem::path(home) / ".config" / "fil";
    }
    return {};
}

void replacePreferenceFile(const std::filesystem::path& path,
                           const std::function<void(std::ostream&)>& write) {
    std::filesystem::create_directories(path.parent_path());
    auto temporary = path.string() + ".XXXXXX";
    const int descriptor = ::mkstemp(temporary.data());
    if (descriptor < 0) throw std::runtime_error("Cannot create " + path.string());
    static_cast<void>(::close(descriptor));
    try {
        std::ofstream output(temporary);
        write(output);
        output.close();
        if (!output) throw std::runtime_error("Cannot write " + path.string());
        std::filesystem::rename(temporary, path);
    } catch (...) {
        std::error_code ignored;
        std::filesystem::remove(temporary, ignored);
        throw;
    }
}

} // namespace fil::gui
