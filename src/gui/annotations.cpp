#include "annotations.hpp"

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <utility>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

namespace fil::gui {
namespace {

struct FileDescriptor {
    int value;
    ~FileDescriptor() { if (value >= 0) static_cast<void>(::close(value)); }
};

std::filesystem::path annotationPath() {
    if (const char* config = std::getenv("XDG_CONFIG_HOME");
        config != nullptr && std::filesystem::path(config).is_absolute()) {
        return std::filesystem::path(config) / "fil" / "annotations";
    }
    if (const char* home = std::getenv("HOME"); home != nullptr && *home != '\0') {
        return std::filesystem::path(home) / ".config" / "fil" / "annotations";
    }
    return {};
}

} // namespace

Annotations::Annotations() : path_(annotationPath()), labels_(read()) {}

Annotations::Labels Annotations::read() const {
    Labels result;
    if (path_.empty() || !std::filesystem::exists(path_)) return result;

    std::ifstream input(path_);
    if (!input) throw std::runtime_error("Cannot read " + path_.string());
    while ((input >> std::ws).peek() != std::char_traits<char>::eof()) {
        AnnotationKey key;
        std::string label;
        for (auto& part : key) input >> std::quoted(part);
        if (!(input >> std::quoted(label)) || label.size() > 120U) {
            throw std::runtime_error("Invalid annotation in " + path_.string());
        }
        result.insert_or_assign(std::move(key), std::move(label));
    }
    if (!input.eof()) throw std::runtime_error("Cannot read " + path_.string());
    return result;
}

std::string Annotations::get(const AnnotationKey& key) const {
    const auto found = labels_.find(key);
    return found == labels_.end() ? std::string{} : found->second;
}

void Annotations::set(const AnnotationKey& key, const std::string& label) {
    if (path_.empty()) throw std::runtime_error("Set HOME or XDG_CONFIG_HOME to save labels");
    std::filesystem::create_directories(path_.parent_path());
    const auto lock_path = path_.string() + ".lock";
    const FileDescriptor lock{::open(lock_path.c_str(), O_CREAT | O_RDWR, 0600)};
    if (lock.value < 0 || ::flock(lock.value, LOCK_EX) != 0) {
        throw std::runtime_error("Cannot lock " + path_.string());
    }

    auto updated = read();
    if (label.empty()) updated.erase(key);
    else updated.insert_or_assign(key, label);

    auto temporary = path_.string() + ".XXXXXX";
    const FileDescriptor file{::mkstemp(temporary.data())};
    if (file.value < 0) throw std::runtime_error("Cannot create " + path_.string());
    try {
        std::ofstream output(temporary);
        for (const auto& [parts, value] : updated) {
            for (const auto& part : parts) output << std::quoted(part) << ' ';
            output << std::quoted(value) << '\n';
        }
        output.close();
        if (!output) throw std::runtime_error("Cannot write " + path_.string());
        std::filesystem::rename(temporary, path_);
    } catch (...) {
        std::error_code ignored;
        std::filesystem::remove(temporary, ignored);
        throw;
    }
    labels_ = std::move(updated);
}

} // namespace fil::gui
