#include "can_decoders.hpp"

#include "monitor.hpp"
#include "preferences.hpp"

#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <utility>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

namespace fil::gui {
namespace {

using Paths = std::map<std::pair<std::string, std::string>, std::filesystem::path>;

Paths readPaths(const std::filesystem::path& path) {
    Paths paths;
    if (!std::filesystem::exists(path)) return paths;
    std::ifstream input(path);
    if (!input) throw std::runtime_error("Cannot read " + path.string());
    std::string network, bus, filename;
    while ((input >> std::ws).peek() != std::char_traits<char>::eof()) {
        if (!(input >> std::quoted(network) >> std::quoted(bus) >> std::quoted(filename))) {
            throw std::runtime_error("Invalid CAN decoder preferences");
        }
        paths.insert_or_assign({network, bus}, filename);
    }
    if (input.bad()) throw std::runtime_error("Cannot read " + path.string());
    return paths;
}

} // namespace

void CanDecoders::restore(const std::string& network, CanDecoderPaths defaults) {
    network_ = network;
    entries_.clear();
    const auto directory = preferenceDirectory();
    if (!directory.empty()) {
        for (const auto& [key, file] : readPaths(directory / "can-decoders")) {
            if (key.first == network) defaults.insert_or_assign(key.second, file);
        }
    }
    std::string error;
    for (const auto& [bus, file] : defaults) {
        if (file.empty()) continue; // A saved empty path opts out of the default.
        auto& entry = entries_[bus];
        entry.path = file;
        try {
            entry.database = devices::Dbc::load(file);
        } catch (const std::exception& failure) {
            if (error.empty()) error = bus + ": " + failure.what();
        }
    }
    if (!error.empty()) throw std::runtime_error(error);
}

void CanDecoders::configure(const std::string& bus, const std::filesystem::path& input) {
    Entry updated;
    if (!input.empty()) {
        updated.path = std::filesystem::absolute(input).lexically_normal();
        updated.database = devices::Dbc::load(updated.path);
    }
    const auto directory = preferenceDirectory();
    if (!directory.empty()) {
        std::filesystem::create_directories(directory);
        struct Lock {
            int fd;
            ~Lock() { if (fd >= 0) static_cast<void>(::close(fd)); }
        } lock{::open((directory / "can-decoders.lock").c_str(), O_CREAT | O_RDWR, 0600)};
        if (lock.fd < 0 || ::flock(lock.fd, LOCK_EX) != 0) {
            throw std::runtime_error("Cannot lock CAN decoder preferences");
        }
        const auto filename = directory / "can-decoders";
        auto paths = readPaths(filename);
        paths.insert_or_assign({network_, bus}, updated.path);
        replacePreferenceFile(filename, [&](std::ostream& output) {
            for (const auto& [key, path] : paths) {
                output << std::quoted(key.first) << ' ' << std::quoted(key.second) << ' '
                       << std::quoted(path.string()) << '\n';
            }
        });
    }
    entries_.insert_or_assign(bus, std::move(updated));
}

const std::filesystem::path& CanDecoders::path(const std::string& bus) const {
    static const std::filesystem::path empty;
    const auto found = entries_.find(bus);
    return found == entries_.end() ? empty : found->second.path;
}

bool CanDecoders::loaded(const std::string& bus) const {
    return database(bus) != nullptr;
}

const devices::Dbc* CanDecoders::database(const std::string& bus) const {
    const auto found = entries_.find(bus);
    return found != entries_.end() && found->second.database ? &*found->second.database : nullptr;
}

std::optional<devices::DecodedCanMessage> CanDecoders::decode(
    const std::string& bus, const CanTraffic& frame) const {
    const auto* decoder = database(bus);
    if (decoder == nullptr || !frame.payload) return std::nullopt;
    return decoder->decode(frame.payload->id, frame.payload->extended, frame.payload->data);
}

} // namespace fil::gui
