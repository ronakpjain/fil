#pragma once

#include <array>
#include <filesystem>
#include <map>
#include <string>

namespace fil::gui {

// Network name, qualified peripheral source, pin/channel.
using AnnotationKey = std::array<std::string, 3>;

class Annotations {
public:
    Annotations();
    [[nodiscard]] std::string get(const AnnotationKey& key) const;
    void set(const AnnotationKey& key, const std::string& label);

private:
    using Labels = std::map<AnnotationKey, std::string>;
    [[nodiscard]] Labels read() const;

    std::filesystem::path path_;
    Labels labels_;
};

} // namespace fil::gui
