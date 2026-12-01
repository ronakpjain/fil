#include "fil/devices/dbc.hpp"

#include <algorithm>
#include <bit>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <locale>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace fil::devices {
namespace {

constexpr std::uint32_t extended_flag = 1U << 31U;

template <typename T>
T integer(std::string_view text) {
    T value{};
    const auto parsed = std::from_chars(text.data(), text.data() + text.size(), value);
    if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size()) {
        throw std::runtime_error("Invalid integer");
    }
    return value;
}

double real(const std::string& text) {
    std::istringstream input(text);
    input.imbue(std::locale::classic());
    double value = 0;
    if (!(input >> value) || !std::isfinite(value) || !(input >> std::ws).eof()) {
        throw std::runtime_error("Invalid scale or offset");
    }
    return value;
}

std::vector<unsigned> signalBits(unsigned start, unsigned count, bool intel, unsigned bytes) {
    if (count == 0U || count > 64U) throw std::runtime_error("Signal length must be 1–64 bits");
    std::vector<unsigned> bits;
    for (unsigned index = 0; index < count; ++index) {
        if (start >= bytes * 8U) throw std::runtime_error("Signal extends beyond its message");
        bits.push_back(start);
        // Motorola starts at the MSB, walking down each byte before the next.
        if (intel) ++start;
        else start = start % 8U == 0U ? start + 15U : start - 1U;
    }
    if (!intel) std::ranges::reverse(bits);
    return bits;
}

std::string unquote(std::string_view text) {
    std::string value;
    for (std::size_t index = 0; index < text.size(); ++index) {
        if (text[index] == '\\' && index + 1 < text.size()) ++index;
        value += text[index];
    }
    return value;
}

std::string choiceKey(const std::string& text) {
    if (text.starts_with('-')) return std::to_string(integer<std::int64_t>(text));
    return std::to_string(integer<std::uint64_t>(text));
}

} // namespace

Dbc Dbc::load(const std::filesystem::path& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("Cannot open " + path.string());

    static const std::regex message_pattern(R"(^BO_\s+([0-9]+)\s+(\w+)\s*:\s*([0-9]+)\s+\w+\s*$)");
    static const std::regex signal_pattern(
        R"dbc(^SG_\s+(\w+)\s*(M|m[0-9]+)?\s*:\s*([0-9]+)\|([0-9]+)@([01])([+-])\s*\(\s*([^,]+),\s*([^)]+)\)\s*\[[^\]]*\]\s*"((?:\\.|[^"\\])*)"\s*.*$)dbc");
    static const std::regex values_pattern(R"(^VAL_\s+([0-9]+)\s+(\w+)\s+(.*?)\s*;\s*$)");
    static const std::regex choice_pattern(R"dbc(\s*(-?[0-9]+)\s+"((?:\\.|[^"\\])*)")dbc");

    Dbc database;
    Message* current = nullptr;
    std::size_t line_number = 0;
    std::string line;
    struct ChoiceTable {
        std::size_t line;
        std::uint32_t id;
        std::string signal;
        std::map<std::string, std::string> values;
    };
    std::vector<ChoiceTable> tables;
    const auto errorAt = [&](const std::string& message) {
        return std::runtime_error(path.filename().string() + ":" + std::to_string(line_number)
                                  + ": " + message);
    };
    try {
        while (std::getline(input, line)) {
            ++line_number;
            const auto start = line.find_first_not_of(" \t\r");
            if (start == std::string::npos) continue;
            if (start == 0U && line.starts_with("\xef\xbb\xbf")) line.erase(0, 3);
            else line.erase(0, start);
            const auto word = std::string_view(line).substr(0, line.find_first_of(" \t\r"));
            if (word == "SG_MUL_VAL_" || word == "SIG_VALTYPE_") {
                if (line.find_first_not_of(" \t\r", word.size()) != std::string::npos) {
                    throw std::runtime_error("Extended multiplexing and floating-point signal types are unsupported");
                }
                continue; // Symbol declaration in the NS_ list.
            }
            if (word != "BO_" && word != "SG_" && word != "VAL_") continue;
            if (line.find_first_not_of(" \t\r", word.size()) == std::string::npos) continue;
            if (line.size() > 8192U) throw std::runtime_error("Definition line exceeds 8192 bytes");

            std::smatch match;
            if (word == "BO_") {
                if (!std::regex_match(line, match, message_pattern)) {
                    throw std::runtime_error("Malformed message definition");
                }
                const auto id = integer<std::uint32_t>(match[1].str());
                if (match[2] == "VECTOR__INDEPENDENT_SIG_MSG") {
                    current = nullptr;
                    continue;
                }
                const auto limit = (id & extended_flag) != 0U ? 0x1fffffffU : 0x7ffU;
                const auto length = integer<unsigned>(match[3].str());
                if ((id & ~extended_flag) > limit || length > 64U) {
                    throw std::runtime_error("CAN identifier or message length is out of range");
                }
                const auto [entry, unique] = database.messages_.try_emplace(
                    id, Message{match[2].str(), length, {}});
                if (!unique) throw std::runtime_error("Duplicate CAN identifier");
                current = &entry->second;
            } else if (word == "SG_") {
                if (current == nullptr) continue;
                if (!std::regex_match(line, match, signal_pattern)) {
                    throw std::runtime_error("Malformed signal definition or unsupported multiplexing");
                }
                const auto multiplex = match[2].str();
                const auto start_bit = integer<unsigned>(match[3].str());
                const auto bit_count = integer<unsigned>(match[4].str());
                const bool signed_value = match[6] == "-";
                if (std::ranges::any_of(current->signals, [&](const Signal& signal) {
                        return signal.name == match[1] || (multiplex == "M" && signal.selector);
                    }) || (multiplex == "M" && signed_value)) {
                    throw std::runtime_error("Duplicate signal or invalid multiplex selector");
                }
                current->signals.push_back({
                    match[1].str(), signalBits(start_bit, bit_count, match[5] == "1", current->length),
                    signed_value, real(match[7].str()), real(match[8].str()), unquote(match[9].str()),
                    multiplex == "M", multiplex.starts_with('m')
                        ? std::optional{integer<std::uint64_t>(multiplex.substr(1))} : std::nullopt, {}
                });
            } else {
                if (!std::regex_match(line, match, values_pattern)) continue; // Environment-variable table.
                ChoiceTable table{line_number, integer<std::uint32_t>(match[1].str()), match[2].str(), {}};
                const auto entries = match[3].str();
                for (auto at = entries.cbegin(); at != entries.cend();) {
                    std::smatch entry;
                    if (!std::regex_search(at, entries.cend(), entry, choice_pattern,
                                           std::regex_constants::match_continuous)) {
                        throw std::runtime_error("Malformed signal value table");
                    }
                    table.values.insert_or_assign(choiceKey(entry[1].str()), unquote(entry[2].str()));
                    at = entry[0].second;
                }
                tables.push_back(std::move(table));
            }
        }
        if (!input.eof()) throw std::runtime_error("Could not read the DBC file");
        if (database.messages_.empty()) throw std::runtime_error("No CAN messages found");
        for (const auto& entry : database.messages_) {
            const auto& message = entry.second;
            const auto selector = std::ranges::find_if(message.signals, &Signal::selector);
            if (selector == message.signals.end() && std::ranges::any_of(
                    message.signals, [](const Signal& signal) { return signal.multiplex_value.has_value(); })) {
                throw std::runtime_error("Message " + message.name + " is missing its multiplex selector");
            }
        }
        for (auto& table : tables) {
            line_number = table.line;
            const auto message = database.messages_.find(table.id);
            if (message == database.messages_.end()) continue;
            const auto signal = std::ranges::find(message->second.signals, table.signal, &Signal::name);
            if (signal != message->second.signals.end()) signal->choices.merge(table.values);
        }
    } catch (const std::exception& error) {
        throw errorAt(error.what());
    }
    return database;
}

std::uint64_t Dbc::Signal::extract(std::span<const std::uint8_t> bytes) const {
    std::uint64_t raw = 0;
    for (std::size_t index = 0; index < bits.size(); ++index) {
        const auto bit = bits[index];
        if ((bytes[bit / 8U] & (1U << (bit % 8U))) != 0U) raw |= std::uint64_t{1} << index;
    }
    return raw;
}

std::int64_t Dbc::Signal::signedRaw(std::uint64_t raw) const {
    if (bits.size() < 64U && (raw >> (bits.size() - 1U)) != 0U) {
        raw |= ~std::uint64_t{0} << bits.size();
    }
    return std::bit_cast<std::int64_t>(raw);
}

double Dbc::Signal::physical(std::uint64_t raw) const {
    const auto number = signed_value ? static_cast<double>(signedRaw(raw)) : static_cast<double>(raw);
    return std::fma(number, factor, offset);
}

DecodedSignal Dbc::Signal::decode(std::uint64_t raw) const {
    DecodedSignal result{name, signed_value ? std::to_string(signedRaw(raw)) : std::to_string(raw),
                         physical(raw), unit};
    if (const auto choice = choices.find(result.value); choice != choices.end()) {
        result.value = choice->second;
        return result;
    }
    if (factor != 1.0 || offset != 0.0) {
        std::ostringstream formatted;
        formatted.imbue(std::locale::classic());
        formatted << std::setprecision(9) << result.physical_value;
        result.value = formatted.str();
    }
    if (!unit.empty()) result.value += " " + unit;
    return result;
}

std::uint64_t Dbc::Message::multiplex(std::span<const std::uint8_t> bytes) const {
    const auto selector = std::ranges::find_if(signals, &Signal::selector);
    return selector == signals.end() ? 0U : selector->extract(bytes);
}

const Dbc::Message* Dbc::findMessage(std::uint32_t id, bool extended, std::size_t payload_size) const {
    if (id > (extended ? 0x1fffffffU : 0x7ffU)) return nullptr;
    const auto found = messages_.find(id | (extended ? extended_flag : 0U));
    return found != messages_.end() && payload_size >= found->second.length ? &found->second : nullptr;
}

std::string_view Dbc::messageName(std::uint32_t id, bool extended, std::size_t payload_size) const {
    const auto* message = findMessage(id, extended, payload_size);
    return message != nullptr ? std::string_view(message->name) : std::string_view{};
}

std::optional<double> Dbc::physicalValue(
    std::uint32_t id, bool extended, std::span<const std::uint8_t> bytes,
    std::string_view signal_name) const {
    const auto* message = findMessage(id, extended, bytes.size());
    if (message == nullptr) return std::nullopt;
    const auto signal = std::ranges::find(message->signals, signal_name, &Signal::name);
    if (signal == message->signals.end()) return std::nullopt;
    if (signal->multiplex_value && *signal->multiplex_value != message->multiplex(bytes)) return std::nullopt;
    return signal->physical(signal->extract(bytes));
}

std::optional<DecodedCanMessage> Dbc::decode(
    std::uint32_t id, bool extended, std::span<const std::uint8_t> bytes) const {
    const auto* message = findMessage(id, extended, bytes.size());
    if (message == nullptr) return std::nullopt;
    DecodedCanMessage decoded{message->name, {}};
    const auto multiplex = message->multiplex(bytes);
    for (const auto& signal : message->signals) {
        if (signal.multiplex_value && *signal.multiplex_value != multiplex) continue;
        decoded.signals.push_back(signal.decode(signal.extract(bytes)));
    }
    return decoded;
}

} // namespace fil::devices
