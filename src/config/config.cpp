#include "fil/config/config.hpp"

#include "fil/common/format.hpp"
#include "fil/cpu/cpu_profiles.hpp"
#include "json_internal.hpp"

#include <algorithm>
#include <charconv>
#include <cctype>
#include <cstdint>
#include <fstream>
#include <functional>
#include <limits>
#include <optional>
#include <sstream>
#include <system_error>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace fil::config {
namespace detail {
class JsonParser {
public:
    /// @brief Creates a parser over one config file's text.
    JsonParser(std::string_view input, std::filesystem::path path) : input_(input), path_(std::move(path)) {}

    /// @brief Parses one complete JSON document.
    Result<JsonValue> parse() {
        skipWhitespace();
        auto value = parseValue();
        if (!value) { return value.error(); }
        skipWhitespace();
        if (position_ != input_.size()) { return makeError("unexpected characters after JSON value"); }
        return std::move(value).value();
    }

private:
    /// @brief Parses the next JSON value based on its leading byte.
    Result<JsonValue> parseValue() {
        if (position_ == input_.size()) { return makeError("expected a JSON value"); }

        switch (input_[position_]) {
        case '{':
            return parseObject();
        case '[':
            return parseArray();
        case '"': {
            auto string = parseString();
            if (!string) { return string.error(); }
            return JsonValue{std::move(string).value()};
        }
        case 't': return parseLiteral("true", JsonValue{true});
        case 'f': return parseLiteral("false", JsonValue{false});
        case 'n': return parseLiteral("null", JsonValue{nullptr});
        default: if (std::isdigit(static_cast<std::uint8_t>(input_[position_])) != 0) {
                return parseNumber();
            }
            return makeError("expected an object, array, string, unsigned integer, boolean, or null");
        }
    }

    /// @brief Parses an object while rejecting duplicate keys.
    Result<JsonValue> parseObject() {
        ++position_;
        skipWhitespace();
        JsonValue::Object object;
        if (consume('}')) { return JsonValue{std::move(object)}; }
 while (true) {
            if (position_ == input_.size() || input_[position_] != '"') { return makeError("expected a quoted object key"); }
            auto key = parseString();
            if (!key) { return key.error(); }
            for (const auto& [existing, value] : object) {
                static_cast<void>(value);
                if (existing == key.value()) { return makeError("duplicate object key '" + key.value() + "'"); }
            }
 skipWhitespace();
            if (!consume(':')) { return makeError("expected ':' after object key"); }
            skipWhitespace();
            auto value = parseValue();
            if (!value) { return value.error(); }
            object.emplace_back( std::move(key).value(), std::make_unique<JsonValue>(std::move(value).value()) );
 skipWhitespace();
            if (consume('}')) { return JsonValue{std::move(object)}; }
            if (!consume(',')) { return makeError("expected ',' or '}' in object"); }
            skipWhitespace();
        }
    }

    /// @brief Parses a JSON array.
    Result<JsonValue> parseArray() {
        ++position_;
        skipWhitespace();
        JsonValue::Array array;
        if (consume(']')) { return JsonValue{std::move(array)}; }
 while (true) {
            auto value = parseValue();
            if (!value) { return value.error(); }
            array.push_back(std::move(value).value());
            skipWhitespace();
            if (consume(']')) { return JsonValue{std::move(array)}; }
            if (!consume(',')) { return makeError("expected ',' or ']' in array"); }
            skipWhitespace();
        }
    }

    /// @brief Parses and unescapes a JSON string.
    Result<std::string> parseString() {
        ++position_;
        std::string result;
        while (position_ < input_.size()) {
            const char character = input_[position_++];
            if (character == '"') { return result; }
            if (static_cast<std::uint8_t>(character) < 0x20U) { return makeError("unescaped control character in string"); }
            if (character != '\\') { result.push_back(character); continue; }
            if (position_ == input_.size()) { return makeError("unterminated string escape"); }
            const char escaped = input_[position_++];
            switch (escaped) {
            case '"': case '\\': case '/': result.push_back(escaped);
                break;
            case 'b': result.push_back('\b');
                break;
            case 'f': result.push_back('\f');
                break;
            case 'n': result.push_back('\n');
                break;
            case 'r': result.push_back('\r');
                break;
            case 't': result.push_back('\t');
                break;
            case 'u': {
                auto codepoint = parseUnicodeEscape();
                if (!codepoint) { return codepoint.error(); }
                appendUtf8(result, codepoint.value());
                break;
            }
            default: return makeError("invalid string escape");
            }
        }
        return makeError("unterminated string");
    }

    /// @brief Parses one four-digit JSON Unicode escape.
    Result<std::uint32_t> parseUnicodeEscape() {
        if (input_.size() - position_ < 4) { return makeError("incomplete Unicode escape"); }
        std::uint32_t value = 0;
        for (std::int32_t index = 0; index < 4; ++index) {
            const char digit = input_[position_++];
            value <<= 4U;
            if (digit >= '0' && digit <= '9') {
                value |= static_cast<std::uint32_t>(digit - '0');
            } else if (digit >= 'a' && digit <= 'f') {
                value |= static_cast<std::uint32_t>(digit - 'a' + 10);
            } else if (digit >= 'A' && digit <= 'F') {
                value |= static_cast<std::uint32_t>(digit - 'A' + 10);
            } else { return makeError("invalid Unicode escape"); }
        }
        if (value >= 0xd800U && value <= 0xdfffU) { return makeError("Unicode surrogate pairs are not supported in config files"); }
        return value;
    }

    /// @brief Encodes a Unicode code point as UTF-8.
    static void appendUtf8(std::string& output, const std::uint32_t codepoint) {
        if (codepoint <= 0x7fU) {
            output.push_back(static_cast<char>(codepoint));
        } else if (codepoint <= 0x7ffU) {
            output.push_back(static_cast<char>(0xc0U | (codepoint >> 6U)));
            output.push_back(static_cast<char>(0x80U | (codepoint & 0x3fU)));
        } else {
            output.push_back(static_cast<char>(0xe0U | (codepoint >> 12U)));
            output.push_back(static_cast<char>(0x80U | ((codepoint >> 6U) & 0x3fU)));
            output.push_back(static_cast<char>(0x80U | (codepoint & 0x3fU)));
        }
    }

    /// @brief Parses a config-supported unsigned JSON integer.
    Result<JsonValue> parseNumber() {
        const std::size_t begin = position_;
        while (position_ < input_.size() && std::isdigit(static_cast<std::uint8_t>(input_[position_])) != 0) { ++position_; }
        if (position_ < input_.size() && (input_[position_] == '.' || input_[position_] == 'e' || input_[position_] == 'E')) {
            return makeError("configuration numbers must be unsigned integers");
        }
 std::uint64_t value = 0;
        const std::string_view digits = input_.substr(begin, position_ - begin);
        const auto conversion = std::from_chars(digits.data(), digits.data() + digits.size(), value);
        if (conversion.ec != std::errc{} || conversion.ptr != digits.data() + digits.size()) {
            return makeError("unsigned integer is out of range");
        }
        return JsonValue{value};
    }

    /// @brief Parses a fixed JSON literal such as true, false, or null.
    Result<JsonValue> parseLiteral(const std::string_view literal, JsonValue value) {
        if (input_.substr(position_, literal.size()) != literal) { return makeError("invalid JSON literal"); }
        position_ += literal.size();
        return value;
    }

    /// @brief Advances over JSON whitespace.
    void skipWhitespace() {
        while (position_ < input_.size()) {
            const char character = input_[position_];
            if (character != ' ' && character != '\t' && character != '\r' && character != '\n') { break; }
            ++position_;
        }
    }

    /// @brief Consumes an expected byte when present.
    bool consume(const char expected) {
        if (position_ < input_.size() && input_[position_] == expected) { ++position_; return true; }
        return false;
    }

    /// @brief Creates a parse error at the current line and column.
    Error makeError(std::string message) const {
        std::size_t line = 1;
        std::size_t column = 1;
        for (std::size_t index = 0; index < position_ && index < input_.size(); ++index) {
            if (input_[index] == '\n') {
                ++line;
                column = 1;
            } else { ++column; }
        }
        return Error{
            ErrorCategory::parse, std::move(message), SourceContext{path_, line, column},
        };
    }
 std::string_view input_;
    std::filesystem::path path_;
    std::size_t position_{0};
};

/// @brief Creates a semantic config error associated with a file.
Error configError(const std::filesystem::path& path, std::string message) {
    return Error{ErrorCategory::config, std::move(message), SourceContext{path, 0, 0}};
}

/// @brief Reads and parses one JSON configuration document.
static Result<JsonValue> loadJson(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) { return Error{ErrorCategory::io, "unable to open config file", SourceContext{path, 0, 0}}; }
    std::ostringstream contents;
    contents << input.rdbuf();
    if (input.bad()) { return Error{ErrorCategory::io, "failed while reading config file", SourceContext{path, 0, 0}}; }
    const std::string text = contents.str();
    return JsonParser(text, path).parse();
}

/// @brief Finds an object member without modifying insertion order.
const JsonValue* find(const JsonValue::Object& object, const std::string_view key) {
    for (const auto& [candidate, value] : object) {
        if (candidate == key) { return value.get(); }
    }
    return nullptr;
}

/// @brief Validates that a JSON value is an object.
Result<const JsonValue::Object*> requireObject( const JsonValue& value, const std::filesystem::path& path, const std::string_view description ) {
    const auto* object = std::get_if<JsonValue::Object>(&value.storage);
    if (object == nullptr) { return configError(path, std::string(description) + " must be an object"); }
    return object;
}

/// @brief Gets a required object field.
Result<const JsonValue*> requireField( const JsonValue::Object& object, const std::filesystem::path& path, const std::string_view key ) {
    const JsonValue* value = find(object, key);
    if (value == nullptr) { return configError(path, "missing required key '" + std::string(key) + "'"); }
    return value;
}

/// @brief Rejects object keys outside an explicit schema allowlist.
Result<void> rejectUnknown( const JsonValue::Object& object, const std::filesystem::path& path, const std::initializer_list<std::string_view> allowed ) {
    for (const auto& [key, value] : object) {
        if (std::ranges::find(allowed, key) == allowed.end()) return configError(path, "unknown key '" + key + "'");
    }
    return {};
}

/// @brief Gets a required string field.
Result<std::string> requireString( const JsonValue::Object& object, const std::filesystem::path& path, const std::string_view key ) {
    auto field = requireField(object, path, key);
    if (!field) return field.error();
    return stringValue(*field.value(), path, key);
}

/// @brief Converts a JSON value to a string with a field-oriented diagnostic.
Result<std::string> stringValue( const JsonValue& value, const std::filesystem::path& path, const std::string_view key ) {
    const auto* string = std::get_if<std::string>(&value.storage);
    if (string == nullptr) { return configError(path, "key '" + std::string(key) + "' must be a string"); }
    return *string;
}

/// @brief Converts a JSON value to a Boolean with a field-oriented diagnostic.
Result<bool> booleanValue( const JsonValue& value, const std::filesystem::path& path, const std::string_view key ) {
    const auto* boolean = std::get_if<bool>(&value.storage);
    if (boolean == nullptr) { return configError(path, "key '" + std::string(key) + "' must be a boolean"); }
    return *boolean;
}

/// @brief Validates that a JSON value is an array.
Result<const JsonValue::Array*> requireArray( const JsonValue& value, const std::filesystem::path& path, const std::string_view description ) {
    const auto* array = std::get_if<JsonValue::Array>(&value.storage);
    if (array == nullptr) { return configError(path, std::string(description) + " must be an array"); }
    return array;
}

/// @brief Converts a JSON integer or numeric string to an unsigned value.
Result<std::uint64_t> numericValue( const JsonValue& value, const std::filesystem::path& path, const std::string_view key ) {
    if (const auto* number = std::get_if<std::uint64_t>(&value.storage)) { return *number; }
    if (const auto* string = std::get_if<std::string>(&value.storage)) {
        auto parsed = parseUnsigned(*string);
        if (parsed) { return parsed.value(); }
        return configError(path, "invalid value for key '" + std::string(key) + "': " + parsed.error().message);
    }
    return configError(path, "key '" + std::string(key) + "' must be an integer or numeric string");
}

/// @brief Gets a required unsigned numeric field.
Result<std::uint64_t> requireUnsigned( const JsonValue::Object& object, const std::filesystem::path& path, const std::string_view key ) {
    auto field = requireField(object, path, key);
    if (!field) { return field.error(); }
    return numericValue(*field.value(), path, key);
}

/// @brief Gets a required unsigned field constrained to 32 bits.
Result<std::uint32_t> requireUint32( const JsonValue::Object& object, const std::filesystem::path& path, const std::string_view key ) {
    auto value = requireUnsigned(object, path, key);
    if (!value) { return value.error(); }
    if (value.value() > std::numeric_limits<std::uint32_t>::max()) {
        return configError(path, "key '" + std::string(key) + "' exceeds 32-bit range");
    }
    return static_cast<std::uint32_t>(value.value());
}

/// @brief Validates an MCU config `cpu` profile name.
Result<void> checkMcuCpu(const std::filesystem::path& source, const std::string& name) {
    if (cpu::parseMProfile(name)) return {};
    if (cpu::parseAProfile(name)) {
        return configError( source, "unsupported cpu '" + name
            + "': Cortex-A profiles are not supported in MCU configs; expected cortex-m4, cortex-m7, or cortex-m33" );
    }
    return configError(source, "unsupported cpu '" + name + "'; expected cortex-m4, cortex-m7, or cortex-m33");
}

/// @brief Parses and validates an MCU/SoC `cpus` topology array.
Result<void> parseMcuCpus(const JsonValue& value, const std::filesystem::path& source,
                          std::vector<cpu::CoreConfig>& out) {
    const auto entries = requireArray(value, source, "key 'cpus'");
    if (!entries) return entries.error();
    const auto& list = *entries.value();
    if (list.empty()) return configError(source, "key 'cpus' requires at least one core");
    if (list.size() > 16U) return configError(source, "key 'cpus' supports at most 16 cores");
    for (const auto& item : list) {
        const auto object = requireObject(item, source, "cpus[]");
        if (!object) return object.error();
        const auto known = rejectUnknown(*object.value(), source, {"name", "profile"});
        if (!known) return known.error();
        const auto name = requireString(*object.value(), source, "name");
        if (!name) return name.error();
        const auto& core_name = name.value();
        if (core_name.empty() || core_name.size() > 32U ||
            !std::all_of(core_name.begin(), core_name.end(), [](const char ch) {
                return std::isalnum(static_cast<unsigned char>(ch)) != 0 || ch == '_' || ch == '-' || ch == '.';
            })) {
            return configError(source, "invalid core name '" + core_name + "'; expected 1-32 letters, digits, '_', '-' or '.'");
        }
        if (std::any_of(out.begin(), out.end(), [&](const cpu::CoreConfig& core) { return core.name == core_name; })) {
            return configError(source, "duplicate core name '" + core_name + "'");
        }
        const auto profile = requireString(*object.value(), source, "profile");
        if (!profile) return profile.error();
        if (const auto m = cpu::parseMProfile(profile.value())) {
            out.push_back(cpu::cortexMCore(core_name, *m));
        } else if (const auto a = cpu::parseAProfile(profile.value())) {
            out.push_back(cpu::cortexACore(core_name, *a));
        } else {
            return configError(source, "unsupported cpu profile '" + profile.value()
                + "'; expected cortex-m4, cortex-m7, cortex-m33, or a Cortex-A profile");
        }
    }
    return {};
}

/// @brief Validates the required config schema version.
static Result<void> validateSchema(const JsonValue::Object& object, const std::filesystem::path& path) {
    auto version = requireUint32(object, path, "schema_version");
    if (!version) { return version.error(); }
    if (version.value() != current_schema_version) {
        return configError( path, "unsupported schema_version " + std::to_string(version.value()) + "; expected " + std::to_string(current_schema_version) );
    }
    return {};
}

/// @brief Converts a path to an absolute, lexically normalized path.
static Result<std::filesystem::path> absoluteNormalized(const std::filesystem::path& path) {
    std::error_code error;
    auto absolute = std::filesystem::absolute(path, error);
    if (error) { return Error{ErrorCategory::io, "unable to resolve absolute path: " + error.message(), SourceContext{path, 0, 0}}; }
    return absolute.lexically_normal();
}

/// @brief Resolves a referenced path relative to its containing config file.
std::filesystem::path resolveRelative( const std::filesystem::path& config_path, const std::filesystem::path& referenced_path ) {
    if (referenced_path.is_absolute()) { return referenced_path.lexically_normal(); }
    return (config_path.parent_path() / referenced_path).lexically_normal();
}
 Result<ConfigDocument> loadConfigDocument(const std::filesystem::path& path,
    const std::string_view description, const std::initializer_list<std::string_view> allowed) {
    auto source = absoluteNormalized(path);
    if (!source) return source.error();
    auto json = loadJson(source.value());
    if (!json) return json.error();
    const auto object = requireObject(json.value(), source.value(), description);
    if (!object) return object.error();
    const auto known = rejectUnknown(*object.value(), source.value(), allowed);
    if (!known) return known.error();
    const auto schema = validateSchema(*object.value(), source.value());
    if (!schema) return schema.error();
    return ConfigDocument{std::move(source).value(), std::get<JsonValue::Object>(std::move(json).value().storage)};
}
} // namespace detail
 namespace {
using namespace detail;

/// @brief Parses a named object after validating its keyed-object shape.
template <typename Value, typename ParseEntry> Result<std::vector<Value>> parseNamedObject(
    const JsonValue& value, const std::filesystem::path& path, const std::string_view description, ParseEntry&& parse_entry ) {
    auto entries = requireObject(value, path, description);
    if (!entries) return entries.error();
    std::vector<Value> result;
    result.reserve(entries.value()->size());
    for (const auto& [name, definition] : *entries.value()) {
        auto parsed = parse_entry(name, *definition);
        if (!parsed) return parsed.error();
        result.push_back(std::move(parsed).value());
    }
    return result;
}

/// @brief One declarative field descriptor; destination type drives conversion via the primitives.
struct FieldSpec {
    std::string_view key;
    std::variant<std::string*, bool*, std::uint64_t*, std::uint32_t*, std::uint16_t*,
                 std::optional<std::uint32_t>*, std::filesystem::path*, std::optional<std::filesystem::path>*> dest;
    bool required{false};
    bool qualified{false}; ///< Diagnostic label is `owner.key` rather than `key`.
    std::uint64_t limit{std::numeric_limits<std::uint64_t>::max()}; ///< Integer maximum; destination max caps it.
    std::string_view rejection{}; ///< Diagnostic when `limit` (or optional-u32 range) is exceeded.
    bool allow_zero{true}; ///< For optional-u32 fields.
    bool optional_u32{false}; ///< Reject zero (unless allow_zero) and >uint32_max via `rejection`.
    std::function<Result<void>(const std::string&)> check{}; ///< Post-assignment check for string fields.
};

/// @brief Parses fields in listed order, preserving first-error precedence and
/// interleaved checks. Absent optionals are skipped; requireds keep requireField wording.
Result<void> parseFields(const JsonValue::Object& object, const std::filesystem::path& path,
                         std::optional<std::string_view> owner, std::initializer_list<FieldSpec> fields) {
    for (const auto& spec : fields) {
        const JsonValue* raw = find(object, spec.key);
        if (raw == nullptr && spec.required) return requireField(object, path, spec.key).error();
        if (raw == nullptr) continue;
        std::string qualified;
        std::string_view label = spec.key;
        if (spec.qualified && owner) { qualified = std::string(*owner) + "." + std::string(spec.key); label = qualified; }
        auto parsed = std::visit([&](auto* dest) -> Result<void> {
            using Dest = std::remove_pointer_t<decltype(dest)>;
            if constexpr (std::is_same_v<Dest, std::uint32_t> || std::is_same_v<Dest, std::optional<std::uint32_t>>) {
                if (spec.optional_u32) {
                    // Absent keys never reach here (parseFields skips them), preserving
                    // the absent-vs-explicit-zero distinction readOptionalUint32 made.
                    auto value = numericValue(*raw, path, label);
                    if (!value) return value.error();
                    if ((!spec.allow_zero && value.value() == 0U) || value.value() > std::numeric_limits<std::uint32_t>::max()) {
                        return configError(path, std::string(spec.rejection));
                    }
                    *dest = static_cast<std::uint32_t>(value.value());
                    return {};
                }
            }
            if constexpr (std::is_same_v<Dest, bool>) {
                auto value = booleanValue(*raw, path, label);
                if (!value) return value.error();
                *dest = value.value();
            } else if constexpr (std::is_integral_v<Dest>) {
                auto value = numericValue(*raw, path, label);
                if (!value) return value.error();
                if (value.value() > std::min(spec.limit, static_cast<std::uint64_t>(std::numeric_limits<Dest>::max()))) {
                    return configError(path, spec.rejection.empty() ? "key '" + std::string(spec.key) + "' exceeds 32-bit range" : std::string(spec.rejection));
                }
                *dest = static_cast<Dest>(value.value());
            } else if constexpr (std::is_same_v<Dest, std::string> || std::is_same_v<Dest, std::filesystem::path>
                                 || std::is_same_v<Dest, std::optional<std::filesystem::path>>) {
                auto value = stringValue(*raw, path, label);
                if (!value) return value.error();
                if constexpr (std::is_same_v<Dest, std::string>) {
                    *dest = value.value();
                    if (spec.check) return spec.check(*dest);
                } else *dest = resolveRelative(path, value.value());
            }
            return {};
        }, spec.dest);
        if (!parsed) return parsed.error();
    }
    return {};
}

/// @brief Validates one entry object (shape, unknown keys) then parses its fields.
Result<void> parseObjectFields(const JsonValue& definition, const std::filesystem::path& path,
                               std::string_view description, std::optional<std::string_view> owner,
                               std::initializer_list<std::string_view> allowed, std::initializer_list<FieldSpec> fields) {
    auto object = requireObject(definition, path, description);
    if (!object) return object.error();
    auto unknown = rejectUnknown(*object.value(), path, allowed);
    if (!unknown) return unknown.error();
    return parseFields(*object.value(), path, owner, fields);
}

/// @brief Parses the board `gpio` object keyed by pin name.
Result<std::vector<GpioPinConfig>> parseGpio(const JsonValue& value, const std::filesystem::path& path) {
    return parseNamedObject<GpioPinConfig>(value, path, "key 'gpio'", [&](const std::string& pin, const JsonValue& definition) -> Result<GpioPinConfig> {
            GpioPinConfig config{pin};
            auto fields = parseObjectFields(definition, path, "GPIO pin '" + pin + "'", pin, {"mode", "value", "trace"}, {
                {.key = "mode", .dest = &config.mode, .qualified = true, .check = [&](const std::string& mode) -> Result<void> {
                    return mode == "input" || mode == "output" || mode == "alternate" || mode == "analog" ? Result<void>{}
                        : configError(path, "GPIO pin '" + pin + "' has unsupported mode '" + mode + "'");
                }}, {.key = "value", .dest = &config.value, .qualified = true}, {.key = "trace", .dest = &config.trace, .qualified = true},
            });
            if (!fields) return fields.error();
            return config;
        });
}

/// @brief Parses the board `can` object keyed by controller name.
Result<std::vector<CanControllerConfig>> parseCan(const JsonValue& value, const std::filesystem::path& path) {
    return parseNamedObject<CanControllerConfig>(value, path, "key 'can'",
        [&](const std::string& instance, const JsonValue& definition) -> Result<CanControllerConfig> {
            CanControllerConfig config{instance, "", false};
            auto fields = parseObjectFields(definition, path, "CAN controller '" + instance + "'", instance, {"bus", "loopback"}, {
                {.key = "bus", .dest = &config.bus, .required = true}, {.key = "loopback", .dest = &config.loopback, .qualified = true},
            });
            if (!fields) return fields.error();
            return config;
        });
}

/// @brief Parses the board `usart` object keyed by peripheral name.
Result<std::vector<UsartConfig>> parseUsart(const JsonValue& value, const std::filesystem::path& path) {
    return parseNamedObject<UsartConfig>(value, path, "key 'usart'", [&](const std::string& instance, const JsonValue& definition) -> Result<UsartConfig> {
            UsartConfig config;
            config.instance = instance;
            auto fields = parseObjectFields(definition, path, "USART '" + instance + "'", instance, {"tx_log", "rx"}, {
                {.key = "tx_log", .dest = &config.tx_log, .qualified = true},
            });
            if (!fields) return fields.error();
            auto object = requireObject(definition, path, "USART '" + instance + "'"); // rx after tx_log
            if (!object) return object.error();
            if (const JsonValue* rx = find(*object.value(), "rx")) {
                auto bytes = requireArray(*rx, path, "key '" + instance + ".rx'");
                if (!bytes) return bytes.error();
                for (const JsonValue& byte : *bytes.value()) {
                    auto parsed = numericValue(byte, path, instance + ".rx");
                    if (!parsed) return parsed.error();
                    if (parsed.value() > 0xffU) return configError(path, "scripted USART RX byte exceeds 255");
                    config.scripted_rx.push_back(static_cast<std::uint8_t>(parsed.value()));
                }
            }
            return config;
        });
}

/// @brief Parses one ADC channel scalar or waveform object.
Result<AdcChannelConfig> parseAdcChannel(const JsonValue& value, const std::filesystem::path& path, const std::string_view description) {
    if (std::holds_alternative<std::uint64_t>(value.storage) || std::holds_alternative<std::string>(value.storage)) {
        auto parsed = numericValue(value, path, description);
        if (!parsed) return parsed.error();
        if (parsed.value() > 4095U) return configError(path, "ADC value exceeds 12-bit range");
        AdcChannelConfig config;
        config.value = static_cast<std::uint16_t>(parsed.value());
        return config;
    }
    auto object = requireObject(value, path, std::string(description));
    if (!object) return object.error();
    auto unknown = rejectUnknown(*object.value(), path, {"type", "value", "min", "max", "period_ms"});
    if (!unknown) return unknown.error();
    auto type = requireString(*object.value(), path, "type");
    if (!type) return type.error();
    AdcChannelConfig config;
    if (type.value() == "constant") {
        auto fields = parseFields(*object.value(), path, std::nullopt, {
            {.key = "value", .dest = &config.value, .required = true, .limit = 4095, .rejection = "ADC value exceeds 12-bit range"},
        });
        if (!fields) return fields.error();
    } else if (type.value() == "sine") {
        config.kind = AdcChannelConfig::Kind::sine;
        std::uint64_t minimum = 0, maximum = 0, period = 0;
        auto fields = parseFields(*object.value(), path, std::nullopt, {
            {.key = "min", .dest = &minimum, .required = true}, {.key = "max", .dest = &maximum, .required = true},
            {.key = "period_ms", .dest = &period, .required = true},
        });
        if (!fields) return fields.error();
        if (minimum > maximum || maximum > 4095U || period == 0)
            return configError(path, "ADC sine input requires 0 <= min <= max <= 4095 and nonzero period_ms");
        config.minimum = static_cast<std::uint16_t>(minimum);
        config.maximum = static_cast<std::uint16_t>(maximum);
        config.period_ms = period;
    } else { return configError(path, "unsupported ADC source type '" + type.value() + "'"); }
    return config;
}

/// @brief Parses the board `adc` object keyed by peripheral name.
Result<std::vector<AdcConfig>> parseAdc(const JsonValue& value, const std::filesystem::path& path) {
    return parseNamedObject<AdcConfig>(value, path, "key 'adc'", [&](const std::string& instance, const JsonValue& definition) -> Result<AdcConfig> {
        auto object = requireObject(definition, path, "ADC '" + instance + "'");
        if (!object) return object.error();
        auto unknown = rejectUnknown(*object.value(), path, {"channels"});
        if (!unknown) return unknown.error();
        auto channels_field = requireField(*object.value(), path, "channels");
        if (!channels_field) return channels_field.error();
        auto channels = requireObject(*channels_field.value(), path, "ADC channels");
        if (!channels) return channels.error();
        AdcConfig config;
        config.instance = instance;
        for (const auto& [channel_name, source] : *channels.value()) {
            auto channel = parseUnsigned(channel_name);
            if (!channel || channel.value() > 31U) { return configError(path, "ADC channel name must be an integer from 0 through 31"); }
            auto parsed = parseAdcChannel(*source, path, instance + ".channels." + channel_name);
            if (!parsed) return parsed.error();
            config.channels.emplace(static_cast<std::uint8_t>(channel.value()), std::move(parsed).value());
        }
        return config;
    });
}

/// @brief Parses the board `spi` object keyed by peripheral name.
Result<std::vector<SpiConfig>> parseSpi(const JsonValue& value, const std::filesystem::path& path) {
    return parseNamedObject<SpiConfig>(value, path, "key 'spi'", [&](const std::string& instance, const JsonValue& definition) -> Result<SpiConfig> {
            SpiConfig config{instance};
            auto fields = parseObjectFields(definition, path, "SPI '" + instance + "'", instance, {"device"}, {
                {.key = "device", .dest = &config.device, .qualified = true},
            });
            if (!fields) return fields.error();
            return config;
        });
}
 template <typename Value> Result<void> parseOptionalSection(const ConfigDocument& document, const std::string_view key,
    Result<Value> (*parse)(const JsonValue&, const std::filesystem::path&), Value& destination) {
    if (const auto* value = find(document.root, key)) {
        auto parsed = parse(*value, document.path);
        if (!parsed) return parsed.error();
        destination = std::move(parsed).value();
    }
    return {};
}
} // namespace
 using namespace detail;
Result<std::uint64_t> parseUnsigned(const std::string_view text) {
    if (text.empty()) { return argumentError("numeric value is empty"); }
    std::uint64_t multiplier = 1;
    std::string_view digits = text;
    const char suffix = text.back();
    if (suffix == 'K' || suffix == 'k') {
        multiplier = 1024;
        digits.remove_suffix(1);
    } else if (suffix == 'M' || suffix == 'm') {
        multiplier = 1024 * 1024;
        digits.remove_suffix(1);
    }
    std::int32_t base = 10;
    if (digits.size() >= 2 && digits[0] == '0' && (digits[1] == 'x' || digits[1] == 'X')) {
        base = 16;
        digits.remove_prefix(2);
    }
    if (digits.empty()) { return argumentError("numeric value has no digits"); }
    std::uint64_t value = 0;
    const auto conversion = std::from_chars(digits.data(), digits.data() + digits.size(), value, base);
    if (conversion.ec != std::errc{} || conversion.ptr != digits.data() + digits.size()) {
        return argumentError("invalid or out-of-range unsigned integer");
    }
    if (value > std::numeric_limits<std::uint64_t>::max() / multiplier) {
        return argumentError("numeric value overflows after size suffix");
    }
    return value * multiplier;
}
 Result<McuConfig> loadMcuConfig(const std::filesystem::path& path) {
    const auto document = loadConfigDocument(path, "MCU config root",
        {"schema_version", "name", "flash_base", "flash_size", "sram_base", "sram_size",
         "ccm_sram_base", "ccm_sram_size", "hse_hz", "cpu", "cpus"});
    if (!document) return document.error();
    const auto& [source, object] = document.value();
 McuConfig config;
    std::string cpu_name{cpu::mcuProfile(config.cpu).name};
    auto fields = parseFields(object, source, std::nullopt, {
        {.key = "hse_hz", .dest = &config.hse_hz, .rejection = "hse_hz must be a nonzero 32-bit frequency",
         .allow_zero = false, .optional_u32 = true}, {.key = "name", .dest = &config.name, .required = true},
        {.key = "flash_base", .dest = &config.flash_base, .required = true}, {.key = "flash_size", .dest = &config.flash_size, .required = true},
        {.key = "sram_base", .dest = &config.sram_base, .required = true}, {.key = "sram_size", .dest = &config.sram_size, .required = true},
        {.key = "ccm_sram_base", .dest = &config.ccm_sram_base, .required = true}, {.key = "ccm_sram_size", .dest = &config.ccm_sram_size, .required = true},
        {.key = "cpu", .dest = &cpu_name, .check = [&](const std::string& name) -> Result<void> {
            return checkMcuCpu(source, name);
        }},
    });
    if (!fields) return fields.error();
    config.cpu = *cpu::parseMProfile(cpu_name);
    const JsonValue* cpus_value = find(object, "cpus");
    if (cpus_value != nullptr) {
        if (find(object, "cpu") != nullptr) {
            return configError(source, "keys 'cpu' and 'cpus' are mutually exclusive; list explicit cores in 'cpus'");
        }
        const auto parsed = parseMcuCpus(*cpus_value, source, config.cpus);
        if (!parsed) return parsed.error();
        for (const auto& core : config.cpus) {
            if (core.kind == cpu::CoreKind::cortex_m) { config.cpu = core.m_profile; break; }
        }
    } else {
        config.cpus.push_back(cpu::cortexMCore("cpu", config.cpu));
    }
    return config;
}
 Result<BoardConfig> loadBoardConfig(const std::filesystem::path& path) {
    const auto document = loadConfigDocument(path, "board config root",
        {"schema_version", "name", "mcu", "elf", "vector_base", "run", "gpio", "can", "usart", "adc", "spi"});
    if (!document) return document.error();
    const auto& [source, object] = document.value();
 BoardConfig config;
    config.source_path = source;
    auto fields = parseFields(object, source, std::nullopt, {
        {.key = "name", .dest = &config.name, .required = true}, {.key = "mcu", .dest = &config.mcu_path, .required = true},
        {.key = "elf", .dest = &config.elf_path, .required = true},
        {.key = "vector_base", .dest = &config.vector_base, .rejection = "key 'vector_base' exceeds 32-bit range", .optional_u32 = true},
    });
    if (!fields) return fields.error();
 if (const JsonValue* run = find(object, "run")) {
        auto run_fields = parseObjectFields(*run, source, "key 'run'", std::nullopt, {"default_duration_ms", "max_instructions"}, {
            {.key = "default_duration_ms", .dest = &config.run.default_duration_ms}, {.key = "max_instructions", .dest = &config.run.max_instructions},
        });
        if (!run_fields) return run_fields.error();
    }
 if (auto section = parseOptionalSection(document.value(), "gpio", parseGpio, config.gpio); !section) return section.error();
    if (auto section = parseOptionalSection(document.value(), "can", parseCan, config.can); !section) return section.error();
    if (auto section = parseOptionalSection(document.value(), "usart", parseUsart, config.usart); !section) return section.error();
    if (auto section = parseOptionalSection(document.value(), "adc", parseAdc, config.adc); !section) return section.error();
    if (auto section = parseOptionalSection(document.value(), "spi", parseSpi, config.spi); !section) return section.error();
    return config;
}
 Result<NetworkConfig> loadNetworkConfig(const std::filesystem::path& path) {
    const auto document = loadConfigDocument(path, "network config root", {"schema_version", "name", "buses", "boards", "stimuli"});
    if (!document) return document.error();
    const auto& [source, object] = document.value();
    auto name = requireString(object, source, "name");
    if (!name) return name.error();
    auto buses_field = requireField(object, source, "buses");
    if (!buses_field) return buses_field.error();
    auto boards_field = requireField(object, source, "boards");
    if (!boards_field) return boards_field.error();
    auto buses = requireObject(*buses_field.value(), source, "key 'buses'");
    if (!buses) return buses.error();
    auto boards = requireArray(*boards_field.value(), source, "key 'boards'");
    if (!boards) return boards.error();
 NetworkConfig config;
    config.name = std::move(name).value();
    config.source_path = source;
    for (const auto& [bus_name, definition] : *buses.value()) {
        CanBusConfig bus_config;
        bus_config.name = bus_name;
        std::string type, timing;
        auto fields = parseObjectFields(*definition, source, "CAN bus '" + bus_name + "'", bus_name, {"type", "bitrate", "timing", "queue_capacity"}, {
            {.key = "type", .dest = &type, .required = true, .check = [&](const std::string& value) -> Result<void> {
                return value == "can" ? Result<void>{} : configError(source, "only CAN network buses are supported");
            }}, {.key = "bitrate", .dest = &bus_config.bitrate, .qualified = true,
             .rejection = "CAN bus bitrate must be a nonzero 32-bit value", .allow_zero = false, .optional_u32 = true},
            {.key = "timing", .dest = &timing, .qualified = true, .check = [&](const std::string& value) -> Result<void> {
                if (value == "immediate") bus_config.timed_delivery = false;
                return value == "immediate" || value == "timed" || value == "timed_fifo" ? Result<void>{}
                    : configError(source, "CAN bus timing must be 'immediate' or 'timed'");
            }}, {.key = "queue_capacity", .dest = &bus_config.queue_capacity, .qualified = true,
             .rejection = "CAN queue_capacity must be a nonzero 32-bit value", .allow_zero = false, .optional_u32 = true},
        });
        if (!fields) return fields.error();
        config.buses.push_back(std::move(bus_config));
    }
    if (boards.value()->empty()) return configError(source, "network must contain at least one board");
    const auto parsePaths = [&](const JsonValue::Array& entries, const std::string_view key, std::vector<std::filesystem::path>& destination) -> Result<void> {
        for (const auto& entry : entries) {
            auto entry_path = stringValue(entry, source, key);
            if (!entry_path) return entry_path.error();
            destination.push_back(resolveRelative(source, entry_path.value()));
        }
        return {};
    };
    const auto board_paths = parsePaths(*boards.value(), "boards[]", config.board_paths);
    if (!board_paths) return board_paths.error();
    if (const JsonValue* stimuli = find(object, "stimuli")) {
        auto entries = requireArray(*stimuli, source, "key 'stimuli'");
        if (!entries) return entries.error();
        const auto stimulus_paths = parsePaths(*entries.value(), "stimuli[]", config.stimulus_paths);
        if (!stimulus_paths) return stimulus_paths.error();
    }
    return config;
}
 std::string normalize(const McuConfig& config) {
    std::ostringstream output;
    output << "schema_version: " << config.schema_version << '\n' << "type: mcu\n" << "name: " << config.name << '\n'
           << "flash: " << hex32(config.flash_base) << "+" << config.flash_size << '\n'
           << "sram: " << hex32(config.sram_base) << "+" << config.sram_size << '\n'
           << "ccm_sram: " << hex32(config.ccm_sram_base) << "+" << config.ccm_sram_size << '\n' << "hse_hz: " << config.hse_hz << '\n';
    if (config.isSingleCortexM() && (config.cpus.empty() || config.cpus.front().name == "cpu")) {
        output << "cpu: " << cpu::mcuProfile(config.cpu).name << '\n';
    } else if (!config.cpus.empty()) {
        output << "cores:";
        for (const auto& core : config.cpus) {
            output << ' ' << core.name << '=' << cpu::coreProfileName(core);
        }
        output << '\n';
    }
    return output.str();
}
 std::string normalize(const BoardConfig& config) {
    std::ostringstream output;
    output << "schema_version: " << config.schema_version << '\n' << "type: board\n"
           << "name: " << config.name << '\n' << "source: " << config.source_path.string() << '\n'
           << "mcu: " << config.mcu_path.string() << '\n' << "elf: " << config.elf_path.string() << '\n';
    if (config.vector_base.has_value()) { output << "vector_base: " << hex32(*config.vector_base) << '\n'; }
    output << "duration_ms: " << config.run.default_duration_ms << '\n'
           << "max_instructions: " << config.run.max_instructions << '\n' << "gpio_pins: " << config.gpio.size() << '\n'
           << "can_controllers: " << config.can.size() << '\n' << "usarts: " << config.usart.size() << '\n'
           << "adcs: " << config.adc.size() << '\n' << "spis: " << config.spi.size() << '\n';
    return output.str();
}
 std::string normalize(const NetworkConfig& config) {
    std::ostringstream output;
    output << "schema_version: " << config.schema_version << '\n' << "type: network\n"
           << "name: " << config.name << '\n' << "source: " << config.source_path.string() << '\n' << "buses: " << config.buses.size() << '\n';
    for (const CanBusConfig& bus : config.buses) {
        output << "bus: " << bus.name << " bitrate=" << bus.bitrate << " timing=" << (bus.timed_delivery ? "timed" : "immediate")
               << " queue_capacity=" << bus.queue_capacity << '\n';
    }
    output << "boards: " << config.board_paths.size() << '\n';
    for (const auto& board : config.board_paths) output << "board: " << board.string() << '\n';
    output << "stimulus_scripts: " << config.stimulus_paths.size() << '\n';
    for (const auto& stimulus : config.stimulus_paths) { output << "stimulus: " << stimulus.string() << '\n'; }
    return output.str();
}

} // namespace fil::config
