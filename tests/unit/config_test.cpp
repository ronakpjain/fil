#include "fil/common/error.hpp"
#include "fil/common/numeric.hpp"
#include "fil/config/config.hpp"
#include "fil/cpu/cpu_profiles.hpp"
#include "../fixture_support.hpp"

#include <cstdint>
#include <gtest/gtest.h>

#include <filesystem>
#include <string>
#include <string_view>
#include <utility>

namespace {
class TempConfigs {
public:
    [[nodiscard]] std::filesystem::path write(const std::filesystem::path& relative,
                                              const std::string_view contents) const {
        return directory_.write(relative, contents);
    }

    [[nodiscard]] const std::filesystem::path& root() const noexcept { return directory_.root(); }

private:
    fil::test::TemporaryDirectory directory_{"fil-config-tests"};
};

TEST(ConfigTest, ChecksNumericHelpers) {
    EXPECT_TRUE(fil::saturatingAdd(std::uint8_t{250U}, std::uint8_t{10U}) == 255U)
        << "saturating addition clamps unsigned overflow";
    EXPECT_TRUE(fil::saturatingAdd(std::uint64_t{40U}, std::uint8_t{2U}) == 42U)
        << "saturating addition accepts narrower operands";
    EXPECT_TRUE(fil::rangeFits(4U, 4U, 8U) && !fil::rangeFits(5U, 4U, 8U) && !fil::rangeFits(-1, 1U, 8U))
        << "range checks handle boundaries and signed rejection";
}

/// @brief Verifies supported numeric formats and overflow handling.
TEST(ConfigTest, ParsesUnsignedValues) {
    const auto decimal = fil::config::parseUnsigned("1234");
    const auto hex = fil::config::parseUnsigned("0x08000000");
    const auto kibibytes = fil::config::parseUnsigned("512K");
    const auto mebibytes = fil::config::parseUnsigned("2M");
    const auto invalid = fil::config::parseUnsigned("12KB");
    const auto overflow = fil::config::parseUnsigned("18446744073709551615M");

    EXPECT_TRUE(decimal && decimal.value() == 1234) << "parses decimal integers";
    EXPECT_TRUE(hex && hex.value() == 0x08000000) << "parses hexadecimal integers";
    EXPECT_TRUE(kibibytes && kibibytes.value() == 512ULL * 1024ULL) << "parses K suffix";
    EXPECT_TRUE(mebibytes && mebibytes.value() == 2ULL * 1024ULL * 1024ULL) << "parses M suffix";
    EXPECT_TRUE(!invalid) << "rejects unsupported suffixes";
    EXPECT_TRUE(!overflow) << "rejects suffix multiplication overflow";
}

/// @brief Verifies valid MCU/board loading and relative path resolution.
TEST(ConfigTest, LoadsMcuAndBoardConfig) {
    TempConfigs files;
    const auto mcu_path = files.write("mcus/g4.json", R"({
  "schema_version": 1,
  "name": "g4",
  "flash_base": "0x08000000",
  "flash_size": "512K",
  "sram_base": "0x20000000",
  "sram_size": "128K",
  "ccm_sram_base": "0x10000000",
  "ccm_sram_size": "32K",
  "hse_hz": 16000000
})");
    const auto board_path = files.write("boards/test.json", R"({
  "schema_version": 1,
  "name": "test-board",
  "mcu": "../mcus/g4.json",
  "elf": "../firmware/test.elf",
  "vector_base": "0x08000000",
  "run": {"default_duration_ms": 25, "max_instructions": 9000},
  "gpio": {"PA0":{"mode":"input","value":true},"PC13":{"mode":"output","trace":true}},
  "can": {"FDCAN1":{"bus":"vehicle","loopback":false}},
  "usart": {"USART1":{"tx_log":"../logs/uart.bin","rx":[1,2,255]}},
  "adc": {"ADC1":{"channels":{"1":2048,"3":{"type":"sine","min":1000,"max":3000,"period_ms":50}}}},
  "spi": {"SPI1":{"device":"echo"}}
})");

    const auto mcu = fil::config::loadMcuConfig(mcu_path);
    const auto board = fil::config::loadBoardConfig(board_path);

    EXPECT_TRUE(mcu && mcu.value().flash_size == 512U * 1024U) << "loads MCU sizes";
    EXPECT_TRUE(mcu && mcu.value().ccm_sram_base == 0x10000000U) << "loads CCM SRAM address";
    EXPECT_TRUE(mcu && mcu.value().hse_hz == 16'000'000U) << "loads HSE frequency";
    EXPECT_TRUE(mcu && mcu.value().cpu == fil::cpu::MProfile::m4) << "defaults to Cortex-M4 when cpu is absent";
    EXPECT_TRUE(board && board.value().name == "test-board") << "loads board name";
    EXPECT_TRUE(board && board.value().mcu_path == mcu_path.lexically_normal())
        << "resolves MCU path against config directory";
    EXPECT_TRUE(board && board.value().elf_path == (files.root() / "firmware/test.elf").lexically_normal())
        << "resolves ELF path against config directory";
    EXPECT_TRUE(board && board.value().run.max_instructions == 9000) << "loads run limits";
    EXPECT_TRUE(board && board.value().gpio.size() == 2 && board.value().gpio[1].trace) << "loads GPIO pin definitions";
    EXPECT_TRUE(board && board.value().can.size() == 1 && board.value().can[0].bus == "vehicle")
        << "loads CAN attachment";
    EXPECT_TRUE(board && board.value().usart.size() == 1 && board.value().usart[0].scripted_rx.size() == 3)
        << "loads USART script";
    EXPECT_TRUE(board && board.value().adc[0].channels.at(3).period_ms == 50) << "loads ADC waveform";
    EXPECT_TRUE(board && board.value().spi[0].device == "echo") << "loads SPI attachment";
}

/// @brief Verifies MCU config CPU profile selection and rejection of Cortex-A names.
TEST(ConfigTest, LoadsAndValidatesMcuCpuProfile) {
    TempConfigs files;
    const std::string base = R"({
  "schema_version": 1,
  "name": "g4",
  "flash_base": "0x08000000",
  "flash_size": "512K",
  "sram_base": "0x20000000",
  "sram_size": "128K",
  "ccm_sram_base": "0x10000000",
  "ccm_sram_size": "32K",
  "hse_hz": 16000000
)";
    const std::pair<std::string, fil::cpu::MProfile> valid[]{
        {"cortex-m4", fil::cpu::MProfile::m4},
        {"cortex-m7", fil::cpu::MProfile::m7},
        {"cortex-m33", fil::cpu::MProfile::m33},
    };
    for (const auto& [name, profile] : valid) {
        const auto path = files.write("mcu-" + name + ".json", base + ",\n  \"cpu\": \"" + name + "\"\n}\n");
        const auto mcu = fil::config::loadMcuConfig(path);
        ASSERT_TRUE(mcu) << "accepts MCU cpu profile " << name << ": " << (mcu ? "" : mcu.error().message);
        EXPECT_EQ(mcu.value().cpu, profile) << name;
    }
    const auto absent = fil::config::loadMcuConfig(files.write("mcu-default.json", base + "}\n"));
    ASSERT_TRUE(absent);
    EXPECT_EQ(absent.value().cpu, fil::cpu::MProfile::m4);

    const std::pair<std::string, std::string> invalid[]{
        {"cortex-a53", "Cortex-A profiles are not supported"},
        {"cortex-a72", "Cortex-A profiles are not supported"},
        {"cortex-m0", "expected cortex-m4, cortex-m7, or cortex-m33"},
        {"Cortex-M7", "expected cortex-m4, cortex-m7, or cortex-m33"},
    };
    for (const auto& [name, diagnostic] : invalid) {
        const auto path = files.write("bad-" + name + ".json", base + ",\n  \"cpu\": \"" + name + "\"\n}\n");
        const auto mcu = fil::config::loadMcuConfig(path);
        ASSERT_FALSE(mcu) << "rejects MCU cpu profile " << name;
        EXPECT_EQ(mcu.error().category, fil::ErrorCategory::config) << name;
        EXPECT_NE(mcu.error().message.find(diagnostic), std::string::npos) << mcu.error().message;
    }
    const auto non_string = fil::config::loadMcuConfig(files.write("bad-type.json", base + ",\n  \"cpu\": 7\n}\n"));
    ASSERT_FALSE(non_string);
    EXPECT_EQ(non_string.error().category, fil::ErrorCategory::config);
    EXPECT_NE(non_string.error().message.find("must be a string"), std::string::npos) << non_string.error().message;
}

/// @brief Verifies network bus parsing and relative board path resolution.
TEST(ConfigTest, LoadsNetworkConfig) {
    TempConfigs files;
    const auto network_path = files.write("network.json", R"({
  "schema_version":1,
  "name":"vehicle",
  "buses":{"vehicle":{"type":"can","bitrate":500000,"timing":"timed_fifo","queue_capacity":8}},
  "stimuli":["stimuli/startup.json"],
  "boards":["boards/a.json","boards/b.json"]
})");
    const auto network = fil::config::loadNetworkConfig(network_path);
    EXPECT_TRUE(network && network.value().buses.size() == 1) << "loads network CAN bus";
    EXPECT_TRUE(network && network.value().buses[0].bitrate == 500000U) << "loads network bitrate";
    EXPECT_TRUE(network && network.value().buses[0].timed_delivery && network.value().buses[0].queue_capacity == 8U)
        << "loads timed FIFO mode and bounded capacity";
    EXPECT_NE(fil::config::normalize(network.value()).find("timing=timed"), std::string::npos);
    EXPECT_TRUE(network && network.value().board_paths[1] == (files.root() / "boards/b.json").lexically_normal())
        << "resolves network board paths against network config";
    EXPECT_TRUE(network && network.value().stimulus_paths.size() == 1U &&
                network.value().stimulus_paths[0] == (files.root() / "stimuli/startup.json").lexically_normal())
        << "resolves network stimulus-script paths against network config";
    const auto default_path = files.write("default-network.json", R"({
  "schema_version":1,"name":"default","buses":{"bus":{"type":"can"}},
  "boards":["boards/a.json"]
})");
    const auto default_network = fil::config::loadNetworkConfig(default_path);
    ASSERT_TRUE(default_network);
    EXPECT_TRUE(default_network.value().buses[0].timed_delivery);
    EXPECT_EQ(default_network.value().buses[0].queue_capacity, 256U);
    EXPECT_NE(fil::config::normalize(default_network.value()).find("timing=timed"), std::string::npos);
    const auto immediate_path = files.write("immediate-network.json", R"({
  "schema_version":1,"name":"immediate","buses":{"bus":{"type":"can","timing":"immediate"}},
  "boards":["boards/a.json"]
})");
    const auto immediate = fil::config::loadNetworkConfig(immediate_path);
    ASSERT_TRUE(immediate);
    EXPECT_FALSE(immediate.value().buses[0].timed_delivery);
    EXPECT_NE(fil::config::normalize(immediate.value()).find("timing=immediate"), std::string::npos);
}

/// @brief Verifies strict schema and JSON failures.
TEST(ConfigTest, RejectsMalformedConfigs) {
    TempConfigs files;
    const auto unknown_path =
        files.write("unknown.json", R"({"schema_version":1,"name":"x","mcu":"m","elf":"e","surprise":true})");
    const auto duplicate_path =
        files.write("duplicate.json", R"({"schema_version":1,"name":"x","name":"y","mcu":"m","elf":"e"})");
    const auto missing_path = files.write("missing.json", R"({"schema_version":1,"name":"x","mcu":"m"})");
    const auto bad_address_path = files.write(
        "bad-address.json", R"({"schema_version":1,"name":"x","mcu":"m","elf":"e","vector_base":"0xnope"})");

    const auto unknown = fil::config::loadBoardConfig(unknown_path);
    const auto duplicate = fil::config::loadBoardConfig(duplicate_path);
    const auto missing = fil::config::loadBoardConfig(missing_path);
    const auto bad_address = fil::config::loadBoardConfig(bad_address_path);
    const auto absent = fil::config::loadBoardConfig(files.root() / "absent.json");

    EXPECT_TRUE(!unknown && unknown.error().message.find("unknown key") != std::string::npos) << "rejects unknown keys";
    EXPECT_TRUE(!duplicate && duplicate.error().category == fil::ErrorCategory::parse)
        << "rejects duplicate keys while parsing";
    EXPECT_TRUE(!missing && missing.error().message.find("missing required key 'elf'") != std::string::npos)
        << "rejects missing keys";
    EXPECT_TRUE(!bad_address && bad_address.error().message.find("invalid value") != std::string::npos)
        << "rejects malformed addresses";
    EXPECT_TRUE(!absent && absent.error().category == fil::ErrorCategory::io)
        << "reports missing config files as IO errors";
    EXPECT_TRUE(!duplicate && duplicate.error().source.has_value() && duplicate.error().source->line == 1)
        << "parse errors contain source locations";
}

/// @brief Exercises a malformed-config corpus table for parser and schema cases.
TEST(ConfigTest, RejectsMalformedConfigCorpusVariants) {
    TempConfigs files;
    const std::pair<std::string, std::string> corpus[]{
        {"empty.json", ""},
        {"truncated.json", "{"},
        {"trailing-comma.json", R"({"schema_version":1,})"},
        {"root-array.json", R"([])"},
        {"unsupported-schema.json", R"({"schema_version":2,"name":"x","mcu":"m","elf":"e"})"},
        {"non-string-name.json", R"({"schema_version":1,"name":7,"mcu":"m","elf":"e"})"},
        {"non-string-mcu.json", R"({"schema_version":1,"name":"x","mcu":[],"elf":"e"})"},
        {"missing-elf.json", R"({"schema_version":1,"name":"x","mcu":"m"})"},
        {"vector-base-overflow.json",
         R"({"schema_version":1,"name":"x","mcu":"m","elf":"e","vector_base":"0x100000000"})"},
        {"nested-unknown.json",
         R"({"schema_version":1,"name":"x","mcu":"m","elf":"e","can":{"FDCAN1":{"bus":"b","bogus":1}}})"},
        {"nested-duplicate.json",
         R"({"schema_version":1,"name":"x","mcu":"m","elf":"e","can":{"FDCAN1":{"bus":"a","bus":"b"}}})"},
    };
    for (const auto& [name, contents] : corpus) {
        const auto path = files.write(name, contents);
        const auto config = fil::config::loadBoardConfig(path);
        EXPECT_FALSE(config.hasValue()) << "malformed config corpus case was accepted: " << name;
    }
}

/// @brief Verifies the committed heterogeneous i.MX 93 profile lists all cores.
TEST(ConfigTest, LoadsCommittedImx93HeterogeneousProfile) {
    const auto path = std::filesystem::path(FIL_SOURCE_DIR) / "configs/mcus/nxp_imx93.json";
    const auto mcu = fil::config::loadMcuConfig(path);
    ASSERT_TRUE(mcu) << (mcu ? "" : mcu.error().message);
    EXPECT_EQ(mcu.value().name, "nxp_imx93");
    ASSERT_EQ(mcu.value().cpus.size(), 3U);
    EXPECT_EQ(mcu.value().cpus[0].name, "a55_0");
    EXPECT_EQ(mcu.value().cpus[0].kind, fil::cpu::CoreKind::cortex_a);
    EXPECT_EQ(mcu.value().cpus[0].a_profile, fil::cpu::AProfile::a55);
    EXPECT_EQ(mcu.value().cpus[1].name, "a55_1");
    EXPECT_EQ(mcu.value().cpus[2].name, "m33");
    EXPECT_EQ(mcu.value().cpus[2].kind, fil::cpu::CoreKind::cortex_m);
    EXPECT_EQ(mcu.value().cpus[2].m_profile, fil::cpu::MProfile::m33);
    EXPECT_FALSE(mcu.value().isSingleCortexM());
    EXPECT_NE(fil::config::normalize(mcu.value()).find("cores: a55_0=cortex-a55 a55_1=cortex-a55 m33=cortex-m33"),
              std::string::npos);
}

/// @brief Verifies additional committed heterogeneous i.MX 8M profiles.
TEST(ConfigTest, LoadsCommittedImx8mHeterogeneousProfiles) {
    struct Expectation {
        const char* file;
        const char* name;
        std::size_t cores;
        const char* m_core;
        fil::cpu::MProfile m_profile;
    };
    const Expectation cases[]{
        {"configs/mcus/nxp_imx8mm.json", "nxp_imx8mm", 5U, "m4", fil::cpu::MProfile::m4},
        {"configs/mcus/nxp_imx8mp.json", "nxp_imx8mp", 5U, "m7", fil::cpu::MProfile::m7},
    };
    for (const auto& expected : cases) {
        const auto path = std::filesystem::path(FIL_SOURCE_DIR) / expected.file;
        const auto mcu = fil::config::loadMcuConfig(path);
        ASSERT_TRUE(mcu) << expected.file << ": " << (mcu ? "" : mcu.error().message);
        EXPECT_EQ(mcu.value().name, expected.name);
        ASSERT_EQ(mcu.value().cpus.size(), expected.cores);
        for (std::size_t i = 0; i < 4U; ++i) {
            EXPECT_EQ(mcu.value().cpus[i].kind, fil::cpu::CoreKind::cortex_a);
            EXPECT_EQ(mcu.value().cpus[i].a_profile, fil::cpu::AProfile::a53);
        }
        EXPECT_EQ(mcu.value().cpus.back().name, expected.m_core);
        EXPECT_EQ(mcu.value().cpus.back().kind, fil::cpu::CoreKind::cortex_m);
        EXPECT_EQ(mcu.value().cpus.back().m_profile, expected.m_profile);
        EXPECT_FALSE(mcu.value().isSingleCortexM());
    }
}

/// @brief Verifies CPU topology parsing, uniqueness, and schema diagnostics.
TEST(ConfigTest, LoadsAndValidatesMcuCpuTopology) {
    TempConfigs files;
    const std::string base = R"({
  "schema_version": 1,
  "name": "soc",
  "flash_base": "0x08000000",
  "flash_size": "512K",
  "sram_base": "0x20000000",
  "sram_size": "128K",
  "ccm_sram_base": "0x10000000",
  "ccm_sram_size": "32K"
)";
    const auto valid = fil::config::loadMcuConfig(files.write(
        "valid.json",
        base + ",\n  \"cpus\": "
               "[{\"name\":\"a55_0\",\"profile\":\"cortex-a55\"},{\"name\":\"m33\",\"profile\":\"cortex-m33\"}]\n}\n"));
    ASSERT_TRUE(valid) << (valid ? "" : valid.error().message);
    ASSERT_EQ(valid.value().cpus.size(), 2U);
    EXPECT_EQ(valid.value().cpus[0].a_profile, fil::cpu::AProfile::a55);
    EXPECT_EQ(valid.value().cpus[1].m_profile, fil::cpu::MProfile::m33);

    const auto default_mcu = fil::config::loadMcuConfig(files.write("default.json", base + "}\n"));
    ASSERT_TRUE(default_mcu);
    ASSERT_EQ(default_mcu.value().cpus.size(), 1U);
    EXPECT_EQ(default_mcu.value().cpus[0].name, "cpu");
    EXPECT_TRUE(default_mcu.value().isSingleCortexM());

    const std::pair<std::string, std::string> invalid[]{
        {R"(,"cpu":"cortex-m4","cpus":[{"name":"m","profile":"cortex-m33"}])", "mutually exclusive"},
        {R"(,"cpus":[])", "at least one core"},
        {R"(,"cpus":[{"name":"m","profile":"cortex-m33"},{"name":"m","profile":"cortex-m4"}])", "duplicate core name"},
        {R"(,"cpus":[{"name":"bad name","profile":"cortex-m33"}])", "invalid core name"},
        {R"(,"cpus":[{"name":"m","profile":"cortex-m0"}])", "unsupported cpu profile"},
        {R"(,"cpus":[{"name":"m","profile":"cortex-m33","extra":1}])", "unknown key 'extra'"},
        {R"(,"cpus":[{"name":"m"}])", "missing required key 'profile'"},
    };
    for (const auto& [suffix, diagnostic] : invalid) {
        const auto parsed = fil::config::loadMcuConfig(files.write("bad.json", base + suffix + "\n}\n"));
        ASSERT_FALSE(parsed) << suffix;
        EXPECT_EQ(parsed.error().category, fil::ErrorCategory::config) << suffix;
        EXPECT_NE(parsed.error().message.find(diagnostic), std::string::npos) << parsed.error().message;
    }
}
} // namespace

/// @brief Runs all configuration and common-utility unit tests.
