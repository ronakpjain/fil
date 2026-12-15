#include "fil/devices/can_bus.hpp"
#include "fil/cli/cli.hpp"
#include "fil/cli/network_protocol.hpp"
#include "fil/sim/world.hpp"
#include "fil/stm32g4/stm32g4.hpp"
#include "../fixture_support.hpp"

#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <fcntl.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <span>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <optional>
#include <sstream>
#include <unistd.h>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace {
struct TempWorldConfigs : fil::test::NetworkFiles {
    TempWorldConfigs() : NetworkFiles("fil-world-tests", "fixture-network") {}

    [[nodiscard]] std::filesystem::path writeNetwork(
        const std::vector<std::filesystem::path>& boards, const std::filesystem::path& stimulus = {},
        const bool include_nested_bus = false, const bool timed = true, const std::uint32_t queue_capacity = 256U ) const {
        std::vector<std::filesystem::path> stimuli;
        if (!stimulus.empty()) stimuli.push_back(stimulus);
        return writeNetworkWithStimuli(boards, stimuli, include_nested_bus, timed, queue_capacity);
    }

    [[nodiscard]] std::filesystem::path writeNetworkWithStimuli(
        const std::vector<std::filesystem::path>& boards, const std::vector<std::filesystem::path>& stimuli,
        const bool include_nested_bus = false, const bool timed = true, const std::uint32_t queue_capacity = 256U ) const {
        std::ostringstream json;
        json << "{\n  \"schema_version\": 1,\n  \"name\": \"fixture-network\",\n" << "  \"buses\": {\"vehicle\": {\"type\": \"can\", \"bitrate\": 500000";
        if (timed) json << ", \"timing\": \"timed\", \"queue_capacity\": " << queue_capacity;
        json << "}";
        if (include_nested_bus) json << ", \"vehicle/sub\": {\"type\": \"can\", \"bitrate\": 500000}";
        json << "},\n  \"boards\": [";
        const auto paths = [&](const auto& entries) {
            for (std::size_t i = 0; i < entries.size(); ++i) {
                if (i) json << ", ";
                json << '"' << entries[i].string() << '"';
            }
            json << ']';
        };
        paths(boards);
        if (!stimuli.empty()) {
            json << ",\n  \"stimuli\": [";
            paths(stimuli);
        }
        json << "\n}\n";
        return write("network.json", json.str());
    }
};

class ScopedStdinPipe {
public:
    ~ScopedStdinPipe() {
        if (original_ >= 0) { static_cast<void>(::dup2(original_, STDIN_FILENO)); static_cast<void>(::close(original_)); }
    }

    [[nodiscard]] bool redirect(const std::vector<std::uint8_t>& input) {
        original_ = ::dup(STDIN_FILENO);
        if (original_ < 0) return false;
        std::int32_t descriptors[2]{};
        if (::pipe(descriptors) != 0) return false;
        if (::dup2(descriptors[0], STDIN_FILENO) < 0) {
            static_cast<void>(::close(descriptors[0]));
            static_cast<void>(::close(descriptors[1]));
            return false;
        }
        static_cast<void>(::close(descriptors[0]));
        std::size_t written = 0U;
        while (written < input.size()) {
            const ssize_t result = ::write(descriptors[1], input.data() + written,
                                          input.size() - written);
            if (result <= 0) { static_cast<void>(::close(descriptors[1])); return false; }
            written += static_cast<std::size_t>(result);
        }
        static_cast<void>(::close(descriptors[1]));
        return true;
    }

private:
    std::int32_t original_{-1};
};

// A tiny flash loop keeps both CPUs runnable without external firmware.
void installDebugLoop(fil::sim::Board& board) {
    const std::vector<std::uint8_t> code{0x01U, 0x30U, 0xfdU, 0xe7U};
    ASSERT_TRUE(board.memory().loadBytes(0x08000100U, code));
    board.cpu().state().r[15] = 0x08000100U;
    board.cpu().state().r[0] = 0U;
    board.cpu().state().halted = false;
}


struct CliRunResult {
    fil::cli::ExitCode result{fil::cli::ExitCode::internal_error};
    std::string out;
    std::string err;
};

/** @brief Runs the CLI capturing stdout/stderr without touching stdin. */
CliRunResult runCli(const std::span<const std::string_view> args) {
    std::ostringstream out;
    std::ostringstream err;
    return {fil::cli::run(args, out, err), out.str(), err.str()};
}

/** @brief Runs the CLI capturing stdout/stderr while feeding the given stdin. */
CliRunResult runCliWithStdin(const std::span<const std::string_view> args,
                             const std::string_view input) {
    std::istringstream stream{std::string(input)};
    std::ostringstream out;
    std::ostringstream err;
    std::streambuf* const original_input = std::cin.rdbuf(stream.rdbuf());
    const auto result = fil::cli::run(args, out, err);
    std::cin.rdbuf(original_input);
    std::cin.clear();
    return {result, out.str(), err.str()};
}

void appendProtocolString(std::vector<std::uint8_t>& payload, const std::string_view value) {
    payload.push_back(static_cast<std::uint8_t>(value.size() & 0xffU));
    payload.push_back(static_cast<std::uint8_t>((value.size() >> 8U) & 0xffU));
    for (const char byte : value) payload.push_back(static_cast<std::uint8_t>(byte));
}

void appendProtocolU32(std::vector<std::uint8_t>& payload, const std::uint32_t value) {
    for (std::uint32_t index = 0U; index < 4U; ++index) { payload.push_back(static_cast<std::uint8_t>((value >> (index * 8U)) & 0xffU)); }
}

void appendProtocolFrame(std::vector<std::uint8_t>& bytes,
                         const fil::cli::network_protocol::Frame& frame) {
    std::ostringstream encoded(std::ios::out | std::ios::binary);
    EXPECT_TRUE(fil::cli::network_protocol::writeFrame(encoded, frame));
    for (const char byte : encoded.str()) bytes.push_back(static_cast<std::uint8_t>(byte));
}

std::vector<std::uint8_t> bytesOf(const std::string& text) {
    std::vector<std::uint8_t> bytes;
    bytes.reserve(text.size());
    for (const char byte : text) bytes.push_back(static_cast<std::uint8_t>(byte));
    return bytes;
}

/** @brief Decodes every complete protocol frame from captured serve output. */
std::vector<fil::cli::network_protocol::Frame> decodeFrames(
    const std::vector<std::uint8_t>& bytes) {
    fil::cli::network_protocol::FrameDecoder decoder;
    EXPECT_TRUE(decoder.append(bytes));
    std::vector<fil::cli::network_protocol::Frame> frames;
    while (true) {
        auto next = decoder.next();
        EXPECT_TRUE(next.hasValue()) << (next ? "" : next.error().message);
        if (!next || !next.value()) break;
        frames.push_back(std::move(*next.value()));
    }
    EXPECT_TRUE(decoder.finish().hasValue());
    return frames;
}

std::uint16_t replyStatus(const fil::cli::network_protocol::Frame& frame) {
    return static_cast<std::uint16_t>(frame.payload[0U])
        | static_cast<std::uint16_t>(static_cast<std::uint16_t>(frame.payload[1U]) << 8U);
}

std::uint32_t protocolFieldU32(const std::vector<std::uint8_t>& bytes, const std::size_t offset) {
    std::uint32_t value = 0U;
    for (std::uint32_t index = 0U; index < 4U; ++index)
        value |= static_cast<std::uint32_t>(bytes[offset + index]) << (index * 8U);
    return value;
}

std::uint64_t protocolFieldU64(const std::vector<std::uint8_t>& bytes, const std::size_t offset) {
    std::uint64_t value = 0U;
    for (std::uint32_t index = 0U; index < 8U; ++index)
        value |= static_cast<std::uint64_t>(bytes[offset + index]) << (index * 8U);
    return value;
}

TEST(WorldTest, DebugHoldDoesNotStopPeersOrSharedEvents) {
    struct HoldCase {
        const char* label;
        fil::sim::SimTimeNs window_ns;
        bool windowed;
    };
    const std::array<HoldCase, 2> cases{{
        {"exact-serial", 0U, false},
        {"windowed", fil::sim::WorldRunOptions{}.cross_board_window_ns, true},
    }};
    for (const auto& hold_case : cases) {
        SCOPED_TRACE(hold_case.label);
        TempWorldConfigs files;
        auto world = fil::sim::World::load(files.namedNetwork({"alpha", "beta"}));
        ASSERT_TRUE(world);
        auto& alpha = *world.value()->board("alpha");
        auto& beta = *world.value()->board("beta");
        installDebugLoop(alpha);
        installDebugLoop(beta);
        auto* bus = world.value()->canBus("vehicle");
        unsigned received = 0;
        ASSERT_TRUE(bus->attach("observer", false, [&](const auto&, const auto) { ++received; }));
        fil::devices::CanFrame frame;
        frame.id = 0x123U;
        ASSERT_TRUE(bus->inject(frame, 0U));
        fil::sim::WorldRunOptions options;
        options.debug_board = &alpha;
        options.duration_ns = 1'000'000U;
        options.cross_board_window_ns = hold_case.window_ns;
        auto result = world.value()->run(options);
        ASSERT_TRUE(result);
        EXPECT_EQ(alpha.cpu().state().r[0], 0U);
        EXPECT_EQ(alpha.cpu().state().r[15], 0x08000100U);
        EXPECT_GT(beta.cpu().state().r[0], 0U);
        EXPECT_EQ(result.value().boards[0].result.instructions, 0U);
        if (hold_case.windowed) {
            EXPECT_EQ(result.value().boards[0].result.reason, fil::sim::BoardStopReason::halted);
            if (std::thread::hardware_concurrency() > 1U) { EXPECT_GT(result.value().parallel_lanes, 0U) << "peers use parallel lanes"; }
        }
        EXPECT_GE(world.value()->eventLoop().now(), 1'000'000U);
        EXPECT_EQ(received, 1U);
    }
}

TEST(WorldTest, StreamsPeripheralDiagnosticsWithoutRetainingCopies) {
    TempWorldConfigs files;
    std::vector<std::string> observed;
    std::optional<std::uint8_t> sent;
    auto world = fil::sim::World::load(files.network({files.writeBoard("board.json", "streaming")}));
    ASSERT_TRUE(world);
    auto* board = world.value()->board("streaming");
    ASSERT_NE(board, nullptr);
    auto* gpio = board->peripherals().gpio("GPIOA");
    auto* usart = board->peripherals().usart("USART1");
    auto* spi = board->peripherals().spi("SPI1");
    ASSERT_NE(gpio, nullptr);
    ASSERT_NE(usart, nullptr);
    ASSERT_NE(spi, nullptr);
    const auto startup_records = world.value()->trace().records().size();
    world.value()->trace().setObserver([&](const auto& record) { observed.push_back(record.type); });
    usart->setTxCallback([&](auto byte, auto) { sent = byte; });
    spi->setEcho(true);
    world.value()->enableStreamingDiagnostics();

    ASSERT_TRUE(board->memory().write32(0x48000018U, 1U)); // GPIOA BSRR
    ASSERT_TRUE(board->memory().write8(0x40013828U, 0x5aU)); // USART1 TDR
    ASSERT_TRUE(board->memory().write32(0x40013004U, 0xf00U)); // SPI1 CR2.DS=1111 16-bit
    ASSERT_TRUE(board->memory().write16(0x4001300cU, 0x1234U)); // SPI1 DR
    ASSERT_TRUE(board->memory().write32(0x40000014U, 1U)); // TIM2 EGR
    EXPECT_TRUE(gpio->output(0));
    EXPECT_EQ(sent, 0x5aU);
    const auto received = board->memory().read16(0x4001300cU);
    ASSERT_TRUE(received);
    EXPECT_EQ(received.value(), 0x1234U);
    EXPECT_EQ(observed, (std::vector<std::string>{"gpio_output", "uart_tx", "spi_transfer", "timer_update"}));
    EXPECT_TRUE(gpio->transitions().empty());
    EXPECT_TRUE(usart->txLog().empty());
    EXPECT_TRUE(spi->transferLog().empty());
    EXPECT_EQ(world.value()->trace().records().size(), startup_records);
}

TEST(WorldTest, DebugStepAndBreakpointOnlyControlSelectedCpu) {
    struct StepCase {
        const char* label;
        fil::sim::SimTimeNs window_ns;
        bool windowed;
    };
    const std::array<StepCase, 2> cases{{
        {"exact-serial", 0U, false},
        {"windowed", fil::sim::WorldRunOptions{}.cross_board_window_ns, true},
    }};
    for (const auto& step_case : cases) {
        SCOPED_TRACE(step_case.label);
        TempWorldConfigs files;
        auto world = fil::sim::World::load(files.namedNetwork({"alpha", "beta"}));
        ASSERT_TRUE(world);
        auto& alpha = *world.value()->board("alpha");
        auto& beta = *world.value()->board("beta");
        installDebugLoop(alpha);
        installDebugLoop(beta);
        fil::sim::BoardRunOptions run;
        run.max_instructions = 1U;
        fil::sim::WorldRunOptions options;
        options.debug_board = &alpha;
        options.debug_run = &run;
        options.cross_board_window_ns = step_case.window_ns;
        auto result = world.value()->run(options);
        ASSERT_TRUE(result);
        ASSERT_EQ(result.value().boards[0].result.instructions, 1U) << fil::sim::boardStopReasonName(result.value().boards[0].result.reason)
            << ": " << result.value().boards[0].result.message;
        EXPECT_EQ(alpha.cpu().state().r[15], 0x08000102U);
        EXPECT_EQ(alpha.cpu().state().r[0], 1U);
        EXPECT_GT(result.value().boards[1].result.instructions, 0U);
        const std::uint32_t stop = 0x08000100U;
        run.max_instructions = 100U;
        run.breakpoints = std::span(&stop, 1U);
        result = world.value()->run(options);
        ASSERT_TRUE(result);
        EXPECT_EQ(result.value().boards[0].result.reason, fil::sim::BoardStopReason::target_reached);
        if (step_case.windowed) {
            EXPECT_EQ(alpha.cpu().state().r[0], 1U); // CPU catch-up happened only up to the breakpoint
        }
        EXPECT_EQ(alpha.cpu().state().r[15], stop);
        if (!step_case.windowed) {
            const auto stopped_at = world.value()->eventLoop().now();
            options.debug_run = nullptr;
            options.duration_ns = 1'000'000U;
            result = world.value()->run(options);
            ASSERT_TRUE(result);
            EXPECT_EQ(alpha.cpu().state().r[0], 1U);
            EXPECT_GE(world.value()->eventLoop().now(), stopped_at + 1'000'000U);
            options.debug_run = &run;
            run.breakpoints = {};
            run.max_instructions = 1U;
            result = world.value()->run(options);
            ASSERT_TRUE(result);
            EXPECT_EQ(result.value().boards[0].result.instructions, 1U);
            EXPECT_EQ(alpha.cpu().state().r[0], 2U); // no CPU catch-up after the halt
        }
    }
}

TEST(WorldTest, DebugWatchpointStopsAfterSelectedInstruction) {
    struct WatchCase {
        const char* label;
        fil::sim::SimTimeNs window_ns;
        std::uint64_t max_instructions;
        bool windowed;
    };
    const std::array<WatchCase, 2> cases{{
        {"exact-serial", 0U, 50'000'000U, false},
        {"windowed", fil::sim::WorldRunOptions{}.cross_board_window_ns, 1'000U, true},
    }};
    for (const auto& watch_case : cases) {
        SCOPED_TRACE(watch_case.label);
        TempWorldConfigs files;
        auto world = fil::sim::World::load(files.namedNetwork({"alpha", "beta"}));
        ASSERT_TRUE(world);
        auto& alpha = *world.value()->board("alpha");
        installDebugLoop(alpha);
        installDebugLoop(*world.value()->board("beta"));
        const std::vector<std::uint8_t> store{0x08U, 0x60U}; // str r0, [r1]
        ASSERT_TRUE(alpha.memory().loadBytes(0x08000100U, store));
        alpha.cpu().state().r[0] = 42U;
        alpha.cpu().state().r[1] = 0x20000000U;
        const fil::sim::Watchpoint watch{0x20000000U, 4U, fil::sim::Watchpoint::Access::write};
        fil::sim::BoardRunOptions run;
        run.max_instructions = watch_case.max_instructions;
        run.watchpoints = std::span(&watch, 1U);
        fil::sim::WorldRunOptions options;
        options.debug_board = &alpha;
        options.debug_run = &run;
        options.cross_board_window_ns = watch_case.window_ns; // exact serial debug oracle when zero
        auto result = world.value()->run(options);
        ASSERT_TRUE(result);
        EXPECT_EQ(result.value().boards[0].result.reason, fil::sim::BoardStopReason::watchpoint);
        EXPECT_EQ(result.value().boards[0].result.instructions, 1U);
        ASSERT_TRUE(result.value().boards[0].result.watchpoint);
        EXPECT_EQ(result.value().boards[0].result.watchpoint->address, 0x20000000U);
        EXPECT_EQ(alpha.memory().read32(0x20000000U).value(), 42U);
        if (!watch_case.windowed) { EXPECT_EQ(alpha.cpu().state().r[15], 0x08000102U); }
        EXPECT_FALSE(alpha.memory().accessWatchLogEnabled());
    }
}

// Windowed debugging keeps peers on parallel lanes; only the selected CPU is exact.
const fil::sim::SimTimeNs debug_window_ns = fil::sim::WorldRunOptions{}.cross_board_window_ns;

TEST(WorldTest, DebugHoldAdvancesTimeWhenAllCpusStopped) {
    for (const fil::sim::SimTimeNs window_ns : std::array<fil::sim::SimTimeNs, 2>{0U, debug_window_ns}) {
        SCOPED_TRACE(window_ns);
        TempWorldConfigs files;
        auto world = fil::sim::World::load(files.network({files.writeBoard("alpha")}));
        ASSERT_TRUE(world);
        fil::sim::WorldRunOptions options;
        options.debug_board = world.value()->board("alpha");
        options.duration_ns = 10'000U;
        options.cross_board_window_ns = window_ns;
        auto result = world.value()->run(options);
        ASSERT_TRUE(result);
        EXPECT_EQ(world.value()->eventLoop().now(), 10'000U);
        EXPECT_EQ(result.value().instructions, 0U);
    }
}

TEST(WorldTest, LoadsSharedCanFabric) {
    TempWorldConfigs files;
    auto network = files.namedNetwork({"alpha", "beta"});
    auto world = fil::sim::World::load(network);
    EXPECT_TRUE(world.hasValue()) << "loads a two-board simulation world";
    if (!world) return;

    EXPECT_TRUE(world.value()->boardCount() == 2U) << "owns every configured world board";
    EXPECT_TRUE(world.value()->board("alpha") != nullptr) << "finds a board by name";
    EXPECT_TRUE(world.value()->canBusCount() == 1U) << "owns every configured CAN bus";
    const auto* bus = world.value()->canBus("vehicle");
    EXPECT_TRUE(bus != nullptr && bus->nodeCount() == 2U) << "attaches both FDCAN nodes to the shared bus";
}

TEST(WorldTest, TimedBusUsesWorldSharedEventLoop) {
    TempWorldConfigs files;
    auto network = files.network({files.writeBoard("timed-world")});
    network.buses[0].timed_delivery = true;
    auto world = fil::sim::World::load(network);
    ASSERT_TRUE(world);
    auto* bus = world.value()->canBus("vehicle");
    ASSERT_NE(bus, nullptr);
    std::vector<std::uint64_t> deliveries;
    ASSERT_TRUE(bus->attach("observer", false,
        [&](const auto&, const auto at) { deliveries.push_back(at); }));
    fil::devices::CanFrame frame;
    frame.id = 0x123U;
    ASSERT_TRUE(bus->inject(frame, world.value()->eventLoop().now()));
    EXPECT_TRUE(deliveries.empty());
    auto duration = fil::devices::classicCanDurationNs(frame, bus->bitrate());
    ASSERT_TRUE(duration);
    const std::uint64_t delivery_time = duration.value() - 6'000U;
    static_cast<void>(world.value()->eventLoop().runDueEvents(delivery_time));
    ASSERT_EQ(deliveries.size(), 1U);
    EXPECT_EQ(deliveries[0], delivery_time);
}

TEST(WorldTest, DispatchesBoardsInFixedOrder) {
    TempWorldConfigs files;
    auto network = files.namedNetwork({"alpha", "beta"});
    auto world = fil::sim::World::load(network);
    if (!world) { EXPECT_TRUE(false) << "loads world for scheduler test"; return; }

    fil::sim::WorldRunOptions options;
    options.cross_board_window_ns = 0U;
    options.max_instructions_per_board = 10U;
    options.duration_ns = 0U;
    options.instruction_quantum = 1U;
    options.trace_instructions = true;
    const auto result = world.value()->run(options);
    EXPECT_TRUE(result.hasValue()) << "runs a fixed-quantum world";
    if (!result) return;

    EXPECT_TRUE(result.value().reason == fil::sim::WorldStopReason::all_boards_stopped) << "stops when both fixture boards reach BKPT";
    EXPECT_TRUE(result.value().instructions == 6U) << "aggregates instruction counts across boards";
    EXPECT_TRUE(result.value().dispatches == 6U) << "dispatches once per one-instruction slice";
    EXPECT_TRUE(result.value().boards.size() == 2U &&
                result.value().boards[0].result.instructions == 3U &&
                result.value().boards[1].result.instructions == 3U) << "keeps independent per-board counters";
    EXPECT_TRUE(result.value().end_time_ns == world.value()->eventLoop().now()) << "reports the shared simulated clock";

    std::vector<std::string> instruction_sources;
    for (const fil::sim::TraceRecord& record : world.value()->trace().records()) {
        if (record.type == "instr") instruction_sources.push_back(record.source);
    }
    EXPECT_TRUE((instruction_sources ==
                 std::vector<std::string>{
                     "alpha",
                     "beta",
                     "alpha",
                     "beta",
                     "alpha",
                     "beta",
                 })) << "traces instruction dispatches in stable network order";
}

TEST(WorldTest, QualifiesSameNamedPeripheralTraceSources) {
    TempWorldConfigs files;
    auto network = files.namedNetwork({"alpha", "beta"});
    auto world = fil::sim::World::load(network);
    EXPECT_TRUE(world.hasValue()) << "loads two boards for peripheral trace qualification";
    if (!world) return;

    fil::sim::Board* alpha = world.value()->board("alpha");
    fil::sim::Board* beta = world.value()->board("beta");
    auto* alpha_gpio = alpha == nullptr ? nullptr : alpha->peripherals().gpio("GPIOA");
    auto* beta_gpio = beta == nullptr ? nullptr : beta->peripherals().gpio("GPIOA");
    EXPECT_TRUE(alpha_gpio != nullptr && beta_gpio != nullptr) << "finds the same GPIO instance on both boards";
    if (alpha_gpio == nullptr || beta_gpio == nullptr) return;

    world.value()->trace().clear();
    EXPECT_TRUE(alpha_gpio->write(0x18U, fil::mem::AccessSize::word, 1U, {}).hasValue() &&
                beta_gpio->write(0x18U, fil::mem::AccessSize::word, 1U, {}).hasValue()) << "drives the same GPIO pin on both boards";

    std::vector<std::string> gpio_sources;
    for (const fil::sim::TraceRecord& record : world.value()->trace().records()) {
        if (record.type == "gpio_output") gpio_sources.push_back(record.source);
    }
    EXPECT_TRUE((gpio_sources == std::vector<std::string>{"alpha.GPIOA", "beta.GPIOA"}))
        << "shared trace qualifies same-named peripherals with stable board prefixes";
}

TEST(WorldTest, EnforcesBudgetsAndValidatesTopology) {
    TempWorldConfigs files;
    const std::filesystem::path alpha = files.writeBoard("alpha");
    auto network = files.network({alpha});
    auto world = fil::sim::World::load(network);
    if (!world) { EXPECT_TRUE(false) << "loads world for budget test"; return; }

    fil::sim::WorldRunOptions options;
    options.cross_board_window_ns = 0U;
    options.max_instructions_per_board = 2U;
    options.duration_ns = 0U;
    options.instruction_quantum = 1U;
    const auto exhausted = world.value()->run(options);
    EXPECT_TRUE(
        exhausted && exhausted.value().reason == fil::sim::WorldStopReason::instruction_budget) << "enforces an independent board instruction budget";

    options.instruction_quantum = 0U;
    EXPECT_TRUE(!world.value()->run(options)) << "rejects a zero scheduling quantum";

    const std::filesystem::path missing = files.writeBoard("missing.json", "missing", "undeclared");
    auto invalid_network = files.network({missing});
    EXPECT_TRUE(!fil::sim::World::load(invalid_network)) << "rejects an attachment to an undeclared bus";
}

TEST(WorldTest, StopsWatchNetworkWhenAllBoardsReachTerminalBoundaries) {
    TempWorldConfigs files;
    const auto network_path = files.writeNetwork({files.writeBoard("watch")});
    const std::string path = network_path.string();
    const std::string_view args[]{
        "watch", path, "--duration", "5ms", "--refresh-ms", "2",
        "--adc-decimation", "4", "--trace-instr", "--live-filter", "can_rx",
    };
    const auto run = runCli(args);

    EXPECT_EQ(run.result, fil::cli::ExitCode::success);
    EXPECT_NE(run.out.find("watching network fixture-network"), std::string::npos);
    EXPECT_TRUE(run.err.empty());
}

TEST(WorldTest, WatchNetworkStreamsExpectationPendingAndIncompleteLive) {
    TempWorldConfigs files;
    const auto stimulus = files.write("expectation.json", R"({
  "schema_version": 1, "name": "live", "events": [
    {"type":"usart","at_ms":0,"board":"watch-live","instance":"USART1","bytes":[]}
  ], "expect": [
    {"type":"can","bus":"vehicle","id":"0x321","data":[1],"at_ms":100,"window_ms":10}
  ]
})");
    const auto network_path = files.writeNetwork(
        {files.writeBoard("watch-live")}, stimulus);
    const std::string path = network_path.string();
    const std::string_view args[]{"watch", path, "--no-wall-pacing",
        "--trace-type", "expectation_pending", "--trace-type", "expectation_incomplete"};
    const auto run = runCliWithStdin(args, "quit\n");

    EXPECT_EQ(run.result, fil::cli::ExitCode::success);
    EXPECT_NE(run.out.find("expectation_pending"), std::string::npos);
    EXPECT_NE(run.out.find("expectation_incomplete"), std::string::npos);
    EXPECT_NE(run.out.find("live/expect/0"), std::string::npos);
    EXPECT_TRUE(run.err.empty());
}

TEST(WorldTest, ExpectationCheckIdsDistinguishDuplicateScriptsAndAttachments) {
    TempWorldConfigs files;
    const std::string_view script = R"({
  "schema_version": 1, "name": "same-name", "events": [
    {"type":"usart","at_ms":0,"board":"duplicate-checks","instance":"USART1","bytes":[]}
  ], "expect": [
    {"type":"can","bus":"vehicle","id":"0x321","data":[1],"at_ms":100,"window_ms":10}
  ]
})";
    const auto first = files.write("first.json", script);
    const auto second = files.write("second.json", script);
    const auto network_path = files.writeNetworkWithStimuli(
        {files.writeBoard("duplicate-checks")},
        {first, second, first});
    const std::string path = network_path.string();
    const std::string_view args[]{"watch", path, "--no-wall-pacing",
        "--trace-type", "expectation_pending", "--trace-type", "expectation_incomplete"};
    const auto run = runCliWithStdin(args, "quit\n");

    EXPECT_EQ(run.result, fil::cli::ExitCode::success);
    for (const std::string_view check_id : {
            "stimulus/0/same-name/expect/0", "stimulus/1/same-name/expect/0",
            "stimulus/2/same-name/expect/0"}) {
        EXPECT_NE(run.out.find(check_id), std::string::npos);
    }
    EXPECT_TRUE(run.err.empty());
}

TEST(WorldTest, CliRejectsInvalidServeAndWatchArguments) {
    struct RejectCase {
        const char* label;
        std::vector<std::string_view> args;
        std::string_view err_part;
        bool expect_out_empty;
    };
    const std::vector<RejectCase> cases{
        {"watch adc decimation", {"watch", "missing.json", "--adc-decimation", "0"}, "[1, 1024]", false},
        {"serve zero refresh-us", {"serve", "missing.json", "--refresh-us", "0"},
            "--refresh-us must be between 1 and", true},
        {"serve unknown transport", {"serve", "network.json", "--transport", "udp"},
            "stdio or tcp", true},
    };
    for (const auto& reject_case : cases) {
        SCOPED_TRACE(reject_case.label);
        const auto run = runCli(reject_case.args);
        EXPECT_EQ(run.result, fil::cli::ExitCode::usage_error);
        EXPECT_NE(run.err.find(reject_case.err_part), std::string::npos);
        if (reject_case.expect_out_empty) { EXPECT_TRUE(run.out.empty()); }
    }
}

TEST(WorldTest, StopsWatchNetworkFromStdin) {
    TempWorldConfigs files;
    const auto network_path = files.writeNetwork({files.writeBoard("watch-quit.json", "watch")});
    const std::string path = network_path.string();
    // A one-instruction budget keeps the board non-terminal past the first
    // slice, so the only way this run exits cleanly is by consuming `quit`
    // from stdin (a terminal board would stop before stdin is ever polled).
    const std::string_view args[]{"watch", path, "--refresh-ms", "1",
        "--instruction-budget", "1"};
    const auto run = runCliWithStdin(args, "quit\n");

    EXPECT_EQ(run.result, fil::cli::ExitCode::success);
    EXPECT_EQ(run.out.find("expectation_"), std::string::npos);
    EXPECT_TRUE(run.err.empty());
}

TEST(WorldTest, ServeNetworkRejectsBinaryOutputToATerminalBeforeLoadingNetwork) {
    const int master = ::posix_openpt(O_RDWR | O_NOCTTY);
    ASSERT_GE(master, 0);
    struct TerminalOutput {
        int master;
        int original{-1};
        int slave{-1};
        ~TerminalOutput() {
            if (original >= 0) {
                std::cout.flush();
                static_cast<void>(::dup2(original, STDOUT_FILENO));
                static_cast<void>(::close(original));
            }
            if (slave >= 0) static_cast<void>(::close(slave));
            static_cast<void>(::close(master));
        }
    } terminal{master};
    ASSERT_EQ(::grantpt(master), 0);
    ASSERT_EQ(::unlockpt(master), 0);
    const char* const slave_name = ::ptsname(master);
    ASSERT_NE(slave_name, nullptr);
    terminal.slave = ::open(slave_name, O_RDWR | O_NOCTTY);
    ASSERT_GE(terminal.slave, 0);
    std::ostringstream errors;
    fil::cli::ExitCode result;
    {
        std::cout.flush();
        terminal.original = ::dup(STDOUT_FILENO);
        ASSERT_GE(terminal.original, 0);
        ASSERT_GE(::dup2(terminal.slave, STDOUT_FILENO), 0);
        const std::string_view args[]{"serve", "missing-network.json"};
        result = fil::cli::run(args, std::cout, errors);
    }
    // Restore stdout before GoogleTest prints assertion results.
    ASSERT_GE(::dup2(terminal.original, STDOUT_FILENO), 0);
    EXPECT_EQ(result, fil::cli::ExitCode::usage_error);
    EXPECT_NE(errors.str().find("cannot write binary protocol frames to a terminal"),
              std::string::npos);
    EXPECT_NE(errors.str().find("watch"), std::string::npos);
    EXPECT_EQ(::fcntl(master, F_SETFL, O_NONBLOCK), 0);
    char byte{};
    EXPECT_EQ(::read(master, &byte, 1), -1); // No protocol bytes were emitted.
    EXPECT_TRUE(errno == EAGAIN || errno == EWOULDBLOCK);
}

TEST(WorldTest, ServeNetworkUsesBinaryStdioFramesForControlsAndTraces) {
    TempWorldConfigs files;
    const auto network_path = files.writeNetwork(
        {files.writeBoard("serve")}, {}, false, false);
    const std::string path = network_path.string();

    std::vector<std::uint8_t> request_bytes;

    std::vector<std::uint8_t> can_payload;
    appendProtocolString(can_payload, "vehicle");
    appendProtocolU32(can_payload, 0x123U);
    can_payload.insert(can_payload.end(), {0U, 1U, 0x5aU});
    appendProtocolFrame(request_bytes, {fil::cli::network_protocol::MessageKind::can_inject, 1U,
                 std::move(can_payload)});

    std::vector<std::uint8_t> adc_payload;
    appendProtocolString(adc_payload, "serve");
    appendProtocolString(adc_payload, "ADC1");
    adc_payload.insert(adc_payload.end(), {5U, 0U, 8U}); // channel 5, value 2048.
    appendProtocolFrame(request_bytes, {fil::cli::network_protocol::MessageKind::adc_set, 2U,
                 std::move(adc_payload)});

    std::vector<std::uint8_t> gpio_payload;
    appendProtocolString(gpio_payload, "serve");
    appendProtocolString(gpio_payload, "GPIOA");
    gpio_payload.insert(gpio_payload.end(), {5U, 1U}); // pin 5 driven high.
    appendProtocolFrame(request_bytes, {fil::cli::network_protocol::MessageKind::gpio_set, 3U,
                 std::move(gpio_payload)});

    std::vector<std::uint8_t> gpio_read;
    appendProtocolString(gpio_read, "serve");
    appendProtocolString(gpio_read, "GPIOA");
    appendProtocolFrame(request_bytes, {fil::cli::network_protocol::MessageKind::gpio_read, 7U, std::move(gpio_read)});

    std::vector<std::uint8_t> missing_bus_payload;
    appendProtocolString(missing_bus_payload, "missing-bus");
    appendProtocolU32(missing_bus_payload, 0x123U);
    missing_bus_payload.insert(missing_bus_payload.end(), {0U, 0U});
    appendProtocolFrame(request_bytes, {fil::cli::network_protocol::MessageKind::can_inject, 4U,
                 std::move(missing_bus_payload)});
    appendProtocolFrame(request_bytes, {fil::cli::network_protocol::MessageKind::describe, 6U, {}});
    appendProtocolFrame(request_bytes, {fil::cli::network_protocol::MessageKind::stop, 5U, {}});

    ScopedStdinPipe stdin_pipe;
    ASSERT_TRUE(stdin_pipe.redirect(request_bytes)) << "redirects test protocol requests to stdin";
    const std::string_view args[]{"serve", path, "--no-wall-pacing", "--refresh-us", "100", "--live-filter", "can_rx"};
    std::ostringstream out(std::ios::out | std::ios::binary);
    std::ostringstream err;
    const auto result = fil::cli::run(args, out, err);

    EXPECT_EQ(result, fil::cli::ExitCode::success);
    EXPECT_NE(err.str().find("request 4"), std::string::npos);

    const auto decoded = decodeFrames(bytesOf(out.str()));
    const auto& frames = decoded;
    ASSERT_EQ(frames.size(), 9U);
    EXPECT_EQ(frames[0].kind, fil::cli::network_protocol::MessageKind::hello);
    // Queue acceptance is acknowledged synchronously; no wire/RX trace exists
    // until the event loop advances the queued transmission.
    for (std::size_t index = 0U; index < 3U; ++index) {
        EXPECT_EQ(frames[index + 1U].kind, fil::cli::network_protocol::MessageKind::reply);
        EXPECT_EQ(frames[index + 1U].request_id, index + 1U);
    }
    EXPECT_EQ(replyStatus(frames[1]), 0U);
    EXPECT_EQ(replyStatus(frames[2]), 0U);
    EXPECT_EQ(replyStatus(frames[3]), 0U);
    EXPECT_EQ(frames[4].kind, fil::cli::network_protocol::MessageKind::gpio_state);
    EXPECT_EQ(frames[4].request_id, 7U);
    ASSERT_EQ(frames[4].payload.size(), 18U);
    // PA5 resets to analog (RM0440 §11.4), which disconnects the digital input
    // path, so an external drive is recorded in the external mask but reads 0
    // in the effective input level until firmware programs MODER to input.
    EXPECT_EQ(frames[4].payload[12], 0U); // Effective input level (analog disconnect).
    EXPECT_EQ(frames[4].payload[14], 0U);       // Firmware output latch untouched.
    EXPECT_EQ(frames[4].payload[16], 1U << 5U); // Externally driven.
    EXPECT_EQ(frames[5].request_id, 4U);
    EXPECT_EQ(replyStatus(frames[5]), 2U);
    EXPECT_EQ(frames[6].kind, fil::cli::network_protocol::MessageKind::targets);
    EXPECT_EQ(frames[6].request_id, 6U);
    std::vector<std::uint8_t> targets;
    appendProtocolU32(targets, 1U);
    appendProtocolString(targets, "serve");
    appendProtocolU32(targets, 1U);
    appendProtocolString(targets, "vehicle");
    EXPECT_EQ(frames[6].payload, targets);
    EXPECT_EQ(frames[7].kind, fil::cli::network_protocol::MessageKind::reply);
    EXPECT_EQ(frames[7].request_id, 5U);
    ASSERT_GE(frames[7].payload.size(), 2U);
    EXPECT_EQ(replyStatus(frames[7]), 0U);
    EXPECT_EQ(frames[8].kind, fil::cli::network_protocol::MessageKind::end);
}

TEST(WorldTest, ServeNetworkReportsTimedCanQueueFullStatus) {
    TempWorldConfigs files;
    const auto network_path = files.writeNetwork(
        {files.writeBoard("serve-queue")}, {}, false, true, 1U);
    const std::string path = network_path.string();
    std::vector<std::uint8_t> requests;
    for (std::uint32_t id = 1U; id <= 3U; ++id) {
        std::vector<std::uint8_t> payload;
        appendProtocolString(payload, "vehicle");
        for (unsigned i = 0; i < 4U; ++i) payload.push_back(static_cast<std::uint8_t>(0x23U >> (8U * i)));
        payload.insert(payload.end(), {0U, 0U});
        appendProtocolFrame(requests,
            {fil::cli::network_protocol::MessageKind::can_inject, id, std::move(payload)});
    }
    appendProtocolFrame(requests,
        {fil::cli::network_protocol::MessageKind::stop, 4U, {}});

    ScopedStdinPipe input;
    ASSERT_TRUE(input.redirect(requests));
    const std::string_view args[]{"serve", path, "--no-wall-pacing"};
    std::ostringstream output(std::ios::out | std::ios::binary);
    std::ostringstream errors;
    EXPECT_EQ(fil::cli::run(args, output, errors), fil::cli::ExitCode::success);

    const auto frames = decodeFrames(bytesOf(output.str()));
    std::vector<std::uint16_t> statuses;
    for (const auto& frame : frames) {
        if (frame.kind != fil::cli::network_protocol::MessageKind::reply) continue;
        ASSERT_GE(frame.payload.size(), 2U);
        statuses.push_back(replyStatus(frame));
    }
    ASSERT_EQ(statuses.size(), 4U);
    EXPECT_EQ(statuses[0], 0U);
    EXPECT_EQ(statuses[1], 4U);
    EXPECT_EQ(statuses[2], 4U);
    EXPECT_EQ(statuses[3], 0U);
}

TEST(WorldTest, ServeNetworkReportsRegisterSnapshotsAndRejectsBadRequests) {
    TempWorldConfigs files;
    const auto network_path = files.writeNetwork(
        {files.writeBoard("serve-cpu")}, {}, false, false);
    const std::string path = network_path.string();
    std::vector<std::uint8_t> requests;
    std::vector<std::uint8_t> board_payload;
    appendProtocolString(board_payload, "serve-cpu");
    appendProtocolFrame(requests,
        {fil::cli::network_protocol::MessageKind::cpu_read, 1U, std::move(board_payload)});
    std::vector<std::uint8_t> missing_payload;
    appendProtocolString(missing_payload, "missing-board");
    appendProtocolFrame(requests,
        {fil::cli::network_protocol::MessageKind::cpu_read, 2U, std::move(missing_payload)});
    std::vector<std::uint8_t> malformed_payload;
    appendProtocolString(malformed_payload, "serve-cpu");
    malformed_payload.push_back(0U); // Trailing byte after the board name.
    appendProtocolFrame(requests,
        {fil::cli::network_protocol::MessageKind::cpu_read, 3U, std::move(malformed_payload)});
    using Kind = fil::cli::network_protocol::MessageKind;
    std::vector<std::uint8_t> device;
    appendProtocolString(device, "serve-cpu");
    appendProtocolFrame(requests, {Kind::peripheral_read, 4U, device});
    auto unknown = device;
    appendProtocolString(unknown, "GPIOZ");
    appendProtocolFrame(requests, {Kind::peripheral_read, 5U, std::move(unknown)});
    appendProtocolString(device, "GPIOA");
    appendProtocolFrame(requests, {Kind::peripheral_read, 6U, device});
    appendProtocolFrame(requests, {Kind::gpio_read, 7U, std::move(device)});
    appendProtocolFrame(requests, {Kind::stop, 8U, {}});

    ScopedStdinPipe input;
    ASSERT_TRUE(input.redirect(requests));
    const std::string_view args[]{"serve", path, "--no-wall-pacing"};
    std::ostringstream out(std::ios::out | std::ios::binary);
    std::ostringstream err;
    EXPECT_EQ(fil::cli::run(args, out, err), fil::cli::ExitCode::success);

    const auto frames = decodeFrames(bytesOf(out.str()));
    ASSERT_EQ(frames.size(), 10U);
    EXPECT_EQ(frames[0].kind, fil::cli::network_protocol::MessageKind::hello);
    EXPECT_EQ(frames[1].kind, fil::cli::network_protocol::MessageKind::cpu_state);
    EXPECT_EQ(frames[1].request_id, 1U);
    const auto& snapshot = frames[1].payload;
    ASSERT_GE(snapshot.size(), 87U);
    // STOP ends the session before any slice runs, so the snapshot is reset state.
    EXPECT_EQ(protocolFieldU64(snapshot, 0U), 0U);
    EXPECT_EQ(protocolFieldU64(snapshot, 8U), 0U); // Nothing retired yet.
    for (const std::size_t offset : {16U, 20U, 24U, 28U, 32U, 36U, 40U, 44U, 48U, 52U, 56U, 60U, 64U, 72U})
        EXPECT_EQ(protocolFieldU32(snapshot, offset), 0U) << "offset " << offset;
    EXPECT_NE(protocolFieldU32(snapshot, 68U), 0U) << "r13 is the initial MSP";
    EXPECT_EQ(protocolFieldU32(snapshot, 76U), 0x08000008U) << "r15 is the reset PC";
    EXPECT_EQ(protocolFieldU32(snapshot, 80U), 0x01000000U) << "xpsr has the Thumb bit";
    EXPECT_EQ(snapshot[84U], 0U) << "reset state is not halted";
    const std::size_t name_length = static_cast<std::size_t>(snapshot[85U])
        | (static_cast<std::size_t>(snapshot[86U]) << 8U);
    ASSERT_EQ(snapshot.size(), 87U + name_length);
    EXPECT_EQ(std::string(snapshot.begin() + 87, snapshot.begin() + 87 + static_cast<std::ptrdiff_t>(name_length)),
              "Reset_Handler");
    EXPECT_EQ(frames[2].kind, fil::cli::network_protocol::MessageKind::reply);
    EXPECT_EQ(replyStatus(frames[2]), 2U);
    EXPECT_EQ(frames[3].kind, fil::cli::network_protocol::MessageKind::reply);
    EXPECT_EQ(replyStatus(frames[3]), 1U);
    EXPECT_EQ(replyStatus(frames[4]), 1U);
    EXPECT_EQ(replyStatus(frames[5]), 2U);
    ASSERT_EQ(frames[6].kind, Kind::peripheral_state);
    EXPECT_EQ(frames[6].request_id, 6U);
    const auto& words = frames[6].payload;
    ASSERT_GE(words.size(), 18U);
    EXPECT_EQ(words.size(), 10U + 8U * (words[8] + 256U * words[9]));
    ASSERT_EQ(frames[7].kind, Kind::gpio_state);
    EXPECT_EQ(protocolFieldU64(words, 0), protocolFieldU64(frames[7].payload, 0));
    EXPECT_EQ(protocolFieldU32(words, 10), 0U); // MODER
    EXPECT_EQ(protocolFieldU32(words, 14), protocolFieldU32(frames[7].payload, 8));
    EXPECT_EQ(replyStatus(frames[8]), 0U);
    EXPECT_EQ(frames[9].kind, Kind::end);
    EXPECT_NE(err.str().find("request 2"), std::string::npos);
    EXPECT_NE(err.str().find("CPU_READ names an unknown board"), std::string::npos);
    EXPECT_NE(err.str().find("malformed CPU_READ payload"), std::string::npos);
}

TEST(WorldTest, ServeNetworkPauseKeepsSnapshotsAtOneTimeAndResumes) {
    TempWorldConfigs files;
    const auto network_path = files.writeNetwork(
        {files.writeBoard("serve-pause")}, {}, false, false);
    const std::string path = network_path.string();
    std::vector<std::uint8_t> requests;
    appendProtocolFrame(requests, {fil::cli::network_protocol::MessageKind::pause, 1U, {}});
    std::vector<std::uint8_t> first_read;
    appendProtocolString(first_read, "serve-pause");
    appendProtocolFrame(requests,
        {fil::cli::network_protocol::MessageKind::cpu_read, 2U, std::move(first_read)});
    std::vector<std::uint8_t> second_read;
    appendProtocolString(second_read, "serve-pause");
    appendProtocolFrame(requests,
        {fil::cli::network_protocol::MessageKind::cpu_read, 3U, std::move(second_read)});
    appendProtocolFrame(requests, {fil::cli::network_protocol::MessageKind::resume, 4U, {}});
    appendProtocolFrame(requests,
        {fil::cli::network_protocol::MessageKind::pause, 5U, {0U}}); // Malformed: nonempty.
    appendProtocolFrame(requests, {fil::cli::network_protocol::MessageKind::stop, 6U, {}});

    ScopedStdinPipe input;
    ASSERT_TRUE(input.redirect(requests));
    const std::string_view args[]{"serve", path, "--no-wall-pacing"};
    std::ostringstream out(std::ios::out | std::ios::binary);
    std::ostringstream err;
    EXPECT_EQ(fil::cli::run(args, out, err), fil::cli::ExitCode::success);

    const auto frames = decodeFrames(bytesOf(out.str()));
    ASSERT_EQ(frames.size(), 8U);
    EXPECT_EQ(frames[1].kind, fil::cli::network_protocol::MessageKind::reply);
    EXPECT_EQ(frames[1].request_id, 1U);
    EXPECT_EQ(replyStatus(frames[1]), 0U);
    ASSERT_EQ(frames[2].kind, fil::cli::network_protocol::MessageKind::cpu_state);
    ASSERT_EQ(frames[3].kind, fil::cli::network_protocol::MessageKind::cpu_state);
    EXPECT_EQ(protocolFieldU64(frames[2].payload, 0U), protocolFieldU64(frames[3].payload, 0U))
        << "paused snapshots share one simulated time";
    EXPECT_EQ(frames[2].payload, frames[3].payload) << "paused snapshots share one CPU state";
    EXPECT_EQ(frames[4].kind, fil::cli::network_protocol::MessageKind::reply);
    EXPECT_EQ(frames[4].request_id, 4U);
    EXPECT_EQ(replyStatus(frames[4]), 0U);
    EXPECT_EQ(frames[5].kind, fil::cli::network_protocol::MessageKind::reply);
    EXPECT_EQ(frames[5].request_id, 5U);
    EXPECT_EQ(replyStatus(frames[5]), 1U);
    EXPECT_EQ(frames[6].kind, fil::cli::network_protocol::MessageKind::reply);
    EXPECT_EQ(frames[6].request_id, 6U);
    EXPECT_EQ(replyStatus(frames[6]), 0U);
    EXPECT_EQ(frames[7].kind, fil::cli::network_protocol::MessageKind::end);
    EXPECT_NE(err.str().find("PAUSE payload must be empty"), std::string::npos);
}

TEST(WorldTest, ServeNetworkStopsOnCleanUnlimitedStdioEof) {
    TempWorldConfigs files;
    const auto network_path = files.writeNetwork({files.writeBoard("serve-eof")});
    const std::string path = network_path.string();
    const std::vector<std::uint8_t> no_input;
    ScopedStdinPipe stdin_pipe;
    ASSERT_TRUE(stdin_pipe.redirect(no_input));

    const std::string_view args[]{"serve", path};
    std::ostringstream out(std::ios::out | std::ios::binary);
    std::ostringstream err;
    EXPECT_EQ(fil::cli::run(args, out, err), fil::cli::ExitCode::success);
    EXPECT_TRUE(err.str().empty());

    fil::cli::network_protocol::FrameDecoder decoder;
    ASSERT_TRUE(decoder.append(bytesOf(out.str())));
    auto hello = decoder.next();
    ASSERT_TRUE(hello && hello.value().has_value());
    EXPECT_EQ(hello.value()->kind, fil::cli::network_protocol::MessageKind::hello);
    auto end = decoder.next();
    ASSERT_TRUE(end && end.value().has_value());
    EXPECT_EQ(end.value()->kind, fil::cli::network_protocol::MessageKind::end);
    ASSERT_GE(end.value()->payload.size(), 10U);
    EXPECT_EQ(end.value()->payload[8U], 1U); // clean EOF
    auto trailing = decoder.next();
    ASSERT_TRUE(trailing);
    EXPECT_FALSE(trailing.value().has_value());
    EXPECT_TRUE(decoder.finish());
}

TEST(WorldTest, NestedBusInjectionDoesNotSatisfyParentBusExpectation) {
    TempWorldConfigs files;
    const auto stimulus = files.write("expectation.json", R"({
  "schema_version": 1, "name": "must-transmit", "events": [
    {"type":"can","at_ms":0,"bus":"vehicle/sub","id":"0x123","data":[1]}
  ], "expect": [
    {"type":"can","bus":"vehicle","id":"0x123","data":[1],"at_ms":0,"window_ms":0}
  ]
})");
    const auto network = files.writeNetwork(
        {files.writeBoard("inject-alpha.json", "inject-alpha", "vehicle/sub")}, stimulus, true);
    const std::string path = network.string();
    const std::string_view args[]{"run", path, "--duration", "0",
        "--instruction-budget", "10", "--inject-can", "vehicle/sub@0:0x123:01"};
    const auto run = runCli(args);
    EXPECT_EQ(run.result, fil::cli::ExitCode::runtime_error);
    EXPECT_NE(run.out.find("[FAIL]"), std::string::npos);
    EXPECT_NE(run.out.find("CAN vehicle id=0x123 data=01"), std::string::npos);
    EXPECT_NE(run.out.find("[0, 0] ms"), std::string::npos);
    EXPECT_EQ(run.err.find("unmet"), std::string::npos) << "expectation details stay on stdout, not stderr";
}

TEST(WorldTest, RunNetworkEvaluatesGpioExpectationWithParallelLanes) {
    if (std::thread::hardware_concurrency() <= 1U) GTEST_SKIP();
    TempWorldConfigs files;
    const auto stimulus = files.write("expectation.json", R"({
  "schema_version": 1, "name": "gpio-expect", "events": [
    {"type":"gpio","at_ms":0,"board":"gpio-par-a","pin":"PB14","value":true}
  ], "expect": [
    {"type":"gpio","board":"gpio-par-a","pin":"PB14","value":true,"at_ms":0,"window_ms":0}
  ]
})");
    const auto network_path = files.writeNetwork(
        {files.writeBoard("gpio-par-a"),
         files.writeBoard("gpio-par-b")}, stimulus);
    const std::string path = network_path.string();
    const std::string_view args[]{"run", path, "--duration", "0",
        "--instruction-budget", "10"};
    const auto run = runCli(args);
    EXPECT_EQ(run.result, fil::cli::ExitCode::runtime_error);
    EXPECT_EQ(fil::test::reportValue(run.out, "parallel_lanes"), "2");
    EXPECT_NE(run.out.find("GPIO gpio-par-a.GPIOB pin 14 level 1"), std::string::npos);
    EXPECT_NE(run.out.find("[FAIL]"), std::string::npos);
    EXPECT_NE(run.out.find("[0, 0] ms"), std::string::npos);
    EXPECT_EQ(run.err.find("unmet"), std::string::npos) << "expectation details stay on stdout, not stderr";
}

TEST(WorldTest, CanOutputTraceCarriesExactBusAndFirmwareOrigin) {
    TempWorldConfigs files;
    auto network = files.network({files.writeBoard("nested.json", "nested", "vehicle/sub")});
    network.buses.push_back({"vehicle/sub", 500000U});
    auto world = fil::sim::World::load(network);
    ASSERT_TRUE(world.hasValue()) << (world ? "" : world.error().message);
    auto* bus = world.value()->canBus("vehicle/sub");
    ASSERT_NE(bus, nullptr);
    const auto sender = bus->attach("firmware/node", false,
        [](const fil::devices::CanFrame&, std::uint64_t) {});
    ASSERT_TRUE(sender.hasValue());
    fil::devices::CanFrame frame;
    frame.id = 0x123U;
    frame.dlc = 1U;
    frame.data[0] = 1U;
    ASSERT_TRUE(bus->send(sender.value(), frame, 0U).hasValue());
    static_cast<void>(world.value()->eventLoop().runDueEvents(1'000'000U));
    const auto found = std::find_if(world.value()->trace().records().begin(),
        world.value()->trace().records().end(), [](const fil::sim::TraceRecord& record) {
            if (record.type != "can_tx") return false;
            const auto has = [&](const std::string_view key, const std::string_view value) {
                return std::find(record.fields.begin(), record.fields.end(),
                    fil::sim::TraceField{std::string(key), std::string(value)}) != record.fields.end();
            };
            return has("bus", "vehicle/sub") && has("origin", "firmware/node");
        });
    EXPECT_NE(found, world.value()->trace().records().end());
}

TEST(WorldTest, NetworkDefaultsUseParallelLanesAndHundredMicrosecondWindows) {
    EXPECT_EQ(fil::sim::WorldRunOptions{}.cross_board_window_ns, 100'000U);
    EXPECT_TRUE(fil::sim::WorldRunOptions{}.enable_parallel_lanes);
    TempWorldConfigs files;
    const auto network_path = files.writeNetwork({
        files.writeBoard("defaults-alpha"),
        files.writeBoard("defaults-beta"),
    });
    const std::string path = network_path.string();
    const std::vector<std::vector<std::string_view>> overrides{
        {}, {"--no-parallel-lanes"}, {"--no-parallel-lanes", "--parallel-lanes"},
        {"--cross-board-window-ns", "0"},
    };
    for (std::size_t i = 0U; i < overrides.size(); ++i) {
        SCOPED_TRACE(i);
        std::vector<std::string_view> args{
            "run", path, "--duration", "0", "--instruction-budget", "1",
        };
        args.insert(args.end(), overrides[i].begin(), overrides[i].end());
        const auto run = runCli(args);
        ASSERT_EQ(run.result, fil::cli::ExitCode::success) << run.err;
        EXPECT_EQ(fil::test::reportValue(run.out, "cross_board_window_ns"),
                  i == 3U ? "0" : "100000");
        const bool parallel = (i == 0U || i == 2U) && std::thread::hardware_concurrency() > 1U;
        EXPECT_EQ(fil::test::reportValue(run.out, "parallel_lanes"),
                  parallel ? "2" : "0");
        EXPECT_TRUE(run.err.empty());
    }
}

TEST(WorldTest, WatchNetworkAcceptsParallelLaneOverrides) {
    TempWorldConfigs files;
    const std::string path = files.writeNetwork({files.writeBoard("watch-lanes")}).string();
    for (const std::string_view option : {"--parallel-lanes", "--no-parallel-lanes"}) {
        SCOPED_TRACE(option);
        const std::string_view args[]{"watch", path, "--duration", "1ms",
                                     "--no-wall-pacing", option};
        const auto run = runCliWithStdin(args, "quit\n");
        EXPECT_EQ(run.result, fil::cli::ExitCode::success) << run.err;
        EXPECT_TRUE(run.err.empty());
    }
}

TEST(WorldTest, ExecutesRunNetworkCli) {
    TempWorldConfigs files;
    const auto network_path = files.writeNetwork({
        files.writeBoard("cli-alpha"),
        files.writeBoard("cli-beta"),
    });
    const std::string path = network_path.string();
    const std::filesystem::path trace_path = network_path.parent_path() / "cli-trace.jsonl";
    const std::string trace_path_text = trace_path.string();
    const std::string_view args[]{
        "run", path, "--duration", "0", "--instruction-budget", "10",
        "--quantum", "1", "--inject-can", "vehicle@0:0x123:01", "--trace", trace_path_text,
        "--trace-instr", "--allow-breakpoint",
    };
    const auto run = runCli(args);
    EXPECT_TRUE(run.result == fil::cli::ExitCode::success) << "run CLI executes a fixture world";
    EXPECT_TRUE(run.out.find("network: fixture-network") != std::string::npos) << "run CLI prints an aggregate summary";
    EXPECT_TRUE(run.out.find("board: cli-alpha") != std::string::npos &&
                run.out.find("board: cli-beta") != std::string::npos) << "run CLI prints per-board results";
    EXPECT_TRUE(run.err.empty()) << "successful run CLI has no error output";
    std::ifstream trace_input(trace_path, std::ios::binary);
    const std::string trace_text{
        std::istreambuf_iterator<char>(trace_input), std::istreambuf_iterator<char>()
    };
    EXPECT_TRUE(
        trace_text.find("\"source\":\"vehicle/external\",\"type\":\"can_tx\"") != std::string::npos)
        << "run CLI schedules an external CAN injection into the trace";
    EXPECT_TRUE(trace_text.find("\"source\":\"vehicle/external\",\"type\":\"can_tx\"") <
                trace_text.find("\"type\":\"instr\"")) << "time-zero CAN injection is delivered before the first CPU instruction";
}
} // namespace
