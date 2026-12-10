#include "fil/sim/stimulus.hpp"
#include "fil/sim/event_loop.hpp"
#include "fil/sim/trace.hpp"
#include "fil/sim/board.hpp"
#include "fil/sim/world.hpp"
#include "fil/devices/scripted_peer.hpp"
#include "fil/mem/memory_bus.hpp"
#include "fil/stm32g4/stm32g4.hpp"
#include "../fixture_support.hpp"

#include <cstdint>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <functional>
#include <filesystem>
#include <limits>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace {
class TempStimulusFiles {
public:
    [[nodiscard]] std::filesystem::path write(
        const std::filesystem::path& relative, const std::string_view contents ) const { return directory_.write(relative, contents); }

    [[nodiscard]] std::filesystem::path writeBoard(const std::string_view name) const {
        const auto fixture = fil::test::fixtureBoardConfig(name);
        std::ostringstream json;
        json << "{\n" << "  \"schema_version\": 1,\n" << "  \"name\": \"" << name << "\",\n" << "  \"mcu\": \"" << fixture.mcu_path.string() << "\",\n"
             << "  \"elf\": \"" << fixture.elf_path.string() << "\",\n" << "  \"vector_base\": \"0x08000000\",\n"
             << "  \"can\": {\"FDCAN1\": {\"bus\": \"vehicle\", \"loopback\": false}}\n" << "}\n";
        return write(std::string(name) + ".json", json.str());
    }

    [[nodiscard]] fil::config::NetworkConfig network(
        const std::filesystem::path& board ) const {
        fil::config::NetworkConfig config;
        config.name = "stimulus-network";
        config.source_path = directory_.root() / "network.json";
        config.buses.push_back({"vehicle", 500000U});
        config.board_paths.push_back(board);
        return config;
    }

private:
    fil::test::TemporaryDirectory directory_{"fil-stimulus-tests"};
};

TEST(StimulusTest, LoadsMixedInputsAndRepeatSchedule) {
    TempStimulusFiles files;
    const auto path = files.write(
        "mixed.json", R"({
  "schema_version": 1,
  "name": "mixed-inputs",
  "events": [
    {"type":"can","at_ms":5,"repeat":{"every_ms":2,"count":3},"bus":"vehicle","id":"0x321","data":[1,2]},
    {"type":"gpio","at_ms":5,"board":"alpha","pin":"PA0","value":true},
    {"type":"adc","at_ms":5,"board":"alpha","instance":"ADC1","channel":2,"value":2048},
    {"type":"usart","at_ms":5,"board":"alpha","instance":"USART1","bytes":[65,66]}
  ]
})"
    );

    const auto script = fil::sim::loadStimulusScript(path);
    ASSERT_TRUE(script.hasValue()) << script.error().message;
    EXPECT_EQ(script.value().name, "mixed-inputs");
    ASSERT_EQ(script.value().events.size(), 4U);
    EXPECT_EQ(script.value().events[0].at_ms, 5U);
    EXPECT_EQ(script.value().events[0].repeat_every_ms, 2U);
    EXPECT_EQ(script.value().events[0].repeat_count, 3U);

    const auto* can = std::get_if<fil::sim::CanStimulus>(&script.value().events[0].input);
    ASSERT_NE(can, nullptr);
    EXPECT_EQ(can->bus, "vehicle");
    EXPECT_EQ(can->id, 0x321U);
    EXPECT_EQ(can->data, (std::vector<std::uint8_t>{1U, 2U}));

    const auto* gpio = std::get_if<fil::sim::GpioStimulus>(&script.value().events[1].input);
    ASSERT_NE(gpio, nullptr);
    EXPECT_EQ(gpio->port, "GPIOA");
    EXPECT_EQ(gpio->pin, 0U);
    ASSERT_TRUE(gpio->level.has_value());
    EXPECT_TRUE(gpio->level.value());

    const auto* adc = std::get_if<fil::sim::AdcStimulus>(&script.value().events[2].input);
    ASSERT_NE(adc, nullptr);
    EXPECT_EQ(adc->instance, "ADC1");
    EXPECT_EQ(adc->channel, 2U);
    EXPECT_EQ(adc->value, 2048U);

    const auto* usart = std::get_if<fil::sim::UsartStimulus>(&script.value().events[3].input);
    ASSERT_NE(usart, nullptr);
    EXPECT_EQ(usart->instance, "USART1");
    EXPECT_EQ(usart->bytes, (std::vector<std::uint8_t>{65U, 66U}));
}

TEST(StimulusTest, ParsesCanOutputExpectationsAndRejectsInvalidWindows) {
    TempStimulusFiles files;
    const auto path = files.write("expect.json", R"({
  "schema_version": 1, "name": "outputs", "events": [{"type":"usart","at_ms":0,"board":"a","instance":"USART1","bytes":[]}],
  "expect": [{"type":"can","bus":"vehicle","id":"0x321","data":[1,2],"at_ms":10,"window_ms":5}]
})");
    const auto script = fil::sim::loadStimulusScript(path);
    ASSERT_TRUE(script.hasValue()) << script.error().message;
    ASSERT_EQ(script.value().expect.size(), 1U);
    const auto& parsed = std::get<fil::sim::CanExpectation>(script.value().expect[0]);
    EXPECT_EQ(parsed.id, 0x321U);
    EXPECT_EQ(parsed.at_ms, 10U);
    EXPECT_EQ(parsed.window_ms, 5U);

    const auto invalid = files.write("bad-window.json", R"({
  "schema_version": 1, "name": "bad-window", "events": [{"type":"usart","at_ms":0,"board":"a","instance":"USART1","bytes":[]}],
  "expect": [{"type":"can","bus":"vehicle","id":1,"data":[256],"at_ms":0,"window_ms":1}]
})");
    EXPECT_FALSE(fil::sim::loadStimulusScript(invalid).hasValue());
}

struct ExpectationMatchCase {
    const char* name;
    std::function<void(fil::sim::TraceRecord&)> mutate;
    bool expected_match;
};

const std::vector<ExpectationMatchCase> can_expectation_match_cases{
    {"NestedBusFirmware", [](fil::sim::TraceRecord&) {}, false},
    {"ParentBusFirmware", [](fil::sim::TraceRecord& record) { record.fields[0].second = "vehicle"; }, true},
    {"NestedExternalInjection", [](fil::sim::TraceRecord& record) { record.fields[1].second = "external"; }, false},
    {"WrongId", [](fil::sim::TraceRecord& record) { record.fields[0].second = "vehicle"; record.fields[2].second = "0x124"; }, false},
    {"WrongExtended", [](fil::sim::TraceRecord& record) { record.fields[0].second = "vehicle"; record.fields[3].second = "true"; }, false},
    {"WrongData", [](fil::sim::TraceRecord& record) { record.fields[0].second = "vehicle"; record.fields[4].second = "02"; }, false},
};

class StimulusCanMatchTest : public testing::TestWithParam<ExpectationMatchCase> {};

TEST_P(StimulusCanMatchTest, ExpectationMatchesExactBusAndFirmwareOrigin) {
    const fil::sim::CanExpectation expected{"vehicle", 0x123U, false, {1U}, 0U, 10U};
    const fil::sim::TraceRecord nested_firmware{5'000'000U, 0U, "vehicle/sub/node", "can_tx", {
        {"bus", "vehicle/sub"}, {"origin", "node"}, {"id", "0x123"},
        {"extended", "false"}, {"data", "01"},
    }};
    const auto match_case = GetParam();
    auto record = nested_firmware;
    match_case.mutate(record);
    EXPECT_EQ(fil::sim::matchesCanExpectation(expected, record), match_case.expected_match);
}

INSTANTIATE_TEST_SUITE_P(StimulusTest, StimulusCanMatchTest,
    testing::ValuesIn(can_expectation_match_cases), [](const testing::TestParamInfo<ExpectationMatchCase>& info) {
        return std::string(info.param.name);
    });

TEST(StimulusTest, ParsesGpioOutputExpectations) {
    TempStimulusFiles files;
    const auto path = files.write("gpio-expect.json", R"({
  "schema_version": 1, "name": "gpio-outputs", "events": [{"type":"usart","at_ms":0,"board":"a","instance":"USART1","bytes":[]}],
  "expect": [{"type":"gpio","board":"dashboard","pin":"PB14","value":true,"at_ms":2500,"window_ms":10}]
})");
    const auto script = fil::sim::loadStimulusScript(path);
    ASSERT_TRUE(script.hasValue()) << script.error().message;
    ASSERT_EQ(script.value().expect.size(), 1U);
    const auto& parsed = std::get<fil::sim::GpioExpectation>(script.value().expect[0]);
    EXPECT_EQ(parsed.board, "dashboard");
    EXPECT_EQ(parsed.port, "GPIOB");
    EXPECT_EQ(parsed.pin, 14U);
    EXPECT_TRUE(parsed.level);
    EXPECT_EQ(parsed.at_ms, 2500U);
    EXPECT_EQ(parsed.window_ms, 10U);

    const auto invalid = files.write("bad-gpio.json", R"({
  "schema_version": 1, "name": "bad-gpio", "events": [{"type":"usart","at_ms":0,"board":"a","instance":"USART1","bytes":[]}],
  "expect": [{"type":"gpio","board":"dashboard","pin":"PZ9","value":true,"at_ms":0,"window_ms":1}]
})");
    EXPECT_FALSE(fil::sim::loadStimulusScript(invalid).hasValue());
}

const std::vector<ExpectationMatchCase> gpio_expectation_match_cases{
    {"CorrectOutput", [](fil::sim::TraceRecord&) {}, true},
    {"WrongLevel", [](fil::sim::TraceRecord& record) { record.fields[1].second = "0"; }, false},
    {"WrongPin", [](fil::sim::TraceRecord& record) { record.fields[0].second = "13"; }, false},
    {"WrongBoard", [](fil::sim::TraceRecord& record) { record.source = "other.GPIOB"; }, false},
    {"WrongPort", [](fil::sim::TraceRecord& record) { record.source = "dashboard.GPIOA"; }, false},
    {"WrongTime", [](fil::sim::TraceRecord& record) { record.time_ns = 4'000'000U; }, false},
    {"WrongType", [](fil::sim::TraceRecord& record) { record.type = "gpio_input"; }, false},
};

class StimulusGpioMatchTest : public testing::TestWithParam<ExpectationMatchCase> {};

TEST_P(StimulusGpioMatchTest, GpioExpectationMatchesFirmwareOutputRecord) {
    const fil::sim::GpioExpectation expectation{"dashboard", "GPIOB", 14U, true, 2U, 1U};
    const fil::sim::TraceRecord output{3'000'000U, 0U, "dashboard.GPIOB", "gpio_output", {
        {"pin", "14"}, {"value", "1"},
    }};
    const auto match_case = GetParam();
    auto record = output;
    match_case.mutate(record);
    EXPECT_EQ(fil::sim::matchesGpioExpectation(expectation, record), match_case.expected_match);
    if (match_case.expected_match) { EXPECT_TRUE(fil::sim::matchesExpectation(fil::sim::Expectation{expectation}, record)); }
}

INSTANTIATE_TEST_SUITE_P(StimulusTest, StimulusGpioMatchTest,
    testing::ValuesIn(gpio_expectation_match_cases), [](const testing::TestParamInfo<ExpectationMatchCase>& info) {
        return std::string(info.param.name);
    });

/** @brief Wires an evaluator into the trace, collecting expectation record types. */
void observeExpectations(fil::sim::TraceRecorder& trace,
                         fil::sim::ExpectationEvaluator& evaluator, std::vector<std::string>& observed) {
    trace.setObserver([&](const fil::sim::TraceRecord& record) {
        evaluator.observe(record);
        if (record.type.starts_with("expectation_")) observed.push_back(record.type);
    });
}

TEST(StimulusTest, EvaluatorEmitsPassForGpioOutput) {
    fil::sim::TraceRecorder trace;
    trace.setTypeAllowlist({"gpio_output", "expectation_pending", "expectation_pass"});
    fil::sim::EventLoop loop;
    fil::sim::ExpectationEvaluator evaluator(trace, {{
        "gpio", 0U, fil::sim::GpioExpectation{"dashboard", "GPIOB", 14U, true, 2U, 4U}
    }});
    std::vector<std::string> observed;
    observeExpectations(trace, evaluator, observed);
    evaluator.begin(0U, loop);
    ASSERT_EQ(observed, (std::vector<std::string>{"expectation_pending"}));

    static_cast<void>(trace.record(3'000'000U, "dashboard.GPIOB", "gpio_output",
        {{"pin", "14"}, {"value", "1"}}));
    EXPECT_EQ(evaluator.status(0U), "pass");
    EXPECT_EQ(std::count(observed.begin(), observed.end(), "expectation_pass"), 1);
    EXPECT_FALSE(evaluator.hasFailures());
    const std::string jsonl = trace.jsonLines();
    EXPECT_NE(jsonl.find("\"expected_port\":\"GPIOB\""), std::string::npos);
    EXPECT_NE(jsonl.find("\"matched_pin\":\"14\""), std::string::npos);
}

TEST(StimulusTest, EvaluatorEmitsLivePendingThenPassAndEscapedTrace) {
    fil::sim::TraceRecorder trace;
    trace.setTypeAllowlist({"expectation_pending", "expectation_pass", "expectation_fail", "expectation_incomplete", "can_tx"});
    const fil::sim::ExpectationCheck check{
        "script\"one", 3U, fil::sim::CanExpectation{"vehicle", 0x123U, false, {0x01U, 0xffU}, 2U, 4U}
    };
    fil::sim::EventLoop loop;
    fil::sim::ExpectationEvaluator evaluator(trace, {check});
    std::vector<std::string> observed;
    observeExpectations(trace, evaluator, observed);
    evaluator.begin(0U, loop);
    ASSERT_EQ(observed, (std::vector<std::string>{"expectation_pending"}));

    fil::sim::CanTraceFrame frame;
    frame.id = 0x123U;
    frame.dlc = 2U;
    frame.data = {0x01U, 0xffU};
    static_cast<void>(trace.recordCanFrame(3'000'000U, "vehicle/node", true, frame,
        "vehicle", "node"));
    EXPECT_EQ(observed, (std::vector<std::string>{"expectation_pending", "expectation_pass"}));
    static_cast<void>(trace.recordCanFrame(4'000'000U, "vehicle/node", true, frame,
        "vehicle", "node"));
    EXPECT_EQ(std::count(observed.begin(), observed.end(), "expectation_pass"), 1);
    EXPECT_EQ(evaluator.status(0U), "pass");
    EXPECT_FALSE(evaluator.hasFailures());
    const std::string jsonl = trace.jsonLines();
    EXPECT_NE(jsonl.find("script\\\"one/expect/3"), std::string::npos);
    EXPECT_NE(jsonl.find("\"matched_time_ns\":\"3000000\""), std::string::npos);
    EXPECT_NE(jsonl.find("\"expected_data\":\"01ff\""), std::string::npos);
}

TEST(StimulusTest, EvaluatorFailsOnlyAfterInclusiveWindowAndCanFinishIncomplete) {
    fil::sim::TraceRecorder trace;
    fil::sim::EventLoop loop;
    fil::sim::ExpectationEvaluator evaluator(trace, {{
        "deadline", 0U, fil::sim::CanExpectation{"vehicle", 0x123U, false, {1U}, 1U, 2U}
    }});
    evaluator.begin(0U, loop);
    static_cast<void>(loop.runDueEvents(3'000'000U));
    EXPECT_EQ(evaluator.status(0U), "pending");
    static_cast<void>(loop.runDueEvents(3'000'001U));
    EXPECT_EQ(evaluator.status(0U), "fail");
    static_cast<void>(loop.runDueEvents(4'000'000U));
    EXPECT_EQ(std::count_if(trace.records().begin(), trace.records().end(), [](const auto& record) {
        return record.type == "expectation_fail";
    }), 1);
    EXPECT_TRUE(evaluator.hasFailures());

    fil::sim::ExpectationEvaluator early(trace, {{
        "early", 0U, fil::sim::CanExpectation{"vehicle", 0x321U, false, {}, 50U, 1U}
    }});
    early.begin(loop.now(), loop);
    early.finish(loop.now());
    EXPECT_EQ(early.status(0U), "incomplete");
    EXPECT_TRUE(early.hasFailures());
}

TEST(StimulusTest, EvaluatorCancelsDeadlinesOnFinishAndDestruction) {
    fil::sim::TraceRecorder trace;
    fil::sim::EventLoop loop;
    {
        fil::sim::ExpectationEvaluator evaluator(trace, {{
            "finish", 0U, fil::sim::CanExpectation{"vehicle", 0x123U, false, {}, 10U, 1U}
        }});
        evaluator.begin(loop.now(), loop);
        EXPECT_EQ(loop.pending(), 1U);
        evaluator.finish(loop.now());
        EXPECT_EQ(loop.pending(), 0U);
    }
    EXPECT_EQ(trace.records().back().type, "expectation_incomplete");
    {
        fil::sim::ExpectationEvaluator evaluator(trace, {{
            "destroy", 0U, fil::sim::CanExpectation{"vehicle", 0x123U, false, {}, 20U, 1U}
        }});
        evaluator.begin(loop.now(), loop);
        EXPECT_EQ(loop.pending(), 1U);
    }
    EXPECT_EQ(loop.pending(), 0U);
    const std::size_t records_before = trace.records().size();
    static_cast<void>(loop.runDueEvents(25'000'000U));
    EXPECT_EQ(trace.records().size(), records_before);
}

TEST(StimulusTest, EvaluatorResolvesAlreadyExpiredWindowWithoutPastCallback) {
    fil::sim::TraceRecorder trace;
    fil::sim::EventLoop loop;
    static_cast<void>(loop.runDueEvents(3'000'001U));
    fil::sim::ExpectationEvaluator evaluator(trace, {{
        "late", 0U, fil::sim::CanExpectation{"vehicle", 0x123U, false, {}, 1U, 2U}
    }});
    evaluator.begin(loop.now(), loop);
    EXPECT_EQ(evaluator.status(0U), "fail");
    EXPECT_EQ(loop.pending(), 0U);
    ASSERT_EQ(trace.records().size(), 2U);
    EXPECT_EQ(trace.records()[0].type, "expectation_pending");
    EXPECT_EQ(trace.records()[1].type, "expectation_fail");
}

TEST(StimulusTest, EvaluatorValidatesTimeAndDirectWindowOverflow) {
    fil::sim::TraceRecorder trace;
    fil::sim::EventLoop loop;
    fil::sim::ExpectationEvaluator evaluator(trace, {});
    EXPECT_THROW(evaluator.begin(1U, loop), std::invalid_argument);
    EXPECT_THROW((fil::sim::ExpectationEvaluator(trace, {{
        "overflow", 0U, fil::sim::CanExpectation{"vehicle", 1U, false, {}, std::numeric_limits<std::uint64_t>::max(), 0U}
    }})), std::invalid_argument);
}

TEST(StimulusTest, RejectsInvalidEvents) {
    TempStimulusFiles files;
    const auto path = files.write(
        "invalid.json", R"({
  "schema_version": 1,
  "name": "invalid",
  "events": [
    {"type":"can","at_ms":0,"bus":"vehicle","id":"0x800","extended":false,"data":[0]}
  ]
})"
    );

    const auto script = fil::sim::loadStimulusScript(path);
    ASSERT_FALSE(script.hasValue());
    EXPECT_NE(script.error().message.find("standard CAN identifiers"), std::string::npos);
}

TEST(StimulusTest, SchedulesCanGpioAdcAndUsartInputs) {
    TempStimulusFiles files;
    const auto board_path = files.writeBoard("alpha");
    auto world = fil::sim::World::load(files.network(board_path));
    ASSERT_TRUE(world.hasValue());

    const auto path = files.write(
        "script.json", R"({
  "schema_version": 1,
  "name": "scheduled-inputs",
  "events": [
    {"type":"can","at_ms":5,"repeat":{"every_ms":2,"count":3},"bus":"vehicle","id":"0x321","data":[1,2]},
    {"type":"gpio","at_ms":5,"board":"alpha","pin":"PA0","value":true},
    {"type":"adc","at_ms":5,"board":"alpha","instance":"ADC1","channel":2,"value":2048},
    {"type":"usart","at_ms":5,"board":"alpha","instance":"USART1","bytes":[65,66]}
  ]
})"
    );
    auto script = fil::sim::loadStimulusScript(path);
    ASSERT_TRUE(script.hasValue()) << script.error().message;
    ASSERT_TRUE(fil::sim::scheduleStimulusScript(script.value(), *world.value()).hasValue());

    auto* board = world.value()->board("alpha");
    ASSERT_NE(board, nullptr);
    auto* gpio = board->peripherals().gpio("GPIOA");
    auto* adc = board->peripherals().adc("ADC1");
    auto* usart = board->peripherals().usart("USART1");
    ASSERT_NE(gpio, nullptr);
    ASSERT_NE(adc, nullptr);
    ASSERT_NE(usart, nullptr);
    adc->setChannelProvider([](const std::uint32_t, const fil::sim::SimTimeNs) {
        return std::uint16_t{123U};
    });
    adc->setConversionDelay(5'000U);
    ASSERT_TRUE(board->memory().write32(0x4002104cU, 1U << 13U));
    ASSERT_TRUE(board->memory().write32(0x40021088U, 2U << 28U));

    const auto result = world.value()->eventLoop().runDueEvents(9'000'000U);
    EXPECT_EQ(result.events_executed, 12U);
    EXPECT_TRUE(usart->hasRxData());

    bool gpio_input_high = false;
    std::vector<fil::sim::SimTimeNs> can_times;
    for (const fil::sim::TraceRecord& record : world.value()->trace().records()) {
        if (record.source == "alpha.GPIOA" && record.type == "gpio_input" &&
            record.time_ns == 5'000'000U) {
            gpio_input_high = std::find(record.fields.begin(), record.fields.end(),
                fil::sim::TraceField{"value", "1"}) != record.fields.end();
        }
        if (record.source == "vehicle/external" && record.type == "can_tx") { can_times.push_back(record.time_ns); }
    }
    EXPECT_TRUE(gpio_input_high);
    EXPECT_EQ(can_times, (std::vector<fil::sim::SimTimeNs>{5'000'000U, 7'000'000U, 9'000'000U}));

    const fil::mem::AccessContext write_context{fil::mem::AccessType::data_write, 0U};
    const fil::mem::AccessContext read_context{fil::mem::AccessType::data_read, 0U};
    ASSERT_TRUE(adc->write(0x30U, fil::mem::AccessSize::word, 2U << 6U, write_context).hasValue());
    ASSERT_TRUE(adc->write(0x08U, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context).hasValue());
    EXPECT_EQ(world.value()->eventLoop().runDueEvents(9'005'000U).events_executed, 1U);
    const auto adc_data = adc->read(0x40U, fil::mem::AccessSize::word, read_context);
    ASSERT_TRUE(adc_data.hasValue());
    EXPECT_EQ(adc_data.value(), 2048U);
}

struct TargetCase {
    const char* name;
    bool expectation_target;
    std::string_view expected_message;
};

const std::array<TargetCase, 2> stimulus_target_cases{{
    {"ExpectationBus", true, "expectation names undeclared CAN bus"},
    {"EventBus", false, "undeclared CAN bus 'missing'"},
}};

class StimulusTargetTest : public testing::TestWithParam<TargetCase> {};

TEST_P(StimulusTargetTest, ValidatesTargetsBeforeScheduling) {
    const auto target_case = GetParam();
    TempStimulusFiles files;
    auto world = fil::sim::World::load(files.network(files.writeBoard("alpha")));
    ASSERT_TRUE(world.hasValue());

    fil::sim::StimulusScript script;
    script.name = target_case.expectation_target ? "bad-expectation-target" : "bad-target";
    script.source_path = files.write("target.json", "{}");
    if (target_case.expectation_target) {
        script.events.push_back(fil::sim::StimulusEvent{
            1U, 0U, 1U, fil::sim::UsartStimulus{"alpha", "USART1", {}}
        });
        script.expect.push_back(fil::sim::CanExpectation{"missing", 1U, false, {}, 0U, 1U});
    } else {
        script.events.push_back(fil::sim::StimulusEvent{
            1U, 0U, 1U, fil::sim::CanStimulus{"missing", 0x123U, false, false, false, {1U}}
        });
    }
    const std::size_t pending_before = world.value()->eventLoop().pending();
    const auto result = fil::sim::scheduleStimulusScript(script, *world.value());
    ASSERT_FALSE(result.hasValue());
    EXPECT_NE(result.error().message.find(target_case.expected_message), std::string::npos);
    EXPECT_EQ(world.value()->eventLoop().pending(), pending_before);
}

INSTANTIATE_TEST_SUITE_P(StimulusTest, StimulusTargetTest,
    testing::ValuesIn(stimulus_target_cases), [](const testing::TestParamInfo<TargetCase>& info) {
        return std::string(info.param.name);
    });

TEST(ScriptedPeerTest, UartQueuesBytesAndReleasesDelayedResponses) {
    fil::devices::ScriptedUartPeer peer("console");
    const std::uint8_t initial[]{0x01U, 0x02U};
    ASSERT_TRUE(peer.queueReceive(initial).hasValue());
    EXPECT_EQ(peer.takeReceive(), (std::vector<std::uint8_t>{0x01U, 0x02U}));

    const std::uint8_t request[]{'P', 'I', 'N', 'G'};
    const std::uint8_t response[]{'P', 'O', 'N', 'G'};
    ASSERT_TRUE(peer.addResponse(request, response, 10U).hasValue());
    ASSERT_TRUE(peer.receive(request, 100U).hasValue());
    EXPECT_TRUE(peer.responsePending());
    EXPECT_EQ(peer.receiveAvailable(), 0U);

    ASSERT_TRUE(peer.advance(109U).hasValue());
    EXPECT_EQ(peer.receiveAvailable(), 0U);
    ASSERT_TRUE(peer.advance(110U).hasValue());
    EXPECT_FALSE(peer.responsePending());
    EXPECT_EQ(peer.takeReceive(), (std::vector<std::uint8_t>{'P', 'O', 'N', 'G'}));
    EXPECT_EQ(peer.transmitted(), (std::vector<std::uint8_t>{'P', 'I', 'N', 'G'}));

    fil::devices::ScriptedUartPeer tiny("tiny", 3U);
    const std::uint8_t overflow[]{1U, 2U, 3U, 4U};
    const auto rejected = tiny.queueReceive(overflow);
    ASSERT_FALSE(rejected.hasValue());
    EXPECT_NE(rejected.error().message.find("overflow"), std::string::npos);
}

TEST(ScriptedPeerTest, SpiQueuesMisoAndRejectsLengthMismatch) {
    fil::devices::ScriptedSpiPeer peer("sensor");
    const std::uint8_t miso[]{0x11U, 0x22U, 0x33U};
    ASSERT_TRUE(peer.queueMiso(miso).hasValue());

    const std::uint8_t first_mosi[]{0xaaU, 0xbbU};
    auto first = peer.transfer(first_mosi);
    ASSERT_TRUE(first.hasValue());
    EXPECT_EQ(first.value(), (std::vector<std::uint8_t>{0x11U, 0x22U}));
    EXPECT_EQ(peer.transmitted(), (std::vector<std::uint8_t>{0xaaU, 0xbbU}));

    const std::uint8_t script_mosi[]{0x01U};
    const std::uint8_t script_miso[]{0x99U};
    ASSERT_TRUE(peer.addResponse(script_mosi, script_miso).hasValue());
    auto scripted = peer.transfer(script_mosi);
    ASSERT_TRUE(scripted.hasValue());
    EXPECT_EQ(scripted.value(), (std::vector<std::uint8_t>{0x99U}));

    const std::uint8_t long_mosi[]{0x01U, 0x02U};
    const auto mismatch = peer.addResponse(long_mosi, script_miso);
    ASSERT_FALSE(mismatch.hasValue());
    EXPECT_NE(mismatch.error().message.find("length"), std::string::npos);

    const std::uint8_t too_many[]{0x01U, 0x02U, 0x03U, 0x04U};
    const auto starved = peer.transfer(too_many);
    ASSERT_FALSE(starved.hasValue());
    EXPECT_NE(starved.error().message.find("insufficient"), std::string::npos);
}

TEST(ScriptedPeerTest, I2cRegisterPointerScriptsAndNackAreDeterministic) {
    fil::devices::ScriptedI2cPeer peer(0x50U, "sensor");
    EXPECT_TRUE(peer.select(0x50U).hasValue());
    const auto nack = peer.select(0x51U);
    ASSERT_FALSE(nack.hasValue());
    EXPECT_NE(nack.error().message.find("NACK"), std::string::npos);

    peer.setRegister(0x10U, 0xaaU);
    const std::uint8_t write[]{0x10U, 0x01U, 0x02U};
    ASSERT_TRUE(peer.write(write).hasValue());
    EXPECT_EQ(peer.registerValue(0x10U), 0x01U);
    EXPECT_EQ(peer.registerValue(0x11U), 0x02U);

    ASSERT_TRUE(peer.write(std::span<const std::uint8_t>(write, 1U)).hasValue());
    auto registers = peer.read(2U);
    ASSERT_TRUE(registers.hasValue());
    EXPECT_EQ(registers.value(), (std::vector<std::uint8_t>{0x01U, 0x02U}));

    const std::uint8_t scripted_write[]{0x20U};
    const std::uint8_t scripted_read[]{0xdeU, 0xadU};
    ASSERT_TRUE(peer.addResponse(scripted_write, scripted_read).hasValue());
    ASSERT_TRUE(peer.write(scripted_write).hasValue());
    auto scripted = peer.read(2U);
    ASSERT_TRUE(scripted.hasValue());
    EXPECT_EQ(scripted.value(), (std::vector<std::uint8_t>{0xdeU, 0xadU}));

    const std::uint8_t short_write[]{0x21U};
    const std::uint8_t short_read[]{0x77U};
    ASSERT_TRUE(peer.addResponse(short_write, short_read).hasValue());
    ASSERT_TRUE(peer.write(short_write).hasValue());
    const auto insufficient = peer.read(2U);
    ASSERT_FALSE(insufficient.hasValue()) << "short scripts fail instead of over-reading";
    EXPECT_NE(insufficient.error().message.find("insufficient"), std::string::npos);
}

TEST(ScriptedPeerTest, CanPeerInjectsFramesAndScriptsResponses) {
    fil::sim::EventLoop loop;
    fil::devices::VirtualCanBus bus("peer-bus", 500'000U,
        fil::devices::VirtualCanBus::DeliveryMode::immediate);
    auto peer = fil::devices::ScriptedCanPeer::attach(bus, "peer");
    ASSERT_TRUE(peer.hasValue()) << peer.error().message;

    std::vector<fil::devices::CanFrame> collected;
    auto collector = bus.attach("collector", false,
        [&](const fil::devices::CanFrame& frame, const std::uint64_t) {
            collected.push_back(frame);
        });
    ASSERT_TRUE(collector.hasValue());

    fil::devices::CanFrame request;
    request.id = 0x100U;
    request.dlc = 1U;
    request.data[0] = 0x11U;
    ASSERT_TRUE(peer.value()->queueFrame(request).hasValue());
    ASSERT_TRUE(peer.value()->flush(loop.now()).hasValue());
    ASSERT_EQ(collected.size(), 1U);
    EXPECT_EQ(collected[0].id, 0x100U);
    ASSERT_EQ(peer.value()->sent().size(), 1U);

    fil::devices::CanFrame reply;
    reply.id = 0x101U;
    reply.dlc = 2U;
    reply.data[0] = 0x22U;
    reply.data[1] = 0x33U;
    const fil::devices::CanFrame replies[]{reply};
    ASSERT_TRUE(peer.value()->addResponse(request, replies).hasValue());
    ASSERT_TRUE(bus.send(collector.value(), request, 5U).hasValue());
    ASSERT_EQ(peer.value()->received().size(), 1U);
    EXPECT_EQ(peer.value()->pendingFrames(), 1U);
    ASSERT_TRUE(peer.value()->flush(6U).hasValue());
    ASSERT_EQ(collected.size(), 2U);
    EXPECT_EQ(collected[1].id, 0x101U);
    EXPECT_EQ(peer.value()->sent().size(), 2U);

    fil::devices::CanFrame invalid;
    invalid.extended = false;
    invalid.id = 0x800U; // exceeds the 11-bit standard identifier range
    const auto rejected = peer.value()->queueFrame(invalid);
    ASSERT_FALSE(rejected.hasValue());
    invalid.id = 0x100U;
    invalid.dlc = 9U; // classic CAN DLC 9-15 is legal and means 8 data bytes
    EXPECT_TRUE(peer.value()->queueFrame(invalid).hasValue());
    invalid.id = 0x800U; // exceeds the 11-bit standard identifier range
    const auto bad_script = peer.value()->addResponse(request, std::span<const fil::devices::CanFrame>(
        &invalid, 1U));
    EXPECT_FALSE(bad_script.hasValue());
}
} // namespace
