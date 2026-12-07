#include "fil/stm32g4/peripheral.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace {

constexpr fil::mem::AccessContext read_context{fil::mem::AccessType::data_read, 0};
constexpr fil::mem::AccessContext write_context{fil::mem::AccessType::data_write, 0};
constexpr auto word = fil::mem::AccessSize::word;
constexpr auto byte = fil::mem::AccessSize::byte;

std::uint32_t inputLevels(fil::stm32g4::GpioPeripheral& gpio) {
    return static_cast<std::uint32_t>(gpio.read(0x10U, word, read_context).value()) & 0xffffU;
}

// RM0440 §9.4.1-§9.4.5: pull selection, open-drain release and deterministic
// held-low behavior on an otherwise undriven pin.
TEST(GpioElectricalTest, PullOpenDrainAndHeldLowResolveDeterministically) {
    fil::stm32g4::GpioPeripheral gpio("GPIOC");
    ASSERT_TRUE(gpio.write(0x00U, word, 0U, write_context)); // all inputs
    ASSERT_TRUE(gpio.write(0x0cU, word, 1U << 0U, write_context)); // PUPDR pin0 pull-up
    EXPECT_EQ(inputLevels(gpio) & (1U << 0U), 1U << 0U);
    ASSERT_TRUE(gpio.write(0x0cU, word, 2U << 0U, write_context)); // pull-down
    EXPECT_EQ(inputLevels(gpio) & (1U << 0U), 0U);
    ASSERT_TRUE(gpio.write(0x0cU, word, 0U, write_context)); // no pull
    EXPECT_EQ(inputLevels(gpio) & (1U << 0U), 0U) << "unpulled input is held low";

    // Pin 1 as open-drain output with a pull-up.
    ASSERT_TRUE(gpio.write(0x00U, word, 1U << 2U, write_context));
    ASSERT_TRUE(gpio.write(0x04U, word, 1U << 1U, write_context)); // OTYPER open-drain
    ASSERT_TRUE(gpio.write(0x0cU, word, 1U << 2U, write_context)); // pull-up
    ASSERT_TRUE(gpio.write(0x18U, word, 1U << 1U, write_context)); // ODR high -> released
    EXPECT_EQ(inputLevels(gpio) & (1U << 1U), 1U << 1U)
        << "released open-drain output is pulled high";
    ASSERT_TRUE(gpio.write(0x28U, byte, 1U << 1U, write_context)); // ODR low -> pull low
    EXPECT_EQ(inputLevels(gpio) & (1U << 1U), 0U)
        << "open-drain low wins over the internal pull-up";

    ASSERT_TRUE(gpio.write(0x0cU, word, 0U, write_context));
    ASSERT_TRUE(gpio.write(0x18U, word, 1U << 1U, write_context)); // released, no pull
    EXPECT_EQ(inputLevels(gpio) & (1U << 1U), 0U)
        << "released open-drain without a pull is deterministically low";
}

// §9.1 rules 1-3: external push-pull wins over pulls, and a conflicting
// external driver is reported as contention exactly once per conflict.
TEST(GpioElectricalTest, ExternalDriveWinsAndContentionIsCountedOnce) {
    fil::stm32g4::GpioPeripheral gpio("GPIOC");
    ASSERT_TRUE(gpio.write(0x00U, word, 0U, write_context)); // all inputs
    ASSERT_TRUE(gpio.write(0x0cU, word, 1U << 4U, write_context)); // pin2 pull-up
    gpio.setInput(2, false);
    EXPECT_EQ(inputLevels(gpio) & (1U << 2U), 0U)
        << "external drive wins over an internal pull-up";
    EXPECT_EQ(gpio.contentionCount(2U), 0U)
        << "an input-mode pin has no internal driver to contend";
    gpio.releaseInput(2);
    EXPECT_EQ(inputLevels(gpio) & (1U << 2U), 1U << 2U);

    ASSERT_TRUE(gpio.write(0x00U, word, 1U << 6U, write_context)); // pin3 output
    ASSERT_TRUE(gpio.write(0x18U, word, 1U << 3U, write_context)); // drive high
    EXPECT_EQ(inputLevels(gpio) & (1U << 3U), 1U << 3U);
    gpio.setInput(3, false);
    EXPECT_EQ(inputLevels(gpio) & (1U << 3U), 0U);
    EXPECT_EQ(gpio.contentionCount(3U), 1U);
    gpio.setInput(3, false);
    EXPECT_EQ(gpio.contentionCount(3U), 1U) << "a steady conflict is not recounted";
    gpio.setInput(3, true);
    EXPECT_EQ(gpio.contentionCount(3U), 1U) << "matching levels are not contention";
    gpio.setInput(3, false);
    EXPECT_EQ(gpio.contentionCount(3U), 2U) << "a new conflict is counted";
    EXPECT_EQ(gpio.contentionCount(), 2U);
    gpio.releaseInput(3);
    EXPECT_EQ(inputLevels(gpio) & (1U << 3U), 1U << 3U);
}

// §9.1 rule 4: unbonded pins read zero and do not report electrical events.
TEST(GpioElectricalTest, UnbondedPinsReadZeroAndIgnoreWrites) {
    fil::stm32g4::GpioPeripheral gpio("GPIOC");
    ASSERT_TRUE(gpio.write(0x00U, word, 0U, write_context)); // all inputs
    ASSERT_TRUE(gpio.write(0x0cU, word, 1U << 8U, write_context)); // pin4 pull-up
    std::vector<bool> edges;
    gpio.setEdgeCallback([&](const std::uint32_t pin, const bool high, const fil::sim::SimTimeNs) {
        if (pin == 4U) edges.push_back(high);
    });
    EXPECT_EQ(inputLevels(gpio) & (1U << 4U), 1U << 4U);
    edges.clear();
    gpio.setBonded(4, false);
    EXPECT_EQ(inputLevels(gpio) & (1U << 4U), 0U);
    EXPECT_TRUE(edges.empty()) << "an unbonded pin suppresses edge reporting";
    gpio.setInput(4, true);
    EXPECT_EQ(inputLevels(gpio) & (1U << 4U), 0U)
        << "an unbonded pin ignores external drive";
    EXPECT_TRUE(edges.empty()) << "an unbonded pin reports no edge";
    gpio.setBonded(4, true);
    EXPECT_EQ(inputLevels(gpio) & (1U << 4U), 1U << 4U)
        << "bonding restores the already-driven external level";
    EXPECT_EQ(edges, (std::vector<bool>{true}));
}

// §9.2: AFR selects one peripheral signal, disconnecting the previous one,
// and only a real resolved level change is reported.
TEST(GpioElectricalTest, AlternateFunctionRoutingSelectsOneSignalPerAfr) {
    fil::stm32g4::GpioPeripheral gpio("GPIOC");
    ASSERT_TRUE(gpio.write(0x00U, word, 2U << 12U, write_context)); // pin6 alternate
    ASSERT_TRUE(gpio.write(0x20U, word, 7U << 24U, write_context)); // AFR[0] pin6 = AF7

    bool usart_level = true;
    std::vector<bool> usart_samples;
    gpio.attachAlternateFunction(6U, 7U, fil::stm32g4::GpioAfSignal{
        [&](const fil::sim::SimTimeNs) { return std::optional<bool>{usart_level}; },
        [&](const bool high, const fil::sim::SimTimeNs) { usart_samples.push_back(high); },
    });
    ASSERT_TRUE(gpio.activeAlternateFunction(6U).has_value());
    EXPECT_EQ(*gpio.activeAlternateFunction(6U), 7U);
    EXPECT_EQ(inputLevels(gpio) & (1U << 6U), 1U << 6U)
        << "the selected AF signal drives the pin";
    ASSERT_FALSE(usart_samples.empty());
    EXPECT_TRUE(usart_samples.back());

    gpio.clearTransitions();
    usart_level = true;
    gpio.refreshPin(6U);
    EXPECT_TRUE(gpio.transitions().empty()) << "unchanged AF level emits no transition";

    // Switch to AF8, which has no signal yet: the AF7 signal is disconnected.
    ASSERT_TRUE(gpio.write(0x23U, byte, 8U, write_context)); // AFR[0].AFR6 = 8
    EXPECT_FALSE(gpio.activeAlternateFunction(6U).has_value());
    usart_level = false;
    gpio.refreshPin(6U);
    EXPECT_TRUE(usart_samples.size() == 1U)
        << "a disconnected signal no longer samples the pin";

    bool timer_level = false;
    std::vector<bool> timer_samples;
    gpio.attachAlternateFunction(6U, 8U, fil::stm32g4::GpioAfSignal{
        [&](const fil::sim::SimTimeNs) { return std::optional<bool>{timer_level}; },
        [&](const bool high, const fil::sim::SimTimeNs) { timer_samples.push_back(high); },
    });
    ASSERT_TRUE(gpio.activeAlternateFunction(6U).has_value());
    EXPECT_EQ(*gpio.activeAlternateFunction(6U), 8U);
    EXPECT_EQ(inputLevels(gpio) & (1U << 6U), 0U);
    ASSERT_FALSE(timer_samples.empty());
    EXPECT_FALSE(timer_samples.back());

    gpio.clearTransitions();
    timer_level = true;
    gpio.refreshAllPins();
    EXPECT_EQ(inputLevels(gpio) & (1U << 6U), 1U << 6U);
    ASSERT_EQ(gpio.transitions().size(), 1U);
    EXPECT_EQ(gpio.transitions().front().pin, 6U);
    EXPECT_TRUE(gpio.transitions().front().high);
    ASSERT_FALSE(timer_samples.empty());
    EXPECT_TRUE(timer_samples.back());

    // Changing AFR again disconnects the timer signal even though it is attached.
    ASSERT_TRUE(gpio.write(0x20U, word, 9U << 24U, write_context));
    EXPECT_FALSE(gpio.activeAlternateFunction(6U).has_value());
    gpio.clearTransitions();
    timer_level = false;
    gpio.refreshPin(6U);
    EXPECT_TRUE(gpio.transitions().empty());
    EXPECT_EQ(timer_samples.size(), 2U);
}

// §9.1 rule 2: the AF output still honors the open-drain output type.
TEST(GpioElectricalTest, AlternateFunctionOpenDrainOnlyPullsLow) {
    fil::stm32g4::GpioPeripheral gpio("GPIOC");
    ASSERT_TRUE(gpio.write(0x00U, word, 2U << 10U, write_context)); // pin5 alternate
    ASSERT_TRUE(gpio.write(0x20U, word, 2U << 20U, write_context)); // AFR[0] pin5 = AF2
    ASSERT_TRUE(gpio.write(0x04U, word, 1U << 5U, write_context)); // open-drain
    ASSERT_TRUE(gpio.write(0x0cU, word, 1U << 10U, write_context)); // pull-up
    bool level = true;
    gpio.attachAlternateFunction(5U, 2U, fil::stm32g4::GpioAfSignal{
        [&](const fil::sim::SimTimeNs) { return std::optional<bool>{level}; },
        {},
    });
    ASSERT_EQ(gpio.activeAlternateFunction(5U).value_or(0xffU), 2U);
    EXPECT_EQ(inputLevels(gpio) & (1U << 5U), 1U << 5U)
        << "open-drain AF high is released and pulled up";
    level = false;
    gpio.refreshPin(5U);
    EXPECT_EQ(inputLevels(gpio) & (1U << 5U), 0U)
        << "open-drain AF low overrides the pull-up";
}

// §9.4.1/§9.4.3/§9.4.4: port-specific reset values and OTYPER reserved bits.
TEST(GpioElectricalTest, ResetElectricalStateAndOtyperMask) {
    fil::stm32g4::GpioPeripheral port_a("GPIOA"), port_b("GPIOB"), port_c("GPIOC");
    EXPECT_EQ(port_a.read(0x08U, word, read_context).value(), 0x0c000000U);
    EXPECT_EQ(port_a.read(0x0cU, word, read_context).value(), 0x64000000U);
    EXPECT_EQ(port_b.read(0x0cU, word, read_context).value(), 0x00000100U);
    EXPECT_EQ(port_c.read(0x08U, word, read_context).value(), 0U);
    EXPECT_EQ(port_c.read(0x0cU, word, read_context).value(), 0U);

    ASSERT_TRUE(port_c.write(0x04U, word, 0xffffffffU, write_context));
    EXPECT_EQ(port_c.read(0x04U, word, read_context).value(), 0x0000ffffU)
        << "OTYPER bits 31:16 are reserved and read zero";
    port_a.reset();
    EXPECT_EQ(port_a.read(0x08U, word, read_context).value(), 0x0c000000U);
}

// §9.3.5: analog mode disconnects the digital input path.
TEST(GpioElectricalTest, AnalogModeIgnoresExternalDigitalDrive) {
    fil::stm32g4::GpioPeripheral gpio("GPIOC");
    ASSERT_TRUE(gpio.write(0x00U, word, 3U << 2U, write_context)); // pin1 analog
    gpio.setInput(1, true);
    EXPECT_EQ(inputLevels(gpio) & (1U << 1U), 0U)
        << "IDR reads zero in analog mode even with an external drive";
    EXPECT_EQ(gpio.contentionCount(1U), 0U);
}

} // namespace
