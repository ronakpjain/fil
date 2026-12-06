#pragma once

#include <array>
#include <cstdint>
#include <string_view>

namespace fil::stm32g4::detail {

struct AlternatePin {
    char port;
    std::uint8_t pin;
    std::uint8_t af;
};

enum class TimerPinSignal { channel, complementary, external_trigger, break_input };

struct TimerPinRoute {
    AlternatePin pin;
    std::string_view timer;
    unsigned channel;
    TimerPinSignal signal{TimerPinSignal::channel};
};

// STM32G474 LQFP64 alternate-function table. Channels are numbered from 1.
constexpr auto timer_pin_routes = std::to_array<TimerPinRoute>({
    {{'A', 8, 6}, "TIM1", 1}, {{'C', 0, 2}, "TIM1", 1},
    {{'A', 9, 6}, "TIM1", 2}, {{'C', 1, 2}, "TIM1", 2},
    {{'A', 10, 6}, "TIM1", 3}, {{'C', 2, 2}, "TIM1", 3},
    {{'A', 11, 11}, "TIM1", 4}, {{'C', 3, 2}, "TIM1", 4},
    {{'A', 7, 6}, "TIM1", 1, TimerPinSignal::complementary},
    {{'A', 11, 6}, "TIM1", 1, TimerPinSignal::complementary},
    {{'B', 13, 6}, "TIM1", 1, TimerPinSignal::complementary},
    {{'C', 13, 4}, "TIM1", 1, TimerPinSignal::complementary},
    {{'A', 12, 6}, "TIM1", 2, TimerPinSignal::complementary},
    {{'B', 0, 6}, "TIM1", 2, TimerPinSignal::complementary},
    {{'B', 14, 6}, "TIM1", 2, TimerPinSignal::complementary},
    {{'B', 1, 6}, "TIM1", 3, TimerPinSignal::complementary},
    {{'B', 9, 12}, "TIM1", 3, TimerPinSignal::complementary},
    {{'B', 15, 4}, "TIM1", 3, TimerPinSignal::complementary},
    {{'F', 0, 6}, "TIM1", 3, TimerPinSignal::complementary},
    {{'C', 5, 6}, "TIM1", 4, TimerPinSignal::complementary},
    {{'A', 12, 11}, "TIM1", 0, TimerPinSignal::external_trigger},
    {{'C', 4, 2}, "TIM1", 0, TimerPinSignal::external_trigger},
    {{'A', 6, 6}, "TIM1", 0, TimerPinSignal::break_input},
    {{'A', 14, 6}, "TIM1", 0, TimerPinSignal::break_input},
    {{'A', 15, 9}, "TIM1", 0, TimerPinSignal::break_input},
    {{'B', 8, 12}, "TIM1", 0, TimerPinSignal::break_input},
    {{'B', 10, 12}, "TIM1", 0, TimerPinSignal::break_input},
    {{'B', 12, 6}, "TIM1", 0, TimerPinSignal::break_input},
    {{'C', 13, 2}, "TIM1", 0, TimerPinSignal::break_input},

    {{'A', 0, 1}, "TIM2", 1}, {{'A', 5, 1}, "TIM2", 1}, {{'A', 15, 1}, "TIM2", 1},
    {{'A', 1, 1}, "TIM2", 2}, {{'B', 3, 1}, "TIM2", 2},
    {{'A', 2, 1}, "TIM2", 3}, {{'A', 9, 10}, "TIM2", 3}, {{'B', 10, 1}, "TIM2", 3},
    {{'A', 3, 1}, "TIM2", 4}, {{'A', 10, 10}, "TIM2", 4}, {{'B', 11, 1}, "TIM2", 4},
    {{'A', 0, 14}, "TIM2", 0, TimerPinSignal::external_trigger},
    {{'A', 5, 2}, "TIM2", 0, TimerPinSignal::external_trigger},
    {{'A', 15, 14}, "TIM2", 0, TimerPinSignal::external_trigger},

    {{'A', 6, 2}, "TIM3", 1}, {{'B', 4, 2}, "TIM3", 1}, {{'C', 6, 2}, "TIM3", 1},
    {{'A', 4, 2}, "TIM3", 2}, {{'A', 7, 2}, "TIM3", 2}, {{'B', 5, 2}, "TIM3", 2},
    {{'C', 7, 2}, "TIM3", 2}, {{'B', 0, 2}, "TIM3", 3}, {{'C', 8, 2}, "TIM3", 3},
    {{'B', 1, 2}, "TIM3", 4}, {{'B', 7, 10}, "TIM3", 4}, {{'C', 9, 2}, "TIM3", 4},
    {{'B', 3, 10}, "TIM3", 0, TimerPinSignal::external_trigger},
    {{'D', 2, 2}, "TIM3", 0, TimerPinSignal::external_trigger},

    {{'A', 11, 10}, "TIM4", 1}, {{'B', 6, 2}, "TIM4", 1},
    {{'A', 12, 10}, "TIM4", 2}, {{'B', 7, 2}, "TIM4", 2},
    {{'A', 13, 10}, "TIM4", 3}, {{'B', 8, 2}, "TIM4", 3},
    {{'B', 9, 2}, "TIM4", 4},
    {{'A', 8, 10}, "TIM4", 0, TimerPinSignal::external_trigger},
    {{'B', 3, 2}, "TIM4", 0, TimerPinSignal::external_trigger},

    {{'A', 0, 2}, "TIM5", 1}, {{'B', 2, 2}, "TIM5", 1},
    {{'A', 1, 2}, "TIM5", 2}, {{'C', 12, 1}, "TIM5", 2},
    {{'A', 2, 2}, "TIM5", 3}, {{'A', 3, 2}, "TIM5", 4},
    {{'B', 12, 2}, "TIM5", 0, TimerPinSignal::external_trigger},

    {{'A', 15, 2}, "TIM8", 1}, {{'B', 6, 5}, "TIM8", 1}, {{'C', 6, 4}, "TIM8", 1},
    {{'A', 14, 5}, "TIM8", 2}, {{'B', 8, 10}, "TIM8", 2}, {{'C', 7, 4}, "TIM8", 2},
    {{'B', 9, 10}, "TIM8", 3}, {{'C', 8, 4}, "TIM8", 3}, {{'C', 9, 4}, "TIM8", 4},
    {{'A', 7, 4}, "TIM8", 1, TimerPinSignal::complementary},
    {{'B', 3, 4}, "TIM8", 1, TimerPinSignal::complementary},
    {{'C', 10, 4}, "TIM8", 1, TimerPinSignal::complementary},
    {{'B', 0, 4}, "TIM8", 2, TimerPinSignal::complementary},
    {{'B', 4, 4}, "TIM8", 2, TimerPinSignal::complementary},
    {{'C', 11, 4}, "TIM8", 2, TimerPinSignal::complementary},
    {{'B', 1, 4}, "TIM8", 3, TimerPinSignal::complementary},
    {{'B', 5, 3}, "TIM8", 3, TimerPinSignal::complementary},
    {{'C', 12, 4}, "TIM8", 3, TimerPinSignal::complementary},
    {{'C', 13, 6}, "TIM8", 4, TimerPinSignal::complementary},
    {{'A', 0, 10}, "TIM8", 0, TimerPinSignal::external_trigger},
    {{'B', 6, 6}, "TIM8", 0, TimerPinSignal::external_trigger},
    {{'A', 0, 9}, "TIM8", 0, TimerPinSignal::break_input},
    {{'A', 6, 4}, "TIM8", 0, TimerPinSignal::break_input},
    {{'A', 10, 11}, "TIM8", 0, TimerPinSignal::break_input},
    {{'B', 7, 5}, "TIM8", 0, TimerPinSignal::break_input},
    {{'D', 2, 4}, "TIM8", 0, TimerPinSignal::break_input},

    {{'A', 2, 9}, "TIM15", 1}, {{'B', 14, 1}, "TIM15", 1},
    {{'A', 3, 9}, "TIM15", 2}, {{'B', 15, 1}, "TIM15", 2},
    {{'A', 1, 9}, "TIM15", 1, TimerPinSignal::complementary},
    {{'B', 15, 2}, "TIM15", 1, TimerPinSignal::complementary},
    {{'A', 9, 9}, "TIM15", 0, TimerPinSignal::break_input},
    {{'C', 5, 2}, "TIM15", 0, TimerPinSignal::break_input},
    {{'A', 6, 1}, "TIM16", 1}, {{'A', 12, 1}, "TIM16", 1},
    {{'B', 4, 1}, "TIM16", 1}, {{'B', 8, 1}, "TIM16", 1},
    {{'A', 13, 1}, "TIM16", 1, TimerPinSignal::complementary},
    {{'B', 6, 1}, "TIM16", 1, TimerPinSignal::complementary},
    {{'B', 5, 1}, "TIM16", 0, TimerPinSignal::break_input},
    {{'A', 7, 1}, "TIM17", 1}, {{'B', 5, 10}, "TIM17", 1}, {{'B', 9, 1}, "TIM17", 1},
    {{'B', 7, 1}, "TIM17", 1, TimerPinSignal::complementary},
    {{'A', 10, 1}, "TIM17", 0, TimerPinSignal::break_input},
    {{'B', 4, 10}, "TIM17", 0, TimerPinSignal::break_input},
    {{'B', 2, 3}, "TIM20", 1}, {{'C', 2, 6}, "TIM20", 2}, {{'C', 8, 6}, "TIM20", 3},
});

// HRTIM timing units A through F, two outputs each.
constexpr std::array<std::array<AlternatePin, 2>, 6> hrtim_pins{{
    {{{'A', 8, 13}, {'A', 9, 13}}},
    {{{'A', 10, 13}, {'A', 11, 13}}},
    {{{'B', 12, 13}, {'B', 13, 13}}},
    {{{'B', 14, 13}, {'B', 15, 13}}},
    {{{'C', 8, 3}, {'C', 9, 3}}},
    {{{'C', 6, 13}, {'C', 7, 13}}},
}};

enum class UsartPinSignal { tx, rx, cts, rts };

struct UsartPinRoute {
    AlternatePin pin;
    unsigned instance;
    UsartPinSignal signal;
};

constexpr auto usart_pin_routes = std::to_array<UsartPinRoute>({
    {{'A', 9, 7}, 1, UsartPinSignal::tx}, {{'B', 6, 7}, 1, UsartPinSignal::tx},
    {{'C', 4, 7}, 1, UsartPinSignal::tx}, {{'A', 10, 7}, 1, UsartPinSignal::rx},
    {{'B', 7, 7}, 1, UsartPinSignal::rx}, {{'C', 5, 7}, 1, UsartPinSignal::rx},
    {{'A', 11, 7}, 1, UsartPinSignal::cts}, {{'A', 12, 7}, 1, UsartPinSignal::rts},
    {{'A', 2, 7}, 2, UsartPinSignal::tx}, {{'A', 14, 7}, 2, UsartPinSignal::tx},
    {{'B', 3, 7}, 2, UsartPinSignal::tx}, {{'A', 3, 7}, 2, UsartPinSignal::rx},
    {{'A', 15, 7}, 2, UsartPinSignal::rx}, {{'B', 4, 7}, 2, UsartPinSignal::rx},
    {{'A', 0, 7}, 2, UsartPinSignal::cts}, {{'A', 1, 7}, 2, UsartPinSignal::rts},
    {{'B', 10, 7}, 3, UsartPinSignal::tx}, {{'B', 9, 7}, 3, UsartPinSignal::tx},
    {{'C', 10, 7}, 3, UsartPinSignal::tx}, {{'B', 11, 7}, 3, UsartPinSignal::rx},
    {{'B', 8, 7}, 3, UsartPinSignal::rx}, {{'C', 11, 7}, 3, UsartPinSignal::rx},
    {{'A', 13, 7}, 3, UsartPinSignal::cts}, {{'B', 13, 7}, 3, UsartPinSignal::cts},
    {{'B', 14, 7}, 3, UsartPinSignal::rts},
});

} // namespace fil::stm32g4::detail
