#pragma once

#include <array>
#include <cstdint>
#include <string_view>

namespace fil::stm32g4::detail {

struct AdcTriggerRoute {
    std::string_view source;
    unsigned signal;
    // Regular ADC12, regular ADC345, injected ADC12, injected ADC345.
    std::array<std::int8_t, 4> selectors;
};

constexpr std::int8_t no_adc_route = -1;

// STM32G474 ADC_CFGR.EXTSEL and ADC_JSQR.JEXTSEL trigger selections.
// Timer signal 0 is TRGO, 1–6 are CC events, 7 is TRGO2.
// HRTIM signals are numbered from 1 and EXTI signals are line numbers.
constexpr auto adc_trigger_routes = std::to_array<AdcTriggerRoute>({
    {"TIM1", 0, {9, 9, 0, 0}},
    {"TIM1", 1, {0, -1, -1, -1}},
    {"TIM1", 2, {1, -1, -1, -1}},
    {"TIM1", 3, {2, 2, -1, 11}},
    {"TIM1", 4, {-1, -1, 1, 1}},
    {"TIM1", 7, {10, 10, 8, 8}},
    {"TIM2", 0, {11, 11, 2, 2}},
    {"TIM2", 1, {-1, 15, 3, -1}},
    {"TIM2", 2, {3, -1, -1, -1}},
    {"TIM2", 3, {-1, 1, -1, -1}},
    {"TIM3", 0, {4, 4, 12, 12}},
    {"TIM3", 1, {-1, 0, 13, -1}},
    {"TIM3", 3, {-1, -1, 11, -1}},
    {"TIM3", 4, {15, -1, 4, -1}},
    {"TIM4", 0, {12, 12, 5, 5}},
    {"TIM4", 1, {-1, 6, -1, -1}},
    {"TIM4", 3, {-1, -1, -1, 4}},
    {"TIM4", 4, {5, -1, -1, 6}},
    {"TIM6", 0, {13, 13, 14, 14}},
    {"TIM7", 0, {30, 30, 30, 30}},
    {"TIM8", 0, {7, 7, 9, 9}},
    {"TIM8", 1, {-1, 3, -1, -1}},
    {"TIM8", 2, {-1, -1, -1, 3}},
    {"TIM8", 4, {-1, -1, 7, 7}},
    {"TIM8", 7, {8, 8, 10, 10}},
    {"TIM15", 0, {14, 14, 15, 15}},
    {"TIM16", 1, {-1, -1, 27, -1}},
    {"TIM20", 0, {16, 16, 16, 16}},
    {"TIM20", 1, {18, 18, -1, -1}},
    {"TIM20", 2, {19, -1, -1, 18}},
    {"TIM20", 3, {20, -1, -1, -1}},
    {"TIM20", 4, {-1, -1, 18, -1}},
    {"TIM20", 7, {17, 17, 17, 17}},
    {"HRTIM1", 1, {21, 21, -1, 27}},
    {"HRTIM1", 2, {-1, 19, 19, 19}},
    {"HRTIM1", 3, {22, 22, -1, 28}},
    {"HRTIM1", 4, {-1, 20, 20, 20}},
    {"HRTIM1", 5, {23, 23, 21, 21}},
    {"HRTIM1", 6, {24, 24, 22, 22}},
    {"HRTIM1", 7, {25, 25, 23, 23}},
    {"HRTIM1", 8, {26, 26, 24, 24}},
    {"HRTIM1", 9, {27, 27, 25, 25}},
    {"HRTIM1", 10, {28, 28, 26, 26}},
    {"EXTI", 2, {-1, 5, -1, -1}},
    {"EXTI", 3, {-1, -1, -1, 13}},
    {"EXTI", 11, {6, -1, -1, -1}},
    {"EXTI", 15, {-1, -1, 6, -1}},
});

} // namespace fil::stm32g4::detail
