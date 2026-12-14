#include "gui/thumb_disasm.hpp"

#include "fil/cortexm/system_control.hpp"
#include "fil/cpu/decoder.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <string_view>

namespace {
using fil::gui::DisasmCategory;

TEST(ThumbDisasmTest, FormatsCommonThumb16And32Encodings) {
    struct Case {
        std::uint32_t address;
        std::uint16_t first;
        std::uint16_t second;
        bool wide;
        std::string_view mnemonic;
        std::string_view operands;
        DisasmCategory category;
    };
    constexpr std::array<Case, 7> cases{{
        {0x0800017eU, 0xbf30U, 0x0000U, false, "wfi", "", DisasmCategory::system},
        {0x0800017aU, 0x2207U, 0x0000U, false, "movs", "r2, #7", DisasmCategory::alu},
        {0x08000180U, 0xe7fdU, 0x0000U, false, "b", "0x0800017e", DisasmCategory::branch},
        {0x08000100U, 0xb530U, 0x0000U, false, "push", "{r4, r5, lr}", DisasmCategory::memory},
        {0x08000102U, 0xbd30U, 0x0000U, false, "pop", "{r4, r5, pc}", DisasmCategory::memory},
        {0x08000172U, 0xf04fU, 0x23e0U, true, "mov", "r3, #0xe000e000", DisasmCategory::alu},
        {0x0800016eU, 0xf8c3U, 0x2418U, true, "str", "r2, [r3, #0x418]", DisasmCategory::memory},
    }};
    for (const auto& c : cases) {
        const auto decoded = c.wide ? fil::cpu::decode32(c.first, c.second) : fil::cpu::decode16(c.first);
        ASSERT_TRUE(decoded.has_value()) << c.mnemonic;
        const auto line = fil::gui::formatInstruction(c.address, c.first, c.second, c.wide, decoded, nullptr, nullptr);
        EXPECT_EQ(line.mnemonic, c.mnemonic);
        EXPECT_EQ(line.operands, c.operands);
        EXPECT_EQ(line.category, c.category);
        EXPECT_EQ(line.width, c.wide ? 4U : 2U);
    }
}

TEST(ThumbDisasmTest, FormatsExceptionsIrqsExcReturnAndFaultFlags) {
    EXPECT_EQ(fil::gui::formatExceptionName(0U), "Thread");
    EXPECT_EQ(fil::gui::formatExceptionName(3U), "HardFault");
    EXPECT_EQ(fil::gui::formatExceptionName(15U), "SysTick");
    EXPECT_EQ(fil::gui::formatExceptionName(16U + 21U), "FDCAN1_IT0 (#21)");
    EXPECT_EQ(fil::gui::formatExceptionName(16U + 18U), "ADC1_2 (#18)");
    EXPECT_EQ(fil::gui::formatExceptionName(16U + 200U), "IRQ 200");

    EXPECT_EQ(fil::gui::describeExcReturn(0xfffffff9U), "EXC_RETURN → Thread / MSP");
    EXPECT_EQ(fil::gui::describeExcReturn(0xffffffedU), "EXC_RETURN → Thread / PSP+FP");
    EXPECT_TRUE(fil::gui::describeExcReturn(0x08000101U).empty());

    using Sc = fil::cortexm::SystemControl;
    EXPECT_TRUE(fil::gui::formatCfsrFlags(0U).empty());
    EXPECT_EQ(fil::gui::formatCfsrFlags(Sc::cfsr_undefinstr | Sc::cfsr_divbyzero), "UNDEFINSTR DIVBYZERO");
    EXPECT_EQ(fil::gui::formatHfsrFlags(Sc::hfsr_forced), "FORCED");
    EXPECT_EQ(fil::gui::formatItState(0x14U), "ite ne");
    EXPECT_EQ(fil::gui::formatItState(0x1aU), "itte ne");
    EXPECT_TRUE(fil::gui::formatItState(0x00U).empty());
}

} // namespace
