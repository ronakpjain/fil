#include "fil/stm32g4/peripheral.hpp"

#include <cstdint>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t dr = 0x00U, idr = 0x04U, cr = 0x08U;
constexpr std::uint32_t init_register = 0x10U, pol_register = 0x14U;
constexpr std::uint32_t cr_reset = 1U << 0U;

void updateCrc(std::uint32_t& crc, const std::uint32_t polynomial,
               const std::uint32_t data_word, const std::uint32_t byte_count) noexcept {
    // RM0440 §16.3.3: DR subword accesses are right-aligned; feed supplied bytes MSB first.
    for (std::uint32_t i = 0U; i < byte_count; ++i) {
        crc ^= ((data_word >> ((byte_count - 1U - i) * 8U)) & 0xffU) << 24U;
        for (std::uint32_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x80000000U) != 0U ? (crc << 1U) ^ polynomial : (crc << 1U);
        }
    }
}

} // namespace

CrcPeripheral::CrcPeripheral(sim::EventLoop* const event_loop, sim::TraceRecorder* const trace)
    : RegisterPeripheral("CRC", 0x18U, event_loop, trace) {
    setResetValue(init_register, 0xffffffffU);
    setResetValue(pol_register, 0x04c11db7U);
    reset();
}

std::uint32_t CrcPeripheral::loadRegister(const std::uint32_t word_offset, const mem::AccessContext&) {
    if (word_offset == dr) return crc_; // REV_OUT is outside this simplified model.
    return word_offset == idr ? (registerValue(idr) & 0xffU) : registerValue(word_offset);
}

void CrcPeripheral::storeRegister(const std::uint32_t word_offset, std::uint32_t,
                                  const std::uint32_t value, const std::uint32_t write_mask,
                                  const mem::AccessContext&) {
    switch (word_offset) {
    case dr:
        updateCrc(crc_, poly_, value, write_mask == 0xffU ? 1U : write_mask == 0xffffU ? 2U : 4U);
        break;
    case idr: setRegister(idr, value & 0xffU); break;
    case cr: if ((value & write_mask & cr_reset) != 0U) crc_ = init_; break;
    case init_register: init_ = crc_ = value; break;
    case pol_register: poly_ = value; break;
    default: break;
    }
}

void CrcPeripheral::onReset() {
    init_ = registerValue(init_register);
    poly_ = registerValue(pol_register);
    crc_ = init_;
}

void CrcPeripheral::update(const std::uint32_t data_word) { updateCrc(crc_, poly_, data_word, 4U); }

} // namespace fil::stm32g4
