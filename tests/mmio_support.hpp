#pragma once

#include "fil/mem/address.hpp"

#include <gtest/gtest.h>
#include <cstdint>
#include <initializer_list>

namespace fil::test {
struct WordWrite {
    std::uint32_t offset;
    std::uint32_t value;
};

/** Apply a register setup in order, stopping at the first failed write. */
template <typename Device>
testing::AssertionResult writeWords(Device& device, std::initializer_list<WordWrite> writes,
                                    mem::AccessContext context = {mem::AccessType::data_write, 0}) {
    for (const auto& [offset, value] : writes) {
        if (!device.write(offset, mem::AccessSize::word, value, context))
            return testing::AssertionFailure() << "register write failed: offset " << offset << ", value " << value;
    }
    return testing::AssertionSuccess();
}
} // namespace fil::test
