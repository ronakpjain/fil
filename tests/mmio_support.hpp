#pragma once

#include "fil/mem/address.hpp"
#include "fil/sim/event_loop.hpp"

#include <gtest/gtest.h>
#include <cstdint>
#include <initializer_list>

namespace fil::test {
/** Check both sides of an exact peripheral deadline without running past an early event. */
inline testing::AssertionResult singleEventAt(sim::EventLoop& loop, sim::SimTimeNs deadline) {
    if (deadline == 0U) return testing::AssertionFailure() << "no preceding tick for a zero deadline";
    const auto early = loop.runDueEvents(deadline - 1U).events_executed;
    if (early != 0U) return testing::AssertionFailure() << early << " events before " << deadline << " ns";
    const auto due = loop.runDueEvents(deadline).events_executed;
    if (due != 1U) return testing::AssertionFailure() << due << " events at " << deadline << " ns, expected one";
    return testing::AssertionSuccess();
}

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
