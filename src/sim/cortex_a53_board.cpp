#include "fil/sim/cortex_a53_board.hpp"

#include <string>

namespace fil::sim {
cpu::A64Stop CortexA53Board::run(const ExecutionOptions<std::uint64_t>& options) {
    const auto exclusive = events.useExclusiveExecution();
    const ExecutionWindow window(events, options);
    const auto start = cpu.instructions;
    const bool batch = options.canBatch();
    const auto source = std::string(cpu::aProfile(cpu.system.profile).name);
    constexpr auto frequency = cortexa::Devices::timer_frequency;
    auto state = cpu::A64Stop::running;
    while (state == cpu::A64Stop::running && window.remaining(cpu.instructions - start) && !window.expired()) {
        if (options.debugStop(cpu.regs.pc)) { break; }
        const auto now = events.now();
        const auto horizon = window.horizon();
        if (horizon && *horizon <= now) {
            advanceEvents(events, 0);
            continue;
        }
        const auto credit = clock_.before(frequency, now, horizon);
        const auto ticks = cpu.devices.ticks();
        cpu.devices.wait_limit = saturatingAdd(ticks, std::max<std::uint64_t>(1, credit));
        // Each instruction consumes one counter tick. WFI can consume the rest
        // of the slice, but cannot pass an event or the caller's deadline.
        const auto slice = std::min<std::uint64_t>(
            options.trace_instructions || options.stop_address || !options.breakpoints.empty() ? 1 : 4096,
            std::max<std::uint64_t>(1, credit));
        const auto pc = cpu.regs.pc;
        const auto before = cpu.instructions;
        do {
            const auto left =
                std::min(window.remaining(cpu.instructions - start), slice - (cpu.devices.ticks() - ticks));
            state = cpu.step(batch ? static_cast<unsigned>(std::min<std::uint64_t>(64, left)) : 1);
        } while (state == cpu::A64Stop::running && cpu.devices.ticks() - ticks < slice &&
                 window.remaining(cpu.instructions - start));
        if (options.profile) profile_.record(pc, cpu.instructions - before);
        cpu.devices.wait_limit = ~std::uint64_t{0};
        if (options.trace_instructions) { window.instruction(trace, source, pc, cpu.opcode); }
        const auto elapsed = clock_.account(cpu.devices.ticks() - ticks, frequency);
        advanceEvents(events, elapsed);
    }
    return state;
}
} // namespace fil::sim
