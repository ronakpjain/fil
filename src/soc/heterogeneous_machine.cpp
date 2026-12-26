#include "fil/soc/heterogeneous_machine.hpp"

#include "fil/cortexm/exceptions.hpp"

#include <algorithm>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace fil::soc {
namespace {
class CoreSlot {
public:
    enum class State : std::uint8_t {
        running,
        stopped,
        fault
    };

    explicit CoreSlot(const cpu::CoreConfig config)
        : config(config) {}

    void bindAArch64(std::span<std::uint8_t> memory) {
        a_core = std::make_unique<cpu::CortexA53>(memory);
        a_core->system.profile = config.a_profile;
    }

    void bindCortexM(std::span<std::uint8_t> memory) {
        bus = std::make_unique<mem::MemoryBus>();
        if (!bus->mapRam(static_cast<std::uint32_t>(shared_ram_base), memory, "shared-ram", true)) {
            throw std::invalid_argument("shared RAM must map below 4 GiB");
        }
        system = std::make_unique<cortexm::SystemControl>(0);
        if (!bus->mapMmio(system_control_base, 0x00100000U, *system, "cortexm-system")) {
            throw std::invalid_argument("cannot map Cortex-M system control");
        }
        exceptions = std::make_unique<cortexm::ExceptionController>(*bus, *system);
        m_core = std::make_unique<cpu::CortexM4>(*bus);
        m_core->setSystemControl(system.get());
        m_core->setProfile(config.m_profile);
    }

    bool isAArch64() const noexcept { return a_core != nullptr; }

    void fail(std::string message) {
        state = State::fault;
        fault_message = std::move(message);
    }

    State step() {
        if (state != State::running) return state;
        if (isAArch64()) {
            const auto stopped = a_core->step(1);
            if (stopped == cpu::A64Stop::running) {
                ++instructions;
                return state;
            }
            if (stopped == cpu::A64Stop::poweroff) {
                state = State::stopped;
                return state;
            }
            fail(stopped == cpu::A64Stop::unsupported ? "unsupported instruction" : "unhandled abort");
            return state;
        }
        const auto result = m_core->step();
        auto& m_state = m_core->state();
        switch (result.reason) {
        case cpu::StopReason::step_complete:
            instructions += result.instructions;
            if (m_state.halted) {
                fail("Cortex-M core entered lockup");
            } else if (m_state.pending_exc_return) {
                const auto value = *m_state.pending_exc_return;
                m_state.pending_exc_return.reset();
                if (const auto returned = exceptions->exceptionReturn(m_state, value); !returned) {
                    fail(returned.error().message);
                }
            }
            if (state == State::running && m_state.pending_exception) {
                const auto number = *m_state.pending_exception;
                m_state.pending_exception.reset();
                if (const auto entered = exceptions->enter(m_state, number); !entered) {
                    fail(entered.error().message);
                }
            }
            if (state == State::running && system->hasEnabledPending()) {
                const auto entered = exceptions->enterPending(m_state);
                if (!entered) fail(entered.error().message);
            }
            return state;
        case cpu::StopReason::halted: state = State::stopped; return state;
        case cpu::StopReason::instruction_budget: return state;
        default:
            fail(result.diagnostic.message.empty() ? "Cortex-M core fault" : result.diagnostic.message);
            return state;
        }
    }

    cpu::CoreConfig config;
    State state{State::running};
    std::uint64_t instructions{0};
    std::string fault_message;
    std::unique_ptr<cpu::CortexA53> a_core;
    std::unique_ptr<mem::MemoryBus> bus;
    std::unique_ptr<cortexm::SystemControl> system;
    std::unique_ptr<cortexm::ExceptionController> exceptions;
    std::unique_ptr<cpu::CortexM4> m_core;
};
} // namespace

struct HeterogeneousMachine::Impl {
    std::span<std::uint8_t> memory;
    std::vector<CoreSlot> slots;
};

HeterogeneousMachine::HeterogeneousMachine(const std::span<std::uint8_t> shared_memory,
                                           const std::span<const cpu::CoreConfig> cores)
    : impl_(std::make_unique<Impl>()) {
    if (shared_memory.empty()) {
        throw std::invalid_argument("heterogeneous machine requires non-empty shared memory");
    }
    if (shared_memory.size() > std::numeric_limits<std::uint32_t>::max() - shared_ram_base) {
        throw std::invalid_argument("shared memory does not fit the 32-bit physical map");
    }
    if (cores.empty() || cores.size() > 16U) { throw std::invalid_argument("expected between 1 and 16 cores"); }
    impl_->memory = shared_memory;
    const auto duplicate = [&](const std::string_view name) {
        return std::any_of(impl_->slots.begin(), impl_->slots.end(),
                           [&](const CoreSlot& slot) { return slot.config.name == name; });
    };
    for (const auto& config : cores) {
        if (config.name.empty() || duplicate(config.name)) {
            throw std::invalid_argument("core names must be non-empty and unique");
        }
        impl_->slots.emplace_back(config);
        auto& slot = impl_->slots.back();
        if (config.kind == cpu::CoreKind::cortex_m) {
            slot.bindCortexM(shared_memory);
        } else {
            slot.bindAArch64(shared_memory);
        }
    }
}

HeterogeneousMachine::~HeterogeneousMachine() = default;
HeterogeneousMachine::HeterogeneousMachine(HeterogeneousMachine&&) noexcept = default;
HeterogeneousMachine& HeterogeneousMachine::operator=(HeterogeneousMachine&&) noexcept = default;

std::span<std::uint8_t> HeterogeneousMachine::memory() const noexcept { return impl_->memory; }

std::size_t HeterogeneousMachine::coreCount() const noexcept { return impl_->slots.size(); }

const cpu::CoreConfig& HeterogeneousMachine::topology(const std::size_t index) const {
    if (index >= impl_->slots.size()) throw std::out_of_range("core index out of range");
    return impl_->slots[index].config;
}

std::size_t HeterogeneousMachine::findCore(const std::string_view name) const noexcept {
    for (std::size_t i = 0; i < impl_->slots.size(); ++i) {
        if (impl_->slots[i].config.name == name) return i;
    }
    return static_cast<std::size_t>(-1);
}

bool HeterogeneousMachine::coreStopped(const std::size_t index) const noexcept {
    return index < impl_->slots.size() && impl_->slots[index].state != CoreSlot::State::running;
}

cpu::CortexA53* HeterogeneousMachine::cortexA(const std::size_t index) noexcept {
    return index < impl_->slots.size() ? impl_->slots[index].a_core.get() : nullptr;
}

cpu::CortexM4* HeterogeneousMachine::cortexM(const std::size_t index) noexcept {
    return index < impl_->slots.size() ? impl_->slots[index].m_core.get() : nullptr;
}

mem::MemoryBus* HeterogeneousMachine::bus(const std::size_t index) noexcept {
    return index < impl_->slots.size() ? impl_->slots[index].bus.get() : nullptr;
}

cortexm::SystemControl* HeterogeneousMachine::systemControl(const std::size_t index) noexcept {
    return index < impl_->slots.size() ? impl_->slots[index].system.get() : nullptr;
}

MachineStop HeterogeneousMachine::step() {
    bool faulted = false;
    for (auto& slot : impl_->slots) {
        if (slot.state == CoreSlot::State::running && slot.step() == CoreSlot::State::fault) { faulted = true; }
    }
    if (faulted) return MachineStop::fault;
    for (const auto& slot : impl_->slots) {
        if (slot.state == CoreSlot::State::running) return MachineStop::running;
    }
    return MachineStop::all_cores_stopped;
}

MachineRunResult HeterogeneousMachine::run(const std::uint64_t instruction_budget) {
    MachineRunResult result;
    result.core_instructions.resize(impl_->slots.size(), 0U);
    std::uint64_t total = 0;
    const auto collect = [&] { result.instructions = instructions(); };
    while (total < instruction_budget) {
        bool ran = false;
        for (std::size_t i = 0; i < impl_->slots.size() && total < instruction_budget; ++i) {
            auto& slot = impl_->slots[i];
            if (slot.state != CoreSlot::State::running) continue;
            ran = true;
            const auto state = slot.step();
            total = instructions();
            if (state == CoreSlot::State::fault) {
                result.instructions = total;
                for (std::size_t j = 0; j < impl_->slots.size(); ++j) {
                    result.core_instructions[j] = impl_->slots[j].instructions;
                }
                result.reason = MachineStop::fault;
                result.faulting_core = i;
                result.fault_message = slot.fault_message;
                return result;
            }
        }
        if (!ran) {
            collect();
            result.reason = MachineStop::all_cores_stopped;
            for (std::size_t j = 0; j < impl_->slots.size(); ++j) {
                result.core_instructions[j] = impl_->slots[j].instructions;
            }
            return result;
        }
    }
    result.instructions = total;
    for (std::size_t j = 0; j < impl_->slots.size(); ++j) {
        result.core_instructions[j] = impl_->slots[j].instructions;
    }
    result.reason = MachineStop::instruction_budget;
    return result;
}

std::uint64_t HeterogeneousMachine::instructions() const noexcept {
    std::uint64_t total = 0;
    for (const auto& slot : impl_->slots) total += slot.instructions;
    return total;
}
} // namespace fil::soc
