#pragma once

/** @file event_loop.hpp
 *  @brief Deterministic simulated-time event scheduling.
 */

#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>

namespace fil::stm32g4 { class AdcPeripheral; }

namespace fil::sim {
class World;

using SimTimeNs = std::uint64_t;
using EventId = std::uint64_t;
using EventCallback = std::function<void()>;

/** @brief Allocation-free built-in callback for a known device slot. */
struct BuiltinEvent {
    void (*invoke)(void* context){nullptr};
    void* context{nullptr};
    [[nodiscard]] explicit operator bool() const noexcept { return invoke != nullptr; }
};

using EventOwner = std::uint32_t;

/** @brief Classification reported immediately before an event callback. */
enum class EventObservation { global, owner_local };
using ObservationBarrier = std::function<void(SimTimeNs, EventOwner, EventObservation)>;

/** @brief Owner used by CAN and other cross-board events. */
inline constexpr EventOwner shared_event_owner = std::numeric_limits<EventOwner>::max();

/** @brief Outcome of one run through due events. */
struct EventRunResult {
    std::size_t events_executed{0};
    bool same_time_limit_hit{false};
    SimTimeNs stopped_at{0};
    std::uint64_t local_owner_mask{0};
    bool shared_event_executed{false};
};

/** @brief Deterministic simulated-time event loop supporting board-private lane domains. */
class EventLoop {
public:
    using EventObservation = fil::sim::EventObservation;
    using ObservationBarrier = fil::sim::ObservationBarrier;

    /** @brief Holds exclusive access while same-thread calls elide relocking. */
    class ExclusiveScope {
    public:
        ~ExclusiveScope() noexcept;
        ExclusiveScope(const ExclusiveScope&) = delete;
        ExclusiveScope& operator=(const ExclusiveScope&) = delete;
        ExclusiveScope(ExclusiveScope&&) = delete;
        ExclusiveScope& operator=(ExclusiveScope&&) = delete;
    private:
        friend class EventLoop;
        explicit ExclusiveScope(EventLoop& loop);
        std::recursive_mutex* mutex_{nullptr};
        void* impl_{nullptr};
        void* previous_{nullptr};
    };

    /** @brief Migrates board-owner queues [0, owner_count) to private lane domains. */
    class LaneDomainsScope {
    public:
        ~LaneDomainsScope() noexcept;
        /** @brief Transactionally merges all lanes; may throw without losing events. */
        void close();
        LaneDomainsScope(const LaneDomainsScope&) = delete;
        LaneDomainsScope& operator=(const LaneDomainsScope&) = delete;
        LaneDomainsScope(LaneDomainsScope&&) = delete;
        LaneDomainsScope& operator=(LaneDomainsScope&&) = delete;
    private:
        friend class EventLoop;
        LaneDomainsScope(EventLoop& loop, std::size_t owner_count);
        EventLoop* loop_{nullptr};
    };

    /** @brief Binds this thread's facade calls to one active lane domain. */
    class LaneDomainScope {
    public:
        ~LaneDomainScope() noexcept;
        LaneDomainScope(const LaneDomainScope&) = delete;
        LaneDomainScope& operator=(const LaneDomainScope&) = delete;
        LaneDomainScope(LaneDomainScope&&) = delete;
        LaneDomainScope& operator=(LaneDomainScope&&) = delete;
    private:
        friend class EventLoop;
        LaneDomainScope(EventLoop& loop, EventOwner owner);
        EventLoop* loop_{nullptr};
        void* previous_loop_{nullptr};
        void* previous_impl_{nullptr};
        EventOwner owner_{shared_event_owner};
    };

    /** @brief RAII scope inherited by events scheduled within one board lane. */
    class OwnerScope {
    public:
        ~OwnerScope();
        OwnerScope(const OwnerScope&) = delete;
        OwnerScope& operator=(const OwnerScope&) = delete;
        OwnerScope(OwnerScope&& other) noexcept;
        OwnerScope& operator=(OwnerScope&&) = delete;
    private:
        friend class EventLoop;
        OwnerScope(EventLoop& loop, EventOwner owner);
        void* impl_{nullptr};
        EventOwner previous_{shared_event_owner};
    };

    explicit EventLoop(std::size_t maximum_same_time_events = 100000);
    ~EventLoop();
    EventLoop(const EventLoop&) = delete;
    EventLoop& operator=(const EventLoop&) = delete;
    EventLoop(EventLoop&&) noexcept;
    EventLoop& operator=(EventLoop&&) noexcept;

    [[nodiscard]] LaneDomainsScope useLaneDomains(std::size_t owner_count);
    [[nodiscard]] LaneDomainScope useLaneDomain(EventOwner owner);
    [[nodiscard]] OwnerScope useOwner(EventOwner owner);
    [[nodiscard]] ExclusiveScope useExclusiveExecution();
    [[nodiscard]] EventOwner activeOwner() const;

    [[nodiscard]] EventId scheduleAfter(SimTimeNs delta, EventCallback callback);
    [[nodiscard]] EventId scheduleAt(SimTimeNs at, EventCallback callback);
    [[nodiscard]] EventId scheduleBuiltinAfter(SimTimeNs delta, BuiltinEvent event);
    [[nodiscard]] EventId scheduleBuiltinAt(SimTimeNs at, BuiltinEvent event);
    [[nodiscard]] bool cancel(EventId id);

    [[nodiscard]] EventRunResult runDueEvents(SimTimeNs deadline);
    [[nodiscard]] EventRunResult runOwnedEvents(EventOwner owner, SimTimeNs deadline);
    [[nodiscard]] EventRunResult runSharedEvents(SimTimeNs deadline);
    [[nodiscard]] EventRunResult advanceBy(SimTimeNs delta);
    void clear();

    [[nodiscard]] SimTimeNs now() const;
    [[nodiscard]] SimTimeNs now(EventOwner owner) const;
    [[nodiscard]] std::size_t pending() const;
    [[nodiscard]] std::uint64_t executedCallbacks() const;
    [[nodiscard]] std::optional<SimTimeNs> nextScheduledTime();
    [[nodiscard]] std::optional<SimTimeNs> nextScheduledTime(EventOwner owner);
    [[nodiscard]] bool hasObservationBarrier() const;
    [[nodiscard]] ObservationBarrier exchangeObservationBarrier(ObservationBarrier barrier);
    [[nodiscard]] std::optional<SimTimeNs> nextObservationTime(EventOwner owner);
    void setMaximumSameTimeEvents(std::size_t maximum);
    [[nodiscard]] std::size_t maximumSameTimeEvents() const;

private:
    friend class ScheduledEvent;
    friend class World;

    [[nodiscard]] EventId scheduleOwnerLocalBuiltinAt(
        SimTimeNs at, BuiltinEvent event, std::function<bool()> locality_guard);

    struct Impl;
    [[nodiscard]] Impl* resolvedImpl() const;
    static EventLoop*& laneBindingLoop() noexcept;
    static void*& laneBindingImpl() noexcept;
    void beginLaneDomains(std::size_t owner_count);
    void finishLaneDomains();
    void orphanLaneDomains() noexcept;

    std::unique_ptr<Impl> impl_;
};

/** @brief Owns one replaceable event scheduled on a longer-lived EventLoop. */
class ScheduledEvent {
public:
    explicit ScheduledEvent(EventLoop* loop = nullptr) noexcept : loop_(loop) {}
    ~ScheduledEvent();
    ScheduledEvent(const ScheduledEvent&) = delete;
    ScheduledEvent& operator=(const ScheduledEvent&) = delete;
    ScheduledEvent(ScheduledEvent&&) = delete;
    ScheduledEvent& operator=(ScheduledEvent&&) = delete;

    [[nodiscard]] EventId scheduleAfter(SimTimeNs delta, EventCallback callback);
    [[nodiscard]] EventId scheduleAt(SimTimeNs at, EventCallback callback);
    [[nodiscard]] EventId scheduleBuiltinAfter(SimTimeNs delta, BuiltinEvent event);
    [[nodiscard]] EventId scheduleBuiltinAt(SimTimeNs at, BuiltinEvent event);
    void retireInvocation() noexcept { id_ = 0U; }
    void cancel() noexcept;

    [[nodiscard]] bool pending() const noexcept { return id_ != 0U; }
    [[nodiscard]] EventId id() const noexcept { return id_; }

private:
    friend class ::fil::stm32g4::AdcPeripheral;
    [[nodiscard]] EventId scheduleOwnerLocalBuiltinAt(
        SimTimeNs at, BuiltinEvent event, std::function<bool()> locality_guard);
    [[nodiscard]] EventCallback retireBefore(EventCallback callback);
    static void builtinTrampoline(void* context);

    EventLoop* loop_{nullptr};
    EventId id_{0};
    struct BuiltinBinding { ScheduledEvent* handle{nullptr}; BuiltinEvent event{}; };
    BuiltinBinding builtin_binding_{};
};

} // namespace fil::sim
