#include "fil/sim/event_loop.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <limits>
#include <mutex>
#include <numeric>
#include <queue>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fil::sim {

struct EventLoop::Impl {
    enum class SlotState : std::uint8_t { free, queued };

    struct Slot {
        SimTimeNs at{0};
        EventId id{0};
        std::uint64_t sequence{0};
        EventOwner owner{shared_event_owner};
        EventCallback callback;
        BuiltinEvent builtin{};
        std::function<bool()> locality_guard;
        bool globally_observed{true};
        SlotState state{SlotState::free};
    };

    struct Entry {
        SimTimeNs at{0};
        std::uint64_t sequence{0};
        std::uint32_t slot{0};
        EventId id{0};
    };

    struct SlotRef {
        std::uint32_t slot{0};
        EventId id{0};
    };

    struct Later {
        bool operator()(const Entry& a, const Entry& b) const noexcept {
            return a.at != b.at ? a.at > b.at : a.sequence > b.sequence;
        }
    };

    using Queue = std::priority_queue<Entry, std::vector<Entry>, Later>;
    static constexpr std::size_t dense_owner_count = 64U;
    static constexpr std::uint64_t lane_id_marker = std::uint64_t{1U} << 63U;
    static constexpr std::uint64_t lane_id_counter_mask = (std::uint64_t{1U} << 56U) - 1U;
    static constexpr std::uint64_t sequence_partition = std::uint64_t{1U} << 56U;

    SimTimeNs shared_now{0};
    EventId next_id{1};
    std::uint64_t next_sequence{0};
    std::size_t maximum_same_time_events{100000};
    mutable std::recursive_mutex mutex;
    EventOwner serial_active_owner{shared_event_owner};
    std::vector<Slot> slots;
    std::vector<std::uint32_t> free_slots;
    Queue events;
    Queue globally_observed_events;
    std::array<Queue, dense_owner_count> dense_owner_events;
    std::unordered_map<EventOwner, Queue> owner_events;
    std::shared_ptr<const ObservationBarrier> observation_barrier;
    std::unordered_map<EventId, SlotRef> live_events;
    std::array<std::optional<SimTimeNs>, dense_owner_count> dense_owner_now;
    std::unordered_map<EventOwner, SimTimeNs> owner_now;
    std::uint64_t executed_callbacks{0U};
    bool owner_dispatch_active{false};
    std::size_t global_dispatch_depth{0U};
    bool lane_domain{false};
    EventOwner lane_owner{shared_event_owner};
    std::uint64_t lane_next_id{1U};
    std::vector<std::unique_ptr<Impl>> lane_domains;
    std::vector<std::unique_ptr<Impl>> spare_lane_domains;
    std::size_t lane_owner_count{0U};
    bool lane_domains_active{false};
    std::atomic<bool> lane_domains_orphaned{false};
    std::thread::id lane_coordinator{};
    std::uint64_t lane_counter_baseline{0U};
    std::array<std::uint64_t, dense_owner_count> next_lane_ids = [] {
        std::array<std::uint64_t, dense_owner_count> ids{};
        ids.fill(1U);
        return ids;
    }();
    std::atomic<std::size_t> active_lane_scopes{0U};
    std::atomic<bool> lane_gate_owned{false};
    struct alignas(64) OwnerFlag { std::atomic<bool> value{false}; };
    std::array<OwnerFlag, dense_owner_count> lane_owner_active{};
    std::recursive_mutex coordinator_gate_mutex;

    static Impl*& exclusiveImpl() noexcept {
        static thread_local Impl* current = nullptr;
        return current;
    }

    struct CoordinatorGateGuard {
        explicit CoordinatorGateGuard(Impl& root) {
            if (root.lane_domains_active && !root.lane_domain) {
                lock = std::unique_lock<std::recursive_mutex>(root.coordinator_gate_mutex);
                if (root.active_lane_scopes.load(std::memory_order_acquire) != 0U) {
                    throw std::logic_error("root EventLoop operation requires parked lane workers");
                }
            }
        }
        std::unique_lock<std::recursive_mutex> lock;
    };

    struct Lock {
        explicit Lock(Impl& impl) : lock(impl.mutex, std::defer_lock) {
            if (exclusiveImpl() != &impl) lock.lock();
            if (!impl.lane_domain && impl.lane_domains_active) {
                gate = std::unique_lock<std::recursive_mutex>(impl.coordinator_gate_mutex);
                if (impl.active_lane_scopes.load(std::memory_order_acquire) != 0U) {
                    throw std::logic_error("root EventLoop operation requires parked lane workers");
                }
            }
        }
        std::unique_lock<std::recursive_mutex> lock;
        std::unique_lock<std::recursive_mutex> gate;
    };

    struct OwnerContextGuard {
        OwnerContextGuard(Impl& i, const EventOwner o) : impl(i), prev(i.serial_active_owner) {
            impl.serial_active_owner = o;
        }
        ~OwnerContextGuard() { impl.serial_active_owner = prev; }
        Impl& impl;
        EventOwner prev;
    };

    [[nodiscard]] SimTimeNs timeFor(const EventOwner owner) const noexcept {
        if (owner == shared_event_owner) return shared_now;
        if (owner < dense_owner_count) {
            return dense_owner_now[owner] ? std::max(*dense_owner_now[owner], shared_now) : shared_now;
        }
        const auto it = owner_now.find(owner);
        return it == owner_now.end() ? shared_now : std::max(it->second, shared_now);
    }

    void setTime(const EventOwner owner, const SimTimeNs time) {
        if (owner == shared_event_owner) shared_now = time;
        else if (owner < dense_owner_count) dense_owner_now[owner] = time;
        else owner_now[owner] = time;
    }

    void discardDeadFront(Queue& queue) const {
        while (!queue.empty()) {
            const Entry& e = queue.top();
            if (e.slot < slots.size() && slots[e.slot].state == SlotState::queued
                && slots[e.slot].id == e.id) return;
            queue.pop();
        }
    }

    [[nodiscard]] Queue* ownerQueue(const EventOwner owner) {
        if (owner < dense_owner_count) {
            discardDeadFront(dense_owner_events[owner]);
            return &dense_owner_events[owner];
        }
        const auto it = owner_events.find(owner);
        if (it == owner_events.end()) return nullptr;
        discardDeadFront(it->second);
        return &it->second;
    }

    [[nodiscard]] Queue& schedulingQueue(const EventOwner owner) {
        return owner < dense_owner_count ? dense_owner_events[owner] : owner_events[owner];
    }

    [[nodiscard]] EventId allocateId() {
        if (lane_domain) {
            if (lane_next_id == 0U || lane_next_id > lane_id_counter_mask) {
                throw std::overflow_error("lane event identifier space exhausted");
            }
            return lane_id_marker | (static_cast<EventId>(lane_owner) << 56U) | lane_next_id++;
        }
        if (next_id == 0U || next_id >= lane_id_marker) {
            throw std::overflow_error("simulation event identifier space exhausted");
        }
        return next_id++;
    }

    [[nodiscard]] std::uint64_t allocateSequence() {
        if (next_sequence == std::numeric_limits<std::uint64_t>::max()) {
            throw std::overflow_error("simulation event sequence space exhausted");
        }
        return next_sequence++;
    }

    void rebuildQueues() {
        events = {};
        globally_observed_events = {};
        for (auto& q : dense_owner_events) q = {};
        owner_events.clear();
        for (const auto& [id, ref] : live_events) {
            if (ref.slot >= slots.size()) continue;
            const Slot& slot = slots[ref.slot];
            if (slot.state != SlotState::queued || slot.id != id) continue;
            const Entry e{slot.at, slot.sequence, ref.slot, id};
            events.push(e);
            if (slot.globally_observed) globally_observed_events.push(e);
            schedulingQueue(slot.owner).push(e);
        }
    }

    void swapEventStorage(Impl& other) noexcept {
        slots.swap(other.slots);
        free_slots.swap(other.free_slots);
        events.swap(other.events);
        globally_observed_events.swap(other.globally_observed_events);
        dense_owner_events.swap(other.dense_owner_events);
        owner_events.swap(other.owner_events);
        live_events.swap(other.live_events);
    }

    void releaseSlot(const std::uint32_t idx) noexcept {
        Slot& s = slots[idx];
        s.state = SlotState::free;
        s.callback = {};
        s.builtin = {};
        s.locality_guard = {};
        free_slots.push_back(idx);
    }

    [[nodiscard]] bool cancelId(const EventId id) noexcept {
        if (id == 0U) return false;
        const auto it = live_events.find(id);
        if (it == live_events.end()) return false;
        const SlotRef ref = it->second;
        live_events.erase(it);
        if (ref.slot >= slots.size() || slots[ref.slot].id != ref.id) return false;
        releaseSlot(ref.slot);
        discardDeadFront(globally_observed_events);
        return true;
    }

    std::uint32_t acquireSlot() {
        std::uint32_t idx = 0U;
        if (!free_slots.empty()) {
            idx = free_slots.back();
            free_slots.pop_back();
        } else {
            if (slots.size() >= std::numeric_limits<std::uint32_t>::max()) {
                throw std::length_error("simulation event slot space exhausted");
            }
            idx = static_cast<std::uint32_t>(slots.size());
            slots.emplace_back();
        }
        slots[idx].state = SlotState::queued;
        return idx;
    }

    template <typename Callback>
    EventId enqueue(const SimTimeNs at, Callback callback, std::function<bool()> guard) {
        constexpr bool builtin = std::is_same_v<Callback, BuiltinEvent>;
        if (!callback) {
            throw std::invalid_argument(builtin ? "simulation built-in callback is empty"
                                                : "simulation event callback is empty");
        }
        const EventOwner owner = serial_active_owner;
        if (lane_domain && owner != lane_owner) {
            throw std::logic_error("lane domain cannot schedule another owner's event");
        }
        if (at < timeFor(owner)) {
            throw std::invalid_argument("cannot schedule a simulation event in the past");
        }
        const EventId id = allocateId();
        const bool global_obs = !guard || owner == shared_event_owner;
        const std::uint32_t idx = acquireSlot();
        Slot& s = slots[idx];
        s.at = at;
        s.id = id;
        s.sequence = allocateSequence();
        s.owner = owner;
        if constexpr (builtin) { s.callback = {}; s.builtin = callback; }
        else { s.callback = std::move(callback); s.builtin = {}; }
        s.locality_guard = std::move(guard);
        s.globally_observed = global_obs;
        const Entry e{s.at, s.sequence, idx, id};
        events.push(e);
        if (global_obs) globally_observed_events.push(e);
        Queue& oq = schedulingQueue(owner);
        discardDeadFront(oq);
        oq.push(e);
        live_events.emplace(id, SlotRef{idx, id});
        return id;
    }

    template <bool Relative, bool Guarded = false, typename Callback>
    EventId schedule(SimTimeNs time, Callback& cb, std::function<bool()>* guard = nullptr) {
        CoordinatorGateGuard cg(*this);
        if constexpr (Guarded) {
            if (!*guard) throw std::invalid_argument("owner-local event requires a locality guard");
        }
        auto run_locked = [&](Impl& target) -> EventId {
            if constexpr (Relative) {
                const auto cur = target.timeFor(target.serial_active_owner);
                if (time > std::numeric_limits<SimTimeNs>::max() - cur) {
                    throw std::overflow_error("simulation event time overflow");
                }
                time += cur;
            }
            if constexpr (Guarded) return target.enqueue(time, std::move(cb), std::move(*guard));
            else return target.enqueue(time, std::move(cb), {});
        };
        if (!lane_domain && lane_domains_active && serial_active_owner < lane_owner_count) {
            Impl& d = *lane_domains[serial_active_owner];
            Lock lock(d);
            d.shared_now = std::max(d.shared_now, shared_now);
            OwnerContextGuard og(d, serial_active_owner);
            return run_locked(d);
        }
        Lock lock(*this);
        return run_locked(*this);
    }

    void invoke(const Entry& e, EventRunResult& result) {
        Slot& s = slots[e.slot];
        const SimTimeNs at = s.at;
        const EventOwner owner = s.owner;
        const EventId id = s.id;
        EventCallback cb = std::move(s.callback);
        const BuiltinEvent bi = s.builtin;
        std::function<bool()> guard = std::move(s.locality_guard);
        s.state = SlotState::free;
        live_events.erase(id);
        free_slots.push_back(e.slot);
        discardDeadFront(globally_observed_events);

        setTime(owner, at);
        if (owner < 64U) result.local_owner_mask |= std::uint64_t{1U} << owner;
        else result.shared_event_executed = true;
        ++result.events_executed;

        OwnerContextGuard owner_guard(*this, owner);
        const auto observer = observation_barrier;
        const bool owner_local = owner != shared_event_owner && guard && guard();
        if (observer && *observer) {
            (*observer)(at, owner, owner_local ? EventObservation::owner_local : EventObservation::global);
            if (owner_local && !guard()) (*observer)(at, owner, EventObservation::global);
        }
        if (bi) bi.invoke(bi.context);
        else cb();
        if (executed_callbacks != std::numeric_limits<std::uint64_t>::max()) ++executed_callbacks;
    }

    EventRunResult dispatchQueue(const bool global, const EventOwner owner, const SimTimeNs deadline) {
        const SimTimeNs current = global ? shared_now : timeFor(owner);
        if (deadline < current) {
            throw std::invalid_argument(global ? "cannot run the simulation clock backwards"
                                               : "cannot run an owner clock backwards");
        }
        EventRunResult result{0, false, current};
        SimTimeNs counted_time = 0U;
        std::size_t at_time = 0U;
        for (;;) {
            Queue* q = global ? &events : ownerQueue(owner);
            if (global) discardDeadFront(*q);
            if (q == nullptr || q->empty() || q->top().at > deadline) {
                if (global) shared_now = deadline;
                else setTime(owner, deadline);
                result.stopped_at = deadline;
                return result;
            }
            const Entry e = q->top();
            if (at_time == 0U || e.at != counted_time) { counted_time = e.at; at_time = 0U; }
            if (at_time >= maximum_same_time_events) {
                if (global) shared_now = e.at;
                else setTime(owner, e.at);
                result.same_time_limit_hit = true;
                result.stopped_at = e.at;
                return result;
            }
            q->pop();
            if (global) shared_now = e.at;
            ++at_time;
            invoke(e, result);
        }
    }

    void beginLaneDomains(const std::size_t owner_count) {
        if (lane_domains_active || lane_domain) throw std::logic_error("lane domains are already active");
        if (owner_count == 0U || owner_count > dense_owner_count) {
            throw std::invalid_argument("lane domain owner count must be in [1, 64]");
        }
        if (owner_dispatch_active || global_dispatch_depth != 0U) {
            throw std::logic_error("cannot migrate events during dispatch");
        }
        if (next_id >= lane_id_marker || next_sequence >= sequence_partition) {
            throw std::overflow_error("event identifier or sequence space cannot be partitioned");
        }

        std::vector<std::unique_ptr<Impl>> domains;
        domains.reserve(owner_count);
        for (std::size_t owner = 0U; owner < owner_count; ++owner) {
            auto d = owner < spare_lane_domains.size() ? std::move(spare_lane_domains[owner]) : nullptr;
            if (!d) d = std::make_unique<Impl>();
            d->lane_domain = true;
            d->lane_owner = static_cast<EventOwner>(owner);
            d->lane_next_id = next_lane_ids[owner];
            d->shared_now = shared_now;
            d->dense_owner_now[owner] = dense_owner_now[owner];
            d->maximum_same_time_events = maximum_same_time_events;
            d->observation_barrier = observation_barrier;
            d->next_sequence = next_sequence + (static_cast<std::uint64_t>(owner) + 1U) * sequence_partition;
            d->executed_callbacks = executed_callbacks;
            domains.push_back(std::move(d));
        }

        Impl prepared;
        prepared.shared_now = shared_now;
        prepared.next_id = next_id;
        prepared.next_sequence = next_sequence;
        prepared.maximum_same_time_events = maximum_same_time_events;
        prepared.observation_barrier = observation_barrier;
        struct Transfer { const Slot* src; Impl* dst; std::uint32_t idx; };
        std::vector<Transfer> transfers;
        transfers.reserve(live_events.size());
        for (const auto& [id, ref] : live_events) {
            if (ref.slot >= slots.size()) continue;
            const Slot& src = slots[ref.slot];
            if (src.state != SlotState::queued || src.id != id) continue;
            Impl& dst = src.owner < owner_count ? *domains[src.owner] : prepared;
            const auto dst_idx = static_cast<std::uint32_t>(dst.slots.size());
            dst.slots.push_back(src);
            dst.live_events.emplace(id, SlotRef{dst_idx, id});
            transfers.push_back(Transfer{&src, &dst, dst_idx});
        }
        prepared.rebuildQueues();
        for (auto& d : domains) d->rebuildQueues();

        // No-throw commit: move callbacks after all allocations succeed.
        for (const auto& t : transfers) {
            Slot& dst = t.dst->slots[t.idx];
            dst.callback = std::move(const_cast<Slot*>(t.src)->callback);
            dst.locality_guard = std::move(const_cast<Slot*>(t.src)->locality_guard);
        }
        swapEventStorage(prepared);
        lane_domains = std::move(domains);
        lane_counter_baseline = executed_callbacks;
        lane_owner_count = owner_count;
        lane_coordinator = std::this_thread::get_id();
        lane_domains_orphaned.store(false, std::memory_order_release);
        lane_domains_active = true;
        lane_gate_owned.store(true, std::memory_order_release);
    }

    void finishLaneDomains() {
        if (!lane_domains_active) return;
        if (active_lane_scopes.load(std::memory_order_acquire) != 0U) {
            throw std::logic_error("cannot close lane domains while workers are active");
        }
        struct Src { Impl* domain; std::uint32_t src; std::uint32_t dst; };
        Impl prepared;
        prepared.shared_now = shared_now;
        prepared.next_id = next_id;
        prepared.maximum_same_time_events = maximum_same_time_events;
        prepared.observation_barrier = observation_barrier;

        std::vector<Src> sources;
        auto append_all = [&](Impl& src) {
            for (const auto& [id, ref] : src.live_events) {
                if (ref.slot >= src.slots.size()) continue;
                const Slot& s = src.slots[ref.slot];
                if (s.state != SlotState::queued || s.id != id) continue;
                const auto dst_idx = static_cast<std::uint32_t>(prepared.slots.size());
                prepared.slots.push_back(s);
                prepared.live_events.emplace(id, SlotRef{dst_idx, id});
                sources.push_back(Src{&src, ref.slot, dst_idx});
            }
        };
        append_all(*this);
        for (auto& d : lane_domains) append_all(*d);

        std::sort(sources.begin(), sources.end(), [](const Src& a, const Src& b) {
            return a.domain->slots[a.src].sequence < b.domain->slots[b.src].sequence;
        });
        for (std::size_t i = 0U; i < sources.size(); ++i) {
            prepared.slots[sources[i].dst].sequence = static_cast<std::uint64_t>(i);
        }
        prepared.rebuildQueues();

        std::uint64_t total_cb = lane_counter_baseline;
        auto add_cb = [&](const std::uint64_t c) {
            const auto d = c >= lane_counter_baseline ? c - lane_counter_baseline : 0U;
            total_cb = d > std::numeric_limits<std::uint64_t>::max() - total_cb
                ? std::numeric_limits<std::uint64_t>::max() : total_cb + d;
        };
        add_cb(executed_callbacks);
        auto merged_ids = next_lane_ids;
        auto merged_clocks = dense_owner_now;
        std::size_t merged_max = maximum_same_time_events;
        auto merged_obs = observation_barrier;
        for (const auto& d : lane_domains) {
            add_cb(d->executed_callbacks);
            merged_ids[d->lane_owner] = d->lane_next_id;
            merged_clocks[d->lane_owner] = d->dense_owner_now[d->lane_owner];
            if (d->lane_owner == 0U) {
                merged_max = d->maximum_same_time_events;
                merged_obs = d->observation_barrier;
            }
        }
        for (const Src& s : sources) {
            prepared.slots[s.dst].callback = std::move(s.domain->slots[s.src].callback);
            prepared.slots[s.dst].locality_guard = std::move(s.domain->slots[s.src].locality_guard);
        }
        swapEventStorage(prepared);
        dense_owner_now = merged_clocks;
        next_lane_ids = merged_ids;
        next_sequence = static_cast<std::uint64_t>(sources.size());
        executed_callbacks = total_cb;
        maximum_same_time_events = merged_max;
        observation_barrier = std::move(merged_obs);
        for (auto& d : lane_domains) {
            d->slots.clear();
            d->free_slots.clear();
            d->live_events.clear();
            d->rebuildQueues();
            d->observation_barrier.reset();
            d->dense_owner_now.fill(std::nullopt);
            d->owner_now.clear();
        }
        spare_lane_domains = std::move(lane_domains);
        lane_owner_count = 0U;
        lane_domains_active = false;
        lane_domains_orphaned.store(false, std::memory_order_release);
        lane_gate_owned.store(false, std::memory_order_release);
        lane_coordinator = {};
    }
};

EventLoop::EventLoop(const std::size_t max_same_time) : impl_(std::make_unique<Impl>()) {
    impl_->maximum_same_time_events = max_same_time;
}

EventLoop::~EventLoop() {
    if (impl_ && impl_->lane_domains_active
        && !impl_->lane_domains_orphaned.load(std::memory_order_acquire)) std::terminate();
}

EventLoop::EventLoop(EventLoop&& other) noexcept {
    if (other.impl_ && other.impl_->lane_domains_active) std::terminate();
    impl_ = std::move(other.impl_);
}

EventLoop& EventLoop::operator=(EventLoop&& other) noexcept {
    if ((impl_ && impl_->lane_domains_active) || (other.impl_ && other.impl_->lane_domains_active)) {
        std::terminate();
    }
    impl_ = std::move(other.impl_);
    return *this;
}

EventLoop*& EventLoop::laneBindingLoop() noexcept { static thread_local EventLoop* p = nullptr; return p; }
void*& EventLoop::laneBindingImpl() noexcept { static thread_local void* p = nullptr; return p; }

EventLoop::Impl* EventLoop::resolvedImpl() const {
    if (laneBindingLoop() == this) return static_cast<Impl*>(laneBindingImpl());
    Impl& root = *impl_;
    if (root.lane_domains_orphaned.load(std::memory_order_acquire)) {
        std::unique_lock<std::recursive_mutex> rl(root.mutex);
        std::unique_lock<std::recursive_mutex> gl(root.coordinator_gate_mutex);
        root.finishLaneDomains();
    }
    Impl::Lock lock(root);
    if (root.lane_domains_active && (std::this_thread::get_id() != root.lane_coordinator
        || root.active_lane_scopes.load(std::memory_order_acquire) != 0U)) {
        throw std::logic_error("root EventLoop operation requires parked lane workers");
    }
    return &root;
}

void EventLoop::beginLaneDomains(const std::size_t owner_count) {
    if (impl_->lane_domains_orphaned.load(std::memory_order_acquire)) finishLaneDomains();
    Impl::Lock lock(*impl_);
    impl_->beginLaneDomains(owner_count);
}

void EventLoop::finishLaneDomains() {
    std::unique_lock<std::recursive_mutex> rl(impl_->mutex);
    std::unique_lock<std::recursive_mutex> gl(impl_->coordinator_gate_mutex);
    impl_->finishLaneDomains();
}

void EventLoop::orphanLaneDomains() noexcept {
    impl_->lane_gate_owned.store(false, std::memory_order_release);
    impl_->lane_domains_orphaned.store(true, std::memory_order_release);
}

EventLoop::LaneDomainsScope::LaneDomainsScope(EventLoop& loop, const std::size_t n) : loop_(&loop) {
    loop_->beginLaneDomains(n);
}
EventLoop::LaneDomainsScope::~LaneDomainsScope() noexcept {
    if (loop_ == nullptr) return;
    try { close(); } catch (...) { loop_->orphanLaneDomains(); }
}
void EventLoop::LaneDomainsScope::close() {
    if (loop_ == nullptr) return;
    loop_->finishLaneDomains();
    loop_ = nullptr;
}

EventLoop::LaneDomainScope::LaneDomainScope(EventLoop& loop, const EventOwner owner)
    : loop_(&loop), previous_loop_(laneBindingLoop()), previous_impl_(laneBindingImpl()), owner_(owner) {
    if (previous_loop_ != nullptr) {
        throw std::logic_error(previous_loop_ == &loop
            ? "lane domain scopes cannot be nested"
            : "cannot nest lane domains from different EventLoops");
    }
    Impl& root = *loop.impl_;
    std::unique_lock<std::recursive_mutex> gate;
    if (!root.lane_gate_owned.load(std::memory_order_acquire)
        && root.active_lane_scopes.load(std::memory_order_acquire) == 0U) {
        gate = std::unique_lock<std::recursive_mutex>(root.coordinator_gate_mutex);
    }
    if (!root.lane_domains_active || owner >= root.lane_owner_count) {
        throw std::logic_error("requested lane domain is not active");
    }
    bool expected = false;
    if (!root.lane_owner_active[owner].value.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        throw std::logic_error("lane owner already has an active worker");
    }
    Impl& d = *root.lane_domains[owner];
    d.shared_now = std::max(d.shared_now, root.shared_now);
    root.active_lane_scopes.fetch_add(1U, std::memory_order_release);
    laneBindingLoop() = &loop;
    laneBindingImpl() = &d;
}

EventLoop::LaneDomainScope::~LaneDomainScope() noexcept {
    if (loop_ == nullptr) return;
    laneBindingLoop() = static_cast<EventLoop*>(previous_loop_);
    laneBindingImpl() = previous_impl_;
    Impl& root = *loop_->impl_;
    root.lane_owner_active[owner_].value.store(false, std::memory_order_release);
    root.active_lane_scopes.fetch_sub(1U, std::memory_order_acq_rel);
}

EventLoop::ExclusiveScope::ExclusiveScope(EventLoop& loop) {
    Impl* const sel = loop.resolvedImpl();
    mutex_ = &sel->mutex;
    impl_ = sel;
    previous_ = Impl::exclusiveImpl();
    mutex_->lock();
    Impl::exclusiveImpl() = sel;
}
EventLoop::ExclusiveScope::~ExclusiveScope() noexcept {
    if (impl_ == nullptr) return;
    Impl::exclusiveImpl() = static_cast<Impl*>(previous_);
    mutex_->unlock();
}

EventLoop::OwnerScope::OwnerScope(EventLoop& loop, const EventOwner owner)
    : impl_(loop.resolvedImpl()), previous_(static_cast<Impl*>(impl_)->serial_active_owner) {
    static_cast<Impl*>(impl_)->serial_active_owner = owner;
}
EventLoop::OwnerScope::~OwnerScope() {
    if (impl_ != nullptr) static_cast<Impl*>(impl_)->serial_active_owner = previous_;
}
EventLoop::OwnerScope::OwnerScope(OwnerScope&& other) noexcept
    : impl_(std::exchange(other.impl_, nullptr)), previous_(other.previous_) {}

EventLoop::ExclusiveScope EventLoop::useExclusiveExecution() { return ExclusiveScope(*this); }
EventLoop::OwnerScope EventLoop::useOwner(const EventOwner owner) { return OwnerScope(*this, owner); }
EventLoop::LaneDomainsScope EventLoop::useLaneDomains(const std::size_t n) { return LaneDomainsScope(*this, n); }
EventLoop::LaneDomainScope EventLoop::useLaneDomain(const EventOwner owner) { return LaneDomainScope(*this, owner); }
EventOwner EventLoop::activeOwner() const { return resolvedImpl()->serial_active_owner; }

EventId EventLoop::scheduleAfter(const SimTimeNs d, EventCallback cb) { return resolvedImpl()->schedule<true>(d, cb); }
EventId EventLoop::scheduleAt(const SimTimeNs at, EventCallback cb) { return resolvedImpl()->schedule<false>(at, cb); }
EventId EventLoop::scheduleBuiltinAfter(const SimTimeNs d, BuiltinEvent ev) { return resolvedImpl()->schedule<true>(d, ev); }
EventId EventLoop::scheduleBuiltinAt(const SimTimeNs at, BuiltinEvent ev) { return resolvedImpl()->schedule<false>(at, ev); }
EventId EventLoop::scheduleOwnerLocalBuiltinAt(const SimTimeNs at, BuiltinEvent ev, std::function<bool()> guard) {
    return resolvedImpl()->schedule<false, true>(at, ev, &guard);
}

bool EventLoop::cancel(const EventId id) {
    Impl* s = resolvedImpl();
    Impl::Lock lock(*s);
    if (s->cancelId(id)) return true;
    if (!s->lane_domain && s->lane_domains_active) {
        for (auto& d : s->lane_domains) {
            Impl::Lock dl(*d);
            if (d->cancelId(id)) return true;
        }
    }
    return false;
}

EventRunResult EventLoop::runDueEvents(const SimTimeNs deadline) {
    Impl* s = resolvedImpl();
    Impl::Lock lock(*s);
    if (s->lane_domain || s->lane_domains_active) {
        throw std::logic_error("global event dispatch is unavailable while lane domains are active");
    }
    if (s->owner_dispatch_active) throw std::logic_error("cannot run global events during an owner run");
    struct G { std::size_t& d; G(std::size_t& v) : d(v) { ++d; } ~G() { --d; } } g{s->global_dispatch_depth};
    return s->dispatchQueue(true, shared_event_owner, deadline);
}

EventRunResult EventLoop::runOwnedEvents(const EventOwner owner, const SimTimeNs deadline) {
    Impl* s = resolvedImpl();
    if (s->lane_domain) {
        if (owner != s->lane_owner) throw std::logic_error("lane domain cannot run another owner's events");
    } else if (s->lane_domains_active && owner < s->lane_owner_count) {
        auto lane = useLaneDomain(owner);
        return runOwnedEvents(owner, deadline);
    }
    Impl::Lock lock(*s);
    if (s->owner_dispatch_active) throw std::logic_error("cannot reenter event dispatch during an owner run");
    struct Guard {
        Impl* s;
        EventOwner owner;
        ~Guard() {
            s->owner_dispatch_active = false;
            if (owner == shared_event_owner && !s->lane_domain && s->lane_domains_active) {
                for (auto& d : s->lane_domains) d->shared_now = s->shared_now;
            }
        }
    } guard{s, owner};
    s->owner_dispatch_active = true;
    return s->dispatchQueue(false, owner, deadline);
}

EventRunResult EventLoop::runSharedEvents(const SimTimeNs deadline) {
    return runOwnedEvents(shared_event_owner, deadline);
}

EventRunResult EventLoop::advanceBy(const SimTimeNs delta) {
    Impl* s = resolvedImpl();
    Impl::Lock lock(*s);
    if (s->lane_domain || s->lane_domains_active) {
        throw std::logic_error("global event advance is unavailable while lane domains are active");
    }
    if (s->owner_dispatch_active) throw std::logic_error("cannot advance global events during an owner run");
    if (delta > std::numeric_limits<SimTimeNs>::max() - s->shared_now) {
        throw std::overflow_error("simulation clock overflow");
    }
    struct G { std::size_t& d; G(std::size_t& v) : d(v) { ++d; } ~G() { --d; } } g{s->global_dispatch_depth};
    return s->dispatchQueue(true, shared_event_owner, s->shared_now + delta);
}

void EventLoop::clear() {
    Impl* s = resolvedImpl();
    Impl::Lock lock(*s);
    auto clear_one = [](Impl& d) {
        d.events = {};
        d.globally_observed_events = {};
        for (auto& q : d.dense_owner_events) q = {};
        d.owner_events.clear();
        d.live_events.clear();
        for (auto& slot : d.slots) {
            slot.state = Impl::SlotState::free;
            slot.callback = {};
            slot.builtin = {};
            slot.locality_guard = {};
        }
        d.free_slots.resize(d.slots.size());
        std::iota(d.free_slots.begin(), d.free_slots.end(), 0U);
    };
    clear_one(*s);
    if (!s->lane_domain && s->lane_domains_active) {
        for (auto& d : s->lane_domains) clear_one(*d);
    }
}

SimTimeNs EventLoop::now() const {
    if (laneBindingLoop() == this) {
        Impl* const b = static_cast<Impl*>(laneBindingImpl());
        if (b && b->lane_domain && b->serial_active_owner == b->lane_owner) {
            return b->timeFor(b->lane_owner);
        }
    }
    Impl* s = resolvedImpl();
    Impl::CoordinatorGateGuard cg(*s);
    const EventOwner owner = s->serial_active_owner;
    if (s->lane_domain && owner != s->lane_owner) {
        throw std::logic_error("lane domain cannot read another owner's clock");
    }
    if (!s->lane_domain && s->lane_domains_active && owner < s->lane_owner_count) {
        Impl& d = *s->lane_domains[owner];
        Impl::Lock lock(d);
        d.shared_now = std::max(d.shared_now, s->shared_now);
        return d.timeFor(owner);
    }
    Impl::Lock lock(*s);
    return s->timeFor(owner);
}

SimTimeNs EventLoop::now(const EventOwner owner) const {
    Impl* s = resolvedImpl();
    Impl::CoordinatorGateGuard cg(*s);
    if (s->lane_domain && owner != s->lane_owner) {
        throw std::logic_error("lane domain cannot read another owner's clock");
    }
    if (!s->lane_domain && s->lane_domains_active && owner < s->lane_owner_count) {
        Impl& d = *s->lane_domains[owner];
        Impl::Lock lock(d);
        d.shared_now = std::max(d.shared_now, s->shared_now);
        return d.timeFor(owner);
    }
    Impl::Lock lock(*s);
    return s->timeFor(owner);
}

std::size_t EventLoop::pending() const {
    Impl* s = resolvedImpl();
    Impl::Lock lock(*s);
    std::size_t total = s->live_events.size();
    if (!s->lane_domain && s->lane_domains_active) {
        for (const auto& d : s->lane_domains) total += d->live_events.size();
    }
    return total;
}

std::uint64_t EventLoop::executedCallbacks() const {
    Impl* s = resolvedImpl();
    Impl::Lock lock(*s);
    if (s->lane_domain || !s->lane_domains_active) return s->executed_callbacks;
    std::uint64_t total = s->lane_counter_baseline;
    auto add = [&](const std::uint64_t c) {
        const auto delta = c >= s->lane_counter_baseline ? c - s->lane_counter_baseline : 0U;
        total = delta > std::numeric_limits<std::uint64_t>::max() - total
            ? std::numeric_limits<std::uint64_t>::max() : total + delta;
    };
    add(s->executed_callbacks);
    for (const auto& d : s->lane_domains) add(d->executed_callbacks);
    return total;
}

std::optional<SimTimeNs> EventLoop::nextScheduledTime() {
    Impl* s = resolvedImpl();
    if (s->lane_domain && s->serial_active_owner != s->lane_owner) {
        throw std::logic_error("lane domain cannot inspect the shared event queue");
    }
    Impl::Lock lock(*s);
    auto earliest = [](Impl& d) -> std::optional<SimTimeNs> {
        d.discardDeadFront(d.events);
        return d.events.empty() ? std::nullopt : std::optional<SimTimeNs>{d.events.top().at};
    };
    auto best = earliest(*s);
    if (!s->lane_domain && s->lane_domains_active) {
        for (auto& d : s->lane_domains) {
            if (const auto c = earliest(*d); c && (!best || *c < *best)) best = c;
        }
    }
    return best;
}

std::optional<SimTimeNs> EventLoop::nextScheduledTime(const EventOwner owner) {
    Impl* s = resolvedImpl();
    Impl::CoordinatorGateGuard cg(*s);
    if (s->lane_domain && owner != s->lane_owner) {
        throw std::logic_error("lane domain cannot inspect another owner's queue");
    }
    if (!s->lane_domain && s->lane_domains_active && owner < s->lane_owner_count) {
        s = s->lane_domains[owner].get();
    }
    Impl::Lock lock(*s);
    Impl::Queue* q = s->ownerQueue(owner);
    return (q == nullptr || q->empty()) ? std::nullopt : std::optional<SimTimeNs>{q->top().at};
}

bool EventLoop::hasObservationBarrier() const {
    Impl* s = resolvedImpl();
    Impl::Lock lock(*s);
    return static_cast<bool>(s->observation_barrier);
}

ObservationBarrier EventLoop::exchangeObservationBarrier(ObservationBarrier barrier) {
    Impl* s = resolvedImpl();
    Impl::Lock lock(*s);
    ObservationBarrier prev = s->observation_barrier ? *s->observation_barrier : ObservationBarrier{};
    s->observation_barrier = barrier
        ? std::make_shared<const ObservationBarrier>(std::move(barrier)) : nullptr;
    if (!s->lane_domain && s->lane_domains_active) {
        for (auto& d : s->lane_domains) d->observation_barrier = s->observation_barrier;
    }
    return prev;
}

std::optional<SimTimeNs> EventLoop::nextObservationTime(const EventOwner owner) {
    Impl* s = resolvedImpl();
    if (s->lane_domain && owner != s->lane_owner) {
        throw std::logic_error("lane domain cannot inspect another owner's observations");
    }
    Impl* target = (!s->lane_domain && s->lane_domains_active && owner < s->lane_owner_count)
        ? s->lane_domains[owner].get() : s;
    Impl::Lock lock(*s);
    Impl::Lock tlock(*target);
    std::optional<SimTimeNs> best;
    auto check_queue = [&](Impl::Queue* q) {
        if (q && !q->empty() && (!best || q->top().at < *best)) best = q->top().at;
    };
    auto observe = [&](Impl& d) {
        check_queue(d.ownerQueue(owner));
        d.discardDeadFront(d.globally_observed_events);
        check_queue(&d.globally_observed_events);
    };
    observe(*target);
    if (!s->lane_domain && s->lane_domains_active) {
        for (auto& d : s->lane_domains) if (d.get() != target) observe(*d);
        s->discardDeadFront(s->globally_observed_events);
        check_queue(&s->globally_observed_events);
    }
    return best;
}

void EventLoop::setMaximumSameTimeEvents(const std::size_t max_events) {
    Impl* s = resolvedImpl();
    Impl::Lock lock(*s);
    s->maximum_same_time_events = max_events;
    if (!s->lane_domain && s->lane_domains_active) {
        for (auto& d : s->lane_domains) d->maximum_same_time_events = max_events;
    }
}

std::size_t EventLoop::maximumSameTimeEvents() const {
    Impl* s = resolvedImpl();
    Impl::Lock lock(*s);
    return s->maximum_same_time_events;
}

ScheduledEvent::~ScheduledEvent() { cancel(); }

EventCallback ScheduledEvent::retireBefore(EventCallback cb) {
    return [this, cb = std::move(cb)]() mutable { id_ = 0U; cb(); };
}

void ScheduledEvent::builtinTrampoline(void* ctx) {
    auto* b = static_cast<BuiltinBinding*>(ctx);
    b->handle->retireInvocation();
    if (b->event) b->event.invoke(b->event.context);
}

EventId ScheduledEvent::scheduleAfter(const SimTimeNs delta, EventCallback cb) {
    if (!cb) throw std::invalid_argument("scheduled event callback is empty");
    cancel();
    if (!loop_) return 0U;
    return id_ = loop_->scheduleAfter(delta, retireBefore(std::move(cb)));
}

EventId ScheduledEvent::scheduleAt(const SimTimeNs at, EventCallback cb) {
    if (!cb) throw std::invalid_argument("scheduled event callback is empty");
    cancel();
    if (!loop_) return 0U;
    return id_ = loop_->scheduleAt(at, retireBefore(std::move(cb)));
}

EventId ScheduledEvent::scheduleBuiltinAfter(const SimTimeNs delta, const BuiltinEvent ev) {
    if (!ev) throw std::invalid_argument("scheduled built-in callback is empty");
    cancel();
    if (!loop_) return 0U;
    builtin_binding_ = BuiltinBinding{this, ev};
    return id_ = loop_->scheduleBuiltinAfter(delta, {&builtinTrampoline, &builtin_binding_});
}

EventId ScheduledEvent::scheduleBuiltinAt(const SimTimeNs at, const BuiltinEvent ev) {
    if (!ev) throw std::invalid_argument("scheduled built-in callback is empty");
    cancel();
    if (!loop_) return 0U;
    builtin_binding_ = BuiltinBinding{this, ev};
    return id_ = loop_->scheduleBuiltinAt(at, {&builtinTrampoline, &builtin_binding_});
}

EventId ScheduledEvent::scheduleOwnerLocalBuiltinAt(
    const SimTimeNs at, const BuiltinEvent ev, std::function<bool()> guard) {
    if (!ev) throw std::invalid_argument("scheduled built-in callback is empty");
    cancel();
    if (!loop_) return 0U;
    builtin_binding_ = BuiltinBinding{this, ev};
    return id_ = loop_->scheduleOwnerLocalBuiltinAt(
        at, {&builtinTrampoline, &builtin_binding_}, std::move(guard));
}

void ScheduledEvent::cancel() noexcept {
    if (id_ != 0U && loop_ != nullptr) static_cast<void>(loop_->cancel(id_));
    id_ = 0U;
}

} // namespace fil::sim
