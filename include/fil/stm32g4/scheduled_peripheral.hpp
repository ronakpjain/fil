#pragma once

#include "fil/stm32g4/peripheral.hpp"

#include <memory>
#include <stdexcept>
#include <utility>

namespace fil::stm32g4 {

/** @brief Register peripheral with one replaceable simulated-time deadline. */
class ScheduledPeripheral : public RegisterPeripheral {
public:
    using Clock = sim::SimTimeNs;
    using RegisterPeripheral::RegisterPeripheral;

    ~ScheduledPeripheral() override { cancelScheduled(); }

    [[nodiscard]] virtual std::optional<Clock> nextDeadline() const { return deadline_; }

    /** @brief Consume the deadline, passing its original timestamp to the callback. */
    virtual void runDue(Clock now) {
        if (!deadline_ || *deadline_ > now) return;
        const Clock deadline = *deadline_;
        auto callback = std::move(callback_);
        cancelScheduled();
        callback(deadline);
    }

    virtual void cancelAll() { cancelScheduled(); }

protected:
    void scheduleAt(Clock when, std::function<void(Clock)> callback) {
        if (!callback) throw std::invalid_argument("peripheral callback is empty");
        cancelScheduled();
        if (auto* loop = eventLoop()) {
            const std::weak_ptr<const std::uint64_t> lifetime = generation_;
            const auto expected = *generation_;
            event_ = loop->scheduleAt(when, [this, when, lifetime, expected] {
                // EventLoop observers run before dispatch and may reset,
                // reschedule, or destroy a peripheral with a dequeued event.
                const auto generation = lifetime.lock();
                if (!generation || *generation != expected) return;
                event_ = 0;
                runDue(when);
            });
        }
        deadline_ = when;
        callback_ = std::move(callback);
    }

    void cancelScheduled() noexcept {
        ++*generation_;
        if (event_ != 0) {
            static_cast<void>(eventLoop()->cancel(event_));
            event_ = 0;
        }
        deadline_.reset();
        callback_ = {};
    }

    /** @brief Derived reset handlers must call this before rebuilding their state. */
    void onReset() override { cancelAll(); }

private:
    std::shared_ptr<std::uint64_t> generation_ = std::make_shared<std::uint64_t>(0);
    sim::EventId event_{0};
    std::optional<Clock> deadline_;
    std::function<void(Clock)> callback_;
};

} // namespace fil::stm32g4
