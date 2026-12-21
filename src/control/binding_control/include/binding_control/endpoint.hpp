#pragma once

#include "binding_control/cycle.hpp"
#include <functional>
#include <utility>

namespace binding_control {
enum class Operation : uint8_t { Start=1, Confirm=2, Acknowledge=3, Initialize=4 };

// Only the bridge owns the transport. A service request, a poll and a chassis
// command always execute serially in the bridge's single-threaded executor.
class Endpoint {
public:
    using Read = std::function<bool(Signals&)>;
    using Check = std::function<bool()>;
    using Clock = std::function<double()>;

    Endpoint(std::string mode, uint64_t session, double wait, double timeout, Read read,
             Check fire, Check available, Check owner, Clock clock, std::function<void()> invalidate = {})
        : mode_(std::move(mode)), session_(session), cycle_(wait,timeout),
          read_(std::move(read)), fire_(std::move(fire)), available_(std::move(available)),
          owner_(std::move(owner)), clock_(std::move(clock)),
          invalidate_(std::move(invalidate)) {
        if ((mode_!="hardware" && mode_!="observe" && mode_!="mock" && !triggerOnly()) || !session_)
            throw std::invalid_argument("Invalid binding endpoint");
    }

    const Cycle& cycle() const { return cycle_; }
    const Signals& signals() const { return signals_; }
    const std::string& mode() const { return mode_; }
    uint64_t session() const { return session_; }
    bool triggerOnly() const { return mode_=="trigger_only" || mode_=="mock_trigger_only"; }
    // A latched fault always takes priority. Only after its original ID is
    // acknowledged can the operator perform the new initial clearance check.
    bool needsCheck() const { return triggerOnly() && !checked_ && !cycle_.faulted(); }
    bool valid() const { return valid_; }
    bool ready() const {
        if (needsCheck() || !valid_ || cycle_.blocks() || mode_=="observe" || !available_() || signals_[Trigger])
            return false;
        if (triggerOnly()) return true;
        return !signals_[Busy] && !signals_[Done] && !signals_[Fault] &&
            signals_[Standstill] && signals_[AtPoint] && signals_[Permit];
    }

    // Never release the chassis while the tool is in the tying position.
    bool chassisClear() {
        if (needsCheck() || cycle_.blocks() || !sample()) return false;
        return !signals_[Trigger] && !signals_[Busy] && !signals_[Fault] && !signals_[AtPoint];
    }

    std::string request(const std::string& target, uint64_t session, uint64_t id,
                        Operation operation, bool confirmed) {
        if (mode_=="observe" || target!=mode_ || session!=session_)
            return "Wrong target, read-only mode or expired session";
        if (cycle_.active()) return "Binding in progress";
        if (!available_()) return "PLC or chassis not idle";
        if (!sample()) return "No valid PLC sample or unique bridge";
        if (triggerOnly()) {
            if (!confirmed) return "Explicit operator confirmation required";
            // A previous session may have ended before a tie was inspected.
            // Clearing the PLC timer cannot prove that the mechanism is clear.
            if (needsCheck()) {
                if (operation!=Operation::Initialize || id!=0 || signals_[Trigger])
                    return "Initial operator check and low PLC bit required";
                checked_=true;
                return {};
            }
            if (cycle_.faulted() && operation!=Operation::Acknowledge)
                return "Acknowledge the pending fault ID before initialization";
            if (operation==Operation::Start) {
                auto error=cycle_.triggerOnly(id,signals_[Trigger],fire_);
                // An unconfirmed write invalidates the pre-write sample now,
                // even if the transport reconnects before the next poll.
                if (cycle_.faulted()) lost();
                return error;
            }
            if ((operation==Operation::Confirm || operation==Operation::Acknowledge) &&
                id && id==cycle_.id() && cycle_.confirm(signals_[Trigger],operation==Operation::Acknowledge))
                return {};
            return "Check operation, ID, pending state and trigger low";
        }
        if (operation==Operation::Acknowledge && confirmed) {
            if (id && id==cycle_.id() && cycle_.reset(signals_)) return {};
            return "Check fault ID, standstill and PLC reset";
        }
        if (operation!=Operation::Start) return "Invalid operation or missing confirmation";
        return cycle_.start(id, signals_, clock_(), fire_);
    }

    void poll() {
        if (!sample()) return;
        cycle_.poll(signals_,clock_());
    }
    void lost() {
        // A trigger could have been set and cleared during the gap. Keep the
        // session and consumed IDs, but withdraw the operator's old clearance.
        checked_ = false;
        valid_ = false;
        signals_.fill(false);
        cycle_.lost();
        if (invalidate_) invalidate_();
    }
private:
    bool sample() {
        if (!owner_() || !read_(signals_)) { lost(); return false; }
        valid_ = true;
        return true;
    }

    const std::string mode_;
    const uint64_t session_;
    Cycle cycle_;
    Read read_;
    Check fire_, available_, owner_;
    Clock clock_;
    std::function<void()> invalidate_;
    Signals signals_{};
    bool valid_{false}, checked_{false};
};
} // namespace binding_control
