#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace binding_control {
// Bit order shared with the field map. All signals are active high.
enum Signal { Trigger, Busy, Done, Fault, Standstill, AtPoint, Permit };
using Signals = std::array<bool, 7>;
enum class Phase : uint8_t { Idle, WaitBusy, Busy, Succeeded, Fault, Unconfirmed, OperatorConfirmed };

class Cycle {
public:
    Cycle(double wait_busy, double total) : wait_(wait_busy), total_(total) {
        if (!(wait_ > 0 && wait_ < total_ && std::isfinite(total_)))
            throw std::invalid_argument("Expected 0 < busy timeout < cycle timeout");
    }

    Phase phase() const { return phase_; }
    uint64_t id() const { return id_; }
    const std::string& detail() const { return detail_; }
    bool active() const { return phase_ == Phase::WaitBusy || phase_ == Phase::Busy; }
    bool faulted() const { return phase_ == Phase::Fault; }
    bool blocks() const { return active() || faulted() || phase_==Phase::Unconfirmed; }

    template<class Write>
    std::string start(uint64_t id, const Signals& s, double now, Write write) {
        if (!id || id <= id_) return "ID must increase within this session";
        if (blocks()) return "Cycle active or fault latched";
        if (!quiet(s) || !s[AtPoint] || !s[Permit])
            return "Check trigger, busy, done, fault, standstill, arm and enable";
        id_ = id;  // Even an uncertain write consumes the ID.
        started_ = now;
        phase_ = Phase::WaitBusy;
        detail_ = "Waiting for a new busy signal";
        if (!write()) {
            fail("Unconfirmed bit write; inspect gun, never replay");
            return detail_;
        }
        return {};
    }

    void poll(const Signals& s, double now) {
        if (!active()) return;
        if (s[Fault]) return fail("PLC gun fault");
        if (!s[Standstill] || !s[AtPoint] || !s[Permit]) return fail("Interlock lost");
        if (now < started_ || now - started_ >= total_) return fail("Cycle timeout");
        if (phase_ == Phase::WaitBusy) {
            if (now - started_ >= wait_) return fail("Busy timeout");
            if (s[Done]) return fail("Completion before busy");
            if (!s[Busy]) return;
            phase_ = Phase::Busy;
            detail_ = "PLC busy";
        } else if (s[Done] && !s[Busy]) {
            if (s[Trigger]) return fail("Trigger not cleared by PLC");
            phase_ = Phase::Succeeded;
            detail_ = "PLC reported completion";
        }
    }

    // One-bit PLC: the falling edge only re-arms the trigger. No PLC result
    // exists. The operator must inspect the mechanism and close the cycle.
    template<class Write>
    std::string triggerOnly(uint64_t id, bool high, Write write) {
        if (!id || id<=id_ || blocks() || high)
            return "Check ID, pending cycle and trigger low";
        id_=id;
        if (!write()) {
            fail("Trigger write outcome unknown; inspect gun");
            return detail_;
        }
        phase_=Phase::Unconfirmed;
        detail_="Trigger written; awaiting operator confirmation";
        return {};
    }

    bool confirm(bool high, bool fault_ack) {
        if (high || phase_!=(fault_ack ? Phase::Fault : Phase::Unconfirmed)) return false;
        phase_=fault_ack ? Phase::Idle : Phase::OperatorConfirmed;
        detail_=fault_ack ? "Host fault acknowledged" : "Operator confirmed; no PLC result";
        return true;
    }

    void lost() { if (active() || phase_==Phase::Unconfirmed) fail("Connection or bridge ownership lost; outcome unknown"); }
    bool reset(const Signals& s) {
        if (!faulted() || !quiet(s)) return false;
        phase_ = Phase::Idle;
        detail_ = "Host fault acknowledged";
        return true;
    }

private:
    static bool quiet(const Signals& s) {
        return s[Standstill] && !s[Trigger] && !s[Busy] && !s[Done] && !s[Fault];
    }
    void fail(const std::string& why) { phase_ = Phase::Fault; detail_ = why; }
    const double wait_, total_;
    double started_{};
    uint64_t id_{};
    Phase phase_{Phase::Idle};
    std::string detail_{"Idle"};
};
}  // namespace binding_control
