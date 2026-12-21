#include "binding_control/cycle.hpp"
#include <iostream>
#include <stdexcept>

#define CHECK(x) do { if (!(x)) throw std::runtime_error(std::to_string(__LINE__) + " " #x); } while(0)

using namespace binding_control;

int main() {
    const Signals ready{false,false,false,false,true,true,true};
    for (int i = 0; i < 7; ++i) {
        auto state = ready;
        state[i] = !state[i];
        Cycle c(1, 5);
        int writes = 0;
        CHECK(!c.start(1, state, 0, [&] { ++writes; return true; }).empty());
        CHECK(!writes && !c.active());
    }
    for (int scenario = 0; scenario <= 11; ++scenario) {
        Cycle c(1, 5);
        auto s = ready;
        int writes = 0;
        const auto start = [&](uint64_t id) {
            return c.start(id, s, 10, [&] { ++writes; return scenario != 1; });
        };
        CHECK(!start(0).empty() && !writes);
        CHECK(start(5).empty() == (scenario != 1));
        CHECK(writes == 1 && c.id() == 5 && c.blocks());
        CHECK(!start(6).empty() && writes == 1);
        if (scenario == 1) {
            CHECK(c.faulted() && c.reset(s));
            CHECK(!start(5).empty() && writes == 1);
            continue;
        }
        CHECK(!c.reset(s));
        CHECK(c.phase() == Phase::WaitBusy);
        s[Trigger] = true;
        c.poll(s, 10.1);
        CHECK(c.phase() == Phase::WaitBusy);
        s[Trigger] = false;
        if (scenario == 2) c.lost();
        if (scenario == 3) s[Done] = true;
        if (scenario == 4) s[Fault] = true;
        if (scenario == 5) s[Standstill] = false;
        if (scenario == 6) s[AtPoint] = false;
        if (scenario == 7) s[Permit] = false;
        s[Busy] = true;
        c.poll(s, scenario == 8 ? 11.01 : 10.2);
        if (scenario == 0 || scenario >= 9) CHECK(c.phase() == Phase::Busy);
        s = ready;
        s[Done] = true;
        s[Trigger] = scenario == 9;
        if (scenario == 10) c.lost();
        c.poll(s, scenario == 11 ? 15.0 : 11.2);
        CHECK(writes == 1 && !c.active());
        if (!scenario) {
            CHECK(c.phase() == Phase::Succeeded && !c.blocks());
            CHECK(!start(7).empty());  // stale completion
        } else {
            CHECK(c.faulted() && c.blocks());
            CHECK(!c.reset(s)); // cannot release on stale completion or held trigger
            CHECK(c.reset(ready));
        }
        s = ready;
        CHECK(!start(5).empty() && !start(4).empty());
        CHECK(start(8).empty() && writes == 2);
    }
    std::cout << "Binding handshake tests passed\n";
}
