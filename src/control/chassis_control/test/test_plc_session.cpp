// Tests run with an in-memory transport. No ROS context, Snap7, socket or PLC.
#include "chassis_control/plc_session.hpp"
#include <iostream>
#include <stdexcept>
#include <vector>
#include <limits>

#define CHECK(condition) do { if (!(condition)) throw std::runtime_error( \
    std::string("line ") + std::to_string(__LINE__) + ": " #condition); } while (0)

struct Memory : plc::Transport {
    std::map<int, uint8_t> mem;
    std::vector<int> writes;
    bool offline = false, ignore_reset = false;
    int lost_reply_at = -1;
    bool change_adjacent = false;
    bool read(const S7Address& a, uint8_t& v) override {
        if (offline) return false;
        v = mem[a.startByte];
        return true;
    }
    bool write(const S7Address& a, const uint8_t* bytes) override {
        if (offline) return false;
        writes.push_back(a.startByte);
        if (!ignore_reset || a.startByte < 600) {
            if (a.dataType == 0 || a.dataType == 5) {
                // Another PLC writer sets bit 7 between the read and the write.
                if (change_adjacent) mem[a.startByte] |= 0x80;
                CHECK(bytes[0] == (a.dataType == 0 ? 1 : 0));
                const auto mask = 1u << a.startBit;
                if (bytes[0]) mem[a.startByte] |= mask;
                else mem[a.startByte] &= ~mask;
            } else {
                for (int i = 0; i < a.dataSize; ++i) mem[a.startByte + i] = bytes[i];
            }
        }
        return lost_reply_at != a.startByte;
    }
};

int main() {
    using namespace plc;
    CHECK(allowed(Port::Auto, 10, 78, 1, 1));
    CHECK(!allowed(Port::Auto, 10, 0, 1, 1));
    CHECK(!allowed(Port::Auto, 10, 78, 1, 2));
    CHECK(!allowed(Port::Auto, 10, 78, 2, 1));
    CHECK(!allowed(Port::Auto, 7, 78, 1, 1));
    CHECK(!allowed(Port::Manual, 10, 78, 1, 1));
    CHECK(allowed(Port::Manual, 10, 0, 1, 1));
    CHECK(allowed(Port::Setpoint, 13, 0, 1, 1));
    CHECK(!allowed(Port::Setpoint, 8, 0, 1, 1));
    CHECK(!allowed(Port::Setpoint, 6, 0, 1, 1));
    CHECK(!allowed(Port::Setpoint, 14, 9, 1, 1));
    CHECK(!allowed(Port::Manual, CMD_BINDING, 0, 1, 1));
    const auto map = buildAddressMap();
    {
        Memory bus;
        Session s(bus, map, 10, 0.15);
        CHECK(!s.send(CMD_BINDING, 0, 0, 0).empty());
        CHECK(bus.writes.empty());
    }
    CHECK(validate(map).empty());
    {
        Memory bus;
        Session s(bus, map, 10, 0.15);
        bus.change_adjacent = true;
        CHECK(s.send(12, 200, 1, 0).empty());
        CHECK(s.send(14, 50, 2, 0).empty());
        CHECK(s.send(10, 0, 3, 0).empty());
        CHECK(bus.mem[50] == 0x90);
    }
    {
        Memory bus;
        Session s(bus, map, 10, 0.15);
        bus.change_adjacent = true;
        CHECK(s.send(13, 1, 1, 0).empty());
        CHECK(s.send(15, 25, 2, 0).empty());
        CHECK(!s.send(8, 0, 3, 0).empty());
        CHECK(s.faulted() && bus.mem[600] == 0x80 && bus.mem[60] == 0);
    }
    for (int invalid_bit : {-1, 8}) {
        auto bad = map;
        bad.at(8).startBit = invalid_bit;
        CHECK(!validate(bad).empty());
    }
    auto bad = map;
    bad.at(23).startByte = 603;
    CHECK(!validate(bad).empty());
    bad = map;
    bad.at(14).startByte = 81;
    CHECK(!validate(bad).empty());
    CHECK(ack(12, true, 0) == "cmd=12;ok=1");
    CHECK(ack(14, false, 984) == "cmd=14;ok=0;id=984");
    {
        Memory bus;
        Session s(bus, map, 10, 0.15);
        CHECK(s.ready() && bus.writes.empty());
        CHECK(s.send(12, 200, 1, 0).empty());
        CHECK(bus.mem[80] == 0x43 && bus.mem[81] == 0x48 && bus.mem[82] == 0 && bus.mem[83] == 0);
        CHECK(s.send(14, 50, 2, 0).empty());
        CHECK(bus.mem[100] == 0 && bus.mem[101] == 0 && bus.mem[102] == 0 && bus.mem[103] == 50);
        bus.mem[50] = 0x02;
        bus.mem[610] = 1;  // previous completion is not the new segment
        CHECK(s.send(10, 0, 3, 0).empty());
        CHECK(bus.mem[50] == 0x12 && bus.mem[610] == 0 && !s.ready());
        CHECK(s.poll(11).empty() && !s.faulted()); // expected duration 4 + 10
        bus.mem[610] = 1;
        CHECK(s.poll(12) == "longitudinal;id=3");
        CHECK(bus.mem[610] == 0 && s.poll(13).empty() && s.ready());
        const auto count = bus.writes.size();
        CHECK(!s.send(10, 0, 3, 15).empty() && bus.writes.size() == count);
    }
    {
        Memory bus;
        Session s(bus, map, 10, 0.15);
        CHECK(s.send(13, 3, 0, 0).empty() && bus.mem[153] == 3);
        CHECK(s.send(15, 25, 0, 0).empty() && bus.mem[123] == 25);
        CHECK(s.send(9, 0, 0, 0).empty());
        CHECK(s.poll(25).empty() && !s.faulted()); // 450/25 + 10
        bus.mem[600] = 1;
        CHECK(s.poll(26) == "horizontal" && bus.mem[600] == 0);
    }
    for (const auto& invalid : std::vector<std::pair<int,float>>{
        {12, 0}, {12, -1}, {13, 2.5f}, {13, 1.99999f}, {15, 0},
        {14, std::numeric_limits<float>::infinity()}, {13, 4294967296.f},
        {12, std::numeric_limits<float>::quiet_NaN()}, {23, 0}, {24, 0},
        {25, 0}, {26, 0}, {99, 0}}) {
        Memory bus;
        Session s(bus, map, 10, 0.15);
        CHECK(!s.send(invalid.first, invalid.second, 1, 0).empty());
        CHECK(bus.writes.empty());
    }
    {
        Memory bus;
        Session s(bus, map, 10, 0.15);
        CHECK(!s.send(10, 0, 1, 0).empty()); // never trigger using unconfirmed old setpoints
        CHECK(bus.writes.empty());
    }
    for (int scenario = 0; scenario < 7; ++scenario) {
        Memory bus;
        Session s(bus, map, 10, 0.15);
        CHECK(s.send(13, 1, 1, 0).empty());
        CHECK(s.send(15, 25, 2, 0).empty());
        if (scenario == 0) bus.lost_reply_at = 60;
        if (scenario == 1) { bus.mem[600] = 1; bus.ignore_reset = true; }
        const auto error = s.send(8, 0, 3, 0);
        CHECK(error.empty() == (scenario > 1));
        if (scenario == 1) CHECK(bus.mem[60] == 0);
        if (scenario == 2) bus.offline = true;
        if (scenario == 3) bus.mem[600] = 2; // foreign bit must never indicate completion
        if (scenario == 4) { bus.mem[600] = 1; bus.ignore_reset = true; }
        if (scenario == 5) CHECK(!s.send(14, 50, 4, 1).empty()); // busy
        CHECK(s.poll(scenario == 6 ? 17 : 1).empty());
        CHECK(s.faulted() && !s.ready());
        bus.offline = false;
        const auto count = bus.writes.size();
        CHECK(!s.send(8, 0, 5, 18).empty() && bus.writes.size() == count);
        CHECK(s.poll(20).empty()); // reconnect must not clear fault or fabricate completion
    }
    // Timeout takes priority over an unobserved, late edge.
    {
        Memory bus;
        Session s(bus, map, 10, 0.15);
        CHECK(s.send(12, 200, 1, 0).empty());
        CHECK(s.send(14, 50, 2, 0).empty());
        CHECK(s.send(10, 0, 3, 0).empty());
        bus.mem[610] = 1;
        CHECK(s.poll(15).empty() && s.faulted());
        CHECK(bus.mem[610] == 1);
    }
    // A restarted process, an unrelated producer or an old parameter pair
    // cannot supply a trigger for another session.
    for (uint64_t id : {0, 4, 100}) {
        Memory bus;
        Session s(bus, map, 10, 0.15);
        CHECK(s.send(12, 200, 1, 0).empty());
        CHECK(s.send(14, 50, 2, 0).empty());
        CHECK(!s.send(10, 0, id, 0).empty() && bus.writes.size() == 2);
    }
    {
        Memory bus;
        Session s(bus, map, 10, 0.15);
        CHECK(s.send(12, 200, 1, 0).empty());
        CHECK(s.send(14, 50, 2, 0).empty());
        s.disconnected();
        CHECK(!s.send(10, 0, 3, 0).empty() && bus.writes.size() == 2);
    }
    std::cout << "PLC session offline tests passed\n";
}
