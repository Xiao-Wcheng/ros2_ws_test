#include "chassis_control/binding_io.hpp"

#include <stdexcept>
#include <tuple>

#define CHECK(condition) do { if (!(condition)) throw std::runtime_error( \
    std::string("line ") + std::to_string(__LINE__) + ": " #condition); } while (0)

namespace {
template<class F> void rejects(F check) {
    try {
        check();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("Invalid PLC configuration accepted");
}

struct FakeBus {
    using Key = std::tuple<int, int, int>;
    std::map<Key, uint8_t> bytes;
    int calls = 0, failOn = -1;

    bool read(const S7Address& a, uint8_t& result) {
        if (++calls == failOn) return false;
        result = bytes.at({a.area, a.dbNumber, a.startByte});
        return true;
    }
};
}  // namespace

#ifdef CHECK_SNAP7_ABI
void testTriggerBit();
#endif

int main() {
#ifdef CHECK_SNAP7_ABI
    testTriggerBit();
#endif
    using namespace plc;
    const auto input = parseFeedback("I0.0");
    CHECK(input.area == S7_AREA_PE && input.dbNumber == 0);
    CHECK(input.startByte == 0 && input.startBit == 0);
    const auto max = parseFeedback("DB65535.DBX65535.7");
    CHECK(max.area == S7_AREA_DB && max.dbNumber == 65535);
    CHECK(max.startByte == 65535 && max.startBit == 7 && max.dataType == 0 && max.dataSize == 1);
    for (const auto* address : {
        "", "M", "M1", "M.1", "M1.", "m1.0", "Q1.0", "M-1.0", "M+1.0", "M1.-1",
        "I1.8", " M1.0", "M1.0 ", "I2.0\n", "DB2.DBX1.0a", "M1.0.1", "M0xff.0",
        "DB.DBX1.2", "DB2.1.2", "DB2.DB1.2", "DB2.DBX.0", "DB2.DBX1.8",
        "DB65536.DBX0.0", "DB1.DBX65536.1", "I65536.0", "M999999999999999999999999.0"
    }) rejects([&] { parseFeedback(address); });

    const auto chassis = buildAddressMap();
    const auto trigger = chassis.at(CMD_BINDING);
    const FeedbackMap points{parseFeedback("M62.7"), parseFeedback("DB12.DBX4.3"),
                             parseFeedback("I62.0"), parseFeedback("DB13.DBX4.3"),
                             parseFeedback("M62.2"), parseFeedback("DB12.DBX4.7")};
    validateBinding(chassis, points);
    auto overridden = chassis;
    overridden.at(CMD_BINDING) = parseFeedback("DB12.DBX4.0");
    validateBinding(overridden, points);
    overridden.erase(CMD_BINDING);
    rejects([&] { validateBinding(overridden, points); });
    for (const auto& address : {
        parseFeedback("I62.1"), parseFeedback("M60.1"), parseFeedback("M82.0"),
        points[1], S7Address{S7_AREA_PA, 0, 62, 0, 0, 1}, S7Address{S7_AREA_MK, 0, 62, 0, 4, 4}
    }) {
        overridden[CMD_BINDING] = address;
        rejects([&] { validateBinding(overridden, points); });
    }
    for (const auto& address : {
        trigger, points[1], parseFeedback("M50.7"), parseFeedback("M83.2"),
        parseFeedback("M610.7"), S7Address{S7_AREA_PA, 0, 62, 1, 0, 1},
        S7Address{S7_AREA_MK, 12, 2, 0, 0, 1}, S7Address{S7_AREA_DB, 1, 2, 8, 0, 1}
    }) {
        auto wrong = points;
        wrong[0] = address;
        rejects([&] { validateBinding(chassis, wrong); });
    }

    FakeBus bus;
    validateBinding(chassis);
    auto conflict=chassis;
    conflict.at(CMD_BINDING)=parseFeedback("M60.1");
    rejects([&] {validateBinding(conflict);});
    bus.bytes[{S7_AREA_MK, 0, 62}]=0x80;
    std::array<bool,7> single{};
    CHECK(readTrigger(bus,trigger,single) && !single[0]);
    bus.bytes[{S7_AREA_MK, 0, 62}]=0x81;
    CHECK(readTrigger(bus,trigger,single) && single[0] && !single[1] && !single[6]);
    CHECK(bus.calls==2);
    bus.calls=0;
    bus.bytes[{S7_AREA_MK, 0, 62}] = 0x05;
    bus.bytes[{S7_AREA_PE, 0, 62}] = 0;
    bus.bytes[{S7_AREA_DB, 12, 4}] = 0x88;
    bus.bytes[{S7_AREA_DB, 13, 4}] = 0;
    std::array<bool, 7> out{};
    CHECK(readBinding(bus, trigger, points, out));
    const std::array<bool, 7> expected{true, false, true, false, false, true, true};
    CHECK(out == expected && bus.calls == 4);
    bus.bytes[{S7_AREA_MK, 0, 62}] = 0x80;
    for (int i = 1; i <= 4; ++i) {
        bus.calls = 0;
        bus.failOn = i;
        CHECK(!readBinding(bus, trigger, points, out));
        CHECK(out == expected && bus.calls == i);
    }
    bus.failOn = -1;
    CHECK(readBinding(bus, trigger, points, out));
    CHECK(!out[0] && out[1] && !out[5]);
}
