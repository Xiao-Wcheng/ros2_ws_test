// The Snap7 ABI is supplied by these test doubles. No network library is linked.
#include "chassis_control/snap7_transport.hpp"
#include "chassis_control/binding_io.hpp"
#include <stdexcept>

namespace {
uint8_t marker = 0xa4;
unsigned writes = 0;
bool lose_reply = false;
int expected_area = S7_AREA_MK, expected_start = 496, expected_word = S7WLBit;
uint8_t expected_value = 1;
void require(bool ok) {
    if (!ok) throw std::runtime_error("Unexpected Snap7 call or trigger byte");
}
}

extern "C" {
S7Object S7API Cli_Create() { return 1; }
void S7API Cli_Destroy(S7Object* client) { *client=0; }
int S7API Cli_ConnectTo(S7Object, const char*, int, int) { return 0; }
int S7API Cli_Disconnect(S7Object) { return 0; }
int S7API Cli_ReadArea(S7Object,int area,int db,int start,int count,int word,void* data) {
    require(area==S7_AREA_MK && db==0 && start==62 && count==1 && word==S7WLByte);
    *static_cast<uint8_t*>(data)=marker;
    return 0;
}
int S7API Cli_WriteArea(S7Object,int area,int db,int start,int count,int word,void* data) {
    require(area==expected_area && db==0 && start==expected_start && count==1 && word==expected_word);
    require(*static_cast<uint8_t*>(data)==expected_value);
    ++writes;
    marker |= 1;
    return lose_reply ? -1 : 0;
}
int S7API Cli_ErrorText(int,char* text,int) { text[0]=0; return 0; }
}

void testTriggerBit() {
    const auto a=buildAddressMap().at(CMD_BINDING);
    plc::Snap7Transport bus;
    std::array<bool,7> signals{};
    require(!bus.triggerBit(a) && !writes);
    require(bus.connect("mock",0,1));
    require(plc::readTrigger(bus,a,signals) && !signals[0]);
    require(bus.triggerBit(a) && marker==0xa5 && writes==1);
    require(plc::readTrigger(bus,a,signals) && signals[0]);
    marker=0xa4; // Simulate PLC timer returning the bit to zero.
    require(plc::readTrigger(bus,a,signals) && !signals[0] && writes==1);
    lose_reply=true;
    require(!bus.triggerBit(a) && !bus.connected() && writes==2);
    require(bus.connect("mock",0,1) && writes==2);
    lose_reply = false;
    const auto map = buildAddressMap();
    for (auto pair : {std::pair<int,int>{7,25}, {8,483}, {9,485}, {10,404}, {11,405},
                      {24,4800}, {26,610}}) {
        expected_area = pair.first==7 ? S7_AREA_PA : S7_AREA_MK;
        expected_start = pair.second;
        expected_value = pair.first>=24 ? 0 : 1;
        expected_word = pair.first==26 ? S7WLByte : S7WLBit;
        require(bus.write(map.at(pair.first), &expected_value));
    }
    const uint8_t zero=0, one=1;
    require(!bus.write(a, &zero));
    require(!bus.write(map.at(CMD_HORIZONTAL_COMPLETE_RESET), &one));
    require(!bus.write(map.at(CMD_VERTICAL_COMPLETE_RESET), &one));
    require(writes==9);
}
