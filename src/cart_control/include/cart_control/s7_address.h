#ifndef S7_ADDRESS_H
#define S7_ADDRESS_H

#include <cstdint>
#include <map>

// S7 区域类型（与 Snap7 常量对齐）。
enum S7Area {
    S7_AREA_PE = 0x81,  // 输入区 I
    S7_AREA_PA = 0x82,  // 输出区 Q
    S7_AREA_MK = 0x83,  // 标志区 M
    S7_AREA_DB = 0x84,  // 数据块 DB
};

// 数据类型：0=BIT, 1=BYTE, 2=WORD, 3=DWORD, 4=REAL,
//           5=BIT_CLEAR(只写0), 6=BYTE_CLEAR(只写0)。
struct S7Address {
    int area;
    int dbNumber;
    int startByte;
    int startBit;
    int dataType;
    int dataSize;
};

// ===== 旧 Qt 稳定版中已经验证的运动命令 =====
constexpr uint8_t CMD_BINDING                      = 6;
// 名称仅保留源代码兼容；现场确认 Q3.1 不能中途停止当前运动段。
constexpr uint8_t CMD_EMERGENCY_STOP               = 7;
constexpr uint8_t CMD_HORIZONTAL_FWD               = 8;
constexpr uint8_t CMD_HORIZONTAL_BWD               = 9;
constexpr uint8_t CMD_VERTICAL_FWD                 = 10;
constexpr uint8_t CMD_VERTICAL_BWD                 = 11;
constexpr uint8_t CMD_SET_FORWARD_DISTANCE         = 12;
constexpr uint8_t CMD_SET_HORIZONTAL_REBAR_COUNT   = 13;
constexpr uint8_t CMD_SET_FORWARD_SPEED            = 14;
constexpr uint8_t CMD_SET_HORIZONTAL_SPEED         = 15;
// 仅供原 Modbus 历史入口编译；S7 运动流程不发送这个命令。
constexpr uint8_t CMD_START                        = 16;

// 兼容旧名称。MD150 的真实语义是“本次横移需要经过的钢筋根数”。
constexpr uint8_t CMD_SET_HORIZONTAL_DISTANCE = CMD_SET_HORIZONTAL_REBAR_COUNT;

// ===== 旧 Qt 的运动完成握手 =====
// 反向核对稳定版 Qt 可执行程序：
//   23 = 读取 MB600（整个 BYTE，非只读 M600.0）
//   24 = 向 M600.0 写 false，复位横移完成锁存
//   25 = 读取 MB610（整个 BYTE）
//   26 = 向 MB610 写 0，复位纵移完成锁存
constexpr uint8_t CMD_HORIZONTAL_COMPLETE_READ     = 23;
constexpr uint8_t CMD_HORIZONTAL_COMPLETE_RESET    = 24;
constexpr uint8_t CMD_VERTICAL_COMPLETE_READ       = 25;
constexpr uint8_t CMD_VERTICAL_COMPLETE_RESET      = 26;

inline const char* cmdName(uint8_t cmd) {
    switch (cmd) {
        case CMD_BINDING:                      return "绑扎钢筋";
        case CMD_EMERGENCY_STOP:               return "历史Q3.1命令(非中途停车)";
        case CMD_HORIZONTAL_FWD:               return "横移前进(左)";
        case CMD_HORIZONTAL_BWD:               return "横移后退(右)";
        case CMD_VERTICAL_FWD:                 return "纵移前进";
        case CMD_VERTICAL_BWD:                 return "纵移后退";
        case CMD_SET_FORWARD_DISTANCE:         return "设置前进距离";
        case CMD_SET_HORIZONTAL_REBAR_COUNT:   return "设置横移钢筋根数";
        case CMD_SET_FORWARD_SPEED:            return "设置前进速度";
        case CMD_SET_HORIZONTAL_SPEED:         return "设置横移速度";
        case CMD_HORIZONTAL_COMPLETE_READ:     return "读取横移完成";
        case CMD_HORIZONTAL_COMPLETE_RESET:    return "复位横移完成";
        case CMD_VERTICAL_COMPLETE_READ:       return "读取纵移完成";
        case CMD_VERTICAL_COMPLETE_RESET:      return "复位纵移完成";
        default:                               return "未知命令";
    }
}

inline std::map<uint8_t, S7Address> buildAddressMap() {
    return {
        // 位命令。
        {CMD_BINDING,        {S7_AREA_MK, 0, 62, 0, 0, 1}},
        {CMD_EMERGENCY_STOP, {S7_AREA_PA, 0,  3, 1, 0, 1}},
        {CMD_HORIZONTAL_FWD, {S7_AREA_MK, 0, 60, 3, 0, 1}},
        {CMD_HORIZONTAL_BWD, {S7_AREA_MK, 0, 60, 5, 0, 1}},
        {CMD_VERTICAL_FWD,   {S7_AREA_MK, 0, 50, 4, 0, 1}},
        {CMD_VERTICAL_BWD,   {S7_AREA_MK, 0, 50, 5, 0, 1}},

        // 运动参数。
        {CMD_SET_FORWARD_DISTANCE,       {S7_AREA_MK, 0,  80, 0, 4, 4}},
        {CMD_SET_FORWARD_SPEED,          {S7_AREA_MK, 0, 100, 0, 3, 4}},
        {CMD_SET_HORIZONTAL_SPEED,       {S7_AREA_MK, 0, 120, 0, 3, 4}},
        {CMD_SET_HORIZONTAL_REBAR_COUNT, {S7_AREA_MK, 0, 150, 0, 3, 4}},

        // Qt 稳定版完成握手。横移读取必须读整个 MB600。
        {CMD_HORIZONTAL_COMPLETE_READ,  {S7_AREA_MK, 0, 600, 0, 1, 1}},
        {CMD_HORIZONTAL_COMPLETE_RESET, {S7_AREA_MK, 0, 600, 0, 5, 1}},
        {CMD_VERTICAL_COMPLETE_READ,    {S7_AREA_MK, 0, 610, 0, 1, 1}},
        {CMD_VERTICAL_COMPLETE_RESET,   {S7_AREA_MK, 0, 610, 0, 6, 1}},
    };
}

#endif  // S7_ADDRESS_H
