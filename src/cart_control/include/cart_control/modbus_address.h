#ifndef MODBUS_ADDRESS_H
#define MODBUS_ADDRESS_H

#include <cstdint>
#include <map>
#include <string>

// ===== Modbus TCP 功能码 =====
constexpr uint8_t MODBUS_FC_READ_COILS               = 0x01;
constexpr uint8_t MODBUS_FC_READ_DISCRETE_INPUTS      = 0x02;
constexpr uint8_t MODBUS_FC_READ_HOLDING_REGISTERS    = 0x03;
constexpr uint8_t MODBUS_FC_READ_INPUT_REGISTERS      = 0x04;
constexpr uint8_t MODBUS_FC_WRITE_SINGLE_COIL         = 0x05;
constexpr uint8_t MODBUS_FC_WRITE_SINGLE_REGISTER     = 0x06;
constexpr uint8_t MODBUS_FC_WRITE_MULTIPLE_COILS      = 0x0F;
constexpr uint8_t MODBUS_FC_WRITE_MULTIPLE_REGISTERS  = 0x10;

// ===== Modbus 地址结构体 =====
struct ModbusAddress {
    int functionCode;   // 功能码 (FC01-FC06 等)
    int startAddress;   // 起始地址 (线圈/寄存器号，0-based)
    int count;          // 数量 (线圈数或寄存器数)
    int unitId;         // 单元 ID (通常 1 或 255)
    std::string description;  // 功能描述
};

// ===== Modbus 命令常量（与 S7 命令共享 cmd 值 1-8） =====
// 这些命令通过 Modbus TCP 发送到执行机构（伺服驱动器等）
// 根据 PLC地址功能对照表.md 第五节，执行机构通过 Modbus TCP 控制

// ===== 构建 Modbus 地址映射表 =====
// ★ 注意: 以下地址为占位值（根据 PLC地址功能对照表.md，Modbus 地址待确认）
//   实际地址需要通过以下方式获取:
//     1. Wireshark 抓包 (端口 502)
//     2. 原程序源码中的 ModbusClient 类
//     3. conf.ini 配置文件
//   可通过 ROS2 参数在运行时覆盖这些地址
inline std::map<uint8_t, ModbusAddress> buildModbusAddressMap() {
    return {
        // 格式: {命令ID, {功能码, 起始地址, 数量, 单元ID, 描述}}

        // === 线圈操作 (FC05 写单个线圈) ===
        // 1# 伺服 — 前进 (线圈地址待确认，占位值 0)
        {1,  {MODBUS_FC_WRITE_SINGLE_COIL, 0, 1, 1, "1#伺服-前进"}},
        // 1# 伺服 — 后退 (线圈地址待确认，占位值 1)
        // 注意: 横移前进对应不同的伺服(3#)，这里需要根据实际 PLC 程序确定映射

        // === 寄存器操作 (FC06 写单个寄存器) ===
        // 前进速度 (保持寄存器地址待确认)
        {7,  {MODBUS_FC_WRITE_SINGLE_REGISTER, 0, 1, 1, "前进速度"}},
    };
}

#endif // MODBUS_ADDRESS_H
