/**
 * PLC 只读诊断工具
 *
 * 用途：
 *   1. 扫描 I/Q/M/DB 区，辅助确认 PLC 当前状态；
 *   2. 正确读取已确认的运动设定寄存器；
 *   3. 用 --watch-motion 只读监视 M50.4/M50.5/M60.3/M60.5，
 *      验证 PLC 是否在动作完成后自动清除运动位。
 *
 * 重要：本工具不向 PLC 写任何内容，也不把 MD80/100/120/150 当作 odom。
 *
 * 用法：
 *   plc_scanner <plc_ip> [rack] [slot]
 *   plc_scanner <plc_ip> [rack] [slot] --watch-motion
 */

#include "snap7.h"
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <vector>

namespace {

volatile std::sig_atomic_t g_keep_running = 1;

void handleSignal(int) {
    g_keep_running = 0;
}

const char* areaName(int area) {
    switch (area) {
        case 0x81: return "PE(I) ";
        case 0x82: return "PA(Q) ";
        case 0x83: return "MK(M) ";
        case 0x84: return "DB    ";
        default:   return "?     ";
    }
}

bool readAndDump(
    S7Object client,
    int area,
    int db,
    int startByte,
    int size,
    int wordLen)
{
    std::vector<byte> buf(size);
    int ret = Cli_ReadArea(
        client, area, db, startByte, size, wordLen, buf.data());
    if (ret != 0) {
        char err[1024];
        Cli_ErrorText(ret, err, sizeof(err));
        std::printf("  [错误] 无法读取 %s byte=%d..%d: %s\n",
                    areaName(area), startByte, startByte + size - 1, err);
        return false;
    }

    bool allZero = true;
    for (int i = 0; i < size; ++i) {
        if (buf[i] != 0) {
            allZero = false;
            break;
        }
    }

    std::printf("  %s byte=%04d..%04d: ",
                areaName(area), startByte, startByte + size - 1);
    if (allZero) {
        std::printf("[全零]\n");
        return true;
    }

    std::printf("\n");
    for (int i = 0; i < size; ++i) {
        if (buf[i] == 0) {
            continue;
        }
        std::printf("    byte %d = 0x%02X (", startByte + i, buf[i]);
        for (int bit = 7; bit >= 0; --bit) {
            std::printf("%d", (buf[i] >> bit) & 1);
            if (bit == 4) {
                std::printf(" ");
            }
        }
        std::printf(")\n");
    }
    return true;
}

void scanMArea(S7Object client) {
    std::printf("\n========== M 区 (MK) 扫描 ==========\n");
    readAndDump(client, 0x83, 0, 0, 32, S7WLByte);
    readAndDump(client, 0x83, 0, 32, 68, S7WLByte);
    readAndDump(client, 0x83, 0, 100, 100, S7WLByte);
    readAndDump(client, 0x83, 0, 200, 56, S7WLByte);
}

void scanQArea(S7Object client) {
    std::printf("\n========== Q 区 (PA) 输出扫描 ==========\n");
    readAndDump(client, 0x82, 0, 0, 16, S7WLByte);
}

void scanIArea(S7Object client) {
    std::printf("\n========== I 区 (PE) 输入扫描 ==========\n");
    readAndDump(client, 0x81, 0, 0, 16, S7WLByte);
}

void scanDBArea(S7Object client) {
    std::printf("\n========== DB 数据块扫描 ==========\n");
    for (int db = 1; db <= 10; ++db) {
        std::vector<byte> buf(32);
        int ret = Cli_ReadArea(
            client, 0x84, db, 0, 32, S7WLByte, buf.data());

        if (ret != 0) {
            char err[1024];
            Cli_ErrorText(ret, err, sizeof(err));
            std::printf("  DB%d: 无法读取 — %s\n", db, err);
            continue;
        }

        bool allZero = true;
        for (byte value : buf) {
            if (value != 0) {
                allZero = false;
                break;
            }
        }
        std::printf("  DB%d: 存在%s\n", db, allZero ? " (前32字节全零)" : "");

        if (db == 1) {
            std::printf("  DB1 详细扫描 (前100字节):\n");
            readAndDump(client, 0x84, 1, 0, 100, S7WLByte);
        }
    }
}

bool readReal(S7Object client, int startByte, float& value) {
    byte data[4] = {0, 0, 0, 0};
    int ret = Cli_ReadArea(
        client, 0x83, 0, startByte, 1, S7WLReal, data);
    if (ret != 0) {
        return false;
    }

    const uint8_t hostBytes[4] = {data[3], data[2], data[1], data[0]};
    std::memcpy(&value, hostBytes, sizeof(value));
    return true;
}

bool readDWord(S7Object client, int startByte, uint32_t& value) {
    byte data[4] = {0, 0, 0, 0};
    int ret = Cli_ReadArea(
        client, 0x83, 0, startByte, 1, S7WLDWord, data);
    if (ret != 0) {
        return false;
    }

    value =
        (static_cast<uint32_t>(data[0]) << 24) |
        (static_cast<uint32_t>(data[1]) << 16) |
        (static_cast<uint32_t>(data[2]) << 8) |
        static_cast<uint32_t>(data[3]);
    return true;
}

void readKnownMotionParameters(S7Object client) {
    std::printf("\n========== 已确认运动设定寄存器 ==========\n");
    std::printf("说明: 这些是 ROS2/Qt 写给 PLC 的设定值，不是位置反馈/odom。\n");

    float forwardDistanceMm = 0.0F;
    if (readReal(client, 80, forwardDistanceMm)) {
        std::printf("  MD80  (纵移距离设定, REAL): %.1f mm\n", forwardDistanceMm);
    } else {
        std::printf("  MD80  (纵移距离设定): 读取失败\n");
    }

    uint32_t value = 0;
    if (readDWord(client, 100, value)) {
        std::printf("  MD100 (纵移速度设定, DWORD): %u mm/s\n", value);
    } else {
        std::printf("  MD100 (纵移速度设定): 读取失败\n");
    }

    if (readDWord(client, 120, value)) {
        std::printf("  MD120 (横移速度设定, DWORD): %u mm/s\n", value);
    } else {
        std::printf("  MD120 (横移速度设定): 读取失败\n");
    }

    if (readDWord(client, 150, value)) {
        std::printf("  MD150 (横移钢筋根数设定, DWORD): %u 根\n", value);
    } else {
        std::printf("  MD150 (横移钢筋根数设定): 读取失败\n");
    }
}

struct MotionBits {
    bool verticalFwd{false};   // M50.4
    bool verticalBwd{false};   // M50.5
    bool horizontalFwd{false}; // M60.3
    bool horizontalBwd{false}; // M60.5
};

bool readMotionBits(S7Object client, MotionBits& bits) {
    byte m50 = 0;
    byte m60 = 0;
    if (Cli_ReadArea(client, 0x83, 0, 50, 1, S7WLByte, &m50) != 0) {
        return false;
    }
    if (Cli_ReadArea(client, 0x83, 0, 60, 1, S7WLByte, &m60) != 0) {
        return false;
    }

    bits.verticalFwd = ((m50 >> 4) & 1U) != 0;
    bits.verticalBwd = ((m50 >> 5) & 1U) != 0;
    bits.horizontalFwd = ((m60 >> 3) & 1U) != 0;
    bits.horizontalBwd = ((m60 >> 5) & 1U) != 0;
    return true;
}

void printMotionBits(const MotionBits& bits) {
    std::printf(
        "M50.4纵移前=%d  M50.5纵移后=%d  M60.3横移前=%d  M60.5横移后=%d\n",
        bits.verticalFwd ? 1 : 0,
        bits.verticalBwd ? 1 : 0,
        bits.horizontalFwd ? 1 : 0,
        bits.horizontalBwd ? 1 : 0);
    std::fflush(stdout);
}

bool motionBitsEqual(const MotionBits& a, const MotionBits& b) {
    return a.verticalFwd == b.verticalFwd &&
           a.verticalBwd == b.verticalBwd &&
           a.horizontalFwd == b.horizontalFwd &&
           a.horizontalBwd == b.horizontalBwd;
}

void watchMotionBits(S7Object client) {
    std::printf("\n========== --watch-motion 只读监视 ==========\n");
    std::printf("每100 ms读取一次；只在状态变化时打印。Ctrl+C退出。\n");
    std::printf("用于验证动作是否出现 0 -> 1 -> 0；本模式绝不写 PLC。\n\n");

    MotionBits previous;
    bool havePrevious = false;
    while (g_keep_running) {
        MotionBits current;
        if (!readMotionBits(client, current)) {
            std::printf("运动位读取失败；500 ms 后重试。\n");
            std::fflush(stdout);
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            continue;
        }

        if (!havePrevious || !motionBitsEqual(previous, current)) {
            printMotionBits(current);
            previous = current;
            havePrevious = true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

void printUsage(const char* program) {
    std::printf("用法: %s <plc_ip> [rack] [slot] [--watch-motion]\n", program);
    std::printf("示例: %s 192.168.1.10 0 1\n", program);
    std::printf("      %s 192.168.1.10 0 1 --watch-motion\n", program);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        printUsage(argv[0]);
        return 1;
    }

    const char* ip = argv[1];
    int rack = 0;
    int slot = 1;
    bool watchMotion = false;
    int numericArg = 0;

    for (int i = 2; i < argc; ++i) {
        if (std::strcmp(argv[i], "--watch-motion") == 0) {
            watchMotion = true;
            continue;
        }
        if (numericArg == 0) {
            rack = std::atoi(argv[i]);
        } else if (numericArg == 1) {
            slot = std::atoi(argv[i]);
        } else {
            printUsage(argv[0]);
            return 1;
        }
        ++numericArg;
    }

    std::printf("========== PLC 只读诊断工具 ==========\n");
    std::printf("目标: %s (rack=%d, slot=%d)\n", ip, rack, slot);

    S7Object client = Cli_Create();
    if (client == 0) {
        std::printf("[致命错误] 无法创建 S7 客户端\n");
        return 1;
    }

    std::printf("正在连接 PLC...\n");
    int ret = Cli_ConnectTo(client, ip, rack, slot);
    if (ret != 0) {
        char err[1024];
        Cli_ErrorText(ret, err, sizeof(err));
        std::printf("[错误] PLC 连接失败: %s\n", err);
        Cli_Destroy(&client);
        return 1;
    }
    std::printf("PLC 连接成功!\n");

    readKnownMotionParameters(client);

    if (watchMotion) {
        std::signal(SIGINT, handleSignal);
        std::signal(SIGTERM, handleSignal);
        watchMotionBits(client);
    } else {
        scanIArea(client);
        scanQArea(client);
        scanMArea(client);
        scanDBArea(client);
    }

    Cli_Disconnect(client);
    Cli_Destroy(&client);
    std::printf("\n========== 诊断结束 ==========\n");
    return 0;
}
