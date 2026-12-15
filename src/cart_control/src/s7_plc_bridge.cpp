#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "cart_control/msg/cart_command.hpp"
#include "cart_control/s7_address.h"
#include "snap7.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <sstream>
#include <string>

class S7PLCBridge : public rclcpp::Node {
public:
    S7PLCBridge() : Node("s7_plc_bridge") {
        declare_parameter<std::string>("plc_ip", "192.168.1.1");
        declare_parameter<int>("plc_rack", 0);
        declare_parameter<int>("plc_slot", 1);
        declare_parameter<int>("completion_poll_ms", 100);
        declare_parameter<double>("motion_timeout_sec", 100.0);
        declare_parameter<double>("rebar_pitch_m", 0.15);

        declareAddressParams(CMD_BINDING, 0x83, 0, 62, 0);
        declareAddressParams(CMD_EMERGENCY_STOP, 0x82, 0, 3, 1);
        declareAddressParams(CMD_HORIZONTAL_FWD, 0x83, 0, 60, 3);
        declareAddressParams(CMD_HORIZONTAL_BWD, 0x83, 0, 60, 5);
        declareAddressParams(CMD_VERTICAL_FWD, 0x83, 0, 50, 4);
        declareAddressParams(CMD_VERTICAL_BWD, 0x83, 0, 50, 5);
        declareAddressParams(CMD_SET_FORWARD_DISTANCE, 0x83, 0, 80, 0);
        declareAddressParams(CMD_SET_FORWARD_SPEED, 0x83, 0, 100, 0);
        declareAddressParams(CMD_SET_HORIZONTAL_SPEED, 0x83, 0, 120, 0);
        declareAddressParams(CMD_SET_HORIZONTAL_REBAR_COUNT, 0x83, 0, 150, 0);
        declareAddressParams(CMD_HORIZONTAL_COMPLETE_READ, 0x83, 0, 600, 0);
        declareAddressParams(CMD_HORIZONTAL_COMPLETE_RESET, 0x83, 0, 600, 0);
        declareAddressParams(CMD_VERTICAL_COMPLETE_READ, 0x83, 0, 610, 0);
        declareAddressParams(CMD_VERTICAL_COMPLETE_RESET, 0x83, 0, 610, 0);

        client_ = Cli_Create();
        if (client_ == 0) {
            RCLCPP_FATAL(get_logger(), "S7 客户端创建失败");
            rclcpp::shutdown();
            return;
        }

        addr_map_ = buildAddressMap();
        applyAddressOverrides();

        result_pub_ = create_publisher<std_msgs::msg::String>("/cart_result", 10);
        ack_pub_ = create_publisher<std_msgs::msg::String>("/cart_command_ack", 10);
        status_pub_ = create_publisher<std_msgs::msg::String>("/plc_status", 10);
        motion_complete_pub_ = create_publisher<std_msgs::msg::String>(
            "/plc_motion_complete", 10);
        motion_fault_pub_ = create_publisher<std_msgs::msg::String>(
            "/plc_motion_fault", 10);

        cmd_sub_ = create_subscription<cart_control::msg::CartCommand>(
            "/cart_command", 10,
            std::bind(&S7PLCBridge::onCartCommand, this, std::placeholders::_1));
        ready_service_ = create_service<std_srvs::srv::Trigger>(
            "/cart_ready",
            [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
                if (motion_fault_latched_ || expected_axis_ != MotionAxis::NONE) {
                    response->success = false;
                    response->message = "PLC motion is active or faulted; finish/check the current step first";
                    return;
                }
                tryConnect();
                byte unused = 0;
                response->success = plc_connected_ && readByte(
                    addr_map_.at(CMD_VERTICAL_COMPLETE_READ), unused);
                response->message = response->success
                    ? "PLC connected and idle (read only; no motion or stop command sent)"
                    : "PLC connection/read failed";
            });

        reconnect_timer_ = create_wall_timer(
            std::chrono::seconds(2),
            std::bind(&S7PLCBridge::onReconnectTimer, this));
        reconnect_timer_->cancel();

        int completion_poll_ms = get_parameter("completion_poll_ms").as_int();
        if (completion_poll_ms < 20) {
            completion_poll_ms = 20;
        }
        completion_timer_ = create_wall_timer(
            std::chrono::milliseconds(completion_poll_ms),
            std::bind(&S7PLCBridge::onCompletionTimer, this));

        RCLCPP_INFO(get_logger(), "S7 客户端句柄创建成功");
        RCLCPP_INFO(get_logger(), "S7 地址映射表已加载，共 %zu 条", addr_map_.size());
        printAddressConfig();

        // Qt 工作程序在任务前先确认 PLC 连接。这里仅连接，不写任何运动参数。
        tryConnect();
        if (!plc_connected_) {
            reconnect_timer_->reset();
        }
        RCLCPP_INFO(get_logger(),
            "completion_poll_v2: read completion before timeout; raw polling trace enabled");
        bool startup_complete = false;
        byte startup_raw = 0;
        if (plc_connected_ && readCompletionSignal(
                MotionAxis::HORIZONTAL, startup_complete, startup_raw)) {
            RCLCPP_INFO(get_logger(),
                "completion_poll_v2 startup: horizontal raw=0x%02X (read only; no reset or motion)",
                startup_raw);
        }
        RCLCPP_INFO(get_logger(), "S7 PLC Bridge 节点已就绪，等待 /cart_command 命令...");
    }

    ~S7PLCBridge() override {
        if (plc_connected_ && client_ != 0) {
            Cli_Disconnect(client_);
        }
        if (client_ != 0) {
            Cli_Destroy(&client_);
            client_ = 0;
        }
    }

private:
    enum class MotionAxis { NONE, HORIZONTAL, LONGITUDINAL };

    static bool isCompletionInternalCommand(uint8_t cmd) {
        return cmd == CMD_HORIZONTAL_COMPLETE_READ ||
               cmd == CMD_HORIZONTAL_COMPLETE_RESET ||
               cmd == CMD_VERTICAL_COMPLETE_READ ||
               cmd == CMD_VERTICAL_COMPLETE_RESET;
    }

    static MotionAxis axisForMotionCommand(uint8_t cmd) {
        if (cmd == CMD_HORIZONTAL_FWD || cmd == CMD_HORIZONTAL_BWD) {
            return MotionAxis::HORIZONTAL;
        }
        if (cmd == CMD_VERTICAL_FWD || cmd == CMD_VERTICAL_BWD) {
            return MotionAxis::LONGITUDINAL;
        }
        return MotionAxis::NONE;
    }

    static const char* axisName(MotionAxis axis) {
        if (axis == MotionAxis::HORIZONTAL) {
            return "horizontal";
        }
        if (axis == MotionAxis::LONGITUDINAL) {
            return "longitudinal";
        }
        return "none";
    }

    void declareAddressParams(uint8_t cmd, int area, int db, int byte_addr, int bit) {
        const std::string prefix = "cmd_" + std::to_string(cmd);
        declare_parameter<int>(prefix + "_area", area);
        declare_parameter<int>(prefix + "_db", db);
        declare_parameter<int>(prefix + "_byte", byte_addr);
        declare_parameter<int>(prefix + "_bit", bit);
    }

    void applyAddressOverrides() {
        static const uint8_t cmds[] = {
            CMD_BINDING, CMD_EMERGENCY_STOP,
            CMD_HORIZONTAL_FWD, CMD_HORIZONTAL_BWD,
            CMD_VERTICAL_FWD, CMD_VERTICAL_BWD,
            CMD_SET_FORWARD_DISTANCE, CMD_SET_FORWARD_SPEED,
            CMD_SET_HORIZONTAL_SPEED, CMD_SET_HORIZONTAL_REBAR_COUNT,
            CMD_HORIZONTAL_COMPLETE_READ, CMD_HORIZONTAL_COMPLETE_RESET,
            CMD_VERTICAL_COMPLETE_READ, CMD_VERTICAL_COMPLETE_RESET,
        };

        for (uint8_t cmd : cmds) {
            const std::string prefix = "cmd_" + std::to_string(cmd);
            auto it = addr_map_.find(cmd);
            if (it == addr_map_.end()) {
                continue;
            }
            it->second.area = get_parameter(prefix + "_area").as_int();
            it->second.dbNumber = get_parameter(prefix + "_db").as_int();
            it->second.startByte = get_parameter(prefix + "_byte").as_int();
            it->second.startBit = get_parameter(prefix + "_bit").as_int();
        }
    }

    std::string addrToString(const S7Address& addr) const {
        std::ostringstream oss;
        if (addr.area == S7_AREA_PE) {
            oss << "I";
        } else if (addr.area == S7_AREA_PA) {
            oss << "Q";
        } else if (addr.area == S7_AREA_MK) {
            oss << "M";
        } else if (addr.area == S7_AREA_DB) {
            oss << "DB" << addr.dbNumber << ".DB";
        } else {
            oss << "AREA(" << addr.area << ")";
        }

        if (addr.area == S7_AREA_DB) {
            oss << ((addr.dataType == 2) ? "W" : "D") << addr.startByte;
        } else if (addr.dataType == 0 || addr.dataType == 5) {
            oss << addr.startByte << "." << addr.startBit;
        } else if (addr.dataType == 1 || addr.dataType == 6) {
            oss << "B" << addr.startByte;
        } else {
            oss << ((addr.dataType == 2) ? "W" : "D") << addr.startByte;
        }
        return oss.str();
    }

    void printAddressConfig() {
        RCLCPP_INFO(get_logger(), "========== 当前 S7 地址配置 ==========");
        for (const auto& [cmd, addr] : addr_map_) {
            const char* type_str = (addr.dataType == 0) ? "BIT" :
                                   (addr.dataType == 1) ? "BYTE" :
                                   (addr.dataType == 2) ? "WORD" :
                                   (addr.dataType == 3) ? "DWORD" :
                                   (addr.dataType == 4) ? "REAL" :
                                   (addr.dataType == 5) ? "BIT_CLEAR" :
                                   (addr.dataType == 6) ? "BYTE_CLEAR" : "?";
            if (addr.dataType == 1 || addr.dataType == 6) {
                const char* prefix = (addr.area == S7_AREA_MK) ? "M" : "";
                RCLCPP_INFO(get_logger(), "  cmd=%d %-16s → %sB%d (%s)",
                            cmd, cmdName(cmd), prefix, addr.startByte, type_str);
            } else {
                RCLCPP_INFO(get_logger(), "  cmd=%d %-18s → %s (%s)",
                            cmd, cmdName(cmd), addrToString(addr).c_str(), type_str);
            }
        }
        RCLCPP_INFO(get_logger(), "========================================");
    }

    bool validateCommandValue(uint8_t cmd, float value, std::string& error) const {
        if (!std::isfinite(value)) {
            error = "命令数值必须为有限数";
            return false;
        }
        if (cmd == CMD_SET_FORWARD_DISTANCE && value <= 0.0F) {
            error = "距离必须大于 0";
            return false;
        }
        if ((cmd == CMD_SET_FORWARD_SPEED || cmd == CMD_SET_HORIZONTAL_SPEED) &&
            value < 1.0F) {
            error = "速度必须大于 0";
            return false;
        }
        if (cmd == CMD_SET_HORIZONTAL_REBAR_COUNT) {
            const float rounded = std::round(value);
            if (value < 1.0F || std::fabs(value - rounded) > 1e-4F) {
                error = "钢筋根数必须是大于等于 1 的整数";
                return false;
            }
        }
        if ((cmd == CMD_SET_HORIZONTAL_REBAR_COUNT ||
             cmd == CMD_SET_FORWARD_SPEED || cmd == CMD_SET_HORIZONTAL_SPEED) &&
            static_cast<double>(value) > std::numeric_limits<uint32_t>::max()) {
            error = "整数设定超出 DWORD 范围";
            return false;
        }
        return true;
    }

    void publishResult(const std::string& text) {
        std_msgs::msg::String msg;
        msg.data = text;
        result_pub_->publish(msg);
    }

    // The executor waits for this exact command's write result before sending
    // the next setpoint/trigger. This is a write ACK, never motion completion.
    void publishAck(uint8_t cmd, bool success) {
        std_msgs::msg::String msg;
        msg.data = "cmd=" + std::to_string(cmd) + ";ok=" + (success ? "1" : "0");
        ack_pub_->publish(msg);
    }

    void rejectCommand(uint8_t cmd, const std::string& reason) {
        publishAck(cmd, false);
        motion_fault_latched_ = true;
        publishMotionFault(std::string(cmdName(cmd)) + " 失败: " + reason);
        RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
    }

    void onCartCommand(const cart_control::msg::CartCommand::SharedPtr cmd) {
        RCLCPP_INFO(get_logger(), "收到命令: cmd=%d (%s), value=%.2f",
                    cmd->cmd, cmdName(cmd->cmd), cmd->value);

        if (isCompletionInternalCommand(cmd->cmd)) {
            rejectCommand(cmd->cmd, "完成握手命令只用于 bridge 内部");
            return;
        }

        std::string validation_error;
        if (!validateCommandValue(cmd->cmd, cmd->value, validation_error)) {
            rejectCommand(cmd->cmd, validation_error);
            return;
        }

        auto it = addr_map_.find(cmd->cmd);
        if (it == addr_map_.end()) {
            rejectCommand(cmd->cmd, "未知命令类型: " + std::to_string(cmd->cmd));
            return;
        }

        // PLC executes an issued segment to completion. Do not overwrite its
        // setpoints or issue another trigger while that segment is active.
        // CMD7 remains a legacy manual command and is NOT an automatic stop.
        if (cmd->cmd != CMD_EMERGENCY_STOP &&
            (motion_fault_latched_ || expected_axis_ != MotionAxis::NONE)) {
            rejectCommand(cmd->cmd, "上一段运动未完成或故障已锁定；禁止新设定/动作");
            return;
        }

        if (!plc_connected_) {
            tryConnect();
            if (!plc_connected_) {
                reconnect_timer_->reset();
                rejectCommand(cmd->cmd, "PLC 未连接");
                return;
            }
        }

        const S7Address& addr = it->second;
        MotionAxis axis = axisForMotionCommand(cmd->cmd);
        bool success = false;

        if (axis != MotionAxis::NONE) {
            success = prepareMotionCompletion(axis);
            if (success) {
                // 忠实继承 Qt：读当前字节，只把目标位改为 true，再写回一次。
                success = writeBitValue(addr, true);
            }
        } else if (addr.dataType == 0) {
            success = writeBitValue(addr, true);
        } else {
            success = writeRegister(addr, cmd->value);
        }

        if (success) {
            // Cache only acknowledged writes, using the value actually stored
            // in the PLC (the speed/count registers are DWORD integers).
            switch (cmd->cmd) {
                case CMD_SET_FORWARD_DISTANCE: forward_distance_mm_ = cmd->value; break;
                case CMD_SET_HORIZONTAL_REBAR_COUNT: horizontal_rebars_ = static_cast<uint32_t>(cmd->value); break;
                case CMD_SET_FORWARD_SPEED: forward_speed_mm_s_ = static_cast<uint32_t>(cmd->value); break;
                case CMD_SET_HORIZONTAL_SPEED: horizontal_speed_mm_s_ = static_cast<uint32_t>(cmd->value); break;
                default: break;
            }
            publishAck(cmd->cmd, true);
            publishResult(std::string(cmdName(cmd->cmd)) + " 执行成功");
            RCLCPP_INFO(get_logger(), "%s 执行成功", cmdName(cmd->cmd));
        } else {
            // A lost write response can mean the PLC did receive the motion.
            // Keep the pending axis for readback, but forbid further motion.
            rejectCommand(cmd->cmd, "PLC 写入失败；不得假定小车已经停止");
        }
    }

    void tryConnect() {
        if (plc_connected_) {
            return;
        }
        const std::string ip = get_parameter("plc_ip").as_string();
        const int rack = get_parameter("plc_rack").as_int();
        const int slot = get_parameter("plc_slot").as_int();

        RCLCPP_INFO(get_logger(), "正在连接 PLC: %s (rack=%d, slot=%d)...",
                    ip.c_str(), rack, slot);
        const int result = Cli_ConnectTo(client_, ip.c_str(), rack, slot);
        if (result == 0) {
            plc_connected_ = true;
            reconnect_timer_->cancel();
            std_msgs::msg::String msg;
            msg.data = "CONNECTED";
            status_pub_->publish(msg);
            RCLCPP_INFO(get_logger(), "PLC 连接成功: %s", ip.c_str());
            return;
        }

        char err_buf[1024];
        Cli_ErrorText(result, err_buf, sizeof(err_buf));
        RCLCPP_WARN(get_logger(), "PLC 连接失败: %s (错误码: %d)", err_buf, result);
    }

    void markDisconnected(const char* context, int result) {
        char err_buf[1024];
        Cli_ErrorText(result, err_buf, sizeof(err_buf));
        RCLCPP_WARN(get_logger(), "%s: %s (错误码: %d)", context, err_buf, result);
        plc_connected_ = false;
        if (client_ != 0) {
            Cli_Disconnect(client_);
        }
        std_msgs::msg::String msg;
        msg.data = "DISCONNECTED";
        status_pub_->publish(msg);
        reconnect_timer_->reset();
        if (expected_axis_ != MotionAxis::NONE) {
            motion_fault_latched_ = true;
            publishMotionFault("运动中 PLC 通信中断；禁止后续段，当前段可能仍在执行");
        }
    }

    bool readByte(const S7Address& addr, byte& value) {
        byte buffer[1] = {0};
        const int result = Cli_ReadArea(
            client_, addr.area, addr.dbNumber, addr.startByte, 1, S7WLByte, buffer);
        if (result != 0) {
            markDisconnected("PLC 读取失败", result);
            return false;
        }
        value = buffer[0];
        return true;
    }

    bool writeByte(const S7Address& addr, byte value) {
        const int result = Cli_WriteArea(
            client_, addr.area, addr.dbNumber, addr.startByte, 1, S7WLByte, &value);
        if (result != 0) {
            markDisconnected("PLC 写入失败", result);
            return false;
        }
        return true;
    }

    bool writeBitValue(const S7Address& addr, bool value) {
        byte current = 0;
        if (!readByte(addr, current)) {
            return false;
        }
        const byte mask = static_cast<byte>(1U << addr.startBit);
        const byte updated = value
            ? static_cast<byte>(current | mask)
            : static_cast<byte>(current & static_cast<byte>(~mask));

        RCLCPP_INFO(get_logger(), "位写入: %s, 当前=0x%02X, bit%d=%d → %d",
                    addrToString(addr).c_str(), current, addr.startBit,
                    (current >> addr.startBit) & 0x01, value ? 1 : 0);
        if (!writeByte(addr, updated)) {
            return false;
        }
        RCLCPP_INFO(get_logger(), "位写入成功: %s = %d",
                    addrToString(addr).c_str(), value ? 1 : 0);
        return true;
    }

    bool writeRegister(const S7Address& addr, float value) {
        int result = 0;
        if (addr.dataType == 2) {
            const uint16_t v = static_cast<uint16_t>(value);
            uint8_t data[2] = {
                static_cast<uint8_t>((v >> 8) & 0xFF),
                static_cast<uint8_t>(v & 0xFF),
            };
            result = Cli_WriteArea(client_, addr.area, addr.dbNumber,
                                   addr.startByte, 1, S7WLWord, data);
        } else if (addr.dataType == 3) {
            const uint32_t v = static_cast<uint32_t>(value);
            uint8_t data[4] = {
                static_cast<uint8_t>((v >> 24) & 0xFF),
                static_cast<uint8_t>((v >> 16) & 0xFF),
                static_cast<uint8_t>((v >> 8) & 0xFF),
                static_cast<uint8_t>(v & 0xFF),
            };
            result = Cli_WriteArea(client_, addr.area, addr.dbNumber,
                                   addr.startByte, 1, S7WLDWord, data);
        } else if (addr.dataType == 4) {
            const float v = value;
            const auto* bytes = reinterpret_cast<const uint8_t*>(&v);
            uint8_t data[4] = {bytes[3], bytes[2], bytes[1], bytes[0]};
            result = Cli_WriteArea(client_, addr.area, addr.dbNumber,
                                   addr.startByte, 1, S7WLReal, data);
        } else {
            RCLCPP_ERROR(get_logger(), "不支持的寄存器类型: dataType=%d", addr.dataType);
            return false;
        }

        if (result != 0) {
            markDisconnected("寄存器写入失败", result);
            return false;
        }
        RCLCPP_INFO(get_logger(), "寄存器写入成功: %s = %.2f",
                    addrToString(addr).c_str(), value);
        return true;
    }

    bool writeByteZero(const S7Address& addr) {
        if (!writeByte(addr, 0)) {
            return false;
        }
        RCLCPP_INFO(get_logger(), "字节清零成功: %s = 0", addrToString(addr).c_str());
        return true;
    }

    bool clearCompletionLatch(MotionAxis axis) {
        const uint8_t reset_cmd = (axis == MotionAxis::HORIZONTAL)
            ? CMD_HORIZONTAL_COMPLETE_RESET
            : (axis == MotionAxis::LONGITUDINAL)
                ? CMD_VERTICAL_COMPLETE_RESET
                : 0;
        if (reset_cmd == 0) {
            return false;
        }
        const auto it = addr_map_.find(reset_cmd);
        if (it == addr_map_.end()) {
            return false;
        }
        if (axis == MotionAxis::HORIZONTAL) {
            return writeBitValue(it->second, false);
        }
        return writeByteZero(it->second);
    }

    bool prepareMotionCompletion(MotionAxis axis) {
        if (motion_fault_latched_) {
            RCLCPP_ERROR(get_logger(),
                         "上一次运动完成等待已超时；请先现场确认设备状态并重启 bridge，拒绝新运动命令");
            return false;
        }
        if (expected_axis_ != MotionAxis::NONE) {
            RCLCPP_ERROR(get_logger(), "上一段 PLC 运动尚未完成，拒绝发送新运动命令");
            return false;
        }
        const double pitch_m = get_parameter("rebar_pitch_m").as_double();
        if (!std::isfinite(pitch_m) || pitch_m <= 0.0) {
            RCLCPP_ERROR(get_logger(), "rebar_pitch_m 必须为正数");
            return false;
        }
        // Static avoidance executes whole planned legs. Freeze a per-leg
        // deadline instead of declaring a normal long move failed after 30 s.
        // A legacy manual trigger without known setpoints keeps its old timeout.
        active_timeout_sec_ = get_parameter("motion_timeout_sec").as_double();
        if (active_timeout_sec_ > 0.0) {
            if (axis == MotionAxis::LONGITUDINAL && forward_distance_mm_ > 0.0 && forward_speed_mm_s_ > 0.0) {
                active_timeout_sec_ += forward_distance_mm_ / forward_speed_mm_s_;
            } else if (axis == MotionAxis::HORIZONTAL && horizontal_rebars_ > 0.0 && horizontal_speed_mm_s_ > 0.0) {
                active_timeout_sec_ += horizontal_rebars_ * pitch_m * 1000.0 / horizontal_speed_mm_s_;
            }
        }
        if (!clearCompletionLatch(axis)) {
            RCLCPP_ERROR(get_logger(), "清除旧完成锁存失败");
            return false;
        }
        expected_axis_ = axis;
        motion_started_at_ = std::chrono::steady_clock::now();
        motion_start_valid_ = true;
        completion_poll_count_ = 0;
        completion_last_poll_s_ = 0.0;
        completion_max_gap_s_ = 0.0;
        completion_next_log_s_ = 0.0;
        completion_last_raw_ = -2;
        return true;
    }

    bool readCompletionSignal(MotionAxis axis, bool& complete, byte& raw_value) {
        const uint8_t read_cmd = (axis == MotionAxis::HORIZONTAL)
            ? CMD_HORIZONTAL_COMPLETE_READ
            : (axis == MotionAxis::LONGITUDINAL)
                ? CMD_VERTICAL_COMPLETE_READ
                : 0;
        if (read_cmd == 0) {
            complete = false;
            raw_value = 0;
            return false;
        }

        const auto it = addr_map_.find(read_cmd);
        if (it == addr_map_.end()) {
            return false;
        }
        const S7Address& addr = it->second;
        if (!readByte(addr, raw_value)) {
            return false;
        }

        // Qt 稳定版 CMD23/CMD25 都把读出的 QVariant 转 bool：
        // 对 BYTE 来说，只要整个字节非 0 就代表最终完成。
        if (addr.dataType == 1) {
            complete = raw_value != 0;
        } else {
            complete = ((raw_value >> addr.startBit) & 0x01) != 0;
        }
        return true;
    }

    bool motionTimedOut() const {
        if (!motion_start_valid_) {
            return false;
        }
        const double timeout_sec = active_timeout_sec_;
        if (timeout_sec <= 0.0) {
            return false;
        }
        const auto elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - motion_started_at_).count();
        return elapsed >= timeout_sec;
    }

    void publishMotionFault(const std::string& reason) {
        std_msgs::msg::String msg;
        msg.data = reason;
        motion_fault_pub_->publish(msg);
        publishResult(reason);
    }

    void onCompletionTimer() {
        if (expected_axis_ == MotionAxis::NONE) {
            return;
        }

        // completion_poll_v2: read first; retain fault locks.
        bool complete = false;
        byte raw_value = 0;
        const bool read_ok = plc_connected_ &&
            readCompletionSignal(expected_axis_, complete, raw_value);

        const double elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - motion_started_at_).count();
        const double gap = elapsed - completion_last_poll_s_;
        if (gap > completion_max_gap_s_) {
            completion_max_gap_s_ = gap;
        }
        completion_last_poll_s_ = elapsed;
        ++completion_poll_count_;

        const int raw_trace = read_ok ? static_cast<int>(raw_value) : -1;
        if (completion_poll_count_ == 1 ||
            raw_trace != completion_last_raw_ ||
            elapsed >= completion_next_log_s_ || motionTimedOut()) {
            RCLCPP_INFO(get_logger(),
                "completion_poll_v2 axis=%s elapsed=%.2fs limit=%.2fs read_ok=%d raw=%d polls=%llu max_gap=%.2fs",
                axisName(expected_axis_), elapsed, active_timeout_sec_,
                read_ok ? 1 : 0, raw_trace,
                completion_poll_count_, completion_max_gap_s_);
            completion_next_log_s_ = elapsed + 5.0;
        }
        completion_last_raw_ = raw_trace;

        if (read_ok && complete) {
            const MotionAxis completed_axis = expected_axis_;
            RCLCPP_INFO(get_logger(),
                "检测到 %s 完成，原始完成字节=0x%02X",
                axisName(completed_axis), raw_value);

            if (clearCompletionLatch(completed_axis)) {
                expected_axis_ = MotionAxis::NONE;
                motion_start_valid_ = false;
                std_msgs::msg::String msg;
                msg.data = completed_axis == MotionAxis::HORIZONTAL
                    ? "horizontal" : "longitudinal";
                motion_complete_pub_->publish(msg);
                RCLCPP_INFO(get_logger(),
                    "PLC 运动完成: %s，完成锁存已按 Qt 逻辑复位",
                    msg.data.c_str());
                return;
            }
            RCLCPP_ERROR(get_logger(),
                "检测到完成，但复位完成锁存失败；不发布完成事件");
        }

        if (motionTimedOut()) {
            const MotionAxis timed_out_axis = expected_axis_;
            expected_axis_ = MotionAxis::NONE;
            motion_start_valid_ = false;
            motion_fault_latched_ = true;
            const std::string reason = std::string(axisName(timed_out_axis)) +
                " 运动完成等待超时；已锁定新运动命令，请现场检查后重启 bridge";
            RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
            publishMotionFault(reason);
            return;
        }
    }

    void onReconnectTimer() {
        if (plc_connected_) {
            reconnect_timer_->cancel();
            return;
        }
        tryConnect();
    }

    S7Object client_{0};
    bool plc_connected_{false};
    bool motion_start_valid_{false};
    bool motion_fault_latched_{false};
    double forward_distance_mm_{0.0};
    double horizontal_rebars_{0.0};
    double forward_speed_mm_s_{0.0};
    double horizontal_speed_mm_s_{0.0};
    double active_timeout_sec_{0.0};
    unsigned long long completion_poll_count_{0};
    double completion_last_poll_s_{0.0};
    double completion_max_gap_s_{0.0};
    double completion_next_log_s_{0.0};
    int completion_last_raw_{-2};
    std::map<uint8_t, S7Address> addr_map_;
    MotionAxis expected_axis_{MotionAxis::NONE};
    std::chrono::steady_clock::time_point motion_started_at_{};

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ack_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr motion_complete_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr motion_fault_pub_;
    rclcpp::Subscription<cart_control::msg::CartCommand>::SharedPtr cmd_sub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr ready_service_;
    rclcpp::TimerBase::SharedPtr reconnect_timer_;
    rclcpp::TimerBase::SharedPtr completion_timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<S7PLCBridge>());
    rclcpp::shutdown();
    return 0;
}
