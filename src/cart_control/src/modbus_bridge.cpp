/**
 * Qt-compatible Modbus TCP bridge for cart_control.
 *
 * This intentionally mirrors the old Qt ModbusClient::writeCoil() behavior:
 *   MBAP: TransactionID=0x0100, Protocol=0, Length=0x0007 by default
 *   UnitID: 0x05 by default
 *   Function: 0x0F (Write Multiple Coils)
 *   Quantity: 0x000C
 *   Byte count: 0x02
 *   Data: per-command bitmask, big-endian, exactly like the Qt QDataStream frame
 *
 * The old Qt frame is not a normal FC05 single-coil command. Sending FC05 to
 * guessed addresses may return success but will not trigger the PLC logic.
 */

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include "cart_control/msg/cart_command.hpp"
#include "cart_control/s7_address.h"   // command constants and cmdName()

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <iomanip>
#include <map>
#include <netinet/in.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

struct QtCoilCommand {
  uint16_t address;
  uint16_t bitmask;
  uint16_t quantity;
  std::string description;
};

class ModbusBridge : public rclcpp::Node {
public:
  ModbusBridge() : Node("modbus_bridge") {
    declare_parameter<std::string>("modbus_ip", "192.168.1.10");
    declare_parameter<int>("modbus_port", 502);
    // Old Qt request uses Unit ID 0x05, not 0x01.
    declare_parameter<int>("modbus_unit_id", 5);
    declare_parameter<int>("modbus_timeout_ms", 1000);
    // true = byte-for-byte compatible with Qt's MBAP length 0x0007.
    // false = standard Modbus TCP length for this request, 0x0009.
    declare_parameter<bool>("qt_compatible_length", true);

    buildDefaultMap();
    declareCommandOverrideParams();
    applyCommandOverrides();
    printConfig();

    result_pub_ = create_publisher<std_msgs::msg::String>("/modbus_result", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/modbus_status", 10);
    cmd_sub_ = create_subscription<cart_control::msg::CartCommand>(
      "/cart_command", 10,
      std::bind(&ModbusBridge::onCartCommand, this, std::placeholders::_1));

    reconnect_timer_ = create_wall_timer(
      std::chrono::seconds(3), std::bind(&ModbusBridge::onReconnectTimer, this));
    reconnect_timer_->cancel();

    RCLCPP_INFO(get_logger(), "Qt-compatible Modbus bridge ready. Waiting for /cart_command...");
  }

  ~ModbusBridge() override { disconnectSocket(); }

private:
  void buildDefaultMap() {
    // Values copied from original Qt RoboticArmController/modbusclient.h + writeCoil().
    cmd_map_ = {
      {CMD_HORIZONTAL_FWD,  {0x00A6, 0x1000, 0x000C, "single step horizontal forward / left"}},
      {CMD_HORIZONTAL_BWD,  {0x00A7, 0x1000, 0x000C, "single step horizontal backward / right"}},
      {CMD_VERTICAL_FWD,    {0x0011, 0x2000, 0x000C, "single step vertical forward"}},
      {CMD_VERTICAL_BWD,    {0x0010, 0x2000, 0x000C, "single step vertical backward"}},
      {CMD_EMERGENCY_STOP,  {0x0000, 0x0008, 0x000C, "emergency stop"}},
      {CMD_BINDING,         {0x0092, 0x0002, 0x000C, "binding motor"}},
      {CMD_START,           {0x0091, 0x0002, 0x000C, "start horizontal move"}},
    };
  }

  void declareCommandOverrideParams() {
    for (const auto& [cmd, c] : cmd_map_) {
      const std::string prefix = "qt_cmd_" + std::to_string(cmd);
      declare_parameter<int>(prefix + "_addr", c.address);
      declare_parameter<int>(prefix + "_mask", c.bitmask);
      declare_parameter<int>(prefix + "_qty", c.quantity);
    }
  }

  void applyCommandOverrides() {
    for (auto& [cmd, c] : cmd_map_) {
      const std::string prefix = "qt_cmd_" + std::to_string(cmd);
      c.address = static_cast<uint16_t>(get_parameter(prefix + "_addr").as_int());
      c.bitmask = static_cast<uint16_t>(get_parameter(prefix + "_mask").as_int());
      c.quantity = static_cast<uint16_t>(get_parameter(prefix + "_qty").as_int());
    }
  }

  static std::string hexDump(const uint8_t* data, size_t len) {
    std::ostringstream oss;
    oss << std::hex << std::uppercase << std::setfill('0');
    for (size_t i = 0; i < len; ++i) {
      if (i) oss << ' ';
      oss << std::setw(2) << static_cast<int>(data[i]);
    }
    return oss.str();
  }

  void printConfig() {
    RCLCPP_INFO(get_logger(), "========== Qt-compatible Modbus config ==========");
    RCLCPP_INFO(get_logger(), "target=%s:%d unit_id=%d qt_compatible_length=%s",
                get_parameter("modbus_ip").as_string().c_str(),
                get_parameter("modbus_port").as_int(),
                get_parameter("modbus_unit_id").as_int(),
                get_parameter("qt_compatible_length").as_bool() ? "true" : "false");
    for (const auto& [cmd, c] : cmd_map_) {
      RCLCPP_INFO(get_logger(), "cmd=%d %-16s -> FC0F addr=0x%04X qty=0x%04X mask=0x%04X (%s)",
                  cmd, cmdName(cmd), c.address, c.quantity, c.bitmask, c.description.c_str());
    }
    RCLCPP_INFO(get_logger(), "=================================================");
  }

  bool connectSocket() {
    if (connected_) return true;

    const std::string ip = get_parameter("modbus_ip").as_string();
    const int port = get_parameter("modbus_port").as_int();
    const int timeout_ms = get_parameter("modbus_timeout_ms").as_int();

    sock_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (sock_fd_ < 0) {
      RCLCPP_ERROR(get_logger(), "socket() failed: %s", std::strerror(errno));
      return false;
    }

    timeval tv{};
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
    ::setsockopt(sock_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    ::setsockopt(sock_fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (::inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) <= 0) {
      RCLCPP_ERROR(get_logger(), "invalid IP address: %s", ip.c_str());
      disconnectSocket();
      return false;
    }

    RCLCPP_INFO(get_logger(), "connecting Modbus TCP %s:%d ...", ip.c_str(), port);
    if (::connect(sock_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
      RCLCPP_ERROR(get_logger(), "connect() failed: %s", std::strerror(errno));
      disconnectSocket();
      return false;
    }

    connected_ = true;
    reconnect_timer_->cancel();
    std_msgs::msg::String status;
    status.data = "MODBUS_CONNECTED";
    status_pub_->publish(status);
    RCLCPP_INFO(get_logger(), "Modbus TCP connected");
    return true;
  }

  void disconnectSocket() {
    if (sock_fd_ >= 0) {
      ::close(sock_fd_);
      sock_fd_ = -1;
    }
    connected_ = false;
  }

  bool sendAll(const uint8_t* data, size_t len) {
    size_t sent = 0;
    while (sent < len) {
      const ssize_t n = ::send(sock_fd_, data + sent, len - sent, 0);
      if (n <= 0) {
        RCLCPP_ERROR(get_logger(), "send failed: %s", std::strerror(errno));
        return false;
      }
      sent += static_cast<size_t>(n);
    }
    return true;
  }

  bool recvSome(std::vector<uint8_t>& out) {
    out.assign(260, 0);
    const ssize_t n = ::recv(sock_fd_, out.data(), out.size(), 0);
    if (n <= 0) {
      RCLCPP_ERROR(get_logger(), "recv failed/timeout: %s", n == 0 ? "closed" : std::strerror(errno));
      return false;
    }
    out.resize(static_cast<size_t>(n));
    return true;
  }

  bool writeQtMultipleCoils(const QtCoilCommand& c) {
    uint8_t request[15]{};

    // Match the Qt program: fixed transaction id 0x0100.
    request[0] = 0x01;
    request[1] = 0x00;
    request[2] = 0x00;
    request[3] = 0x00;

    const bool qt_len = get_parameter("qt_compatible_length").as_bool();
    const uint16_t mbap_length = qt_len ? 0x0007 : 0x0009;
    request[4] = static_cast<uint8_t>((mbap_length >> 8) & 0xFF);
    request[5] = static_cast<uint8_t>(mbap_length & 0xFF);

    request[6] = static_cast<uint8_t>(get_parameter("modbus_unit_id").as_int() & 0xFF);
    request[7] = 0x0F;
    request[8] = static_cast<uint8_t>((c.address >> 8) & 0xFF);
    request[9] = static_cast<uint8_t>(c.address & 0xFF);
    request[10] = static_cast<uint8_t>((c.quantity >> 8) & 0xFF);
    request[11] = static_cast<uint8_t>(c.quantity & 0xFF);
    request[12] = 0x02;
    request[13] = static_cast<uint8_t>((c.bitmask >> 8) & 0xFF);
    request[14] = static_cast<uint8_t>(c.bitmask & 0xFF);

    RCLCPP_INFO(get_logger(), "TX: %s", hexDump(request, sizeof(request)).c_str());
    if (!sendAll(request, sizeof(request))) return false;

    std::vector<uint8_t> response;
    if (!recvSome(response)) return false;
    RCLCPP_INFO(get_logger(), "RX: %s", hexDump(response.data(), response.size()).c_str());

    if (response.size() < 12) {
      RCLCPP_ERROR(get_logger(), "short response: %zu bytes", response.size());
      return false;
    }
    if (response[7] & 0x80) {
      const uint8_t ex = response.size() > 8 ? response[8] : 0;
      RCLCPP_ERROR(get_logger(), "Modbus exception: fc=0x%02X ex=0x%02X", response[7], ex);
      return false;
    }
    if (response[7] != 0x0F) {
      RCLCPP_ERROR(get_logger(), "unexpected function in response: 0x%02X", response[7]);
      return false;
    }
    const uint16_t resp_addr = static_cast<uint16_t>((response[8] << 8) | response[9]);
    const uint16_t resp_qty = static_cast<uint16_t>((response[10] << 8) | response[11]);
    if (resp_addr != c.address || resp_qty != c.quantity) {
      RCLCPP_ERROR(get_logger(), "response mismatch: addr=0x%04X qty=0x%04X", resp_addr, resp_qty);
      return false;
    }
    return true;
  }

  void onCartCommand(const cart_control::msg::CartCommand::SharedPtr msg) {
    RCLCPP_INFO(get_logger(), "received cmd=%d (%s), value=%.2f", msg->cmd, cmdName(msg->cmd), msg->value);

    auto it = cmd_map_.find(msg->cmd);
    if (it == cmd_map_.end()) {
      std_msgs::msg::String result;
      result.data = std::string("unsupported command: ") + std::to_string(msg->cmd);
      result_pub_->publish(result);
      RCLCPP_ERROR(get_logger(), "%s", result.data.c_str());
      return;
    }

    if (!connectSocket()) {
      std_msgs::msg::String result;
      result.data = std::string(cmdName(msg->cmd)) + " failed: Modbus not connected";
      result_pub_->publish(result);
      reconnect_timer_->reset();
      return;
    }

    const bool ok = writeQtMultipleCoils(it->second);
    std_msgs::msg::String result;
    result.data = std::string("[Modbus Qt] ") + cmdName(msg->cmd) + (ok ? " success" : " failed");
    result_pub_->publish(result);

    if (!ok) {
      disconnectSocket();
      std_msgs::msg::String status;
      status.data = "MODBUS_DISCONNECTED";
      status_pub_->publish(status);
      reconnect_timer_->reset();
    }
  }

  void onReconnectTimer() {
    if (!connected_) connectSocket();
  }

  int sock_fd_{-1};
  bool connected_{false};
  std::map<uint8_t, QtCoilCommand> cmd_map_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<cart_control::msg::CartCommand>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr reconnect_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ModbusBridge>());
  rclcpp::shutdown();
  return 0;
}
