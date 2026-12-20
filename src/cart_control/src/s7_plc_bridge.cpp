#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include "cart_control/msg/cart_command.hpp"
#include "cart_control/snap7_transport.hpp"

#include <chrono>
#include <memory>

using Command = cart_control::msg::CartCommand;
using Text = std_msgs::msg::String;
using Trigger = std_srvs::srv::Trigger;
using Publisher = rclcpp::Publisher<Text>::SharedPtr;

class S7PLCBridge final : public rclcpp::Node {
public:
    S7PLCBridge() : Node("s7_plc_bridge") {
        ip_ = declare_parameter<std::string>("plc_ip", "192.168.1.1");
        rack_ = bounded("plc_rack", 0, 0, 7);
        slot_ = bounded("plc_slot", 1, 0, 31);
        const int period = bounded("completion_poll_ms", 100, 20, 60000);
        const double timeout = declare_parameter<double>("motion_timeout_sec", 100.0);
        const double pitch = declare_parameter<double>("rebar_pitch_m", 0.15);
        auto addresses = buildAddressMap();
        for (auto& [cmd, a] : addresses) {
            const auto prefix = "cmd_" + std::to_string(cmd);
            a.area = bounded(prefix + "_area", a.area, 0, 255);
            a.dbNumber = bounded(prefix + "_db", a.dbNumber, 0, 65535);
            a.startByte = bounded(prefix + "_byte", a.startByte, 0, 65535);
            a.startBit = bounded(prefix + "_bit", a.startBit, 0, 7);
            RCLCPP_INFO(get_logger(), "cmd=%u %s area=%d db=%d byte=%d bit=%d size=%d",
                unsigned(cmd), cmdName(cmd), a.area, a.dbNumber, a.startByte, a.startBit, a.dataSize);
        }
        session_ = std::make_unique<plc::Session>(io_, std::move(addresses), timeout, pitch);
        result_ = create_publisher<Text>("/cart_result", 10);
        ack_ = create_publisher<Text>("/cart_command_ack", 10);
        status_ = create_publisher<Text>("/plc_status", 10);
        complete_ = create_publisher<Text>("/plc_motion_complete", 10);
        fault_ = create_publisher<Text>("/plc_motion_fault", 10);
        const bool manual = declare_parameter<bool>("manual_mode", false);
        command_ = create_subscription<Command>(
            manual ? "/plc/manual_command" : "/plc/cart_command", 10,
            [this, manual](Command::ConstSharedPtr msg) {
                onCommand(*msg, manual ? plc::Port::Manual : plc::Port::Auto,
                          command_->get_publisher_count());
            });
        if (manual) {
            setpoints_ = create_subscription<Command>("/plc/manual_setpoint", 10,
                [this](Command::ConstSharedPtr msg) {
                    onCommand(*msg, plc::Port::Setpoint, setpoints_->get_publisher_count());
                });
        }
        ready_ = create_service<Trigger>("/cart_ready",
            [this](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> r) {
                r->success = count_publishers(ack_->get_topic_name()) == 1 &&
                    command_->get_publisher_count() <= 1 && io_.connected() && session_->ready();
                if (r->success) r->message = "PLC readable, bridge idle; physical standstill not verified";
                else r->message = session_->faulted() ? session_->fault() : "Check publisher count, bridge count, active motion and PLC connection";
                report();
            });
        // rclcpp::spin uses one executor thread. No simultaneous Snap7 requests.
        heartbeat_ = create_wall_timer(std::chrono::seconds(2), [this] { heartbeat(); });
        completion_ = create_wall_timer(std::chrono::milliseconds(period), [this] {
            if (!session_->active() || session_->faulted() || !io_.connected()) return;
            const auto event = session_->poll(nowSeconds());
            if (!event.empty()) publish(complete_, event);
            report();
        });
        heartbeat();
    }

private:
    int bounded(const std::string& name, int initial, int lo, int hi) {
        const auto value = declare_parameter<int64_t>(name, initial);
        if (value < lo || value > hi) throw std::invalid_argument("Invalid parameter " + name);
        return static_cast<int>(value);
    }

    static double nowSeconds() {
        using namespace std::chrono;
        return duration<double>(steady_clock::now().time_since_epoch()).count();
    }

    static void publish(const Publisher& out, const std::string& data) {
        Text msg;
        msg.data = data;
        out->publish(msg);
    }

    void report(bool periodic = false) {
        if (!io_.connected()) session_->disconnected();
        if (periodic || was_connected_ != io_.connected()) {
            publish(status_, !io_.connected() ? "DISCONNECTED" :
                             (session_->faulted() ? "FAULT" : "CONNECTED"));
            if (!io_.connected())
                RCLCPP_WARN(get_logger(), "PLC disconnected: %s", io_.error().c_str());
            was_connected_ = io_.connected();
        }
        if (session_->faulted() && !reported_) {
            if (!periodic && io_.connected()) publish(status_, "FAULT");
            reported_ = true;
            publish(fault_, session_->fault());
            publish(result_, session_->fault());
            RCLCPP_ERROR(get_logger(), "%s", session_->fault().c_str());
        }
    }

    void heartbeat() {
        if (io_.connect(ip_, rack_, slot_) && (!session_->active() || session_->faulted()))
            session_->probe(); // idle read: never clears latches or sets parameters
        report(true);
    }

    void onCommand(const Command& cmd, plc::Port port, size_t publishers) {
        std::string error;
        if (!plc::allowed(port, cmd.cmd, cmd.request_id, publishers,
                          count_publishers(ack_->get_topic_name())))
            error = session_->fail("Check command channel, ID and unique publisher/bridge");
        else if (!io_.connected())
            error = session_->fail("PLC disconnected; command not sent");
        else
            error = session_->send(cmd.cmd, cmd.value, cmd.request_id, nowSeconds());
        publish(ack_, plc::ack(cmd.cmd, error.empty(), cmd.request_id));
        publish(result_, std::string(cmdName(cmd.cmd)) +
                (error.empty() ? " 写入成功" : " 写入拒绝或失败: " + error));
        report();
    }

    plc::Snap7Transport io_;
    std::unique_ptr<plc::Session> session_;
    std::string ip_;
    int rack_{}, slot_{};
    bool reported_{false}, was_connected_{false};
    Publisher result_, ack_, status_, complete_, fault_;
    rclcpp::Subscription<Command>::SharedPtr command_, setpoints_;
    rclcpp::Service<Trigger>::SharedPtr ready_;
    rclcpp::TimerBase::SharedPtr heartbeat_, completion_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<S7PLCBridge>());
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("s7_plc_bridge"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
