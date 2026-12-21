#pragma once

#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/binding_state.hpp>
#include <robot_interfaces/srv/bind.hpp>
#include "binding_control/endpoint.hpp"

namespace binding_control {
inline double steadySeconds() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

// Binding shares the chassis node's executor and its single PLC connection.
// The simulator constructs exactly the same server with an in-memory adapter.
class Server {
    using State = robot_interfaces::msg::BindingState;
    using Bind = robot_interfaces::srv::Bind;
    rclcpp::Node& node_;
    rclcpp::Publisher<State>::SharedPtr publisher_;
    Endpoint endpoint_;
    rclcpp::Service<Bind>::SharedPtr service_;
    rclcpp::TimerBase::SharedPtr timer_;

    void publish() {
        const auto& s=endpoint_.signals();
        State msg;
        msg.mode=endpoint_.mode();
        msg.session_id=endpoint_.session();
        msg.request_id=endpoint_.cycle().id();
        msg.phase=static_cast<uint8_t>(endpoint_.cycle().phase());
        msg.detail=endpoint_.cycle().detail();
        msg.trigger_only=endpoint_.triggerOnly();
        msg.needs_initial_check=endpoint_.needsCheck();
        if (msg.needs_initial_check) msg.detail="Initial operator check required";
        msg.feedback_valid=endpoint_.valid();
        msg.ready=endpoint_.ready();
        msg.trigger=s[Trigger];
        msg.busy=s[Busy];
        msg.done=s[Done];
        msg.plc_fault=s[Fault];
        msg.chassis_stopped=s[Standstill];
        msg.arm_at_point=s[AtPoint];
        msg.permit=s[Permit];
        publisher_->publish(msg);
    }

public:
    Server(rclcpp::Node& node, const std::string& mode, int period_ms, double wait, double timeout,
           Endpoint::Read read, Endpoint::Check fire, Endpoint::Check available, Endpoint::Check owner,
           std::function<void()> invalidate = {})
        : node_(node),
          publisher_(node.create_publisher<State>("binding/state",10)),
          endpoint_(mode, static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()),
                    wait,timeout,std::move(read),std::move(fire),std::move(available),
                    [this, owner=std::move(owner)]{
                        return node_.count_publishers(publisher_->get_topic_name())==1 && owner();
                    },steadySeconds,std::move(invalidate)) {
        if (period_ms<20 || period_ms>1000 || wait*1000 < 2*period_ms || timeout>300)
            throw std::invalid_argument("Invalid binding poll interval or timeouts");
        if (mode!="observe") {
            service_=node.create_service<Bind>("binding/command",
                [this](const std::shared_ptr<Bind::Request> req, std::shared_ptr<Bind::Response> res){
                    auto error=endpoint_.request(req->target,req->session_id,req->request_id,
                                                 static_cast<Operation>(req->operation),req->operator_confirmed);
                    res->accepted=error.empty();
                    res->detail=error.empty() ? endpoint_.cycle().detail() : error;
                    publish();
                });
        }
        timer_=node.create_wall_timer(std::chrono::milliseconds(period_ms),[this]{
            endpoint_.poll();
            publish();
        });
    }

    bool chassisClear() {return endpoint_.chassisClear();}
    void lost() {endpoint_.lost();}
};
} // namespace binding_control
