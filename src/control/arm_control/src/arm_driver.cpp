#include "arm_control/core.hpp"
#ifdef ARM_BUILD_SDK
#include "arm_control/realman.hpp"
#endif
#include <chrono>
#include <memory>
#include <sstream>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace arm_control {
using JointState=sensor_msgs::msg::JointState;
using PoseStamped=geometry_msgs::msg::PoseStamped;
using Bool=std_msgs::msg::Bool;
using String=std_msgs::msg::String;
using Enable=std_srvs::srv::SetBool;
using Stop=std_srvs::srv::Trigger;
using namespace std::chrono_literals;

class ArmNode final : public rclcpp::Node {
  std::string mode_;
  std::unique_ptr<Device> device_;
  std::unique_ptr<Controller> arm_;
  rclcpp::Publisher<JointState>::SharedPtr joints_;
  rclcpp::Publisher<PoseStamped>::SharedPtr flange_,base_abc_,abc_offset_;
  rclcpp::Publisher<String>::SharedPtr status_;
  rclcpp::Service<Enable>::SharedPtr enable_;
  rclcpp::Service<Stop>::SharedPtr stop_;
  rclcpp::Subscription<Bool>::SharedPtr interlock_;
  rclcpp::Subscription<JointState>::SharedPtr movej_;
  rclcpp::TimerBase::SharedPtr timer_;

  void publish_status() {
    std::ostringstream out;
    out<<"mode="<<mode_<<" moving="<<arm_->moving()<<" armed="<<arm_->armed()
       <<" fault="<<arm_->failed()<<" controller_busy=";
    if (arm_->failed()) out<<"unknown";
    else out<<arm_->feedback().busy;
    out<<" state="<<arm_->status();
    for (int code:arm_->feedback().errors) out<<" error="<<code;
    String msg;
    msg.data=out.str();
    status_->publish(msg);
  }
  static PoseStamped stamped(const Pose& p,const char* frame,int64_t ns) {
    PoseStamped msg;
    msg.header.stamp=rclcpp::Time(ns,RCL_SYSTEM_TIME);
    msg.header.frame_id=frame;
    msg.pose.position.x=p.x;
    msg.pose.position.y=p.y;
    msg.pose.position.z=p.z;
    msg.pose.orientation.x=p.qx;
    msg.pose.orientation.y=p.qy;
    msg.pose.orientation.z=p.qz;
    msg.pose.orientation.w=p.qw;
    return msg;
  }
  void poll() {
    if (arm_->tick()) {
      const auto& s=arm_->feedback();
      JointState msg;
      msg.header.stamp=now();
      msg.name=names;
      msg.position.assign(s.position.begin(),s.position.end());
      joints_->publish(msg);
      if (base_abc_ && s.vision && !arm_->failed() && !s.busy && !arm_->moving()) {
        const auto& sample=*s.vision;
        base_abc_->publish(stamped(sample.base_to_abc,"Base",sample.stamp_ns));
        abc_offset_->publish(stamped(sample.tip_to_abc,"Arm_Tip",sample.stamp_ns));
      }
      if (s.flange) {
        PoseStamped pose;
        pose.header.stamp=msg.header.stamp;
        pose.header.frame_id="realman_world";
        pose.pose.position.x=s.flange->x;
        pose.pose.position.y=s.flange->y;
        pose.pose.position.z=s.flange->z;
        pose.pose.orientation.x=s.flange->qx;
        pose.pose.orientation.y=s.flange->qy;
        pose.pose.orientation.z=s.flange->qz;
        pose.pose.orientation.w=s.flange->qw;
        flange_->publish(pose);
      }
    }
    publish_status();
  }
  // Configuration is read once. ROS parameter writes cannot grant permissions.
  template<class T> T setting(const std::string& name,T value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only=true;
    return declare_parameter<T>(name,value,descriptor);
  }
public:
  ArmNode():Node("arm") {
    mode_=setting<std::string>("mode","mock");
    auto ip=setting<std::string>("arm_ip","");
    auto port=setting<int>("tcp_port",8080);
    Policy policy;
    policy.allow_motion=setting<bool>("allow_motion",false);
    policy.speed_percent=setting<int>("speed_percent",5);
    policy.max_step_rad=setting<double>("max_step_rad",0.1);
    policy.interlock_ms=setting<int>("interlock_ms",500);
    policy.timeout_ms=setting<int>("motion_timeout_ms",15000);
    policy.validate();
    if (mode_=="mock") {
      device_=std::make_unique<Mock>();
    } else if (mode_=="hardware") {
#ifdef ARM_BUILD_SDK
      if (get_parameter("use_sim_time").as_bool())
        throw std::invalid_argument("hardware requires real timestamps");
      const bool vision=setting<bool>("publish_vision_pose",false);
      if (vision && policy.allow_motion)
        throw std::invalid_argument("vision feedback requires read-only hardware mode");
      device_=std::make_unique<Realman>(ip,port,vision);
      if (vision) {
        base_abc_=create_publisher<PoseStamped>("~/base_abc_pose",5);
        abc_offset_=create_publisher<PoseStamped>("~/abc_offset",5);
      }
#else
      (void)ip;
      (void)port;
      throw std::invalid_argument("hardware disabled at build time");
#endif
    } else throw std::invalid_argument("mode must be mock or hardware");

    arm_=std::make_unique<Controller>(*device_,policy,[] {
      return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    });
    joints_=create_publisher<JointState>("~/joint_states",1);
    flange_=create_publisher<PoseStamped>("~/flange_pose",1);
    status_=create_publisher<String>("~/status",1);
    stop_=create_service<Stop>("~/stop",[this](const std::shared_ptr<Stop::Request>,
        std::shared_ptr<Stop::Response> res) {
      res->success=arm_->stop();
      res->message=arm_->status();
      publish_status();
    });
    if (policy.allow_motion) {
      interlock_=create_subscription<Bool>("~/interlock",1,[this](Bool::ConstSharedPtr msg) {
        arm_->interlock(msg->data);
      });
      enable_=create_service<Enable>("~/enable",[this](const std::shared_ptr<Enable::Request> req,
          std::shared_ptr<Enable::Response> res) {
        res->success=req->data ? arm_->enable(now().nanoseconds()) : arm_->stop();
        res->message=arm_->status();
        publish_status();
      });
      movej_=create_subscription<JointState>("~/movej",1,[this](JointState::ConstSharedPtr msg) {
        const auto q=parse_target(msg->name,msg->position,msg->velocity,msg->effort);
        if (!q || msg->header.stamp.sec<0 || msg->header.stamp.nanosec>=1000000000u ||
            !msg->header.frame_id.empty()) {
          if (!arm_->moving()) arm_->stop();
          RCLCPP_WARN(get_logger(),"Invalid MoveJ message");
        } else if (!arm_->command(*q,rclcpp::Time(msg->header.stamp).nanoseconds(),now().nanoseconds())) {
          RCLCPP_WARN(get_logger(),"MoveJ rejected: %s",arm_->status().c_str());
        }
        publish_status();
      });
    }
    timer_=create_wall_timer(50ms,[this]{poll();});
    RCLCPP_INFO(get_logger(),"arm mode=%s, motion policy=%s",mode_.c_str(),
                policy.allow_motion ? "interlock and enable required":"read only");
  }
};
}  // namespace arm_control

int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  try {
    rclcpp::spin(std::make_shared<arm_control::ArmNode>());
  } catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("arm"),"%s",error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
