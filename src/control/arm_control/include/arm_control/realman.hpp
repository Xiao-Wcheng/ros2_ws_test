#pragma once
#include "arm_control/core.hpp"
#include "rm_interface.h"
#include <arpa/inet.h>
#include <chrono>
#include <cstring>

namespace arm_control {

// The SDK owns process-wide threads. One instance per arm_driver process.
class Realman final : public Device {
  rm_robot_handle *handle_{};
  const bool vision_;

  static int64_t stamp() {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
  }
  static std::optional<Pose> measured(const rm_pose_t& pose) {
    auto p=pose.position;
    auto e=pose.euler;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(e.rx) || !std::isfinite(e.ry) || !std::isfinite(e.rz))
      return std::nullopt;
    auto q=rm_algo_euler2quaternion(e);
    const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    if (!std::isfinite(norm) || std::abs(norm-1.0)>1e-3) return std::nullopt;
    return Pose{p.x,p.y,p.z,q.x,q.y,q.z,q.w};
  }
  std::optional<Pose> current_offset() const {
    rm_frame_t work{},tool{};
    if (!vision_ || rm_get_current_work_frame(handle_,&work)!=0 ||
        std::strncmp(work.frame_name,"Base",sizeof(work.frame_name))!=0 ||
        rm_get_current_tool_frame(handle_,&tool)!=0 ||
        std::strncmp(tool.frame_name,"Abc",sizeof(tool.frame_name))!=0)
      return std::nullopt;
    // The factory Base work frame must have a zero translation and rotation.
    for (float v:{work.pose.position.x,work.pose.position.y,work.pose.position.z,
                  work.pose.euler.rx,work.pose.euler.ry,work.pose.euler.rz})
      if (!std::isfinite(v) || std::abs(v)>1e-6f) return std::nullopt;
    return measured(tool.pose);
  }
  static bool same_offset(const Pose& a,const Pose& b) {
    return a.x==b.x && a.y==b.y && a.z==b.z && a.qx==b.qx &&
           a.qy==b.qy && a.qz==b.qz && a.qw==b.qw;
  }
  static void check(int rc,const char* operation) {
    if (rc) throw std::runtime_error(std::string(operation)+" failed, SDK code "+std::to_string(rc));
  }
  void close() noexcept {
    if (handle_ && handle_->id>0) rm_delete_robot_arm(handle_);
    rm_destroy();
  }
  static double rad(float degrees) {return degrees*(pi/180.0);}
  static Pose flange(rm_robot_handle* handle,rm_pose_t tcp) {
    // The controller's active work/tool pose includes the pendant tool.
    // Return the SDK's default end pose, never the URDF CAD flange TF.
    auto end=rm_algo_tool2end(handle,tcp);
    auto p=end.position;
    auto q=rm_algo_euler2quaternion(end.euler);
    double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(norm) || std::abs(norm-1.0)>1e-3)
      throw std::runtime_error("invalid SDK end pose");
    return {p.x,p.y,p.z,q.x,q.y,q.z,q.w};
  }
public:
  Realman(const std::string& ip,int port,bool vision=false) : vision_(vision) {
    in_addr address{};
    if (inet_pton(AF_INET,ip.c_str(),&address)!=1 || address.s_addr==0 ||
        (ntohl(address.s_addr)>>24)>=224 || port<1 || port>65535)
      throw std::invalid_argument("hardware requires a unicast arm_ip and valid tcp_port");
    check(rm_init(RM_DUAL_MODE_E),"rm_init");
    try {
      rm_set_timeout(150);
      handle_=rm_create_robot_arm(ip.c_str(),port);
      if (!handle_ || handle_->id<=0) throw std::runtime_error("rm_create_robot_arm failed");
      rm_robot_info_t info{};
      check(rm_get_robot_info(handle_,&info),"rm_get_robot_info");
      if (info.arm_dof!=6 || info.force_type!=RM_MODEL_RM_B_E ||
          (info.arm_model!=RM_MODEL_RM_63_II_E && info.arm_model!=RM_MODEL_RM_63_III_E))
        throw std::runtime_error("controller is not an RML63-II/III standard B arm");
      float low[ARM_DOF]{},high[ARM_DOF]{};
      check(rm_get_joint_min_pos(handle_,low),"rm_get_joint_min_pos");
      check(rm_get_joint_max_pos(handle_,high),"rm_get_joint_max_pos");
      for (size_t i=0;i<limits.lower.size();++i) {
        limits.lower[i]=rad(low[i]);
        limits.upper[i]=rad(high[i]);
      }
      if (!limits.accepts(limits.lower)) throw std::runtime_error("invalid controller limits");
    } catch (...) {close();throw;}
  }
  ~Realman() override {close();}
  Realman(const Realman&)=delete;
  Realman& operator=(const Realman&)=delete;

  Feedback read() override {
    Feedback state;
    rm_current_arm_state_t raw{};
    const auto before=current_offset();
    const auto start=stamp();
    check(rm_get_current_arm_state(handle_,&raw),"rm_get_current_arm_state");
    const auto finish=stamp();
    if (raw.err.err_len>sizeof(raw.err.err)/sizeof(raw.err.err[0]))
      throw std::runtime_error("invalid controller error count");
    state.errors.assign(raw.err.err,raw.err.err+raw.err.err_len);
    for(size_t i=0;i<state.position.size();++i) state.position[i]=rad(raw.joint[i]);
    state.flange=flange(handle_,raw.pose);
    if (state.errors.empty()) {
      rm_arm_current_trajectory_e type{};
      float data[ARM_DOF]{};
      check(rm_get_arm_current_trajectory(handle_,&type,data),"rm_get_arm_current_trajectory");
      state.busy=type!=RM_NO_PLANNING_E;
      // The SDK already reports the active TCP. Do not apply Abc a second time.
      // A frame change, slow query or invalid pose disables this observation only.
      if (before && !state.busy && finish>=start && finish-start<=50000000) {
        const auto after=current_offset();
        const auto tcp=measured(raw.pose);
        if (after && tcp && same_offset(*before,*after))
          state.vision=ToolSample{*tcp,*after,start+(finish-start)/2};
      }
    }
    return state;
  }
  void move(const Joints& target,int speed) override {
    if (!limits.accepts(target) || speed<1 || speed>100)
      throw std::invalid_argument("invalid MoveJ parameters");
    float degrees[ARM_DOF]{};
    for(size_t i=0;i<target.size();++i) degrees[i]=static_cast<float>(target[i]*(180.0/pi));
    check(rm_movej(handle_,degrees,speed,0,0,RM_MOVE_NBLOCK),"rm_movej");
  }
  void stop() override {check(rm_set_arm_stop(handle_),"rm_set_arm_stop");}
};
}  // namespace arm_control
