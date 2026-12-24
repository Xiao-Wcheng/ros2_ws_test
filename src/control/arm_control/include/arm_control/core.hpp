#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace arm_control {
using Joints = std::array<double, 6>;
constexpr double pi = 3.14159265358979323846;

inline const std::vector<std::string> names{"joint1","joint2","joint3","joint4","joint5","joint6"};
inline std::optional<Joints> parse_target(const std::vector<std::string>& joints,
    const std::vector<double>& q,const std::vector<double>& velocity,const std::vector<double>& effort) {
  if (joints!=names || q.size()!=names.size() || !velocity.empty() || !effort.empty())
    return std::nullopt;
  Joints target{};
  std::copy(q.begin(),q.end(),target.begin());
  return target;
}

struct Limits {
  Joints lower{-pi,-pi,-pi,-pi,-pi,-pi};
  Joints upper{pi,pi,pi,pi,pi,pi};
  bool accepts(const Joints& q) const {
    for (size_t i=0; i<q.size(); ++i) {
      if (!(std::isfinite(lower[i]) && std::isfinite(upper[i]) && lower[i]<upper[i] &&
            std::isfinite(q[i]) && q[i]>=lower[i] && q[i]<=upper[i])) return false;
    }
    return true;
  }
};

struct Pose {
  double x,y,z,qx,qy,qz,qw;
};
// Time is the midpoint of the read-only SDK query, in system-clock ns.
// Only present for a stationary controller whose frames were checked.
struct ToolSample {
  Pose base_to_abc, tip_to_abc;
  int64_t stamp_ns;
};
struct Feedback {
  Joints position{};
  bool busy{};
  std::vector<int> errors;
  std::optional<Pose> flange;
  std::optional<ToolSample> vision;
};

struct Device {
  Limits limits;
  virtual Feedback read()=0;
  virtual void move(const Joints& position, int speed_percent)=0;
  virtual void stop()=0;
  virtual ~Device()=default;
};

// Deterministic command/feedback simulator. No synthetic flange or robot TF.
class Mock final : public Device {
  Feedback state_;
  Joints goal_{};
  double increment_{};
public:
  Feedback read() override {
    for (size_t i=0; i<goal_.size(); ++i) {
      auto& q=state_.position[i];
      double d=goal_[i]-q;
      q = std::abs(d)<=increment_ ? goal_[i] : q+std::copysign(increment_,d);
    }
    state_.busy = goal_!=state_.position;
    return state_;
  }
  void move(const Joints& q,int speed) override {goal_=q; increment_=0.001*speed;}
  void stop() override {goal_=state_.position;}
};

struct Policy {
  bool allow_motion{false};
  int speed_percent{5};
  double max_step_rad{0.1};
  int interlock_ms{500};
  int timeout_ms{15000};
  void validate() const {
    if (speed_percent<1 || speed_percent>100 || !std::isfinite(max_step_rad) ||
        max_step_rad<=0 || max_step_rad>pi || interlock_ms<100 || interlock_ms>2000 ||
        timeout_ms<500 || timeout_ms>120000) throw std::invalid_argument("Invalid arm motion policy");
  }
};

// All SDK operations share one serialized owner. Wall deadlines use a monotonic
// clock. The ROS clock is only used to reject pre-enable or delayed commands.
class Controller {
  Device& dev_;
  const Policy policy_;
  std::function<int64_t()> clock_;
  Feedback state_{};
  Joints goal_{};
  int64_t permit_until_{}, deadline_{}, enable_until_{}, enabled_stamp_{}, last_stamp_{};
  bool ready_{}, moving_{}, failed_{};
  int settled_{};
  std::string status_{"starting"};

  bool permitted() const {return policy_.allow_motion && clock_()<permit_until_ && !failed_;}
  void revoke() {enabled_stamp_=0; enable_until_=0;}
  bool reject(const std::string& reason) {
    if (!failed_ && !moving_) status_=reason;
    return false;
  }
  bool halt(std::string reason, bool fault) {
    revoke();
    ready_=false;
    permit_until_=0;
    const bool was_moving=std::exchange(moving_,false);
    if (was_moving) {
      try {dev_.stop();}
      catch (const std::exception& e) {
        fault=true;
        reason+="; stop unconfirmed: ";
        reason+=e.what();
      }
    }
    if (!failed_) status_=std::move(reason);
    failed_|=fault;
    return !failed_;
  }
  bool watchdog() {
    if (moving_ && (!permitted() || clock_()>=deadline_))
      return halt("motion timeout or interlock lost",true);
    if (enabled_stamp_ && (!permitted() || clock_()>=enable_until_)) {
      revoke();
      status_="permission expired";
    }
    return !failed_;
  }

public:
  Controller(Device& dev, Policy policy, std::function<int64_t()> clock)
    : dev_(dev),policy_(policy),clock_(std::move(clock)) {policy_.validate();}
  Controller(const Controller&)=delete;
  Controller& operator=(const Controller&)=delete;
  ~Controller() {if (moving_) stop();}
  bool moving() const {return moving_;}
  bool failed() const {return failed_;}
  bool armed() const {return enabled_stamp_!=0 && clock_()<enable_until_ && permitted();}
  const std::string& status() const {return status_;}
  const Feedback& feedback() const {return state_;}

  void interlock(bool value) {
    // A delayed heartbeat cannot silently extend an expired authorization.
    if (!watchdog()) return;
    if (value) permit_until_=clock_()+policy_.interlock_ms;
    else if (moving_ || enabled_stamp_) halt("interlock withdrawn",moving_);
    else permit_until_=0;
  }
  bool stop() {return halt("disarmed",false);}
  bool tick() {
    if (!watchdog()) return false;
    try {state_=dev_.read();}
    catch (const std::exception& e) {return halt(e.what(),true);}
    if (!watchdog()) return false;
    if (!dev_.limits.accepts(state_.position)) return halt("invalid joint feedback",true);
    ready_=true;
    if (!state_.errors.empty()) {
      halt("controller error",true);
      return true;  // Publish this measured sample and its controller error codes.
    }
    if (moving_) {
      bool reached=!state_.busy;
      for (size_t i=0; i<goal_.size(); ++i)
        reached &= std::abs(state_.position[i]-goal_[i])<=0.001;
      settled_=reached ? settled_+1 : 0;
      if (settled_>=3) {moving_=false; status_="at target";}
    } else if (state_.busy) {
      revoke();
      status_="controller busy";
    } else if (status_=="starting" || status_=="controller busy") {
      status_="idle";
    }
    return true;
  }
  bool enable(int64_t now_ns) {
    if (moving_ || !watchdog() || !ready_ || state_.busy || !permitted() ||
        now_ns<=0 || now_ns<=last_stamp_) return reject("not ready or not permitted");
    enabled_stamp_=now_ns;
    enable_until_=clock_()+2000;
    status_="enabled for one target";
    return true;
  }
  bool command(const Joints& target,int64_t stamp_ns,int64_t now_ns) {
    if (moving_ || !armed()) return reject("command refused");
    const auto minimum_stamp=std::max(enabled_stamp_,last_stamp_);
    const auto expires=enable_until_;
    revoke();
    if (stamp_ns<=minimum_stamp || now_ns<stamp_ns || now_ns-stamp_ns>250000000)
      return reject("bad timestamp");
    last_stamp_=stamp_ns;
    if (!dev_.limits.accepts(target)) return reject("invalid joint target");
    const auto before=clock_();
    if (!tick() || failed_ || state_.busy || !permitted() || clock_()>=expires ||
        (clock_()-before)*1000000+now_ns-stamp_ns>250000000)
      return reject("preflight failed");
    for (size_t i=0; i<target.size(); ++i)
      if (std::abs(state_.position[i]-target[i])>policy_.max_step_rad)
        return reject("joint step too large");
    moving_=true;
    settled_=0;
    goal_=target;
    deadline_=clock_()+policy_.timeout_ms;
    status_="in progress";
    try {dev_.move(target,policy_.speed_percent);}
    catch (const std::exception& e) {return halt(e.what(),true);}
    return watchdog();
  }
};
}  // namespace arm_control
