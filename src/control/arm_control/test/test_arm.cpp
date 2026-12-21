#include "arm_control/core.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace arm_control;
#define CHECK(expr) do { if (!(expr)) throw std::runtime_error(#expr); } while (0)

struct Plant final : Device {
  Feedback reading;
  int moves{}, stops{};
  bool link{true}, reject_move{}, reject_stop{};
  std::function<void()> on_read;
  Feedback read() override {
    if (on_read) on_read();
    if (!link) throw std::runtime_error("disconnected");
    return reading;
  }
  void move(const Joints&, int) override {
    ++moves;
    if (reject_move) throw std::runtime_error("reply lost");
  }
  void stop() override {
    ++stops;
    if (reject_stop) throw std::runtime_error("stop unconfirmed");
  }
};

struct Fixture {
  Plant robot;
  int64_t ms{1000};
  Controller arm{robot, Policy{true}, [this] { return ms; }};
  Joints target{0, -0.05, 0, 0, 0, 0};
  void permit() {
    CHECK(arm.tick());
    arm.interlock(true);
    CHECK(arm.enable(1000000000));
  }
  bool send() {return arm.command(target, 1001000000, 1002000000);}
};

void wrong_mode_or_no_permission_cannot_move() {
  Plant dev;
  Controller disabled(dev, Policy{}, [] {return 1000;});
  disabled.tick();
  disabled.interlock(true);
  CHECK(!disabled.enable(1000000000));
  CHECK(!disabled.command(Joints{}, 1001000000, 1002000000));
  disabled.stop();
  CHECK(!dev.moves && !dev.stops);
  Fixture f;
  CHECK(!f.send());
  f.arm.tick();
  CHECK(!f.arm.enable(1000000000));
  f.arm.interlock(true);
  CHECK(!f.send());
  CHECK(!f.robot.moves);
}

void reject_invalid_targets_and_old_commands() {
  for (double val : {0.11, std::numeric_limits<double>::quiet_NaN(),
                     std::numeric_limits<double>::infinity()}) {
    Fixture f;
    f.permit();
    f.target[2] = val;
    CHECK(!f.send() && !f.robot.moves);
  }
  for (int64_t stamp : {0LL, 999999999LL, 1004000000LL}) {
    Fixture f;
    f.permit();
    CHECK(!f.arm.command(f.target, stamp, 1002000000) && !f.robot.moves);
  }
  Fixture stale;
  stale.permit();
  CHECK(!stale.arm.command(stale.target, 1001000000, 1800000000));
  Fixture lost;
  lost.permit();
  lost.ms += 510;
  lost.arm.interlock(true);
  CHECK(!lost.send() && !lost.robot.moves);
  Fixture limit;
  limit.robot.limits.upper[0] = 0.02;
  limit.permit();
  limit.target[0] = 0.03;
  CHECK(!limit.send() && !limit.robot.moves);
  Fixture busy;
  busy.permit();
  busy.robot.reading.busy = true;
  CHECK(!busy.send() && !busy.robot.moves);
}

void one_authorization_covers_one_motion() {
  Fixture f;
  f.permit();
  CHECK(f.send() && f.arm.moving() && f.robot.moves == 1);
  CHECK(!f.send() && !f.arm.enable(1003000000) && f.robot.moves == 1);
  f.robot.reading.position = f.target;
  f.robot.reading.busy = true;
  for (int i=0; i<3; ++i) f.arm.tick();
  CHECK(f.arm.moving());
  f.robot.reading.busy = false;
  for (int i=0; i<3; ++i) f.arm.tick();
  CHECK(!f.arm.moving() && !f.send() && f.robot.moves == 1 && !f.robot.stops);
  CHECK(f.arm.enable(1004000000));
  CHECK(!f.send());
}

void lost_command_response_or_lost_link_disarms() {
  Fixture f;
  f.permit();
  f.robot.reject_move=true;
  CHECK(!f.send() && f.robot.stops==1 && f.arm.failed());
  CHECK(!f.arm.enable(1003000000));
  Fixture g;
  g.permit();
  CHECK(g.send());
  g.robot.link=false;
  CHECK(!g.arm.tick() && g.robot.stops==1 && g.arm.failed());
  g.robot.link=true;
  g.arm.interlock(true);
  CHECK(!g.send() && !g.arm.enable(1003000000));
}

void stop_and_timeouts_take_priority() {
  for (int cause=0; cause<6; ++cause) {
    Fixture f;
    f.permit();
    CHECK(f.send());
    if (cause==0) CHECK(f.arm.stop());
    if (cause==1) f.arm.interlock(false);
    if (cause==2) f.ms+=501;
    if (cause==3) f.robot.reading.errors={101};
    if (cause==4) {
      for(int i=0;i<220 && f.arm.moving();++i) {
        f.ms+=100;
        f.arm.interlock(true);
        f.arm.tick();
      }
    }
    if (cause==5) {
      f.robot.reject_stop=true;
      CHECK(!f.arm.stop() && f.arm.failed());
    }
    f.arm.tick();
    CHECK(!f.arm.moving() && f.robot.stops==1 && !f.send());
  }
}

void mock_is_incremental_and_never_resumes_after_stop() {
  Mock dev;
  Joints goal{0.07,0,0,0,0,0};
  dev.move(goal,5);
  auto p=dev.read();
  CHECK(p.busy && p.position[0]>0 && p.position[0]<0.07);
  dev.stop();
  auto stopped=dev.read();
  CHECK(!stopped.busy && stopped.position==p.position);
  dev.move(goal,5);
  for (int i=0;i<30;++i) p=dev.read();
  CHECK(!p.busy && p.position==goal);
}

void reject_malformed_joint_messages() {
  std::vector<std::string> names{"joint1","joint2","joint3","joint4","joint5","joint6"};
  std::vector<double> q{0,0,0,0,0,0.025};
  CHECK(parse_target(names,q,{},{}).value()[5]==0.025);
  CHECK(!parse_target(names,q,{1},{}));
  CHECK(!parse_target(names,q,{},{1}));
  std::swap(names[0], names[1]);
  CHECK(!parse_target(names,q,{},{}));
  std::swap(names[0], names[1]);
  q.pop_back();
  CHECK(!parse_target(names,q,{},{}));
}

void invalid_samples_are_not_published_and_inhibit_writes() {
  for (double bad : {4.0, std::numeric_limits<double>::quiet_NaN()}) {
    Fixture f;
    f.permit();
    CHECK(f.send());
    f.robot.reading.position[5]=bad;
    CHECK(!f.arm.tick() && f.arm.failed() && f.robot.stops==1);
    CHECK(!f.send() && f.robot.moves==1);
  }
}

void delayed_feedback_and_expired_enable_cannot_dispatch() {
  Fixture f;
  f.permit();
  for (int i=0; i<21; ++i) {
    f.ms+=100;
    f.arm.interlock(true);
  }
  CHECK(!f.send() && !f.robot.moves);
  Fixture g;
  g.permit();
  g.robot.on_read = [&]{g.ms+=251;};
  CHECK(!g.send() && !g.robot.moves && !g.arm.armed());
}

void policy_rejects_invalid_settings() {
  for (int i=0; i<4; ++i) {
    Policy p;
    if (i==0) p.max_step_rad=std::numeric_limits<double>::quiet_NaN();
    if (i==1) p.speed_percent=101;
    if (i==2) p.interlock_ms=0;
    if (i==3) p.timeout_ms=-1;
    bool rejected=false;
    try {p.validate();} catch (const std::invalid_argument&) {rejected=true;}
    CHECK(rejected);
  }
}

int main() {
  policy_rejects_invalid_settings();
  delayed_feedback_and_expired_enable_cannot_dispatch();
  invalid_samples_are_not_published_and_inhibit_writes();
  reject_malformed_joint_messages();
  wrong_mode_or_no_permission_cannot_move();
  reject_invalid_targets_and_old_commands();
  one_authorization_covers_one_motion();
  lost_command_response_or_lost_link_disarms();
  stop_and_timeouts_take_priority();
  mock_is_incremental_and_never_resumes_after_stop();
  std::cout<<"arm motion guard and simulation passed\n";
}
