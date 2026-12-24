// Test the adapter by replacing only the vendor ABI. Never link libapi_cpp here.
#include "rm_interface.h"
#include "arm_control/realman.hpp"
#include <iostream>

using namespace arm_control;
#define CHECK(expr) do { if (!(expr)) throw std::runtime_error(#expr); } while (0)

static rm_robot_handle fake{1};
static bool connected=false,initialized=false,wrong_model=false,controller_busy=false;
static int read_result=0,errors=0;
static double goal=0;
static int frame_reads=0, bad_frames=0;
extern "C" {
int rm_init(rm_thread_mode_e m) {initialized=m==RM_DUAL_MODE_E;return 0;}
int rm_destroy(){initialized=false;return 0;}
void rm_set_timeout(int){}
rm_robot_handle* rm_create_robot_arm(const char*,int) {connected=true;return &fake;}
int rm_delete_robot_arm(rm_robot_handle*) {connected=false;return 0;}
int rm_get_robot_info(rm_robot_handle*,rm_robot_info_t* info) {
  info->arm_dof=6;
  info->arm_model=wrong_model ? RM_MODEL_RM_65_E : RM_MODEL_RM_63_II_E;
  info->force_type=RM_MODEL_RM_B_E;
  return 0;
}
int rm_get_joint_min_pos(rm_robot_handle*,float* q) {std::fill_n(q,6,-120.0f);return 0;}
int rm_get_joint_max_pos(rm_robot_handle*,float* q) {std::fill_n(q,6,120.0f);return 0;}
int rm_get_current_work_frame(rm_robot_handle*,rm_frame_t* f) {
  ++frame_reads;
  std::strcpy(f->frame_name,bad_frames==1 ? "Work1" : "Base");
  if (bad_frames==2) f->pose.position.x=0.02f;
  return bad_frames==6 ? -1 : 0;
}
int rm_get_current_tool_frame(rm_robot_handle*,rm_frame_t* f) {
  std::strcpy(f->frame_name,bad_frames==3 ? "Arm_Tip" : "Abc");
  f->pose.position.z=(bad_frames==4 && frame_reads%2) ? 0.1f : 0.125f;
  if (bad_frames==5) f->pose.euler.rx=NAN;
  return 0;
}
int rm_get_current_arm_state(rm_robot_handle*,rm_current_arm_state_t* s) {
  s->joint[0]=-90; s->joint[5]=90;
  s->pose.position.z=0.5;
  s->err.err_len=errors;
  s->err.err[0]=8; s->err.err[1]=9;
  return read_result;
}
int rm_get_arm_current_trajectory(rm_robot_handle*,rm_arm_current_trajectory_e* t,float*) {
  *t=controller_busy ? RM_JOINT_SPACE_PLANNING_E : RM_NO_PLANNING_E;
  return 0;
}
rm_pose_t rm_algo_tool2end(rm_robot_handle*,rm_pose_t p) {p.position.z-=0.125;return p;}
rm_quat_t rm_algo_euler2quaternion(rm_euler_t) {return {1,0,0,0};}
int rm_movej(rm_robot_handle*,const float* q,int speed,int blend,int connect,int block) {
  if (speed!=5 || blend || connect || block!=RM_MOVE_NBLOCK || q[6]!=0) return 1;
  goal=q[2]; return 0;
}
int rm_set_arm_stop(rm_robot_handle*) {return 0;}
}

template<class F> void must_reject(F f) {
  try { f(); } catch (const std::exception&) {return;}
  throw std::runtime_error("expected error");
}

int main() {
  must_reject([]{Realman d("not-an-address",8080);});
  must_reject([]{Realman d("192.0.2.1",65536);});
  wrong_model=true;
  must_reject([]{Realman d("192.0.2.1",8080);});
  CHECK(!connected && !initialized);
  wrong_model=false;
  {
    Realman d("192.0.2.1",8080);
    CHECK(connected && initialized);
    CHECK(std::abs(d.limits.lower[5]+2.0943951)<1e-6);
    controller_busy=true;
    auto state=d.read();
    CHECK(state.busy && state.errors.empty());
    errors=2;
    state=d.read();
    CHECK(state.errors.size()==2 && state.errors[1]==9);
    CHECK(std::abs(state.position[0]+1.5707963)<1e-6);
    CHECK(std::abs(state.position[5]-1.5707963)<1e-6);
    CHECK(state.flange && state.flange->z==0.375 && state.flange->qw==1);
    d.move({0,0,pi/6,0,0,0},5);
    CHECK(std::abs(goal-30)<1e-5);
    read_result=-2;
    must_reject([&d]{d.read();});
  }
  CHECK(!connected && !initialized);
  CHECK(frame_reads==0);
  read_result=0; errors=0; controller_busy=false;
  {
    Realman d("192.0.2.1",8080,true);
    auto sample=d.read();
    CHECK(sample.vision && sample.vision->base_to_abc.z==0.5);
    CHECK(sample.vision->tip_to_abc.z==0.125 && sample.vision->stamp_ns>0);
    for (bad_frames=1;bad_frames<=6;++bad_frames) CHECK(!d.read().vision);
    bad_frames=0; controller_busy=true;
    CHECK(!d.read().vision);
    controller_busy=false; errors=1;
    CHECK(!d.read().vision);
  }
  std::cout<<"RealMan offline ABI boundary passed\n";
}
