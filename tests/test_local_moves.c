/* SPDX-License-Identifier: Apache-2.0 */
/* Copyright (c) 2026 Yaolin Dong */
/* MCU-local joint moves of the tool page (automatic payload identification),
 * with the real local control, motion, mode and stop state machines. */
#define main app_motion_tests_main
#include "test_app_motion.c"
#undef main
#include "app_local_control.h"
#include "app_control_mode.h"
#include "app_gravity.h"
#include "app_enable.h"
#include "arm_gravity.h"

uint8_t AppFdcan_BusFault(void) { return 0; }
uint8_t AppTasks_Enabling(void) { return 0; }
uint8_t AppEnable_InProgress(void) { return 0; }
void AppEnable_CancelAndHold(void) {}
uint8_t AppEnable_Start(uint32_t mask) { (void)mask; return 0; }
static unsigned disables;
void AppEnable_Disable(uint32_t mask) {
  (void)mask; ++disables;
  for (unsigned i=0;i<7;++i) dm_motor_runtime.enabled[i]=0;
  dm_motor_runtime.control_enabled=0; eth_udp_command.control_mode=DM_ETH_CONTROL_IDLE;
}
uint8_t AppDamiao_StartLocalProfile(uint8_t mode) { (void)mode; return 4; }
uint8_t AppDamiao_LocalProfileStatus(void) { return 0; }
void AppDamiao_Cancel(void) {}
void AppDamiao_CancelMotors(uint32_t mask) { (void)mask; }

/* The drives follow their command exactly: the arm is where it is told. */
static void advance(unsigned ticks)
{
  for (unsigned n=0;n<ticks;++n) {
    ++tick;
    AppLocalControl_Process(); AppMotion_Tick(0); AppGravity_Tick(); AppSafety_Tick();
    for (unsigned i=0;i<8;++i) {
      if (i<7) {
        dm_motors[i].velocity=(dm_motor_runtime.command_position[i]-dm_motors[i].position)*1000.f;
        dm_motors[i].position=dm_motor_runtime.command_position[i];
      }
      dm_motors[i].feedback_tick=tick; ++dm_motors[i].feedback_count;
    }
  }
}
static void settle(unsigned ticks)
{
  for (unsigned n=0;n<ticks;++n) {
    advance(1);
    AppMotion_FeedLocal();
    for (unsigned i=0;i<7;++i) dm_motors[i].velocity=0;
  }
}
static float joint(unsigned i)
{
  return (dm_motors[i].position-dm_motor_runtime.zero_offset[i])*DM_MOTOR_DIRECTION(i);
}
static AppLocalMoveReply move_reply(void) { AppLocalMoveReply r; AppLocalControl_MoveReply(&r); return r; }
static AppMotionLocalStatus moving(void) { AppMotionLocalStatus m; AppMotion_LocalStatus(&m); return m; }

/* An enabled MIT arm in an IDLE hold at q (rad), as after a local enable. */
static void idle_at(const float q[7])
{
  ready(DM_ETH_MODE_MIT);
  eth_udp_command.control_mode=DM_ETH_CONTROL_IDLE;
  eth_udp_command.motor_mode[7]=DM_ETH_MODE_FORCE_POS;
  for (unsigned i=0;i<7;++i) {
    dm_motor_runtime.zero_offset[i]=0;
    dm_motors[i].position=q[i]*DM_MOTOR_DIRECTION(i);
    dm_motors[i].position_max=12.5f;
    dm_motor_runtime.command_position[i]=dm_motors[i].position;
    eth_udp_command.target_kp[i]=40; eth_udp_command.target_kd[i]=1;
    eth_udp_command.target_torque[i]=0;
  }
  AppSafety_SetLocalHold(1);
  eth_udp_command.active=1;
  eth_udp_command.last_tick=tick;
}

int main(void)
{
  dm_motor_runtime.zero_valid=1;
  const float start[7]={0,.7f,0,.8f,0,0,0};
  float target[7]; memcpy(target,start,sizeof(target));
  target[5]=.3f; target[6]=-.4f;
  idle_at(start);

  /* Refused speeds never switch the mode. */
  assert(AppLocalControl_RequestMove(target,0.f)); advance(1);
  assert(move_reply().result==INFRABOT_REPLY_INVALID && eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE);
  assert(AppLocalControl_RequestMove(target,4.f)); advance(1);
  assert(move_reply().result==INFRABOT_REPLY_INVALID);

  /* A move: NRT joint mode under a local session, gravity feed-forward at
   * the commanded pose, arrival, then a hand-back that keeps it. */
  assert(AppLocalControl_RequestMove(target,.4f));
  assert(!AppLocalControl_RequestMove(target,.4f)); /* one queued at a time */
  advance(1);
  AppLocalMoveReply r=move_reply();
  assert(r.processed==r.requested && !r.result && r.id);
  assert(eth_udp_command.control_mode==DM_ETH_CONTROL_NRT_JOINT && AppMotion_LocalOwned());
  assert(!AppSafety_LocalHold()); /* no IDLE watch while the planner owns the arm */
  settle(200);
  float model[7], still[7]={0}, q[7];
  for (unsigned i=0;i<7;++i) q[i]=(dm_motor_runtime.command_position[i]-dm_motor_runtime.zero_offset[i])*DM_MOTOR_DIRECTION(i);
  assert(ArmGravity_Evaluate(q,still,0,model,NULL));
  for (unsigned i=0;i<7;++i) assert(fabsf(eth_udp_command.target_torque[i]-model[i])<.05f);
  assert(fabsf(model[1])>.5f); /* a real load on the shoulder */
  /* PC moves cannot take over a local session. */
  {
    AppMotionRequest pc=request(77); pc.command.joint.target[0]=.1f;
    AppMotionReply reply=exchange(&pc,0x0A000001);
    assert(reply.result==ARM_BAD_SESSION && AppMotion_LocalOwned());
  }
  settle(3000);
  assert(moving().state==ARM_DONE);
  for (unsigned i=0;i<7;++i) assert(fabsf(joint(i)-target[i])<1e-4f);
  /* Between moves a PC mode switch cannot end it and drop its feed-forward. */
  assert(AppControlMode_Switch(DM_ETH_CONTROL_IDLE)==4 && AppMotion_LocalOwned());
  assert(eth_udp_command.control_mode==DM_ETH_CONTROL_NRT_JOINT);
  /* Next segment continues from the command, same session. */
  const uint32_t first=moving().id;
  assert(AppLocalControl_RequestMove(start,.4f)); advance(1);
  assert(!move_reply().result && moving().id==first+1);
  settle(3000); assert(moving().state==ARM_DONE);
  float held[7];
  for (unsigned i=0;i<7;++i) held[i]=eth_udp_command.target_torque[i];
  AppLocalControl_EndMoves(); advance(1);
  assert(!AppMotion_LocalOwned() && eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE);
  assert(AppSafety_LocalHold() && !AppSafety_Stopping());
  for (unsigned i=0;i<7;++i) assert(eth_udp_command.target_torque[i]==held[i]); /* no sag */
  advance(500); /* no PC: the local IDLE hold is not a lost stream */
  assert(!AppSafety_Stopping() && dm_motor_runtime.control_enabled && !disables);
  for (unsigned i=0;i<7;++i) assert(fabsf(joint(i)-start[i])<1e-4f);

  /* An LCD STOP mid-move: controlled stop, hold, never a disable. */
  assert(AppLocalControl_RequestMove(target,.4f)); advance(1); assert(!move_reply().result);
  settle(400);
  assert(moving().state==ARM_RUNNING);
  AppLocalControl_Request(APP_LOCAL_STOP); advance(1);
  assert(!AppMotion_LocalOwned() && eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE);
  settle(600);
  assert(!AppSafety_Stopping() && dm_motor_runtime.control_enabled && !disables);
  assert(AppSafety_LocalHold());
  /* The routine ending afterwards is harmless. */
  AppLocalControl_EndMoves(); advance(1); assert(!AppSafety_Stopping());
  /* A queued request is dropped by a STOP in the same tick. */
  AppSafety_Clear();
  assert(AppLocalControl_RequestMove(target,.4f));
  AppLocalControl_Request(APP_LOCAL_STOP); advance(1);
  assert(move_reply().result==INFRABOT_REPLY_BUSY && !AppMotion_LocalOwned());
  settle(600);

  /* Without the LCD feeding it the session fails: a controlled stop. */
  AppSafety_Clear();
  assert(AppLocalControl_RequestMove(start,.4f)); advance(1); assert(!move_reply().result);
  advance(APP_MOTION_LOCAL_FEED_MS+ARM_MOVE_HEARTBEAT_MS+5);
  assert(moving().state==ARM_FAILED && moving().reason==ARM_COMM_TIMEOUT);
  InfrabotSafetyStatus stop; AppSafety_Report(&stop);
  assert(stop.stop_reason==INFRABOT_STOP_MOVE_LOST);
  AppLocalControl_EndMoves(); settle(600);
  assert(!AppMotion_LocalOwned() && dm_motor_runtime.control_enabled && !disables);

  /* A fault stop is not acknowledged by a local move. */
  AppSafety_Stop(INFRABOT_STOP_TORQUE_LIMIT,2,0); settle(600);
  assert(AppLocalControl_RequestMove(start,.4f)); advance(1);
  assert(move_reply().result==INFRABOT_REPLY_NOT_READY && eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE);
  AppSafety_Clear();

  /* A target outside the joint limits is refused; the hold and its
   * feed-forward stay exactly as they were. */
  for (unsigned i=0;i<7;++i) { dm_motors[i].position_max=2.f; eth_udp_command.target_torque[i]=.25f; }
  float bad[7]; memcpy(bad,start,sizeof(bad)); bad[6]=2.5f;
  assert(AppLocalControl_RequestMove(bad,.4f)); advance(1);
  assert(move_reply().result==(0x80U|ARM_INVALID) && !AppMotion_LocalOwned());
  assert(eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE && AppSafety_LocalHold());
  for (unsigned i=0;i<7;++i) assert(eth_udp_command.target_torque[i]==.25f);

  /* An explicit DISABLE still wins over a running local move. */
  for (unsigned i=0;i<7;++i) dm_motors[i].position_max=12.5f;
  assert(AppLocalControl_RequestMove(target,.4f)); advance(1); assert(!move_reply().result);
  settle(100);
  AppLocalControl_Request(APP_LOCAL_DISABLE); advance(2);
  assert(disables==1 && !AppMotion_LocalOwned());
  puts("local moves: NRT session, gravity feed-forward, PC refused, STOP/feed loss/fault/limit/disable: OK");
}
