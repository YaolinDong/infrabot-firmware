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
#include "app_tool.h"
#include "app_persist.h"
#include "infrabot_ik_mcu.h"
#include "robot_controller.h"

uint8_t RobotController_OperationalStatus(void)
{
  return eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE ? ROBOT_STATUS_IDLE_HOLD : ROBOT_STATUS_NRT_JOINT;
}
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

static unsigned active_slot;
uint8_t AppPersist_LoadTools(ArmToolLibrary *lib)
{
  *lib=(ArmToolLibrary){.count=2,.active=active_slot,.tools={
    {.name="Empty",.revision=1},
    {.name="Old",.revision=3,.profile={.mass_kg=1.14f,.com_m={-.036f,-.014f,-.007f},
                                      .tcp_m={.16f,.012f,-.018f},.rpy_rad={.1f,.2f,.3f}}}}};
  lib->applied=lib->tools[active_slot];
  return 1;
}

/* The fixture is independent of both the programmed feed-forward and the
 * active TCP. Use the gradient of its potential energy as sensor feedback. */
static float potential(const float q[7], const ArmToolProfile *fixture)
{
  ArmIkPose pose;
  ArmIk_ToolPose(q,fixture->com_m,(float[3]){0},&pose,NULL,NULL);
  return fixture->mass_kg*9.80665f*pose.position[2];
}

/* Drive the LCD at 30 Hz against the real 1 kHz planner. The same physical
 * fixture must give the same result under different saved tool profiles. */
static void payload_round_trip(unsigned slot,int disturb)
{
  const float zero[7]={0};
  const ArmToolProfile tool={.mass_kg=.62f,.com_m={.015f,-.02f,.07f}};
  idle_at(zero);
  active_slot=slot;
  AppTool_Load();
  assert(AppTool_Editing()==slot);
  const ArmNamedTool saved=*AppTool_Draft();
  float loaded[7],bare[7],q[7];
  assert(ArmGravity_Evaluate(zero,zero,0,loaded,NULL));
  assert(ArmGravity_BareStatic(zero,bare));
  if (slot) assert(fabsf(loaded[3]-bare[3])>1.f);
  assert(AppTool_AutoStart());
  const uint32_t start=tick;
  uint32_t first_miss=0,last_miss=0;
  unsigned spikes=0;
  while (AppTool_AutoActive() && tick-start<180000U) {
    advance(33);
    /* At id 14 the planner has latched completion of the fourth lower
     * offset. Inject two isolated velocity excursions after DONE. Each
     * lasts just one control tick and is invisible at the next UI poll. */
    if (disturb && moving().id==14 && moving().state==ARM_DONE &&
        (!spikes || (spikes==1 && tick-first_miss>=200U))) {
      assert(AppTool_AutoPhase()==TOOL_AUTO_BELOW);
      dm_motors[6].velocity=.05128205f;
      advance(1);
      assert(moving().state==ARM_DONE && moving().settling_mask==0x40 && dm_motors[6].velocity==0.f);
      if (!spikes) first_miss=tick;
      last_miss=tick;
      ++spikes;
    }
    for (unsigned j=0;j<7;++j) q[j]=joint(j);
    assert(ArmGravity_BareStatic(q,bare));
    assert(!memcmp(AppTool_Active(),&saved.profile,sizeof(saved.profile)));
    for (unsigned j=0;j<7;++j) {
      assert(fabsf(eth_udp_command.target_torque[j]-bare[j])<1.e-5f);
      const float old=q[j];
      q[j]=old+.002f;
      const float high=potential(q,&tool);
      q[j]=old-.002f;
      const float low=potential(q,&tool);
      q[j]=old;
      dm_motors[j].torque=(bare[j]+(high-low)/.004f)*DM_MOTOR_DIRECTION(j);
    }
    AppTool_SampleTick(TOOL_PAYLOAD);
    if (spikes && tick-last_miss<APP_LOCAL_MOVE_DWELL_MS)
      assert(AppTool_AutoPhase()==TOOL_AUTO_BELOW && moving().id==14);
    if (spikes && moving().id==15) assert(!moving().settling_mask && spikes==2);
  }
  assert(spikes==(disturb ? 2U : 0U));
  advance(1); /* process the handover to IDLE */
  const AppToolStatus *s=AppTool_Status(TOOL_PAYLOAD);
  assert(s->state==TOOL_FIT_READY && s->poses==TOOL_AUTO_POSES);
  assert(fabsf(s->proposed.mass_kg-tool.mass_kg)<.003f);
  for(unsigned j=0;j<3;++j) assert(fabsf(s->proposed.com_m[j]-tool.com_m[j])<.001f);
  assert(!memcmp(s->proposed.tcp_m,saved.profile.tcp_m,sizeof(s->proposed.tcp_m)));
  assert(!memcmp(s->proposed.rpy_rad,saved.profile.rpy_rad,sizeof(s->proposed.rpy_rad)));
  assert(!AppTool_Unsaved() && !AppTool_IsDirty() && !memcmp(AppTool_Draft(),&saved,sizeof(saved)));
  assert(!memcmp(AppTool_Active(),&saved.profile,sizeof(saved.profile)));
  float after[7];
  assert(ArmGravity_Evaluate(zero,zero,0,after,NULL) && !memcmp(after,loaded,sizeof(after)));
  static ArmToolProfile first;
  if (!slot) first=s->proposed;
  else assert(first.mass_kg==s->proposed.mass_kg && !memcmp(first.com_m,s->proposed.com_m,sizeof(first.com_m)));
  for (unsigned j=0;j<7;++j) assert(fabsf(joint(j))<1e-5f);
  assert(dm_motor_runtime.command_position[7]==.3f);
  assert(AppSafety_LocalHold() && !AppMotion_LocalOwned() && !disables);
  assert(eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE);
  printf("payload round trip: %u ms, active %.3f kg, identified %.3f kg, IDLE at zero\n",
         (unsigned)(tick-start),saved.profile.mass_kg,s->proposed.mass_kg);
}

int main(void)
{
  dm_motor_runtime.zero_valid=1;
  payload_round_trip(0,0);
  payload_round_trip(1,0);
  payload_round_trip(1,1);
  const float start[7]={0,.7f,0,.8f,0,0,0};
  float target[7]; memcpy(target,start,sizeof(target));
  target[5]=.3f; target[6]=-.4f;
  idle_at(start);

  /* Refused speeds never switch the mode. */
  assert(AppLocalControl_RequestMove(target,0.f,0)); advance(1);
  assert(move_reply().result==INFRABOT_REPLY_INVALID && eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE);
  assert(AppLocalControl_RequestMove(target,4.f,0)); advance(1);
  assert(move_reply().result==INFRABOT_REPLY_INVALID);
  eth_udp_command.motor_mode[3]=DM_ETH_MODE_POS_VEL;
  assert(AppLocalControl_RequestMove(target,.4f,0)); advance(1);
  assert(move_reply().result==INFRABOT_REPLY_MISMATCH && !AppMotion_LocalOwned());
  eth_udp_command.motor_mode[3]=DM_ETH_MODE_MIT;

  /* A move: NRT joint mode under a local session, gravity feed-forward at
   * the commanded pose, arrival, then a hand-back that keeps it. */
  assert(AppLocalControl_RequestMove(target,.4f,0));
  assert(!AppLocalControl_RequestMove(target,.4f,0)); /* one queued at a time */
  advance(1);
  AppLocalMoveReply r=move_reply();
  assert(r.processed==r.requested && !r.result && r.id);
  assert(eth_udp_command.control_mode==DM_ETH_CONTROL_NRT_JOINT && AppMotion_LocalOwned());
  assert(!AppSafety_LocalHold()); /* no IDLE watch while the planner owns the arm */
  settle(200);
  float model[7], q[7];
  for (unsigned i=0;i<7;++i) q[i]=(dm_motor_runtime.command_position[i]-dm_motor_runtime.zero_offset[i])*DM_MOTOR_DIRECTION(i);
  assert(ArmGravity_BareStatic(q,model));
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
  assert(AppLocalControl_RequestMove(start,.4f,first+1)); advance(1);
  assert(move_reply().result==INFRABOT_REPLY_MISMATCH && moving().id==first);
  assert(AppLocalControl_RequestMove(start,.4f,first)); advance(1);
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
  assert(AppLocalControl_RequestMove(target,.4f,0)); advance(1); assert(!move_reply().result);
  settle(400);
  assert(moving().state==ARM_RUNNING);
  AppLocalControl_Request(APP_LOCAL_STOP); advance(1);
  assert(!AppMotion_LocalOwned() && eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE);
  settle(600);
  assert(!AppSafety_Stopping() && dm_motor_runtime.control_enabled && !disables);
  assert(AppSafety_LocalHold());
  /* A late return-to-zero request after STOP must not start a new session. */
  const float home[7]={0};
  assert(AppLocalControl_RequestMove(home,.3f,first)); advance(1);
  assert(move_reply().result==INFRABOT_REPLY_MISMATCH && !AppMotion_LocalOwned());
  assert(eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE);
  /* The routine ending afterwards is harmless. */
  AppLocalControl_EndMoves(); advance(1); assert(!AppSafety_Stopping());
  /* A queued request is dropped by a STOP in the same tick. */
  AppSafety_Clear();
  assert(AppLocalControl_RequestMove(target,.4f,0));
  AppLocalControl_Request(APP_LOCAL_STOP); advance(1);
  assert(move_reply().result==INFRABOT_REPLY_BUSY && !AppMotion_LocalOwned());
  settle(600);

  /* Without the LCD feeding it the session fails: a controlled stop. */
  AppSafety_Clear();
  assert(AppLocalControl_RequestMove(start,.4f,0)); advance(1); assert(!move_reply().result);
  advance(APP_MOTION_LOCAL_FEED_MS+ARM_MOVE_HEARTBEAT_MS+5);
  assert(moving().state==ARM_FAILED && moving().reason==ARM_COMM_TIMEOUT);
  InfrabotSafetyStatus stop; AppSafety_Report(&stop);
  assert(stop.stop_reason==INFRABOT_STOP_MOVE_LOST);
  AppLocalControl_EndMoves(); settle(600);
  assert(!AppMotion_LocalOwned() && dm_motor_runtime.control_enabled && !disables);

  /* A fault stop is not acknowledged by a local move. */
  AppSafety_Stop(INFRABOT_STOP_TORQUE_LIMIT,2,0); settle(600);
  assert(AppLocalControl_RequestMove(start,.4f,0)); advance(1);
  assert(move_reply().result==INFRABOT_REPLY_NOT_READY && eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE);
  AppSafety_Clear();

  /* A target outside the joint limits is refused; the hold and its
   * feed-forward stay exactly as they were. */
  for (unsigned i=0;i<7;++i) { dm_motors[i].position_max=2.f; eth_udp_command.target_torque[i]=.25f; }
  float bad[7]; memcpy(bad,start,sizeof(bad)); bad[6]=2.5f;
  assert(AppLocalControl_RequestMove(bad,.4f,0)); advance(1);
  assert(move_reply().result==(0x80U|ARM_INVALID) && !AppMotion_LocalOwned());
  assert(eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE && AppSafety_LocalHold());
  for (unsigned i=0;i<7;++i) assert(eth_udp_command.target_torque[i]==.25f);

  /* An explicit DISABLE still wins over a running local move. */
  for (unsigned i=0;i<7;++i) dm_motors[i].position_max=12.5f;
  assert(AppLocalControl_RequestMove(target,.4f,0)); advance(1); assert(!move_reply().result);
  settle(100);
  AppLocalControl_Request(APP_LOCAL_DISABLE); advance(2);
  assert(disables==1 && !AppMotion_LocalOwned());
  puts("local moves: NRT session, gravity feed-forward, PC refused, STOP/feed loss/fault/limit/disable: OK");
}
