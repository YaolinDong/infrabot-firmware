/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include "tool_calibration.h"
#include "arm_gravity.h"
#include "app_tool.h"
#include "app_tool_info.h"
#include "app_persist.h"
#include "app_local_control.h"
#include "app_motion.h"
#include "app_state.h"
#include "robot_controller.h"
#include "infrabot_ik_mcu.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* ---- Mocked controller: enable state, operator requests, a local planner
 * that puts the arm at its target, and the flash library. */
static uint32_t clock_ms;
static uint8_t enabled = 1, mode_status = ROBOT_STATUS_IDLE_HOLD;
static ArmToolProfile stored;
static uint8_t can_write=1;
static unsigned writes, persist_busy;
MockMotor dm_motors[8];
uint64_t AppEthernet_GetTimeUs(void) { return (uint64_t)clock_ms*1000U; }
uint32_t HAL_GetTick(void) { return clock_ms; }
uint8_t RobotController_OperationalStatus(void) { return enabled ? mode_status : ROBOT_STATUS_DISABLED; }
uint8_t AppSafety_Braking(void) { return 0; }
uint8_t AppSafety_Stopping(void) { return 0; }
uint8_t AppSafety_TorqueLimitMask(void) { return 0; }
uint8_t AppEnable_InProgress(void) { return 0; }
uint8_t AppLocalControl_SetupPending(void) { return 0; }
uint8_t AppEnable_BeginToolChange(void) { return !enabled; }
void AppEnable_EndToolChange(void) {}
uint8_t AppPersist_Busy(void) { return persist_busy; }
uint8_t AppPersist_WriteTool(AppToolWrite op,unsigned id,const ArmNamedTool *t)
{ (void)op;(void)id;assert(!enabled);if (!can_write) return 0;stored=t->profile;++writes;return 1; }
uint8_t AppPersist_LoadTools(ArmToolLibrary *lib) { *lib=(ArmToolLibrary)ARM_TOOL_LIBRARY_DEFAULT;return 0; }

static unsigned local_requests[APP_LOCAL_ACTIONS];
void AppLocalControl_Request(uint8_t action) { ++local_requests[action]; }

/* The arm: joint angles, and the true tool the drives' torques carry. */
static float arm_q[7];
static ArmToolProfile true_tool;
static float torque_bias[7];
static int simulate_drag;
static const float friction[7]={0.f,.35f,.52f,.62f,.07f,.08f,.10f};
static float potential(const float q[7], const ArmToolProfile *tool)
{
  ArmIkPose f;
  ArmIk_ToolPose(q,(float[3]){0},(float[3]){0},&f,NULL,NULL);
  float z = f.position[2];
  for (unsigned i=0; i<3; ++i) z += f.rotation[2][i]*tool->com_m[i];
  return tool->mass_kg*9.80665f*z;
}
static void true_torque(const float q[7], float torque[7])
{
  float bare[7];
  assert(ArmGravity_BareStatic(q,bare));
  for (unsigned j=0; j<7; ++j) {
    torque[j]=bare[j]+torque_bias[j];
    float p[7]; memcpy(p,q,sizeof(p)); p[j]+=.002f;
    const float high=potential(p,&true_tool);
    p[j]-=.004f;
    torque[j]+=(high-potential(p,&true_tool))/.004f;
  }
}
static void publish_arm(void)
{
  float torque[7];
  true_torque(arm_q,torque);
  for (unsigned j=0;j<7;++j) {
    const float sign=DM_MOTOR_DIRECTION(j);
    dm_motor_runtime.enabled[j]=enabled;
    dm_motors[j].state=1;
    dm_motors[j].velocity=0;
    dm_motors[j].position=arm_q[j]*sign;
    dm_motors[j].torque=torque[j]*sign;
    dm_motors[j].feedback_count++;
    dm_motors[j].feedback_tick=clock_ms;
  }
  dm_motor_runtime.control_enabled=enabled;
}

/* Local moves: arrive after 300 ms; a stop cancels the session. */
static AppLocalMoveReply move_reply;
static AppMotionLocalStatus motion;
static float move_target[7], requested_speed;
static uint32_t move_at;
static unsigned move_count, ends, feeds;
static uint8_t refuse_moves, fail_move_at;
uint8_t AppLocalControl_RequestMove(const float target[7], float speed, uint32_t previous_id)
{
  assert(previous_id==(motion.owned?motion.id:0));
  requested_speed=speed;
  assert(speed>0 && speed<=TOOL_TRANSIT_SPEED_RAD_S);
  ++move_reply.requested;
  move_reply.processed=move_reply.requested;
  if (refuse_moves) { move_reply.result=INFRABOT_REPLY_NOT_READY; move_reply.id=0; return 1; }
  ++move_count;
  memcpy(move_target,target,sizeof(move_target));
  if (!motion.owned) { motion=(AppMotionLocalStatus){.owned=1}; eth_udp_command.control_mode=DM_ETH_CONTROL_NRT_JOINT; }
  motion.id++;
  motion.state=ARM_RUNNING;
  move_reply.id=motion.id;
  move_reply.result=0;
  move_at=clock_ms;
  if (fail_move_at && move_count==fail_move_at) { motion.state=ARM_FAILED; motion.reason=ARM_MOTOR_FAULT; }
  return 1;
}
void AppLocalControl_EndMoves(void)
{
  ++ends;
  motion.owned=0;
  eth_udp_command.control_mode=DM_ETH_CONTROL_IDLE;
}
void AppLocalControl_MoveReply(AppLocalMoveReply *out) { *out=move_reply; }
void AppMotion_LocalStatus(AppMotionLocalStatus *out) { *out=motion; }
void AppMotion_FeedLocal(void) { ++feeds; }
uint8_t AppMotion_Owned(void) { return motion.owned; }

/* One LCD frame every 33 ms; a running local move lands on its target. */
static void feedback_frame(void)
{
  clock_ms+=33;
  const ToolAutoPhase phase=AppTool_AutoPhase();
  const int side=(phase==TOOL_AUTO_INCREASING || phase==TOOL_AUTO_SAMPLE_UP) ? 1 :
                 (phase==TOOL_AUTO_DECREASING || phase==TOOL_AUTO_SAMPLE_DOWN) ? -1 : 0;
  if (motion.owned && motion.state==ARM_RUNNING && clock_ms-move_at>=300) {
    memcpy(arm_q,move_target,sizeof(arm_q));
    if (simulate_drag) for (unsigned j=1;j<7;++j) arm_q[j]-=.003f*side;
    motion.state=ARM_DONE;
  }
  publish_arm();
  if (simulate_drag && motion.state==ARM_DONE)
    for (unsigned j=1;j<7;++j) dm_motors[j].torque+=side*friction[j]*DM_MOTOR_DIRECTION(j);
}

/* Independent fixed-point fixture, pivot in base (0.294763,0.184437,0.524969) m.
 * Position-only numerical IK with the wrist angles prescribed. */
static const float pivot_q[][7] = {
  {.2571636f,1.7760069f,.4991796f,1.6454729f,.3714418f,.6531000f,1.2961936f},
  {.2661981f,1.3198599f,.4778935f,1.2995048f,-.0759076f,-.4789853f,-.3587430f},
  {.1806178f,1.6369210f,.4069779f,1.4158966f,.2520537f,.6574301f,.9814737f},
  {.4731997f,1.8729897f,.6363975f,2.1143351f,.8768547f,-.6543582f,1.2177633f},
  {.1857702f,1.3910606f,.4037013f,1.1440229f,-.6160531f,-.6030402f,.1125611f},
  {.1245334f,1.4619387f,.3389009f,1.2501079f,-.6072139f,-.2922199f,.5181793f},
  {.1250477f,1.3547688f,.3534401f,1.1656976f,.7228159f,.6264240f,.1031017f},
  {.1926743f,1.2621820f,.3762309f,1.3071172f,.1307161f,-.0866311f,-.4044579f}
};
