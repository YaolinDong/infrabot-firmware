/* SPDX-License-Identifier: Apache-2.0 */
#include "tool_calibration.h"
#include "arm_gravity.h"
#include "app_tool.h"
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
static int tool_on = 1;
static float potential(const float q[7], const ArmToolProfile *tool)
{
  ArmIkPose f;
  ArmIk_Forward(q, &f); /* bare model during generation */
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
    if (!tool_on) continue;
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
static float move_target[7];
static uint32_t move_at;
static unsigned move_count, ends, feeds;
static uint8_t refuse_moves, fail_move_at;
uint8_t AppLocalControl_RequestMove(const float target[7], float speed)
{
  assert(speed>0 && speed<=TOOL_AUTO_SPEED_RAD_S);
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
static void frame(ToolCalibrationKind k)
{
  clock_ms+=33;
  if (motion.owned && motion.state==ARM_RUNNING && clock_ms-move_at>=300) {
    memcpy(arm_q,move_target,sizeof(arm_q));
    motion.state=ARM_DONE;
  }
  publish_arm();
  AppTool_SampleTick(k);
}
static void frames(ToolCalibrationKind k, unsigned n) { for (unsigned i=0;i<n;++i) frame(k); }
static void capture(ToolCalibrationKind k, const float *q)
{
  memcpy(arm_q,q,sizeof(arm_q));
  AppTool_StartSample(k);
  frames(k,18);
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
/* Library: edits apply in RAM, activation while the arm holds still in IDLE,
 * flash writes wait for every drive to be off. */
static void library_test(const ToolSample samples[8])
{
  AppTool_Load();
  assert(AppTool_Editing()==TOOL_FLANGE_ID && AppTool_Name("Flange",0)==TOOL_EDIT_NAME);
  assert(AppTool_Name("Test",1)==TOOL_EDIT_OK && AppTool_Editing()==0);
  dm_motor_runtime.zero_valid = 1;
  for (unsigned i=0; i<8; ++i) {
    capture(TOOL_PAYLOAD,samples[i].q);
    assert(AppTool_Status(TOOL_PAYLOAD)->poses == i+1);
  }
  AppTool_Solve(TOOL_PAYLOAD);
  assert(AppTool_Status(TOOL_PAYLOAD)->state == TOOL_FIT_READY && !AppTool_Status(TOOL_PAYLOAD)->paired);
  assert(fabsf(AppTool_Status(TOOL_PAYLOAD)->proposed.mass_kg-.46f)<.002f);
  assert(AppTool_Active()->mass_kg == 0.f);
  AppTool_Save(TOOL_PAYLOAD);
  assert(AppTool_Status(TOOL_PAYLOAD)->state==TOOL_DRAFT_READY);
  /* Enabled and holding: stored and used at once, flash later. */
  assert(AppTool_Store()==TOOL_EDIT_OK && AppTool_Library()->count==1 && !writes && AppTool_Unsaved());
  assert(AppTool_Use(0)==TOOL_EDIT_OK && fabsf(AppTool_Active()->mass_kg-.46f)<.002f);
  /* Hand-guiding (or any mode or motion) uses the profile: no switch. */
  eth_udp_command.control_mode=DM_ETH_CONTROL_GRAVITY_FREE;
  assert(AppTool_Use(TOOL_FLANGE_ID)==TOOL_EDIT_BUSY && AppTool_Library()->active==0);
  eth_udp_command.control_mode=DM_ETH_CONTROL_IDLE;
  /* Disabled: the queue reaches flash, in order, once per disabled period. */
  enabled=0;publish_arm();can_write=0;
  assert(!AppTool_Flush() && AppTool_FlashFailed() && AppTool_Unsaved());
  can_write=1;
  assert(!AppTool_Flush()); /* no retry every frame */
  enabled=1;publish_arm();assert(!AppTool_Flush());
  enabled=0;publish_arm();persist_busy=1;assert(!AppTool_Flush());
  persist_busy=0;assert(AppTool_Flush() && writes==2 && !AppTool_Unsaved() && !AppTool_FlashFailed());
  assert(fabsf(stored.mass_kg-.46f)<.002f);
  enabled=1;publish_arm();
  assert(AppTool_Name("DM4310",0)==TOOL_EDIT_OK && AppTool_Store()==TOOL_EDIT_OK);
  assert(!strcmp(AppTool_Library()->applied.name,"Test")); /* active snapshot is separate */
  assert(AppTool_Name("Probe",2)==TOOL_EDIT_OK && AppTool_Status(TOOL_PAYLOAD)->poses==0);
  assert(AppTool_Draft()->profile.mass_kg==AppTool_Active()->mass_kg);
  assert(AppTool_Name("DM4310",0)==TOOL_EDIT_NAME && AppTool_Store()==TOOL_EDIT_OK);
  assert(AppTool_Remove()==TOOL_EDIT_OK && !AppTool_Entry(1));
  assert(AppTool_Edit(0)==TOOL_EDIT_OK && AppTool_Status(TOOL_PAYLOAD)->poses==8);
  assert(AppTool_DeleteSample(TOOL_PAYLOAD,2));
  assert(fabsf(AppTool_Sample(TOOL_PAYLOAD,2)->q[0]-samples[3].q[0])<1e-5f);
  AppTool_Reset(TOOL_PAYLOAD);
  AppTool_Save(TOOL_PAYLOAD);
  assert(AppTool_Active()->mass_kg>0 && !AppTool_Draft()->profile.mass_kg);
  assert(AppTool_Store()==TOOL_EDIT_OK && AppTool_Use(0)==TOOL_EDIT_OK && !AppTool_Active()->mass_kg);
  /* Every queued change reaches flash at the next disable. */
  enabled=0;publish_arm();
  const unsigned before=writes;
  /* Store, store Probe, delete Probe, store, activate. */
  assert(AppTool_Flush() && writes==before+5 && stored.mass_kg==0.f);
  enabled=1;publish_arm();
  clock_ms += 100;
  dm_motors[0].feedback_tick=clock_ms-100;
  AppTool_StartSample(TOOL_TCP);
  AppTool_SampleTick(TOOL_TCP);
  assert(AppTool_Status(TOOL_TCP)->state == TOOL_UNSTEADY && AppTool_Status(TOOL_TCP)->poses == 0);
}
/* A tap on a TCP row while hand-guiding holds, records and hand-guides on. */
static void one_tap_test(void)
{
  assert(AppTool_Edit(0)==TOOL_EDIT_OK);
  AppTool_Reset(TOOL_TCP);
  assert(AppTool_TcpGoal()==TOOL_TCP_POINTS);
  mode_status=ROBOT_STATUS_GRAVITY_FREE;
  const unsigned stops=local_requests[APP_LOCAL_STOP], guides=local_requests[APP_LOCAL_TOOL_FREE];
  memcpy(arm_q,pivot_q[0],sizeof(arm_q));
  AppTool_RecordAt(TOOL_TCP,0);
  assert(AppTool_Status(TOOL_TCP)->state==TOOL_HOLDING && local_requests[APP_LOCAL_STOP]==stops+1);
  frames(TOOL_TCP,10); /* still guiding: waits */
  assert(AppTool_Status(TOOL_TCP)->state==TOOL_HOLDING);
  mode_status=ROBOT_STATUS_IDLE_HOLD;
  frames(TOOL_TCP,20);
  assert(AppTool_Status(TOOL_TCP)->poses==1 && local_requests[APP_LOCAL_TOOL_FREE]==guides+1);
  /* A refused point hand-guides again so it can be fixed. */
  mode_status=ROBOT_STATUS_GRAVITY_FREE;
  AppTool_RecordAt(TOOL_TCP,1);
  mode_status=ROBOT_STATUS_IDLE_HOLD;
  frames(TOOL_TCP,20);
  assert(AppTool_Status(TOOL_TCP)->state==TOOL_REPEAT && local_requests[APP_LOCAL_TOOL_FREE]==guides+2);
  /* The hold never comes: give up after a while, hand-guide again. */
  mode_status=ROBOT_STATUS_GRAVITY_FREE;
  AppTool_RecordAt(TOOL_TCP,1);
  frames(TOOL_TCP,200);
  assert(AppTool_Status(TOOL_TCP)->state==TOOL_UNSTEADY && local_requests[APP_LOCAL_TOOL_FREE]==guides+3);
  /* The last point stays held for the result. */
  mode_status=ROBOT_STATUS_IDLE_HOLD;
  for (unsigned i=1;i<4;++i) {
    memcpy(arm_q,pivot_q[i],sizeof(arm_q));
    mode_status=ROBOT_STATUS_GRAVITY_FREE;
    AppTool_RecordAt(TOOL_TCP,i);
    mode_status=ROBOT_STATUS_IDLE_HOLD;
    frames(TOOL_TCP,20);
  }
  assert(AppTool_TcpComplete() && local_requests[APP_LOCAL_TOOL_FREE]==guides+5);
  AppTool_Solve(TOOL_TCP);
  assert(AppTool_Status(TOOL_TCP)->state==TOOL_FIT_READY);
  assert(fabsf(AppTool_Status(TOOL_TCP)->proposed.tcp_m[2]-.083f)<.0001f);
  AppTool_Reset(TOOL_TCP);
}
/* The one-button payload routine on a simulated arm. */
static void run_auto(int empty)
{
  assert(AppTool_AutoStart(empty) && AppTool_AutoActive());
  for (unsigned n=0;n<2000 && AppTool_AutoActive();++n) frame(TOOL_PAYLOAD);
  assert(!AppTool_AutoActive());
}
static void auto_test(void)
{
  const float start[7]={.3f,.9f,-.2f,1.1f,.2f,.1f,-.3f};
  assert(AppTool_Edit(0)==TOOL_EDIT_OK);
  memcpy(arm_q,start,sizeof(arm_q));
  publish_arm();
  true_tool=(ArmToolProfile){.mass_kg=.62f,.com_m={.015f,-.02f,.07f}};
  /* Not from hand-guiding or another mode. */
  mode_status=ROBOT_STATUS_GRAVITY_FREE;
  assert(!AppTool_AutoStart(0) && AppTool_Status(TOOL_PAYLOAD)->state==TOOL_AUTO_REFUSED && !move_count);
  mode_status=ROBOT_STATUS_IDLE_HOLD;
  /* The run: ten wrist poses, J1-J4 never move, back to the start, a fit
   * against the arm model. */
  run_auto(0);
  const AppToolStatus *s=AppTool_Status(TOOL_PAYLOAD);
  assert(move_count==TOOL_AUTO_POSES+1 && ends==1 && s->auto_pose==TOOL_AUTO_POSES);
  assert(s->poses==TOOL_AUTO_POSES && s->state==TOOL_FIT_READY && !s->paired && s->split_valid);
  assert(fabsf(s->proposed.mass_kg-.62f)<.003f);
  for (unsigned j=0;j<3;++j) assert(fabsf(s->proposed.com_m[j]-true_tool.com_m[j])<.002f);
  for (unsigned j=0;j<7;++j) assert(fabsf(arm_q[j]-start[j])<1e-6f);
  for (unsigned i=0;i<TOOL_AUTO_POSES;++i) {
    const ToolSample *p=AppTool_Sample(TOOL_PAYLOAD,i);
    for (unsigned j=0;j<4;++j) assert(fabsf(p->q[j]-start[j])<1e-5f); /* window averages */
    assert(fabsf(p->q[5])<1.4f+1e-5f);
  }
  /* A torque offset the arm model does not know biases the model fit; an
   * unloaded run from the same pose removes it. */
  const float bias[7]={.15f,-.4f,.25f,.12f,.05f,.03f,-.06f};
  memcpy(torque_bias,bias,sizeof(torque_bias));
  run_auto(0);
  assert(fabsf(s->proposed.mass_kg-.62f)>.01f || s->state!=TOOL_FIT_READY);
  /* The baseline needs the bare flange active and no tool mounted. */
  assert(!AppTool_AutoStart(1) && s->auto_result==TOOL_RUN_TOOL_ACTIVE);
  assert(AppTool_Use(TOOL_FLANGE_ID)==TOOL_EDIT_OK);
  tool_on=0;
  run_auto(1);
  assert(s->state==TOOL_BASELINE_READY && AppTool_BaselineReady());
  for (unsigned j=0;j<7;++j) assert(fabsf(arm_q[j]-start[j])<1e-6f);
  tool_on=1;
  run_auto(0);
  assert(s->state==TOOL_FIT_READY && s->paired && s->quality.rms<.01f);
  assert(fabsf(s->proposed.mass_kg-.62f)<.003f);
  for (unsigned j=0;j<3;++j) assert(fabsf(s->proposed.com_m[j]-true_tool.com_m[j])<.002f);
  /* Away from the baseline's start it is not used. */
  arm_q[0]+=.3f;publish_arm();
  assert(!AppTool_BaselineReady());
  run_auto(0);
  assert(!s->paired);
  memset(torque_bias,0,sizeof(torque_bias));

  /* STOP while moving: the run ends, the arm holds, its poses are dropped. */
  const unsigned before_ends=ends;
  assert(AppTool_AutoStart(0));
  frames(TOOL_PAYLOAD,40);
  assert(AppTool_AutoActive() && s->auto_pose>0);
  AppTool_CancelSample(TOOL_PAYLOAD);
  assert(!AppTool_AutoActive() && ends==before_ends+1 && s->state==TOOL_AUTO_STOPPED);
  assert(s->auto_result==TOOL_RUN_STOPPED && s->poses==0);
  /* A STOP from elsewhere (session cancelled) is reported the same way. */
  assert(AppTool_AutoStart(0));
  frames(TOOL_PAYLOAD,3);
  motion.owned=0;motion.state=ARM_CANCELLED;
  frames(TOOL_PAYLOAD,2);
  assert(!AppTool_AutoActive() && s->auto_result==TOOL_RUN_STOPPED);
  /* A failed move ends it with its reason. */
  move_count=0;fail_move_at=3;
  assert(AppTool_AutoStart(0));
  for (unsigned n=0;n<200 && AppTool_AutoActive();++n) frame(TOOL_PAYLOAD);
  assert(s->auto_result==TOOL_RUN_FAILED && s->auto_detail==(0x40|ARM_MOTOR_FAULT));
  fail_move_at=0;
  /* A refused move (the controller was not ready). */
  refuse_moves=1;
  assert(AppTool_AutoStart(0));
  frames(TOOL_PAYLOAD,2);
  assert(s->auto_result==TOOL_RUN_REFUSED && s->auto_detail==INFRABOT_REPLY_NOT_READY);
  refuse_moves=0;
  /* A pose that keeps moving (cable pull) ends the run. */
  assert(AppTool_AutoStart(0));
  for (unsigned n=0;n<400 && AppTool_AutoActive();++n) {
    frame(TOOL_PAYLOAD);
    if (motion.state==ARM_DONE) arm_q[6]+=(n&1)?.01f:-.01f;
  }
  assert(s->auto_result==TOOL_RUN_UNSTEADY);
  /* The LCD keeps the session fed while the routine runs. */
  assert(feeds>0);
  /* Editing a tool, library actions and solving wait for the routine. */
  assert(AppTool_AutoStart(0));
  assert(AppTool_Use(TOOL_FLANGE_ID)==TOOL_EDIT_BUSY && !AppTool_DeleteSample(TOOL_PAYLOAD,0));
  AppTool_AutoStop();
  assert(!AppTool_AutoActive());
}
static void direction_test(const ToolSample *poses)
{
  /* J1 turns around base Z. Both snapshots describe a consistent tool
   * frame (inverse of the first flange rotation) despite their different q. */
  ToolSample z=poses[0];
  z.q[0]+=.6f;
  ArmToolProfile p={.mass_kg=.5f,.tcp_m={.12f,.01f,0}};
  float err;
  assert(ToolCalibration_Orient(&poses[0],&z,&p,&err)==TOOL_OK && err<1.e-5f);
  ToolProfile_Apply(&p);
  ArmIkPose tcp;
  ArmIk_Forward(poses[0].q,&tcp);
  for(unsigned i=0;i<3;++i) for(unsigned j=0;j<3;++j)
    assert(fabsf(tcp.rotation[i][j]-(i==j))<1.e-5f);

  /* A Cartesian target in the taught frame must also reach the IK solver. */
  ArmIkOptions options;
  ArmIk_DefaultOptions(&options);
  options.time_budget_us=0;
  float seed[7]; memcpy(seed,poses[0].q,sizeof(seed));seed[1]+=.03f;
  ArmIkResult ik=ArmIk_Solve(&tcp,seed,&options,NULL);
  assert(ik.success);
  ArmIkPose reached;
  ArmIk_Forward(ik.q,&reached);
  for(unsigned j=0;j<3;++j) {
    assert(fabsf(reached.position[j]-tcp.position[j])<.001f);
    for(unsigned k=0;k<3;++k) assert(fabsf(reached.rotation[j][k]-tcp.rotation[j][k])<.005f);
  }

  AppTool_SetMethod(TOOL_AXES_Z);
  capture(TOOL_ORIENTATION,z.q);
  AppTool_Solve(TOOL_ORIENTATION);assert(AppTool_Status(TOOL_ORIENTATION)->preview);
  AppTool_SetMethod(TOOL_AXES_ZX);
  capture(TOOL_ORIENTATION,poses[0].q);
  assert(AppTool_Axis(0)==1 && AppTool_Axis(1)==0);
  assert(AppTool_DeleteSample(TOOL_ORIENTATION,1) && AppTool_NextAxis()==0 && AppTool_Axis(0)==1);
  capture(TOOL_ORIENTATION,poses[0].q);
  AppTool_Solve(TOOL_ORIENTATION);
  assert(AppTool_Status(TOOL_ORIENTATION)->state==TOOL_FIT_READY);
  AppTool_Save(TOOL_ORIENTATION);
  assert(AppTool_Store()==TOOL_EDIT_OK && AppTool_Use(0)==TOOL_EDIT_OK);
  float saved_angles[3];
  memcpy(saved_angles,AppTool_Active()->rpy_rad,sizeof(saved_angles));
  for(unsigned a=0;a<3;++a) assert(fabsf(saved_angles[a]-p.rpy_rad[a])<1.e-5f);
  /* Both raw rows survive save; fit a different field without losing orientation. */
  assert(AppTool_SetTcpGoal(4));
  capture(TOOL_TCP,poses[0].q);capture(TOOL_TCP,poses[0].q);
  assert(AppTool_Status(TOOL_TCP)->state==TOOL_REPEAT && AppTool_Status(TOOL_TCP)->poses==1);
  for(unsigned i=1;i<4;++i) capture(TOOL_TCP,poses[i].q);
  AppTool_Solve(TOOL_TCP);
  assert(AppTool_Status(TOOL_TCP)->state==TOOL_FIT_READY);
  const AppToolStatus *ts=AppTool_Status(TOOL_TCP);
  assert(ts->quality.valid && ts->quality.max<.0001f);
  memcpy(arm_q,poses[6].q,sizeof(arm_q));
  AppTool_CheckTcp(); frames(TOOL_TCP,18);
  assert(ts->verified && ts->poses==4 && ts->validation_m<.0001f);
  memcpy(arm_q,poses[0].q,sizeof(arm_q));
  AppTool_RecordAt(TOOL_TCP,2);frames(TOOL_TCP,18);
  assert(ts->state==TOOL_REPEAT && ts->preview && ts->poses==4);
  memcpy(arm_q,poses[4].q,sizeof(arm_q));
  AppTool_RecordAt(TOOL_TCP,2);frames(TOOL_TCP,18);
  assert(ts->poses==4 && !ts->verified && !ts->preview && AppTool_PosIndex(2)==2);
  AppTool_Solve(TOOL_TCP);
  AppTool_Save(TOOL_TCP);
  assert(AppTool_Store()==TOOL_EDIT_OK && AppTool_Use(0)==TOOL_EDIT_OK);
  assert(fabsf(AppTool_Active()->tcp_m[2]-.083f)<.0001f);
  assert(!memcmp(AppTool_Active()->rpy_rad,saved_angles,sizeof(saved_angles)));
  assert(AppTool_SetTcpGoal(6) && !AppTool_Status(TOOL_TCP)->preview);
  AppTool_Solve(TOOL_TCP);assert(AppTool_Status(TOOL_TCP)->state==TOOL_TARGET_COUNT);
  assert(AppTool_DeleteSample(TOOL_TCP,1) && AppTool_Status(TOOL_TCP)->poses==3);
  assert(AppTool_PosIndex(1)<0 && AppTool_PosIndex(3)>=0);
  /* More than the original 24, without preselecting a payload sample count. */
  for(unsigned i=0;i<32;++i) capture(TOOL_PAYLOAD,poses[i%8].q);
  assert(AppTool_Status(TOOL_PAYLOAD)->poses==32);
  /* A full shared pool refuses another pose; a single deletion frees one. */
  const unsigned capacity=TOOL_SAMPLE_CAPACITY-3-2;
  for(unsigned i=32;i<capacity;++i) capture(TOOL_PAYLOAD,poses[i%8].q);
  AppTool_StartSample(TOOL_PAYLOAD);
  assert(AppTool_Status(TOOL_PAYLOAD)->state==TOOL_FULL);
  assert(AppTool_DeleteSample(TOOL_PAYLOAD,8));
  capture(TOOL_PAYLOAD,poses[0].q);
  assert(AppTool_Status(TOOL_PAYLOAD)->poses==capacity);
  assert(AppTool_Status(TOOL_TCP)->poses==3 && AppTool_Status(TOOL_ORIENTATION)->poses==2);
  assert(AppTool_Axis(0)==1 && AppTool_Axis(1)==0);
  AppTool_Reset(TOOL_PAYLOAD);
}

int main(void)
{
  const ArmToolProfile ref = {.mass_kg=.46f,.com_m={.06f,-.018f,.032f},.tcp_m={.025f,-.018f,.083f}};
  true_tool=ref;
  ToolSample s[8] = {0};
  float bare[8][7], rms;
  for (unsigned i=0; i<8; ++i) {
    memcpy(s[i].q, pivot_q[i], sizeof(s[i].q));
    assert(ArmGravity_BareStatic(s[i].q,bare[i]));
    true_torque(s[i].q,s[i].torque);
  }
  ArmToolProfile fit = {0};
  assert(ToolCalibration_Fit(TOOL_TCP,s,8,&fit,&rms)==TOOL_OK && rms<.00001f);
  assert(ToolCalibration_Fit(TOOL_PAYLOAD,s,8,&fit,&rms)==TOOL_OK && rms<.001f);
  for (unsigned i=0; i<3; ++i) {
    assert(fabsf(fit.com_m[i]-ref.com_m[i])<.001f);
    assert(fabsf(fit.tcp_m[i]-ref.tcp_m[i])<.00001f);
  }
  assert(fabsf(fit.mass_kg-ref.mass_kg)<.002f);
  ToolProfile_Apply(&fit);
  for (unsigned i=0; i<8; ++i) {
    ArmIkPose tcp,f;
    float v[3][7], w[3][7], torque[7], twist[6], dq[7]={0,.3f,.1f,-.2f,.35f,.4f,-.25f};
    ArmIk_ForwardJacobian(s[i].q,&tcp,v,w);
    ArmIk_Forward(s[i].q,&f);
    assert(fabsf(tcp.position[2]-.524969f)<.00001f);
    assert(ArmGravity_Evaluate(s[i].q,dq,0,torque,twist));
    for(unsigned j=0;j<7;++j) assert(fabsf(torque[j]-s[i].torque[j])<.002f);
    for(unsigned a=0;a<3;++a) {
      float velocity=0;
      for(unsigned j=0;j<7;++j) velocity+=v[a][j]*dq[j];
      assert(fabsf(velocity-twist[a])<1e-5f && fabsf(f.position[a]-tcp.position[a])<1e-6f);
    }
  }
  /* Recalibrating an attached tool uses bare flange geometry and bare torque. */
  assert(ToolCalibration_Fit(TOOL_PAYLOAD,s,8,&fit,&rms)==TOOL_OK);
  assert(ToolCalibration_Fit(TOOL_TCP,s,8,&fit,&rms)==TOOL_OK);
  float out[7]; assert(ArmGravity_BareStatic(s[0].q,out) && !memcmp(bare[0],out,sizeof(out)));
  /* The pose-set check needs no torques and agrees with the fit. */
  float qs[8][7];
  for (unsigned i=0;i<8;++i) memcpy(qs[i],s[i].q,sizeof(qs[i]));
  assert(ToolCalibration_PayloadSpread((const float (*)[7])qs,8)>.05f);
  for (unsigned i=1;i<8;++i) memcpy(qs[i],qs[0],sizeof(qs[i]));
  assert(ToolCalibration_PayloadSpread((const float (*)[7])qs,8)<.01f);
  assert(ToolCalibration_PayloadSpread((const float (*)[7])qs,4)==0.f);
  library_test(s);
  one_tap_test();
  ToolProfile_Apply(&(ArmToolProfile){0});
  auto_test();
  assert(AppTool_Edit(0)==TOOL_EDIT_OK);
  direction_test(s);
  for (unsigned i=0;i<8;++i) s[i]=s[0];
  assert(ToolCalibration_Fit(TOOL_TCP,s,8,&fit,&rms)==TOOL_POSE_SPREAD);
  assert(ToolCalibration_Fit(TOOL_PAYLOAD,s,8,&fit,&rms)==TOOL_POSE_SPREAD);
  s[0].torque[0]=NAN;
  assert(ToolCalibration_Fit(TOOL_PAYLOAD,s,8,&fit,&rms)==TOOL_BAD_FIT);
  puts("tool calibration: pivot, known load, one-tap TCP, automatic payload (model and unloaded baseline),"
       " stop/fail/refuse, library while held, flash on disable, rejection OK");
}
