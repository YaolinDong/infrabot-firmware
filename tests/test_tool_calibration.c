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
static void frame(ToolCalibrationKind k)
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
  /* The hold after STOP can retain the previous tool's feed-forward.
   * Refuse that manual capture without changing the hold. */
  eth_udp_command.target_torque[3]=1.2f;
  capture(TOOL_PAYLOAD,samples[0].q);
  assert(AppTool_Status(TOOL_PAYLOAD)->state==TOOL_LOADED_HOLD);
  assert(!AppTool_Status(TOOL_PAYLOAD)->poses && eth_udp_command.target_torque[3]==1.2f);
  float bare[7];
  assert(ArmGravity_BareStatic(samples[0].q,bare));
  for (unsigned i=0; i<8; ++i) {
    for (unsigned j=0;j<7;++j) {
      dm_motor_runtime.command_position[j]=samples[i].q[j]*DM_MOTOR_DIRECTION(j);
      eth_udp_command.target_torque[j]=i==0 ? bare[j] : 0.f;
    }
    capture(TOOL_PAYLOAD,samples[i].q);
    assert(AppTool_Status(TOOL_PAYLOAD)->poses == i+1);
  }
  AppTool_Solve(TOOL_PAYLOAD);
  assert(AppTool_Status(TOOL_PAYLOAD)->state == TOOL_FIT_READY);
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
static const float ready_pose[7]={0,.7f,0,.8f,0,0,0};
static const float zero_pose[7]={0};
enum { AUTO_MOVES=1+4*TOOL_AUTO_POSES+2 };
static void expect_pose(const float actual[7],const float expected[7])
{
  for (unsigned j=0;j<7;++j) assert(fabsf(actual[j]-expected[j])<1e-5f);
}
static void advance_to_phase(ToolAutoPhase phase)
{
  for (unsigned n=0;n<2000 && AppTool_AutoPhase()!=phase;++n) frame(TOOL_PAYLOAD);
  assert(AppTool_AutoPhase()==phase);
}
static void run_auto(void)
{
  const unsigned previous_count=move_count;
  assert(AppTool_AutoStart() && AppTool_AutoPhase()==TOOL_AUTO_APPROACH);
  expect_pose(move_target,ready_pose);
  assert(requested_speed==TOOL_TRANSIT_SPEED_RAD_S);
  const AppToolStatus *s=AppTool_Status(TOOL_PAYLOAD);
  float lower[7],centre[7];
  for(unsigned i=0;i<TOOL_AUTO_POSES;++i) {
    advance_to_phase(TOOL_AUTO_BELOW);
    if (!i) expect_pose(arm_q,ready_pose);
    assert(s->poses==i && s->auto_pose==i && !s->preview);
    assert(requested_speed==TOOL_TRANSIT_SPEED_RAD_S);
    memcpy(lower,move_target,sizeof(lower));
    advance_to_phase(TOOL_AUTO_INCREASING);
    assert(requested_speed==TOOL_SAMPLE_SPEED_RAD_S);
    memcpy(centre,move_target,sizeof(centre));
    if (!i) expect_pose(centre,ready_pose);
    advance_to_phase(TOOL_AUTO_SAMPLE_UP);
    advance_to_phase(TOOL_AUTO_ABOVE);
    assert(s->poses==i && s->auto_pose==i && !AppTool_Sample(TOOL_PAYLOAD,i));
    assert(requested_speed==TOOL_TRANSIT_SPEED_RAD_S);
    assert(lower[0]==0.f && centre[0]==0.f && move_target[0]==0.f);
    for(unsigned j=1;j<7;++j) {
      assert(fabsf(centre[j]-lower[j]-TOOL_APPROACH_RAD)<1.e-5f);
      assert(fabsf(move_target[j]-centre[j]-TOOL_APPROACH_RAD)<1.e-5f);
      assert(lower[j]>ArmGravity_Lower()[j] && move_target[j]<ArmGravity_Upper()[j]);
    }
    advance_to_phase(TOOL_AUTO_DECREASING);
    assert(requested_speed==TOOL_SAMPLE_SPEED_RAD_S);
    expect_pose(move_target,centre);
    advance_to_phase(TOOL_AUTO_SAMPLE_DOWN);
    assert(s->poses==i);
  }
  advance_to_phase(TOOL_AUTO_RETURN);
  assert(AppTool_Status(TOOL_PAYLOAD)->poses==TOOL_AUTO_POSES);
  expect_pose(move_target,ready_pose);
  assert(requested_speed==TOOL_TRANSIT_SPEED_RAD_S);
  advance_to_phase(TOOL_AUTO_HOLD);
  const uint32_t arrived=clock_ms;
  expect_pose(arm_q,ready_pose);
  advance_to_phase(TOOL_AUTO_HOME);
  assert(clock_ms-arrived>=TOOL_NEUTRAL_HOLD_MS);
  assert(move_count==previous_count+AUTO_MOVES);
  assert(requested_speed==TOOL_TRANSIT_SPEED_RAD_S);
  expect_pose(move_target,zero_pose);
  advance_to_phase(TOOL_AUTO_IDLE);
  expect_pose(arm_q,zero_pose);
  assert(eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE && enabled);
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
  assert(!AppTool_AutoStart() && AppTool_Status(TOOL_PAYLOAD)->state==TOOL_AUTO_REFUSED && !move_count);
  mode_status=ROBOT_STATUS_IDLE_HOLD;
  /* Refuse an out-of-range starting hold before posting a move. */
  arm_q[3]=-.5f;publish_arm();
  assert(!AppTool_AutoStart() && !move_count);
  memcpy(arm_q,start,sizeof(arm_q));publish_arm();
  run_auto();
  const AppToolStatus *s=AppTool_Status(TOOL_PAYLOAD);
  assert(move_count==AUTO_MOVES && ends==1 && s->auto_pose==TOOL_AUTO_POSES);
  assert(s->poses==TOOL_AUTO_POSES && s->state==TOOL_FIT_READY && s->split_valid);
  assert(fabsf(s->proposed.mass_kg-.62f)<.003f);
  for (unsigned j=0;j<3;++j) assert(fabsf(s->proposed.com_m[j]-true_tool.com_m[j])<.002f);
  expect_pose(AppTool_Sample(TOOL_PAYLOAD,0)->q,ready_pose);
  float min_q[7],max_q[7];
  memcpy(min_q,ready_pose,sizeof(min_q));
  memcpy(max_q,ready_pose,sizeof(max_q));
  for (unsigned i=0;i<TOOL_AUTO_POSES;++i) {
    const ToolSample *p=AppTool_Sample(TOOL_PAYLOAD,i);
    assert(p->slot==i && p->q[0]==0.f);
    for (unsigned j=1;j<7;++j) {
      min_q[j]=fminf(min_q[j],p->q[j]);
      max_q[j]=fmaxf(max_q[j],p->q[j]);
    }
    assert(fabsf(p->q[5])<1.4f+1e-5f);
  }
  assert(max_q[1]-min_q[1]>.6f && max_q[3]-min_q[3]>.5f);
  for (unsigned j=1;j<7;++j) assert(max_q[j]-min_q[j]>.4f);
  /* Opposite hold errors and direction-dependent torque cancel in the mean. */
  simulate_drag=1;
  run_auto();
  simulate_drag=0;
  assert(s->preview && s->poses==TOOL_AUTO_POSES && s->rms<.002f);
  assert(fabsf(s->proposed.mass_kg-true_tool.mass_kg)<.002f);
  for (unsigned j=0;j<3;++j) assert(fabsf(s->proposed.com_m[j]-true_tool.com_m[j])<.001f);
  expect_pose(AppTool_Sample(TOOL_PAYLOAD,0)->q,ready_pose);
  /* A wrist-only error can be hidden by averaging over all seven joints. */
  ToolSample wrist[TOOL_AUTO_POSES];
  for (unsigned i=0;i<TOOL_AUTO_POSES;++i) {
    wrist[i]=*AppTool_Sample(TOOL_PAYLOAD,i);
    wrist[i].torque[6]+=(i&1U)?.2f:-.2f;
  }
  ArmToolProfile untouched=true_tool;
  ToolFitReport report;
  assert(ToolCalibration_Estimate(TOOL_PAYLOAD,wrist,TOOL_AUTO_POSES,&untouched,&report,NULL)==TOOL_BAD_FIT);
  assert(report.valid && report.rms<.1f && report.issues==TOOL_CHECK_JOINT_RMS);
  assert(report.rms_joint==6 && report.joint_rms>report.joint_limit);
  assert(!memcmp(&untouched,&true_tool,sizeof(untouched)));

  /* Full rank alone is insufficient when only J5 observes a parameter. */
  ToolSample dependent[5]={0};
  for (unsigned i=0;i<5;++i) {
    dependent[i].q[1]=dependent[i].q[3]=1.57f;
    dependent[i].q[4]=.25f*i-.5f;
    true_torque(dependent[i].q,dependent[i].torque);
  }
  assert(ToolCalibration_Estimate(TOOL_PAYLOAD,dependent,5,&untouched,&report,NULL)==TOOL_BAD_FIT);
  assert(report.valid && report.rms<.001f && report.issues==TOOL_CHECK_NO_REDUNDANCY);
  assert(report.omitted_joint==4);

  /* A fixed elbow bias can pass every RMS limit. Excluding J4 exposes it. */
  const ArmNamedTool draft=*AppTool_Draft();
  const ArmToolLibrary saved=*AppTool_Library();
  const unsigned old_writes=writes;
  torque_bias[3]=1.2f;
  run_auto();
  assert(s->state==TOOL_RESIDUAL && !s->preview && !s->split_valid && s->quality.valid);
  assert(s->quality.issues==TOOL_CHECK_MASS_SHIFT && s->quality.omitted_joint==3);
  assert(s->quality.mass_shift_kg>.29f && s->quality.mass_shift_kg>s->quality.mass_limit_kg);
  assert(s->poses==TOOL_AUTO_POSES && AppTool_PointError(TOOL_PAYLOAD,0)>=0.f);
  AppTool_Save(TOOL_PAYLOAD);
  assert(!memcmp(&draft,AppTool_Draft(),sizeof(draft)));
  assert(!memcmp(&saved,AppTool_Library(),sizeof(saved)) && writes==old_writes);
  AppTool_Solve(TOOL_PAYLOAD); /* Recomputing from the list cannot bypass the checks. */
  assert(!s->preview && s->quality.issues==TOOL_CHECK_MASS_SHIFT);

  const float bias[7]={.15f,-.4f,.25f,.12f,.05f,.03f,-.06f};
  memcpy(torque_bias,bias,sizeof(torque_bias));
  run_auto();
  assert(s->state==TOOL_RESIDUAL && !s->preview && s->quality.issues);
  memset(torque_bias,0,sizeof(torque_bias));
  run_auto();
  assert(s->state==TOOL_FIT_READY && s->preview && !s->quality.issues);
  assert(fabsf(s->proposed.mass_kg-true_tool.mass_kg)<.003f);

  /* Reject opposite approaches that do not reach the same measured pose.
   * Do not publish a half pair or start the next offset. */
  assert(AppTool_AutoStart());
  advance_to_phase(TOOL_AUTO_SAMPLE_DOWN);
  const unsigned before_pair_failure=move_count;
  arm_q[3]+=.04f;
  advance_to_phase(TOOL_AUTO_IDLE);
  assert(s->auto_result==TOOL_RUN_PAIR && s->auto_detail==4);
  assert(!s->preview && !s->poses && move_count==before_pair_failure);

  /* Both endpoints can be within the 50 mrad arrival tolerance without
   * making a useful approach. Simulate only 5 mrad of actual travel. */
  assert(AppTool_AutoStart());
  advance_to_phase(TOOL_AUTO_BELOW);
  move_target[1]=ready_pose[1]-.04f;
  advance_to_phase(TOOL_AUTO_INCREASING);
  move_target[1]=ready_pose[1]-.035f;
  const unsigned short_leg=move_count;
  advance_to_phase(TOOL_AUTO_IDLE);
  assert(s->auto_result==TOOL_RUN_PAIR && s->auto_detail==2);
  assert(!s->preview && !s->poses && move_count==short_leg);

  /* STOP must also interrupt either half of a pair and the way home. */
  const ToolAutoPhase stages[]={TOOL_AUTO_APPROACH,TOOL_AUTO_BELOW,TOOL_AUTO_INCREASING,
    TOOL_AUTO_SAMPLE_UP,TOOL_AUTO_ABOVE,TOOL_AUTO_DECREASING,TOOL_AUTO_SAMPLE_DOWN,
    TOOL_AUTO_RETURN,TOOL_AUTO_HOLD,TOOL_AUTO_HOME};
  for (unsigned i=0;i<sizeof(stages)/sizeof(stages[0]);++i) {
    assert(AppTool_AutoStart());
    advance_to_phase(stages[i]);
    const unsigned issued=move_count;
    if(stages[i]==TOOL_AUTO_HOLD) {
      frames(TOOL_PAYLOAD,15);
      motion.owned=0;motion.state=ARM_CANCELLED;
      eth_udp_command.control_mode=DM_ETH_CONTROL_IDLE;
    } else AppTool_AutoStop();
    frames(TOOL_PAYLOAD,50);
    assert(!AppTool_AutoActive() && move_count==issued && s->auto_result==TOOL_RUN_STOPPED);
    assert(!s->preview && s->poses==0 && enabled);
  }

  /* A disturbed pause must restart the full dwell from fresh feedback. */
  assert(AppTool_AutoStart());
  advance_to_phase(TOOL_AUTO_HOLD);
  frames(TOOL_PAYLOAD,20);
  arm_q[1]+=.2f;
  frame(TOOL_PAYLOAD);
  memcpy(arm_q,ready_pose,sizeof(arm_q));
  const uint32_t recovered=clock_ms;
  advance_to_phase(TOOL_AUTO_HOME);
  assert(clock_ms-recovered>=250U+TOOL_NEUTRAL_HOLD_MS);
  advance_to_phase(TOOL_AUTO_IDLE);

  /* Never proceed to home after a failed return or persistent position error. */
  move_count=0;fail_move_at=AUTO_MOVES-1;
  assert(AppTool_AutoStart());
  advance_to_phase(TOOL_AUTO_IDLE);
  assert(s->auto_result==TOOL_RUN_FAILED && move_count==AUTO_MOVES-1);
  fail_move_at=0;
  assert(AppTool_AutoStart());
  advance_to_phase(TOOL_AUTO_HOLD);
  unsigned held_count=move_count;
  arm_q[1]+=.2f;publish_arm();
  advance_to_phase(TOOL_AUTO_IDLE);
  assert(s->auto_result==TOOL_RUN_UNSTEADY && move_count==held_count);

  /* STOP while moving: the run ends, the arm holds, its poses are dropped. */
  const unsigned before_ends=ends;
  assert(AppTool_AutoStart());
  frames(TOOL_PAYLOAD,100);
  assert(AppTool_AutoActive() && s->auto_pose>0);
  AppTool_CancelSample(TOOL_PAYLOAD);
  assert(!AppTool_AutoActive() && ends==before_ends+1 && s->state==TOOL_AUTO_STOPPED);
  assert(s->auto_result==TOOL_RUN_STOPPED && s->poses==0);
  /* A STOP from elsewhere (session cancelled) is reported the same way. */
  assert(AppTool_AutoStart());
  frames(TOOL_PAYLOAD,3);
  motion.owned=0;motion.state=ARM_CANCELLED;
  frames(TOOL_PAYLOAD,2);
  assert(!AppTool_AutoActive() && s->auto_result==TOOL_RUN_STOPPED);
  /* A failed move ends it with its reason. */
  move_count=0;fail_move_at=3;
  assert(AppTool_AutoStart());
  for (unsigned n=0;n<200 && AppTool_AutoActive();++n) frame(TOOL_PAYLOAD);
  assert(s->auto_result==TOOL_RUN_FAILED && s->auto_detail==(0x40|ARM_MOTOR_FAULT));
  fail_move_at=0;
  /* A refused move (the controller was not ready). */
  refuse_moves=1;
  assert(AppTool_AutoStart());
  frames(TOOL_PAYLOAD,2);
  assert(s->auto_result==TOOL_RUN_REFUSED && s->auto_detail==INFRABOT_REPLY_NOT_READY);
  refuse_moves=0;
  /* A pose that keeps moving (cable pull) ends the run. */
  assert(AppTool_AutoStart());
  for (unsigned n=0;n<400 && AppTool_AutoActive();++n) {
    frame(TOOL_PAYLOAD);
    if (motion.state==ARM_DONE) arm_q[6]+=(n&1)?.01f:-.01f;
  }
  assert(s->auto_result==TOOL_RUN_UNSTEADY);
  /* The LCD keeps the session fed while the routine runs. */
  assert(feeds>0);
  /* Editing a tool, library actions and solving wait for the routine. */
  assert(AppTool_AutoStart());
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
  /* One LCD-owned buffer is reused across preflight, TCP, full payload,
   * and half fits. Previous calculations must not leak into the next. */
  ToolFitWorkspace work;
  memset(&work,0xa5,sizeof(work));
  assert(ToolCalibration_PayloadSpreadWithWorkspace(&work,(const float (*)[7])qs,8)==
         ToolCalibration_PayloadSpread((const float (*)[7])qs,8));
  for (unsigned pass=0;pass<4;++pass) {
    const ToolCalibrationKind kind=(pass&1U) ? TOOL_PAYLOAD : TOOL_TCP;
    const unsigned n=pass==3 ? 5 : 8;
    ArmToolProfile from_scratch={0}, reused={0};
    ToolFitReport a,b;
    float ea[8],eb[8];
    assert(ToolCalibration_Estimate(kind,s,n,&from_scratch,&a,ea)==TOOL_OK);
    assert(ToolCalibration_EstimateWithWorkspace(&work,kind,s,n,&reused,&b,eb)==TOOL_OK);
    assert(!memcmp(&from_scratch,&reused,sizeof(reused)) && !memcmp(ea,eb,n*sizeof(float)));
    assert(a.rms==b.rms && a.mass_shift_kg==b.mass_shift_kg && a.issues==b.issues);
  }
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
  puts("tool calibration: pivot, known load, one-tap TCP, automatic payload (neutral, 10 pairs, neutral, zero),"
       " stop/fail/refuse, library while held, flash on disable, rejection OK");
}
