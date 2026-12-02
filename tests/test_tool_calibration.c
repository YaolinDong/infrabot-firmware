/* SPDX-License-Identifier: Apache-2.0 */
#include "tool_calibration.h"
#include "arm_gravity.h"
#include "app_tool.h"
#include "app_state.h"
#include "robot_controller.h"
#include "infrabot_ik_mcu.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint32_t clock_ms;
static uint8_t enabled = 1;
static ArmToolProfile stored;
MockMotor dm_motors[8];
uint32_t HAL_GetTick(void) { return clock_ms; }
uint8_t RobotController_OperationalStatus(void) { return enabled ? ROBOT_STATUS_IDLE_HOLD : ROBOT_STATUS_DISABLED; }
uint8_t AppSafety_Braking(void) { return 0; }
uint8_t AppSafety_TorqueLimitMask(void) { return 0; }
uint8_t AppEnable_BeginToolChange(void) { return !enabled; }
void AppEnable_EndToolChange(void) {}
uint8_t AppPersist_SaveTool(const ArmToolProfile *p) { stored = *p; return 1; }
uint8_t AppPersist_LoadTool(ArmToolProfile *p) { *p = stored; return 1; }

static void session_test(const ToolSample samples[8])
{
  dm_motor_runtime.zero_valid = 1;
  for (unsigned i=0; i<8; ++i) {
    AppTool_StartSample(TOOL_PAYLOAD);
    for (unsigned n=0; n<18; ++n) {
      clock_ms += 33;
      for (unsigned j=0; j<7; ++j) {
        const float sign = DM_MOTOR_DIRECTION(j);
        dm_motor_runtime.enabled[j] = dm_motors[j].state = 1;
        dm_motors[j].position = samples[i].q[j]*sign;
        dm_motors[j].torque = samples[i].torque[j]*sign;
        dm_motors[j].feedback_count++;
        dm_motors[j].feedback_tick = clock_ms;
      }
      AppTool_SampleTick(TOOL_PAYLOAD);
    }
    assert(AppTool_Status(TOOL_PAYLOAD)->poses == i+1);
  }
  AppTool_Solve(TOOL_PAYLOAD);
  assert(AppTool_Status(TOOL_PAYLOAD)->state == TOOL_FIT_READY);
  assert(AppTool_Active()->mass_kg == 0.f);
  AppTool_Save(TOOL_PAYLOAD);
  assert(AppTool_Status(TOOL_PAYLOAD)->state == TOOL_DISABLE_FIRST && stored.mass_kg == 0.f);
  enabled = 0;
  AppTool_Save(TOOL_PAYLOAD);
  assert(AppTool_Status(TOOL_PAYLOAD)->state == TOOL_SAVED && fabsf(stored.mass_kg-.46f)<.002f);
  AppTool_Reset(TOOL_TCP);
  AppTool_Save(TOOL_TCP);
  assert(fabsf(stored.mass_kg-.46f)<.002f);
  AppTool_Reset(TOOL_PAYLOAD);
  assert(AppTool_Active()->mass_kg > 0);
  AppTool_Save(TOOL_PAYLOAD);
  assert(AppTool_Active()->mass_kg == 0);
  enabled = 1;
  clock_ms += 100;
  AppTool_StartSample(TOOL_TCP);
  AppTool_SampleTick(TOOL_TCP);
  assert(AppTool_Status(TOOL_TCP)->state == TOOL_UNSTEADY && AppTool_Status(TOOL_TCP)->poses == 0);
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

static float potential(const float q[7], const ArmToolProfile *tool)
{
  ArmIkPose f;
  ArmIk_Forward(q, &f); /* bare model during generation */
  float z = f.position[2];
  for (unsigned i=0; i<3; ++i) z += f.rotation[2][i]*tool->com_m[i];
  return tool->mass_kg*9.80665f*z;
}

int main(void)
{
  const ArmToolProfile ref = {.mass_kg=.46f,.com_m={.06f,-.018f,.032f},.tcp_m={.025f,-.018f,.083f}};
  ToolSample s[8] = {0};
  float bare[8][7], rms;
  for (unsigned i=0; i<8; ++i) {
    memcpy(s[i].q, pivot_q[i], sizeof(s[i].q));
    assert(ArmGravity_BareStatic(s[i].q,bare[i]));
    for (unsigned j=0; j<7; ++j) {
      float q[7]; memcpy(q,s[i].q,sizeof(q)); q[j]+=.002f;
      const float high=potential(q,&ref);
      q[j]-=.004f;
      s[i].torque[j]=bare[i][j]+(high-potential(q,&ref))/.004f;
    }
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
  session_test(s);
  for (unsigned i=0;i<8;++i) s[i]=s[0];
  assert(ToolCalibration_Fit(TOOL_TCP,s,8,&fit,&rms)==TOOL_POSE_SPREAD);
  assert(ToolCalibration_Fit(TOOL_PAYLOAD,s,8,&fit,&rms)==TOOL_POSE_SPREAD);
  s[0].torque[0]=NAN;
  assert(ToolCalibration_Fit(TOOL_PAYLOAD,s,8,&fit,&rms)==TOOL_BAD_FIT);
  puts("tool calibration: pivot, known load, active FK/Jacobian/gravity/twist and rejection OK");
}
