/* SPDX-License-Identifier: Apache-2.0 */
#include "app_tool.h"
#include "app_enable.h"
#include "app_persist.h"
#include "app_safety.h"
#include "app_state.h"
#include "arm_gravity.h"
#include "dm_runtime.h"
#include "eth_state.h"
#include "platform.h"
#include "robot_controller.h"
#include <math.h>
#include <string.h>

/* One saved summary per settled pose. The LCD task polls independently of the
 * 1 kHz control task. Only the short feedback snapshot needs exclusion. */
typedef struct {
  AppToolStatus status;
  ToolSample pose[TOOL_MAX_POSES];
} Session;
static Session sessions[2];
static ArmToolProfile active;
static struct {
  ToolSample sum;
  float anchor[7];
  uint32_t previous_count[7], start_ms, last_ms;
  unsigned n;
} window;

void AppTool_Load(void)
{
  if (AppPersist_LoadTool(&active)) ToolProfile_Apply(&active);
}

const ArmToolProfile *AppTool_Active(void) { return &active; }
const AppToolStatus *AppTool_Status(ToolCalibrationKind k) { return &sessions[k].status; }

static void cancel_window(ToolCalibrationKind k, AppToolState state)
{
  sessions[k].status.state = state;
  window.n = 0;
}

void AppTool_CancelSample(ToolCalibrationKind k)
{
  if (sessions[k].status.state == TOOL_CAPTURING) cancel_window(k, TOOL_IDLE);
}

void AppTool_StartSample(ToolCalibrationKind k)
{
  AppToolStatus *s = &sessions[k].status;
  if (s->poses >= TOOL_MAX_POSES) { s->state = TOOL_FULL; return; }
  s->preview = 0;
  s->state = TOOL_CAPTURING;
  memset(&window, 0, sizeof(window));
  window.start_ms = platform_now_ms();
}

void AppTool_SampleTick(ToolCalibrationKind k)
{
  AppToolStatus *s = &sessions[k].status;
  if (s->state != TOOL_CAPTURING) return;
  ToolSample sample;
  uint32_t counts[7];
  int fresh = 1;
  platform_enter_critical();
  const uint32_t now = platform_now_ms();
  int valid = dm_motor_runtime.zero_valid && RobotController_OperationalStatus() == ROBOT_STATUS_IDLE_HOLD
              && eth_udp_command.control_mode == DM_ETH_CONTROL_IDLE && !AppSafety_Braking()
              && !AppSafety_TorqueLimitMask();
  for (unsigned j = 0; j < 7; ++j) {
    const float sign = DM_MOTOR_DIRECTION(j);
    sample.q[j] = (dm_motors[j].position-dm_motor_runtime.zero_offset[j])*sign;
    sample.torque[j] = dm_motors[j].torque*sign;
    counts[j] = dm_motors[j].feedback_count;
    fresh &= counts[j] != window.previous_count[j];
    valid &= dm_motor_runtime.enabled[j] && dm_motors[j].state == 1 &&
             counts[j] && (int32_t)(now-dm_motors[j].feedback_tick) <= 30 &&
             fabsf(dm_motors[j].velocity) <= .04f && isfinite(sample.q[j]) &&
             isfinite(sample.torque[j]);
  }
  platform_exit_critical();

  if (!valid || now-window.start_ms > 2000U || (window.n && now-window.last_ms > 100U)) { cancel_window(k, TOOL_UNSTEADY); return; }
  if (!fresh) return;
  window.last_ms = now;
  for (unsigned j = 0; j < 7; ++j) {
    if (k == TOOL_PAYLOAD && (sample.q[j] < ArmGravity_Lower()[j] ||
                              sample.q[j] > ArmGravity_Upper()[j])) {
      cancel_window(k, TOOL_UNSTEADY); return;
    }
    if (!window.n) window.anchor[j] = sample.q[j];
    if (fabsf(sample.q[j] - window.anchor[j]) > .005f) { cancel_window(k, TOOL_UNSTEADY); return; }
    window.previous_count[j] = counts[j];
    window.sum.q[j] += sample.q[j];
    window.sum.torque[j] += sample.torque[j];
  }
  if (++window.n < 12 || now-window.start_ms < 450U) return;
  ToolSample *pose = &sessions[k].pose[s->poses++];
  for (unsigned j = 0; j < 7; ++j) {
    pose->q[j] = window.sum.q[j]/window.n;
    pose->torque[j] = window.sum.torque[j]/window.n;
  }
  cancel_window(k, TOOL_RECORDED);
}

void AppTool_Solve(ToolCalibrationKind k)
{
  AppToolStatus *s = &sessions[k].status;
  s->preview = 0;
  s->proposed = active;
  s->rms = 0;
  const ToolFitStatus fit = ToolCalibration_Fit(k, sessions[k].pose, s->poses, &s->proposed, &s->rms);
  if (fit == TOOL_OK) { s->state = TOOL_FIT_READY; s->preview = 1; }
  else s->state = fit == TOOL_NEED_POSES ? TOOL_MORE : fit == TOOL_POSE_SPREAD ? TOOL_SPREAD : TOOL_RESIDUAL;
}

void AppTool_Reset(ToolCalibrationKind k)
{
  AppToolStatus *s = &sessions[k].status;
  *s = (AppToolStatus){.state = TOOL_RESET_READY, .preview = 1, .proposed = active};
  if (k == TOOL_TCP) memset(s->proposed.tcp_m, 0, sizeof(active.tcp_m));
  else {
    s->proposed.mass_kg = 0;
    memset(s->proposed.com_m, 0, sizeof(active.com_m));
  }
}

void AppTool_Save(ToolCalibrationKind k)
{
  AppToolStatus *s = &sessions[k].status;
  if (!s->preview) return;
  if (!AppEnable_BeginToolChange()) { s->state = TOOL_DISABLE_FIRST; return; }
  ArmToolProfile next = active;
  if (k == TOOL_TCP) memcpy(next.tcp_m, s->proposed.tcp_m, sizeof(next.tcp_m));
  else {
    next.mass_kg = s->proposed.mass_kg;
    memcpy(next.com_m, s->proposed.com_m, sizeof(next.com_m));
  }
  if (AppPersist_SaveTool(&next)) {
    platform_enter_critical();
    ToolProfile_Apply(&next);
    active = next;
    platform_exit_critical();
    *s = (AppToolStatus){.state = TOOL_SAVED};
  } else s->state = TOOL_SAVE_ERROR;
  AppEnable_EndToolChange();
}
