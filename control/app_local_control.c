/* SPDX-License-Identifier: Apache-2.0 */
/* Copyright (c) 2026 Yaolin Dong */
#include "dm_runtime.h"
#include "eth_state.h"
#include "control_services.h"
#include "platform.h"
#include "app_local_control.h"
#include "app_state.h"
#include "app_enable.h"
#include "app_control_mode.h"
#include "app_safety.h"
#include "app_gravity.h"
#include "app_motion.h"
#include "arm_gravity.h"
#include <math.h>

_Static_assert(APP_LOCAL_ACTIONS<=16U,"local request bitmask capacity");
static volatile uint16_t requests;
static AppLocalControlStatus status;
static uint8_t preparing, enabling;
uint8_t AppLocalControl_SetupPending(void){return preparing || enabling;}

/* One queued local move (LCD -> control task) and its reply. */
static volatile uint8_t move_pending, end_pending;
static float move_target[DM_ARM_MOTOR_COUNT], move_speed;
static uint32_t previous_move;
static AppLocalMoveReply move_reply;

uint8_t AppLocalControl_RequestMove(const float target[7], float speed, uint32_t previous_id)
{
  platform_enter_critical();
  const uint8_t free = !move_pending && !end_pending;
  if (free) {
    for (unsigned i = 0; i < DM_ARM_MOTOR_COUNT; ++i) move_target[i] = target[i];
    move_speed = speed;
    previous_move = previous_id;
    move_pending = 1U;
    ++move_reply.requested;
  }
  platform_exit_critical();
  return free;
}
void AppLocalControl_EndMoves(void)
{
  platform_enter_critical(); end_pending = 1U; platform_exit_critical();
}
void AppLocalControl_MoveReply(AppLocalMoveReply *out)
{
  platform_enter_critical(); *out = move_reply; platform_exit_critical();
}
/* A STOP or DISABLE answers a queued move instead of starting it. */
static void drop_moves(void)
{
  platform_enter_critical();
  if (move_pending) {
    move_pending = 0U;
    move_reply.processed = move_reply.requested;
    move_reply.id = 0U;
    move_reply.result = INFRABOT_REPLY_BUSY;
  }
  platform_exit_critical();
}
/* The only local move client is payload ID. Use the same bare-arm model for
 * every leg and dwell as for the fit. Never change the active tool or TCP. */
static int payload_move_torque(const float q[DM_ARM_MOTOR_COUNT], float torque[DM_ARM_MOTOR_COUNT])
{
  static const float limit[DM_ARM_MOTOR_COUNT] = DM_ARM_TORQUE_LIMIT_NM;
  if (!ArmGravity_BareStatic(q,torque)) return 0;
  for (unsigned i = 0; i < DM_ARM_MOTOR_COUNT; ++i)
    torque[i] = fminf(fmaxf(torque[i], -.85f*limit[i]), .85f*limit[i]);
  return 1;
}

void AppLocalControl_Request(uint8_t action)
{
  if (action >= APP_LOCAL_ACTIONS) return;
  platform_enter_critical(); requests |= (uint16_t)(1U << action); platform_exit_critical();
}
void AppLocalControl_Status(AppLocalControlStatus *out)
{
  if (!out) return;
  platform_enter_critical(); *out = status; out->pending_actions=requests; platform_exit_critical();
}
static void result(uint8_t code, uint8_t success)
{
  status.result = code;
  status.state = code ? APP_LOCAL_REJECTED : success;
}
static uint8_t arm_enabled(void)
{
  for (unsigned i=0; i<DM_ARM_MOTOR_COUNT; ++i)
    if (!dm_motor_runtime.enabled[i]) return 0U;
  return 1U;
}
static void cancel_setup(void)
{
  drop_moves();
  if (preparing) AppDamiao_Cancel();
  preparing = enabling = 0U;
  AppEnable_CancelAndHold();
  AppGravity_CancelRequest();
}
static void cancel_arm_start_requests(void)
{
  /* A queued PC enable must not undo a STOP/DISABLE pressed this tick. */
  platform_enter_critical();
  eth_udp_command.enable_request &= ~DM_ARM_MOTOR_MASK;
  if (eth_udp_command.control_request==DM_ETH_CMD_ENABLE ||
      eth_udp_command.control_request==DM_ETH_CMD_SET_ZERO_ENABLE)
    eth_udp_command.control_request=0U;
  platform_exit_critical();
  AppDamiao_CancelMotors(DM_ARM_MOTOR_MASK);
}
static uint8_t resume(void)
{
  InfrabotSafetyStatus stop = {0};
  AppSafety_Report(&stop);
  if (AppSafety_Braking() || AppGravity_Recovering() || AppEnable_InProgress() ||
      eth_maintenance.pending || eth_maintenance.waiting || eth_maintenance.profile_pending)
    return INFRABOT_REPLY_BUSY;
  if (eth_udp_command.control_mode != DM_ETH_CONTROL_IDLE) return INFRABOT_REPLY_MISMATCH;
  if (!dm_motor_runtime.zero_valid || !arm_enabled() || !AppControlMode_ProfileReady() || AppFdcan_BusFault())
    return INFRABOT_REPLY_NOT_READY;
  /* An explicit resume acknowledges communication loss or an operator stop.
   * Hardware/limit/invalid-target faults require inspection and re-enable. */
  if (!AppSafety_Resumable(stop.stop_reason)) return INFRABOT_REPLY_NOT_READY;
  static const float torque_limit[DM_ARM_MOTOR_COUNT] = DM_ARM_TORQUE_LIMIT_NM;
  for (unsigned i=0; i<DM_ARM_MOTOR_COUNT; ++i) {
    if (!dm_motors[i].feedback_count || (int32_t)(platform_now_ms()-dm_motors[i].feedback_tick)>50 ||
        dm_motors[i].state!=1U || !isfinite(dm_motors[i].position) ||
        !isfinite(dm_motors[i].velocity) || !isfinite(dm_motors[i].torque) ||
        fabsf(dm_motors[i].torque)>=torque_limit[i] ||
        dm_motors[i].temperature_mos>=DM_GRAVITY_MAX_TEMP_C ||
        dm_motors[i].temperature_coil>=DM_GRAVITY_MAX_TEMP_C) return INFRABOT_REPLY_NOT_READY;
    if (fabsf(dm_motors[i].velocity)>.05f) return INFRABOT_REPLY_BUSY;
  }
  if (AppControlMode_IsLocalCompliant(stop.stop_mode))
    return AppControlMode_Switch(stop.stop_mode); /* normal one-second ramp */
  /* A screen cannot restart a PC's interrupted trajectory or command
   * producer. Acknowledge into IDLE, preserving the actual holding torque. */
  if (!AppMotion_ReleaseHold()) return INFRABOT_REPLY_BUSY;
  AppSafety_SetLocalHold(1U);
  AppSafety_Clear();
  eth_udp_command.active=0U;
  return 0U;
}
static void enable_arm(void)
{
  if (!dm_motor_runtime.zero_valid || AppFdcan_BusFault()) { result(7U,0U); return; }
  if (eth_udp_command.control_mode!=DM_ETH_CONTROL_IDLE) { result(6U,0U); return; }
  if (AppGravity_Owned() || AppSafety_Braking() || AppEnable_InProgress() ||
      eth_maintenance.pending || eth_maintenance.waiting || eth_maintenance.profile_pending) {
    result(4U,0U); return;
  }
  if (arm_enabled()) { result(0U,APP_LOCAL_ENABLED); return; }
  if (!AppControlMode_ProfileReady()) {
    const uint8_t code=AppDamiao_StartLocalProfile(DM_ETH_MODE_MIT);
    if (code) { result(code,0U); return; }
    preparing=1U; result(0U,APP_LOCAL_PROFILE); return;
  }
  AppSafety_SetLocalHold(1U);
  if (!AppEnable_Start(DM_ARM_MOTOR_MASK)) { result(4U,0U); return; }
  AppSafety_Clear();
  enabling=1U; result(0U,APP_LOCAL_ENABLING);
}
/* The gains of the hold the move starts from; the template where a drive
 * reports none the planner accepts. */
static float move_gain(float value, float fallback, float max)
{
  return isfinite(value) && value > 0.0f && value <= max ? value : fallback;
}
static uint8_t start_move(uint32_t *id)
{
  static const float kp[DM_ARM_MOTOR_COUNT] = {DM_MIT_KP_8009P, DM_MIT_KP_8009P, DM_MIT_KP_4340P,
    DM_MIT_KP_4340P, DM_MIT_KP_4310, DM_MIT_KP_4310, DM_MIT_KP_4310};
  static const float kd[DM_ARM_MOTOR_COUNT] = {DM_MIT_KD_8009P, DM_MIT_KD_8009P, DM_MIT_KD_4340P,
    DM_MIT_KD_4340P, DM_MIT_KD_4310, DM_MIT_KD_4310, DM_MIT_KD_4310};
  if (!dm_motor_runtime.zero_valid || !arm_enabled() || AppFdcan_BusFault()) return INFRABOT_REPLY_NOT_READY;
  /* POS_VEL drives cannot apply the calibration feed-forward. */
  for (unsigned i=0; i<DM_ARM_MOTOR_COUNT; ++i)
    if (eth_udp_command.motor_mode[i]!=DM_ETH_MODE_MIT) return INFRABOT_REPLY_MISMATCH;
  if (AppSafety_Braking() || AppSafety_Stopping() || AppGravity_Owned() || AppEnable_InProgress() ||
      eth_maintenance.pending || eth_maintenance.waiting || eth_maintenance.profile_pending)
    return INFRABOT_REPLY_BUSY;
  if (!isfinite(move_speed) || move_speed <= 0.0f || move_speed > DM_ARM_MAX_SPEED_RAD_S)
    return INFRABOT_REPLY_INVALID;
  /* A STOP between the LCD observing DONE and posting the next waypoint
   * must never turn that waypoint into a new run from IDLE. */
  if (previous_move) {
    AppMotionLocalStatus last;
    AppMotion_LocalStatus(&last);
    if (!last.owned || last.id!=previous_move || last.state!=ARM_DONE)
      return INFRABOT_REPLY_MISMATCH;
  } else if (eth_udp_command.control_mode!=DM_ETH_CONTROL_IDLE) return INFRABOT_REPLY_MISMATCH;
  uint8_t switched = 0U;
  /* The hold's feed-forward, which the mode switch clears. */
  float hold_torque[DM_ARM_MOTOR_COUNT];
  for (unsigned i = 0; i < DM_ARM_MOTOR_COUNT; ++i) hold_torque[i] = eth_udp_command.target_torque[i];
  if (eth_udp_command.control_mode == DM_ETH_CONTROL_IDLE) {
    /* Like hand-guiding: only an operator or stream stop is acknowledged
     * here; a fault stop needs inspection and a re-enable. */
    InfrabotSafetyStatus stop = {0};
    AppSafety_Report(&stop);
    if (!AppSafety_Resumable(stop.stop_reason)) return INFRABOT_REPLY_NOT_READY;
    const uint8_t code = AppControlMode_Switch(DM_ETH_CONTROL_NRT_JOINT);
    if (code) return code;
    switched = 1U;
  } else if (eth_udp_command.control_mode != DM_ETH_CONTROL_NRT_JOINT || !AppMotion_LocalOwned())
    return INFRABOT_REPLY_MISMATCH;
  ArmMoveCommand c = {0};
  c.timeout_ms = 60000U;
  c.dwell_ms = APP_LOCAL_MOVE_DWELL_MS;
  /* Arrival allows the PD error of a tool the model does not know yet. */
  c.position_tolerance = APP_LOCAL_MOVE_POSITION_RAD;
  c.velocity_tolerance = APP_LOCAL_MOVE_VELOCITY_RAD_S;
  for (unsigned i = 0; i < DM_ARM_MOTOR_COUNT; ++i) {
    c.target[i] = move_target[i];
    c.velocity_max[i] = move_speed;
    c.acceleration_max[i] = 1.0f;
    c.kp[i] = move_gain(eth_udp_command.target_kp[i], kp[i], 500.0f);
    c.kd[i] = move_gain(eth_udp_command.target_kd[i], kd[i], 5.0f);
  }
  const uint8_t result = AppMotion_StartLocal(&c, payload_move_torque, AppEnable_InProgress(), id);
  if (result != ARM_OK && switched) {
    /* Back to the hold this request started from, watched locally, in the
     * same tick: no frame without its feed-forward reaches the drives. */
    (void)AppControlMode_Switch(DM_ETH_CONTROL_IDLE);
    for (unsigned i = 0; i < DM_ARM_MOTOR_COUNT; ++i) eth_udp_command.target_torque[i] = hold_torque[i];
    AppSafety_SetLocalHold(1U);
  }
  return result == ARM_OK ? 0U : (uint8_t)(0x80U | result);
}
/* Ends the session into a local IDLE hold that keeps the last command and
 * its gravity feed-forward (a mode switch would clear the feed-forward, and
 * the arm would sag by it).  An arrived move just hands over; one still moving
 * makes a controlled stop; a failed one has had its stop and is released. */
static void end_moves(void)
{
  if (AppMotion_LocalOwned()) {
    AppMotionLocalStatus moving;
    AppMotion_LocalStatus(&moving);
    if (moving.state == ARM_DONE && AppMotion_EndLocal()) {
      platform_enter_critical();
      eth_udp_command.control_mode = DM_ETH_CONTROL_IDLE;
      eth_udp_command.cartesian_target_valid = 0U;
      eth_udp_command.sequence_valid = 0U;
      eth_udp_command.last_tick = platform_now_ms();
      for (unsigned i = 0; i < DM_ARM_MOTOR_COUNT; ++i) eth_udp_command.target_velocity[i] = 0.0f;
      platform_exit_critical();
    } else if (moving.state == ARM_FAILED) (void)AppMotion_ReleaseHold();
    else {
      AppSafety_SetLocalHold(1U);
      AppSafety_Stop(INFRABOT_STOP_REQUESTED, INFRABOT_NO_JOINT, 0U);
    }
  }
  /* The stop that ended it may have come from a PC or a fault, in NRT mode:
   * the hold that follows is the screen's. */
  if (eth_udp_command.control_mode == DM_ETH_CONTROL_IDLE) AppSafety_SetLocalHold(1U);
}
static void process_moves(void)
{
  platform_enter_critical();
  const uint8_t end = end_pending, start = move_pending && !end;
  end_pending = 0U;
  if (end) move_pending = 0U;
  platform_exit_critical();
  if (end) { end_moves(); return; }
  if (!start) return;
  uint32_t id = 0U;
  const uint8_t result = start_move(&id);
  platform_enter_critical();
  move_pending = 0U;
  move_reply.processed = move_reply.requested;
  move_reply.id = result ? 0U : id;
  move_reply.result = result;
  platform_exit_critical();
}

void AppLocalControl_Process(void)
{
  platform_enter_critical(); const uint16_t req=requests; requests=0U; platform_exit_critical();
  /* External disable also cancels a queued LCD enable. Stop/disable win over
   * all starting actions received in the same tick. */
  if (eth_udp_command.control_request==DM_ETH_CMD_DISABLE ||
      (eth_udp_command.disable_request & DM_ARM_MOTOR_MASK)) {
    cancel_setup(); return;
  }
  if (req & (1U<<APP_LOCAL_DISABLE)) {
    cancel_setup(); cancel_arm_start_requests();
    AppMotion_RequestRelease();
    AppEnable_Disable(DM_ARM_MOTOR_MASK); /* explicit LCD operator action only */
    status.action=APP_LOCAL_DISABLE; result(0U,APP_LOCAL_DISABLED); return;
  }
  if ((req & (1U<<APP_LOCAL_STOP)) || AppSafety_StopRequested()) {
    cancel_setup(); cancel_arm_start_requests();
    if (req & (1U<<APP_LOCAL_STOP)) {
      AppSafety_SetLocalHold(1U);
      AppSafety_Stop(INFRABOT_STOP_REQUESTED,INFRABOT_NO_JOINT,0U);
    }
    status.action=APP_LOCAL_STOP; result(0U,APP_LOCAL_STOPPED);
    return;
  }
  if (preparing) {
    const uint8_t code=AppDamiao_LocalProfileStatus();
    if (code==INFRABOT_REPLY_BUSY && eth_maintenance.waiting) return;
    preparing=0U;
    if (code || !AppControlMode_ProfileReady()) { result(code ? code : 6U,0U); return; }
    enable_arm(); return;
  }
  if (enabling) {
    if (AppEnable_InProgress()) return;
    enabling=0U; result(arm_enabled() ? 0U : 7U,APP_LOCAL_ENABLED);
  }
  process_moves();
  if (req & (1U<<APP_LOCAL_ENABLE)) { status.action=APP_LOCAL_ENABLE; enable_arm(); }
  else if (req & (1U<<APP_LOCAL_RESUME)) {
    status.action=APP_LOCAL_RESUME; result(resume(),APP_LOCAL_RESUMED);
  } else if(req & ((1U<<APP_LOCAL_JOINT_ADM)|(1U<<APP_LOCAL_CART_ADM))){
    const uint8_t cart=(req&(1U<<APP_LOCAL_CART_ADM))!=0;
    status.action=cart?APP_LOCAL_CART_ADM:APP_LOCAL_JOINT_ADM;
    result(AppControlMode_Switch(cart?DM_ETH_CONTROL_CARTESIAN_ADMITTANCE:DM_ETH_CONTROL_JOINT_ADMITTANCE),APP_LOCAL_RESUMED);
  } else if (req & ((1U<<APP_LOCAL_JOINT_IMP)|(1U<<APP_LOCAL_CART_IMP))) {
    const uint8_t cart=(req & (1U<<APP_LOCAL_CART_IMP))!=0U;
    status.action=cart?APP_LOCAL_CART_IMP:APP_LOCAL_JOINT_IMP;
    result(AppControlMode_Switch(cart?DM_ETH_CONTROL_CARTESIAN_IMPEDANCE:DM_ETH_CONTROL_JOINT_IMPEDANCE),APP_LOCAL_RESUMED);
  } else if (req & (1U << APP_LOCAL_TOOL_FREE)) {
    /* A calibration tap is valid only from an enabled stationary hold.
     * Recheck in the motor task: the LCD can be one frame behind a stop. */
    InfrabotSafetyStatus stop = {0};
    AppSafety_Report(&stop);
    status.action = APP_LOCAL_TOOL_FREE;
    uint8_t code = INFRABOT_REPLY_NOT_READY;
    if (eth_udp_command.control_mode == DM_ETH_CONTROL_IDLE &&
        !AppSafety_Stopping() && AppSafety_Resumable(stop.stop_reason))
      code = AppControlMode_Switch(DM_ETH_CONTROL_GRAVITY_FREE);
    result(code, APP_LOCAL_RESUMED);
  } else if (req & ((1U<<APP_LOCAL_FREE)|(1U<<APP_LOCAL_LOCK))) {
    const uint8_t lock=(req & (1U<<APP_LOCAL_LOCK))!=0U;
    status.action=lock ? APP_LOCAL_LOCK : APP_LOCAL_FREE;
    result(AppControlMode_Switch(lock ? DM_ETH_CONTROL_GRAVITY_LOCK : DM_ETH_CONTROL_GRAVITY_FREE),APP_LOCAL_RESUMED);
  }
}
const char *AppLocalControl_Message(const AppLocalControlStatus *s)
{
  if (s->result==4U) return "Busy: wait for stop/setup or let the arm settle";
  if (s->result==5U) return "Profile setup requires disabled drives";
  if (s->result==6U) return "STOP first; compliance requires verified MIT profile";
  if (s->result==7U) return "Not ready: check zero, feedback, drive/stop fault";
  if (s->result) return "Setup failed: check CAN/self-check log";
  switch (s->state) {
    case APP_LOCAL_PROFILE: return "Applying MIT profile and checking drive parameters...";
    case APP_LOCAL_ENABLING: return "Enabling J1-J7 in stages...";
    case APP_LOCAL_ENABLED: return "Arm enabled; J8 is controlled separately";
    case APP_LOCAL_DISABLED: return "Arm disabled: holding torque removed";
    case APP_LOCAL_STOPPED: return "STOP requested: brake, restore gains, hold enabled";
    case APP_LOCAL_RESUMED: return "Resumed: local compliance or IDLE ready for PC motion";
    default: return "J1-J7 controls; DISABLE removes holding torque";
  }
}
