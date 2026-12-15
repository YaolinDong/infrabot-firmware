/* SPDX-License-Identifier: Apache-2.0 */
/* Copyright (c) 2026 Yaolin Dong */
#ifndef APP_MOTION_H
#define APP_MOTION_H
#include "arm_motion.h"

/* The DMOV request / DMOS reply (protocol.h).  For op=ARM_MOVEJ
 * command.joint is used; for op=ARM_MOVEP command.cartesian. */
typedef InfrabotMoveRequest AppMotionRequest;
typedef InfrabotMoveReply AppMotionReply;

/* Ethernet owns publish/take; the control task alone owns the planner. */
uint8_t AppMotion_Publish(const AppMotionRequest *request, uint32_t ip, uint16_t port);
uint8_t AppMotion_TakeReply(AppMotionReply *reply, uint32_t *ip, uint16_t *port);
uint8_t AppMotion_Owned(void);
uint8_t AppMotion_ReleaseHold(void); /* Only a completed hold can relinquish ownership. */
void AppMotion_RequestCancel(void);
/* Ends a move as the arm alone is disabled: no full DISABLE (gripper). */
void AppMotion_RequestRelease(void);
void AppMotion_Tick(uint8_t enabling);
/* A CAN frame of the move could not be sent: it fails (controlled stop). */
void AppMotion_TxFailed(void);
/* A controlled stop ends a move owning the arm (control task): ARM_CANCEL
 * releases it, another reason fails it (latched for DMOS).  No-op for a move
 * that has already failed. */
void AppMotion_Abort(uint8_t reason);
/* A failed move is still latched (owned, FAILED). */
uint8_t AppMotion_Failed(void);
void AppMotion_PrintStatus(void); /* Low-priority status task only. */

/* MCU-local joint moves for the LCD's automatic payload identification.
 * Control task only, in DM_ETH_CONTROL_NRT_JOINT.  No PC owns such a session:
 * PC moves are refused (ARM_BAD_SESSION) while it runs, no DMOS reply is
 * sent, and the session's watchdog stays fresh while this task ticks.  A
 * controlled stop (LCD or PC STOP, drive fault, not following) ends it like
 * a PC move.  Each call starts the next stop-to-stop segment once the
 * previous one is DONE. */
#define APP_MOTION_LOCAL_SESSION 0x4C43440000000000ULL /* "LCD" */
/* The session fails (ARM_COMM_TIMEOUT: a controlled stop) once its owner has
 * not called AppMotion_FeedLocal for this long, plus the 100 ms watchdog. */
#define APP_MOTION_LOCAL_FEED_MS 500U
/* Torque feed-forward at a commanded joint pose (rad -> N m); 0 = invalid. */
typedef int (*AppMotionTorque)(const float q[ARM_AXES], float torque[ARM_AXES]);
typedef struct {
  uint32_t id;
  uint8_t owned, state, reason;
  /* DONE stays latched. A nonzero mask means a subsequent excursion
   * has not yet been followed by another full dwell at the endpoint. */
  uint8_t settling_mask;
  float max_error;
} AppMotionLocalStatus;
/* command.torque is unused: each tick sends torque(command position). */
uint8_t AppMotion_StartLocal(const ArmMoveCommand *command, AppMotionTorque torque,
                             uint8_t enabling, uint32_t *id);
uint8_t AppMotion_LocalOwned(void);
/* Ends an arrived local session (control task); AppMotion_ReleaseHold
 * refuses one, so no PC mode switch drops its feed-forward. */
uint8_t AppMotion_EndLocal(void);
void AppMotion_FeedLocal(void);                        /* any task */
void AppMotion_LocalStatus(AppMotionLocalStatus *out); /* any task */
#endif
