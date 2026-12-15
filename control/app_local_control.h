/* SPDX-License-Identifier: Apache-2.0 */
/* Copyright (c) 2026 Yaolin Dong */
#ifndef APP_LOCAL_CONTROL_H
#define APP_LOCAL_CONTROL_H
#include <stdint.h>
enum { APP_LOCAL_ENABLE, APP_LOCAL_DISABLE, APP_LOCAL_STOP, APP_LOCAL_RESUME,
       APP_LOCAL_FREE, APP_LOCAL_LOCK, APP_LOCAL_JOINT_IMP, APP_LOCAL_CART_IMP, APP_LOCAL_JOINT_ADM,APP_LOCAL_CART_ADM, APP_LOCAL_TOOL_FREE, APP_LOCAL_ACTIONS };
enum { APP_LOCAL_READY, APP_LOCAL_PROFILE, APP_LOCAL_ENABLING, APP_LOCAL_ENABLED,
       APP_LOCAL_DISABLED, APP_LOCAL_STOPPED, APP_LOCAL_RESUMED, APP_LOCAL_REJECTED };
typedef struct { uint8_t action, state, result; uint16_t pending_actions; } AppLocalControlStatus;
/* LCD only posts intentions. All motor operations run in the control task. */
void AppLocalControl_Request(uint8_t action);
uint8_t AppLocalControl_SetupPending(void);
void AppLocalControl_Process(void);
void AppLocalControl_Status(AppLocalControlStatus *out);
const char *AppLocalControl_Message(const AppLocalControlStatus *status);

/* Payload identification only. Bare-arm feed-forward, independent of the
 * selected tool. Normal hand-guiding and PC moves do not use this path. The
 * LCD posts one target (J1-J7, rad; speed rad/s); the control task switches an
 * IDLE hold to NRT joint mode and runs it as a local motion session
 * (app_motion.h).  A STOP or DISABLE drops a queued request.  Returns 0 while
 * the previous request is still queued. previous_id=0 opens a new session;
 * a continuation must match the last completed move of a live session. */
#define APP_LOCAL_MOVE_DWELL_MS 300U
#define APP_LOCAL_MOVE_POSITION_RAD .05f
#define APP_LOCAL_MOVE_VELOCITY_RAD_S .05f
uint8_t AppLocalControl_RequestMove(const float target[7], float speed, uint32_t previous_id);
/* Ends the local session: a finished one returns to a local IDLE hold, one
 * still moving makes a controlled stop. */
void AppLocalControl_EndMoves(void);
/* The last processed request: its number (1, 2, ... per RequestMove), the
 * motion id it started (AppMotion_LocalStatus) and its result: 0 = started,
 * else an INFRABOT_REPLY_* code or 0x80 | an ARM_* result. */
typedef struct { uint32_t requested, processed, id; uint8_t result; } AppLocalMoveReply;
void AppLocalControl_MoveReply(AppLocalMoveReply *out);
#endif
