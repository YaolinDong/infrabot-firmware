/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include "tool_calibration.h"

typedef enum {
  TOOL_IDLE, TOOL_CAPTURING, TOOL_RECORDED, TOOL_FIT_READY, TOOL_RESET_READY,
  TOOL_SAVED, TOOL_UNSTEADY, TOOL_FULL, TOOL_MORE, TOOL_SPREAD, TOOL_RESIDUAL,
  TOOL_SAVE_ERROR, TOOL_TARGET_COUNT, TOOL_REPEAT, TOOL_VERIFIED, TOOL_DRAFT_READY,
  TOOL_HOLDING,        /* one-tap record from hand-guiding: waiting for the hold */
  TOOL_AUTO_RUNNING,   /* automatic payload routine moving or sampling */
  TOOL_AUTO_STOPPED,   /* the routine was stopped, or a move or a sample failed */
  TOOL_AUTO_REFUSED,   /* the routine starts from a settled, enabled IDLE hold */
  TOOL_LOADED_HOLD     /* manual point would inherit non-bare feed-forward */
} AppToolState;

/* Each completed pose averages two approaches with the same tool fitted. */
enum { TOOL_AUTO_POSES = 10, TOOL_TCP_POINTS = 4, TOOL_NEUTRAL_HOLD_MS = 1000 };
#define TOOL_TRANSIT_SPEED_RAD_S 0.3f
#define TOOL_SAMPLE_SPEED_RAD_S 0.15f
#define TOOL_APPROACH_RAD 0.08726646f  /* 5 degrees on J2-J7 */
#define TOOL_PAIR_TOLERANCE_RAD 0.03f
#define TOOL_APPROACH_RESAMPLE_MS 1000U
typedef enum {
  TOOL_AUTO_IDLE, TOOL_AUTO_APPROACH,
  TOOL_AUTO_BELOW, TOOL_AUTO_INCREASING, TOOL_AUTO_SAMPLE_UP,
  TOOL_AUTO_ABOVE, TOOL_AUTO_DECREASING, TOOL_AUTO_SAMPLE_DOWN,
  TOOL_AUTO_RETURN, TOOL_AUTO_HOLD, TOOL_AUTO_HOME
} ToolAutoPhase;
/* Why the last automatic run ended; detail is the AppLocalMoveReply result
 * (REFUSED) or 0x40 | the ARM_* reason of the failed move (FAILED). */
typedef enum {
  TOOL_RUN_OK, TOOL_RUN_STOPPED, TOOL_RUN_REFUSED, TOOL_RUN_FAILED, TOOL_RUN_UNSTEADY,
  TOOL_RUN_POSE, /* invalid pose, approach or insufficient spread */
  TOOL_RUN_PAIR  /* approaches disagreed, detail is the 1-based joint */
} ToolRunResult;

/* Local payload diagnostics. Numeric values appear in the MCU run log. */
typedef enum {
  TOOL_SETTLE_SPEED=1, TOOL_SETTLE_POSITION, TOOL_SETTLE_STALE, TOOL_SETTLE_DRIVE,
  TOOL_SETTLE_INVALID, TOOL_SETTLE_CONTROL, TOOL_SETTLE_WINDOW, TOOL_SETTLE_DWELL
} ToolSettleIssue;

typedef struct {
  unsigned poses;
  AppToolState state;
  float rms;
  uint8_t preview;
  ArmToolProfile proposed;
  ToolFitReport quality;
  float validation_m, half_mass[2];
  uint8_t verified, split_valid;
  uint8_t auto_pose;   /* routine progress: poses recorded of TOOL_AUTO_POSES */
  uint8_t auto_result; /* ToolRunResult of the last run */
  uint8_t auto_detail; /* UNSTEADY: ToolSettleIssue */
  uint8_t auto_failed_phase, auto_joint; /* last failure, joint 1..7 or 0 */
} AppToolStatus;

/* Startup before scheduler. The tool task owns the library, LCD drafts and local capture sessions. */
typedef enum {
  TOOL_EDIT_OK, TOOL_EDIT_BUSY, TOOL_EDIT_NAME, TOOL_EDIT_FULL, TOOL_EDIT_FLASH,
  TOOL_EDIT_UNSAVED /* too many changes wait for flash: disable the drives */
} AppToolEdit;
void AppTool_Load(void);
const ArmToolLibrary *AppTool_Library(void);
/* Read from the Ethernet task. Copies the applied revision and saved slots
 * together, never the LCD's draft or its currently selected preview. */
void AppTool_Snapshot(ArmToolLibrary *out, uint8_t *pending, uint8_t *failed);
/* Cached at activation. Checked in the control task before accepting a
 * PC Cartesian mode, when the lower-priority LCD cannot change the tool. */
uint32_t AppTool_FrameKey(void);
/* Activation takes effect at once while J1-J7 hold still in IDLE (nothing
 * uses the profile there: the hold's feed-forward is fixed, and the next
 * local mode ramps in from it) or while they are disabled.  TOOL_EDIT_BUSY
 * while hand-guiding, in another mode or moving. */
AppToolEdit AppTool_Use(unsigned id);
AppToolEdit AppTool_Name(const char *name, int create);
/* Library changes apply in RAM at once and reach flash while every drive is
 * disabled: a flash write stalls the bank, which may be the one the running
 * image executes from.  The LCD task calls this every frame; 1 = all saved. */
int AppTool_Flush(void);
int AppTool_Unsaved(void);     /* changes not yet in flash */
int AppTool_FlashFailed(void); /* the last write failed; retried at the next disable or edit */
typedef enum { TOOL_AXES_FLANGE, TOOL_AXES_Z, TOOL_AXES_ZX } ToolAxesMethod;
unsigned AppTool_Editing(void);
const ArmNamedTool *AppTool_Entry(unsigned id);
const ArmNamedTool *AppTool_Draft(void);
int AppTool_IsDirty(void);
AppToolEdit AppTool_Edit(unsigned id);
AppToolEdit AppTool_Store(void);
AppToolEdit AppTool_Discard(void);
AppToolEdit AppTool_Remove(void);
AppToolEdit AppTool_Manual(const ArmToolProfile *p);
ToolAxesMethod AppTool_Method(void);
void AppTool_SetMethod(ToolAxesMethod method);
int AppTool_PosIndex(unsigned slot);
float AppTool_PointError(ToolCalibrationKind k,unsigned index);
/* Records row `index`.  While hand-guiding it holds the arm first, waits for
 * the settled IDLE hold, samples, and hand-guides again while TCP points
 * remain or the sample failed. */
void AppTool_RecordAt(ToolCalibrationKind k,unsigned index);
void AppTool_CheckTcp(void);
unsigned AppTool_TcpGoal(void);
int AppTool_SetTcpGoal(unsigned goal);
int AppTool_TcpComplete(void); /* every TCP point of the goal recorded */
const ToolSample *AppTool_Sample(ToolCalibrationKind kind, unsigned index);
int AppTool_DeleteSample(ToolCalibrationKind kind, unsigned index);
/* 0 = aligned +X, 1 = aligned +Z. Retained when the other row is deleted. */
unsigned AppTool_Axis(unsigned index);
unsigned AppTool_NextAxis(void);
const ArmToolProfile *AppTool_Active(void);
const AppToolStatus *AppTool_Status(ToolCalibrationKind kind);
void AppTool_StartSample(ToolCalibrationKind kind);
/* Polls a sample window, a one-tap record and the automatic routine; call
 * every LCD frame while the tool page is open. */
void AppTool_SampleTick(ToolCalibrationKind kind);
/* Also ends a running automatic routine. */
void AppTool_CancelSample(ToolCalibrationKind kind);
void AppTool_Solve(ToolCalibrationKind kind);
void AppTool_Reset(ToolCalibrationKind kind);
void AppTool_Save(ToolCalibrationKind kind);

/* Use bare-arm feed-forward throughout. Enter neutral, approach each pose
 * twice from opposite sides, return to neutral and dwell, then go to zero.
 * The saved and active tool profiles are not changed by this routine. */
int AppTool_AutoStart(void);
ToolAutoPhase AppTool_AutoPhase(void);
/* A controlled stop while moving; the drives stay enabled and hold. */
void AppTool_AutoStop(void);
int AppTool_AutoActive(void);

/* LCD task only. The SDK never borrows an operator's draft or samples. */
int AppTool_RemoteReady(void);
int AppTool_RemoteConflict(unsigned id);
AppToolEdit AppTool_RemoteWrite(unsigned *id,const char *name,const ArmToolProfile *profile);
