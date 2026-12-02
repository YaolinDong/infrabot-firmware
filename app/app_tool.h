/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include "tool_calibration.h"

typedef enum {
  TOOL_IDLE, TOOL_CAPTURING, TOOL_RECORDED, TOOL_FIT_READY, TOOL_RESET_READY,
  TOOL_SAVED, TOOL_UNSTEADY, TOOL_FULL, TOOL_MORE, TOOL_SPREAD, TOOL_RESIDUAL,
  TOOL_DISABLE_FIRST, TOOL_SAVE_ERROR
} AppToolState;

typedef struct {
  unsigned poses;
  AppToolState state;
  float rms;
  uint8_t preview;
  ArmToolProfile proposed;
} AppToolStatus;

/* Startup before scheduler; thereafter the LCD task owns both sessions. */
void AppTool_Load(void);
const ArmToolProfile *AppTool_Active(void);
const AppToolStatus *AppTool_Status(ToolCalibrationKind kind);
void AppTool_StartSample(ToolCalibrationKind kind);
void AppTool_SampleTick(ToolCalibrationKind kind);
void AppTool_CancelSample(ToolCalibrationKind kind);
void AppTool_Solve(ToolCalibrationKind kind);
void AppTool_Reset(ToolCalibrationKind kind);
void AppTool_Save(ToolCalibrationKind kind);
