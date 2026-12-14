/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <stdint.h>

typedef struct {
  float mass_kg;
  float com_m[3];  /* Both vectors are in Link_flange axes, from its origin. */
  float tcp_m[3];
  float rpy_rad[3]; /* flange-to-tool rotation Rz(yaw) Ry(pitch) Rx(roll) */
} ArmToolProfile;

enum { TOOL_NAME_BYTES = 14, TOOL_LIBRARY_SIZE = 8, TOOL_FLANGE_ID = TOOL_LIBRARY_SIZE, TOOL_TCP_MAX = 9,
       TOOL_PAYLOAD_MIN = 5, TOOL_SAMPLE_CAPACITY = 1024 };
typedef struct { char name[TOOL_NAME_BYTES]; uint16_t revision; ArmToolProfile profile; } ArmNamedTool;
typedef struct { unsigned count, active; ArmNamedTool applied, tools[TOOL_LIBRARY_SIZE]; } ArmToolLibrary;
#define ARM_TOOL_LIBRARY_DEFAULT { .active=TOOL_FLANGE_ID, .applied={.name="Flange"} }
typedef enum { TOOL_PAYLOAD, TOOL_TCP, TOOL_ORIENTATION, TOOL_KIND_COUNT } ToolCalibrationKind;
int ToolName_Valid(const char name[TOOL_NAME_BYTES]);
typedef struct { float q[7], torque[7], unloaded[7]; uint8_t paired, slot; } ToolSample;
typedef enum { TOOL_OK, TOOL_NEED_POSES, TOOL_POSE_SPREAD, TOOL_BAD_FIT } ToolFitStatus;

typedef struct {
  float center[3], mean, min, max, rms, bare_rms, peak_joint_error;
  unsigned worst, peak_joint, peak_pose;
  uint8_t valid; /* a residual can be reported even when the fit is rejected */
} ToolFitReport;
ToolFitStatus ToolCalibration_Estimate(ToolCalibrationKind kind, const ToolSample *samples,
                                       unsigned count, int paired, ArmToolProfile *profile,
                                       ToolFitReport *report, float *point_errors);
/* Only the requested parameters are replaced on success. RMS is in N m
 * per joint for payload, and metres of tip-to-pivot distance for TCP. */
ToolFitStatus ToolCalibration_Fit(ToolCalibrationKind kind, const ToolSample *samples,
                                  unsigned count, ArmToolProfile *profile, float *rms);
/* First pose: tool +X parallel to base +X. Second: tool +Z parallel to base +Z.
 * Output error is the deviation from perpendicular, radians. */
ToolFitStatus ToolCalibration_Orient(const ToolSample *x, const ToolSample *z,
                                     ArmToolProfile *profile, float *error);
/* Smallest over largest |r_ii| of the payload regressor at these joint
 * angles, the conditioning ToolCalibration_Estimate rejects below 0.01
 * (TOOL_POSE_SPREAD).  It needs no torques, so a pose set can be checked
 * before the arm moves.  0 for invalid input or too few poses. */
float ToolCalibration_PayloadSpread(const float (*q)[7], unsigned count);
int ToolProfile_Valid(const ArmToolProfile *profile);
void ToolProfile_Apply(const ArmToolProfile *profile);
