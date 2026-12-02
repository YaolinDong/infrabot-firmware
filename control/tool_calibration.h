/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <stdint.h>

typedef struct {
  float mass_kg;
  float com_m[3];  /* Both vectors are in Link_flange axes, from its origin. */
  float tcp_m[3];
} ArmToolProfile;

typedef enum { TOOL_PAYLOAD, TOOL_TCP } ToolCalibrationKind;
enum { TOOL_MIN_POSES = 5, TOOL_MAX_POSES = 24 };
typedef struct { float q[7], torque[7]; } ToolSample;
typedef enum { TOOL_OK, TOOL_NEED_POSES, TOOL_POSE_SPREAD, TOOL_BAD_FIT } ToolFitStatus;

/* Only the requested half of profile is replaced on success. RMS is in N m
 * per joint for payload, and metres of tip-to-pivot distance for TCP. */
ToolFitStatus ToolCalibration_Fit(ToolCalibrationKind kind, const ToolSample *samples,
                                  unsigned count, ArmToolProfile *profile, float *rms);
int ToolProfile_Valid(const ArmToolProfile *profile);
void ToolProfile_Apply(const ArmToolProfile *profile);
