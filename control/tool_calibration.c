/* SPDX-License-Identifier: Apache-2.0 */
#include "tool_calibration.h"
#include "arm_gravity.h"
#include "infrabot_ik_mcu.h"
#include <math.h>
#include <string.h>

/* QR by Givens rotations. Store the upper triangle and transformed RHS;
 * no normal matrix, heap or pose-count dependent solver stack. */
typedef struct {
  double upper[6][7];
  double error2, signal2;
  unsigned n;
} ToolFit;

static void add_row(ToolFit *fit, double row[7])
{
  const unsigned n = fit->n;
  fit->signal2 += row[n] * row[n];
  for (unsigned i = 0; i < n; ++i) {
    if (row[i] == 0.) continue;
    double *r = fit->upper[i];
    const double norm = hypot(r[i], row[i]);
    const double c = r[i] / norm, s = row[i] / norm;
    for (unsigned j = i; j <= n; ++j) {
      const double v = r[j];
      r[j] = c*v + s*row[j];
      row[j] = c*row[j] - s*v;
    }
  }
  fit->error2 += row[n] * row[n];
}

int ToolProfile_Valid(const ArmToolProfile *p)
{
  /* Numerical sanity limits for a fitted tool, not a rated payload. */
  if (!isfinite(p->mass_kg) || p->mass_kg < 0.f || p->mass_kg > 10.f) return 0;
  for (unsigned j = 0; j < 3; ++j) {
    if (!isfinite(p->com_m[j]) || fabsf(p->com_m[j]) > 1.f ||
        !isfinite(p->tcp_m[j]) || fabsf(p->tcp_m[j]) > 1.f) return 0;
  }
  return 1;
}

void ToolProfile_Apply(const ArmToolProfile *p)
{
  float com[3], tcp[3];
  ArmIk_FlangePointInLink7(p->com_m, com);
  ArmIk_FlangePointInLink7(p->tcp_m, tcp);
  ArmIk_SetTcpOffset(p->tcp_m);
  ArmGravity_SetTool(p->mass_kg, com, tcp);
}

ToolFitStatus ToolCalibration_Fit(ToolCalibrationKind kind, const ToolSample *samples,
                                  unsigned count, ArmToolProfile *profile, float *rms)
{
  if (count < TOOL_MIN_POSES || count > TOOL_MAX_POSES) return TOOL_NEED_POSES;
  ToolFit fit = {.n = kind == TOOL_TCP ? 6U : 4U};
  for (unsigned i = 0; i < count; ++i) {
    const ToolSample *p = &samples[i];
    for (unsigned j = 0; j < 7; ++j)
      if (!isfinite(p->q[j]) || (kind == TOOL_PAYLOAD && !isfinite(p->torque[j]))) return TOOL_BAD_FIT;
    float v[3][7], w[3][7];
    ArmIkPose flange;
    ArmIk_FlangeJacobian(p->q, &flange, v, w);
    if (kind == TOOL_TCP) {
      /* R_i * tcp - pivot = -p_i in base coordinates. */
      for (unsigned j = 0; j < 3; ++j) {
        double row[7] = {flange.rotation[j][0], flange.rotation[j][1], flange.rotation[j][2]};
        row[3+j] = -1.;
        row[6] = -flange.position[j];
        add_row(&fit, row);
      }
    } else {
      float bare[7];
      if (!ArmGravity_BareStatic(p->q, bare)) return TOOL_BAD_FIT;
      const double g = 9.80665; /* Base upright, same convention as H7C v1. */
      for (unsigned j = 0; j < 7; ++j) {
        double row[7] = {g*v[2][j]};
        for (unsigned k = 0; k < 3; ++k)
          row[1+k] = g*(w[0][j]*flange.rotation[1][k] - w[1][j]*flange.rotation[0][k]);
        row[4] = p->torque[j] - bare[j];
        add_row(&fit, row);
      }
    }
  }

  double largest = 0., x[6] = {0};
  for (unsigned j = 0; j < fit.n; ++j) largest = fmax(largest, fabs(fit.upper[j][j]));
  for (int i = (int)fit.n-1; i >= 0; --i) {
    const double *r = fit.upper[i];
    if (fabs(r[i]) <= .01 * largest) return TOOL_POSE_SPREAD;
    double value = r[fit.n];
    for (unsigned j = (unsigned)i+1; j < fit.n; ++j) value -= r[j]*x[j];
    x[i] = value/r[i];
  }
  ArmToolProfile proposed = *profile;
  *rms = (float)sqrt(fit.error2 / (kind == TOOL_TCP ? count : 7U*count));
  if (!isfinite(*rms)) return TOOL_BAD_FIT;
  if (kind == TOOL_TCP) {
    if (*rms > .005f) return TOOL_BAD_FIT;
    for (unsigned j = 0; j < 3; ++j) proposed.tcp_m[j] = (float)x[j];
  } else {
    if (x[0] <= 0. || *rms > .5f || fit.error2 >= .5*fit.signal2) return TOOL_BAD_FIT;
    proposed.mass_kg = (float)x[0];
    for (unsigned j = 0; j < 3; ++j) proposed.com_m[j] = (float)(x[j+1]/x[0]);
  }
  if (!ToolProfile_Valid(&proposed)) return TOOL_BAD_FIT;
  *profile = proposed;
  return TOOL_OK;
}
