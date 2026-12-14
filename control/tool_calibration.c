/* SPDX-License-Identifier: Apache-2.0 */
#include "tool_calibration.h"
#include "arm_gravity.h"
#include "infrabot_ik_mcu.h"
#include <math.h>
#include <string.h>

/* Incremental QR by Givens rotations, without forming normal equations. */
static void add_row(ToolFitQr *fit, double row[7])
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

int ToolName_Valid(const char name[TOOL_NAME_BYTES])
{
  for (unsigned i=0; i<TOOL_NAME_BYTES; ++i) {
    const char c=name[i];
    if (!c) return i>0 && name[i-1]!=' ';
    if (!((c>='a' && c<='z') || (c>='A' && c<='Z') || (c>='0' && c<='9') ||
          c=='_' || c=='-' || (i>0 && c==' '))) return 0;
  }
  return 0;
}

int ToolProfile_Valid(const ArmToolProfile *p)
{
  /* Numerical sanity limits for a fitted tool, not a rated payload. */
  if (!isfinite(p->mass_kg) || p->mass_kg < 0.f || p->mass_kg > 10.f) return 0;
  for (unsigned j = 0; j < 3; ++j) {
    if (!isfinite(p->com_m[j]) || fabsf(p->com_m[j]) > 1.f ||
        !isfinite(p->rpy_rad[j]) || fabsf(p->rpy_rad[j]) > 3.14160f ||
        !isfinite(p->tcp_m[j]) || fabsf(p->tcp_m[j]) > 1.f) return 0;
  }
  return 1;
}

void ToolProfile_Apply(const ArmToolProfile *p)
{
  float com[3], tcp[3];
  ArmIk_FlangePointInLink7(p->com_m, com);
  ArmIk_FlangePointInLink7(p->tcp_m, tcp);
  ArmIk_SetToolFrame(p->tcp_m,p->rpy_rad);
  ArmGravity_SetTool(p->mass_kg, com, tcp);
}

static int pose_rows(ToolCalibrationKind kind, const ToolSample *p, double rows[7][7])
{
  float v[3][7], w[3][7];
  ArmIkPose flange;
  for (unsigned j=0; j<7; ++j) {
    if (!isfinite(p->q[j])) return 0;
    if (kind==TOOL_PAYLOAD && !isfinite(p->torque[j])) return 0;
  }
  ArmIk_FlangeJacobian(p->q,&flange,v,w);
  if (kind==TOOL_TCP) {
    for (unsigned j=0; j<3; ++j) {
      for (unsigned k=0; k<3; ++k) rows[j][k]=flange.rotation[j][k];
      rows[j][3+j]=-1.;
      rows[j][6]=-flange.position[j];
    }
  } else {
    float bare[7];
    if (!ArmGravity_BareStatic(p->q,bare)) return 0;
    for (unsigned j=0; j<7; ++j) {
      rows[j][0]=9.80665*v[2][j];
      for (unsigned k=0; k<3; ++k)
        rows[j][1+k]=9.80665*(w[0][j]*flange.rotation[1][k]-w[1][j]*flange.rotation[0][k]);
      rows[j][4]=p->torque[j]-bare[j];
    }
  }
  return 1;
}

/* Use the same QR and rank test for the primary and leave-one-joint-out
 * fits. A row is an axis at a pose, so omit that axis at every pose. */
static ToolFitStatus solve(ToolCalibrationKind kind, const ToolSample *samples,
                           unsigned count, unsigned omit, ToolFitWorkspace *work, double x[6])
{
  ToolFitQr *fit=&work->fit;
  *fit = (ToolFitQr){.n = kind == TOOL_TCP ? 6U : 4U};
  const unsigned axes=kind==TOOL_TCP ? 3 : 7;
  for (unsigned i=0; i<count; ++i) {
    memset(work->rows,0,sizeof(work->rows));
    if (!pose_rows(kind,&samples[i],work->rows)) return TOOL_BAD_FIT;
    for (unsigned j=0; j<axes; ++j) if (j!=omit) add_row(fit,work->rows[j]);
  }

  double largest = 0.;
  for (unsigned j = 0; j < fit->n; ++j) largest = fmax(largest, fabs(fit->upper[j][j]));
  for (int i = (int)fit->n-1; i >= 0; --i) {
    const double *r = fit->upper[i];
    if (fabs(r[i]) <= .01 * largest) return TOOL_POSE_SPREAD;
    double value = r[fit->n];
    for (unsigned j = (unsigned)i+1; j < fit->n; ++j) value -= r[j]*x[j];
    x[i] = value/r[i];
    if (!isfinite(x[i])) return TOOL_BAD_FIT;
  }
  return TOOL_OK;
}

/* A fixed shoulder or elbow can keep a nearly constant holding bias through
 * the entire wrist sweep. Half-set fits share that bias. Reject estimates
 * that depend on a single drive even if their pooled RMS looks good.
 * Reuse the primary workspace after consuming its residuals. */
static void check_payload(const ToolSample *samples, unsigned count, double mass,
                          const double error2[7], ToolFitWorkspace *workspace, ToolFitReport *report)
{
  /* H7C screening limits in N m. The wrist has a much smaller torque range. */
  double worst_ratio=-1.;
  for (unsigned j=0;j<7;++j) {
    const double limit=j<4 ? .50 : .15;
    const double rms=sqrt(error2[j]/count);
    if (rms/limit>worst_ratio) {
      worst_ratio=rms/limit;
      report->rms_joint=(uint8_t)j;
      report->joint_rms=(float)rms;
      report->joint_limit=(float)limit;
    }
  }
  if (worst_ratio>1.) report->issues|=TOOL_CHECK_JOINT_RMS;

  /* Allow for absolute measurement noise on smaller loads, but never
   * accept a change exceeding half the mass. No tool-specific prior. */
  const double limit=fmin(.5*mass,fmax(.15,.25*mass));
  report->mass_limit_kg=(float)limit;
  double max_shift=0.;
  for (unsigned j=0;j<7;++j) {
    double alt[6];
    if (solve(TOOL_PAYLOAD,samples,count,j,workspace,alt)!=TOOL_OK) {
      report->omitted_joint=(uint8_t)j;
      report->issues|=TOOL_CHECK_NO_REDUNDANCY;
      return;
    }
    const double shift=fabs(alt[0]-mass);
    if (shift>max_shift) {
      max_shift=shift;
      report->omitted_joint=(uint8_t)j;
    }
  }
  report->mass_shift_kg=(float)max_shift;
  if (max_shift>limit) report->issues|=TOOL_CHECK_MASS_SHIFT;
}

ToolFitStatus ToolCalibration_EstimateWithWorkspace(ToolFitWorkspace *work,
    ToolCalibrationKind kind, const ToolSample *samples, unsigned count,
    ArmToolProfile *profile, ToolFitReport *report, float *point_errors)
{
  *report=(ToolFitReport){0};
  if (kind != TOOL_TCP && kind != TOOL_PAYLOAD) return TOOL_BAD_FIT;
  if (count < (kind == TOOL_TCP ? 4U : TOOL_PAYLOAD_MIN) ||
      count > TOOL_SAMPLE_CAPACITY) return TOOL_NEED_POSES;
  double x[6],joint_error2[7]={0};
  const unsigned axes=kind==TOOL_TCP ? 3 : 7;
  const ToolFitStatus result=solve(kind,samples,count,axes,work,x);
  if (result!=TOOL_OK) return result;
  ArmToolProfile proposed=*profile;
  report->rms=(float)sqrt(work->fit.error2/(kind==TOOL_TCP ? count : 7U*count));
  if (!isfinite(report->rms)) return TOOL_BAD_FIT;
  report->bare_rms=(float)sqrt(work->fit.signal2/(axes*count));
  report->min=INFINITY;
  if (kind==TOOL_TCP)
    for (unsigned j=0;j<3;++j) report->center[j]=(float)x[3+j];
  for (unsigned i=0; i<count; ++i) {
    double sum=0.;
    memset(work->rows,0,sizeof(work->rows));
    if (!pose_rows(kind,&samples[i],work->rows)) return TOOL_BAD_FIT;
    for (unsigned j=0; j<axes; ++j) {
      double e=-work->rows[j][work->fit.n];
      for (unsigned k=0; k<work->fit.n; ++k) e+=work->rows[j][k]*x[k];
      sum+=e*e;
      joint_error2[j]+=e*e;
      if (fabs(e)>report->peak_joint_error) {
        report->peak_joint_error=(float)fabs(e);
        report->peak_joint=j;
        report->peak_pose=i;
      }
    }
    const float dist=(float)sqrt(kind==TOOL_TCP?sum:sum/axes);
    if (point_errors) point_errors[i]=dist;
    report->mean+=dist/count;
    report->min=fminf(report->min,dist);
    if (dist>report->max) { report->max=dist; report->worst=i; }
  }
  report->valid=1;
  if (kind == TOOL_TCP) {
    if (report->rms > .005f) return TOOL_BAD_FIT;
    for (unsigned j = 0; j < 3; ++j) proposed.tcp_m[j] = (float)x[j];
  } else {
    if (x[0] <= 0. || report->rms > .5f || work->fit.error2 >= .5*work->fit.signal2) return TOOL_BAD_FIT;
    check_payload(samples,count,x[0],joint_error2,work,report);
    if (report->issues) return TOOL_BAD_FIT;
    proposed.mass_kg = (float)x[0];
    for (unsigned j = 0; j < 3; ++j) proposed.com_m[j] = (float)(x[j+1]/x[0]);
  }
  if (!ToolProfile_Valid(&proposed)) return TOOL_BAD_FIT;
  *profile = proposed;
  return TOOL_OK;
}

ToolFitStatus ToolCalibration_Estimate(ToolCalibrationKind kind, const ToolSample *samples,
                                       unsigned count, ArmToolProfile *profile,
                                       ToolFitReport *report, float *point_errors)
{
  ToolFitWorkspace work;
  return ToolCalibration_EstimateWithWorkspace(&work,kind,samples,count,profile,report,point_errors);
}

float ToolCalibration_PayloadSpreadWithWorkspace(ToolFitWorkspace *work,
    const float (*q)[7], unsigned count)
{
  if (!q || count < TOOL_PAYLOAD_MIN || count > TOOL_SAMPLE_CAPACITY) return 0.f;
  ToolFitQr *fit=&work->fit;
  *fit=(ToolFitQr){.n=4U};
  for (unsigned i=0; i<count; ++i) {
    ToolSample pose = {0};
    memset(work->rows,0,sizeof(work->rows));
    memcpy(pose.q, q[i], sizeof(pose.q));
    if (!pose_rows(TOOL_PAYLOAD, &pose, work->rows)) return 0.f;
    for (unsigned j=0; j<7; ++j) add_row(fit, work->rows[j]);
  }
  double largest = 0., smallest = INFINITY;
  for (unsigned j=0; j<fit->n; ++j) {
    largest = fmax(largest, fabs(fit->upper[j][j]));
    smallest = fmin(smallest, fabs(fit->upper[j][j]));
  }
  return largest > 0. && isfinite(smallest) ? (float)(smallest/largest) : 0.f;
}

float ToolCalibration_PayloadSpread(const float (*q)[7], unsigned count)
{
  ToolFitWorkspace work;
  return ToolCalibration_PayloadSpreadWithWorkspace(&work,q,count);
}

ToolFitStatus ToolCalibration_Fit(ToolCalibrationKind kind, const ToolSample *samples,
                                  unsigned count, ArmToolProfile *profile, float *rms)
{
  ToolFitReport report;
  ToolFitStatus code=ToolCalibration_Estimate(kind,samples,count,profile,&report,NULL);
  *rms=report.rms;
  return code;
}

ToolFitStatus ToolCalibration_Orient(const ToolSample *x_pose, const ToolSample *z_pose,
                                     ArmToolProfile *profile, float *error)
{
  float x[3], z[3], y[3], v[3][7], w[3][7];
  ArmIkPose flange;
  for (unsigned j=0; j<7; ++j)
    if ((x_pose && !isfinite(x_pose->q[j])) || !isfinite(z_pose->q[j])) return TOOL_BAD_FIT;
  ArmIk_FlangeJacobian(z_pose->q,&flange,v,w);
  memcpy(z,flange.rotation[2],sizeof(z)); /* R_BF^T * base +Z */
  if (x_pose) {
    ArmIk_FlangeJacobian(x_pose->q,&flange,v,w);
    memcpy(x,flange.rotation[0],sizeof(x));
  } else {
    /* Single-axis teaching preserves a deterministic roll convention. */
    x[0]=fabsf(z[0])<.96f; x[1]=1.f-x[0]; x[2]=0.f;
  }
  const float dot=x[0]*z[0]+x[1]*z[1]+x[2]*z[2];
  *error=x_pose ? asinf(fminf(1.f,fabsf(dot))) : 0.f;
  if (!isfinite(dot) || *error>.17453293f) return TOOL_BAD_FIT;
  const float length=sqrtf(1.f-dot*dot);
  for (unsigned j=0; j<3; ++j) x[j]=(x[j]-dot*z[j])/length;
  y[0]=z[1]*x[2]-z[2]*x[1]; y[1]=z[2]*x[0]-z[0]*x[2]; y[2]=z[0]*x[1]-z[1]*x[0];
  const float horizontal=hypotf(x[0],x[1]);
  ArmToolProfile proposed=*profile;
  proposed.rpy_rad[1]=atan2f(-x[2],horizontal);
  proposed.rpy_rad[0]=horizontal>1.e-5f ? atan2f(y[2],z[2]) : 0.f;
  proposed.rpy_rad[2]=horizontal>1.e-5f ? atan2f(x[1],x[0]) : atan2f(-y[0],y[1]);
  if (!ToolProfile_Valid(&proposed)) return TOOL_BAD_FIT;
  *profile=proposed;
  return TOOL_OK;
}
