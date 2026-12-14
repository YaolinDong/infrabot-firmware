/* SPDX-License-Identifier: Apache-2.0 */
#include "app_tool.h"
#include "app_enable.h"
#include "app_gravity.h"
#include "app_local_control.h"
#include "app_motion.h"
#include "app_persist.h"
#include "app_safety.h"
#include "app_state.h"
#include "arm_gravity.h"
#include "infrabot_ik_mcu.h"
#include "dm_runtime.h"
#include "eth_state.h"
#include "platform.h"
#include "robot_controller.h"
#include <math.h>
#include <string.h>

/* One saved summary per settled pose. The LCD task polls independently of the
 * 1 kHz control task. Only the short feedback snapshot needs exclusion. */
typedef struct {
  AppToolStatus status[TOOL_KIND_COUNT];
  unsigned tcp_goal;
  ToolAxesMethod method;
  ArmNamedTool draft;
} Session;
/* The extra slot is the read-only flange and never owns samples. */
static Session sessions[TOOL_LIBRARY_SIZE+1];
static const ArmNamedTool flange={.name="Flange"};
static unsigned editing=TOOL_FLANGE_ID;
enum WindowUse { RECORD_POINT, CHECK_TCP, AUTO_POINT };

static ArmToolLibrary library=ARM_TOOL_LIBRARY_DEFAULT;
/* Contiguous slices in (tool, kind) order. Variable length payload runs
 * share AXI RAM; sample insertion/removal happens only on the LCD task. */
static ToolSample points[TOOL_SAMPLE_CAPACITY] __attribute__((section(".lcd_ram")));
static float point_errors[TOOL_SAMPLE_CAPACITY] __attribute__((section(".lcd_ram")));
static unsigned used;
static AppToolStatus *status(ToolCalibrationKind k) { return &sessions[editing].status[k]; }
static unsigned start_of(ToolCalibrationKind k)
{
  unsigned start=0;
  for (unsigned t=0; t<=editing; ++t)
    for (unsigned j=0; j<(t==editing ? (unsigned)k : TOOL_KIND_COUNT); ++j)
      start+=sessions[t].status[j].poses;
  return start;
}

static struct {
  ToolSample sum;
  float anchor[7];
  uint32_t previous_count[7], start_ms, last_ms;
  unsigned n, index, slot;
  enum WindowUse use;
} window;

/* A one-tap record from hand-guiding: hold, sample, hand-guide again. */
static struct {
  enum WindowUse use;
  unsigned index, slot;
  uint32_t since;
  uint8_t guide;
} hold;

/* Library writes not yet in flash, oldest first; RAM already has them. */
enum { TOOL_WRITE_QUEUE = 16 };
static struct { AppToolWrite op; unsigned id; ArmNamedTool tool; } queue[TOOL_WRITE_QUEUE];
static unsigned queued;
static uint8_t flush_failed, flush_tried;

/* The automatic payload routine, and the unloaded run it can pair with. */
enum { AUTO_OFF, AUTO_MOVE, AUTO_SAMPLE };
static struct {
  uint8_t phase, empty, paired, pose, attempts, returning;
  float start[7], target[TOOL_AUTO_POSES][7];
  uint32_t request, motion_id, since, retry_at;
} run;
static struct {
  uint8_t valid;
  float start[7], target[TOOL_AUTO_POSES][7];
  ToolSample pose[TOOL_AUTO_POSES];
} baseline;
static void auto_tick(void);

void AppTool_Load(void)
{
  AppPersist_LoadTools(&library);
  queued=0;
  ToolProfile_Apply(&library.applied.profile);
  (void)AppTool_Edit(library.active);
}

const ArmToolLibrary *AppTool_Library(void) { return &library; }
const ArmToolProfile *AppTool_Active(void) { return &library.applied.profile; }
const AppToolStatus *AppTool_Status(ToolCalibrationKind k) { return status(k); }
const ToolSample *AppTool_Sample(ToolCalibrationKind k, unsigned i)
{
  return i<status(k)->poses ? &points[start_of(k)+i] : NULL;
}
/* A sample, a one-tap record or the routine owns the poses of this tool. */
static int sampling(const AppToolStatus *s)
{
  return s->state==TOOL_CAPTURING || s->state==TOOL_HOLDING || run.phase;
}
unsigned AppTool_TcpGoal(void)
{
  const unsigned goal=sessions[editing].tcp_goal;
  return goal ? goal : TOOL_TCP_POINTS;
}
int AppTool_SetTcpGoal(unsigned goal)
{
  AppToolStatus *s=status(TOOL_TCP);
  if (goal<4 || goal>TOOL_TCP_MAX || sampling(s)) return 0;
  for (unsigned i=0;i<s->poses;++i) if (AppTool_Sample(TOOL_TCP,i)->slot>=goal) return 0;
  if (goal!=AppTool_TcpGoal()) {
    sessions[editing].tcp_goal=goal;
    s->preview=s->verified=s->quality.valid=0;
    s->state=TOOL_IDLE;
  }
  return 1;
}
unsigned AppTool_Editing(void) { return editing; }
const ArmNamedTool *AppTool_Entry(unsigned id)
{
  if (id==TOOL_FLANGE_ID) return &flange;
  if (id>=TOOL_LIBRARY_SIZE) return NULL;
  if (sessions[id].draft.name[0]) return &sessions[id].draft;
  return library.tools[id].name[0] ? &library.tools[id] : NULL;
}
const ArmNamedTool *AppTool_Draft(void) { return AppTool_Entry(editing); }
int AppTool_IsDirty(void)
{
  return editing!=TOOL_FLANGE_ID && memcmp(AppTool_Draft(),&library.tools[editing],sizeof(ArmNamedTool));
}
AppToolEdit AppTool_Edit(unsigned id)
{
  const ArmNamedTool *entry=AppTool_Entry(id);
  if (!entry) return TOOL_EDIT_NAME;
  for (unsigned k=0;k<TOOL_KIND_COUNT;++k) AppTool_CancelSample((ToolCalibrationKind)k);
  editing=id;
  if (id<TOOL_LIBRARY_SIZE) sessions[id].draft=*entry;
  return TOOL_EDIT_OK;
}

ToolAxesMethod AppTool_Method(void) { return sessions[editing].method; }
void AppTool_SetMethod(ToolAxesMethod method)
{
  if (method>TOOL_AXES_ZX || method==AppTool_Method()) return;
  AppTool_CancelSample(TOOL_ORIENTATION);
  sessions[editing].method=method;
  AppToolStatus *s=status(TOOL_ORIENTATION);
  s->preview=0;
  s->state=TOOL_IDLE;
}
unsigned AppTool_Axis(unsigned i)
{
  const ToolSample *p=AppTool_Sample(TOOL_ORIENTATION,i);
  return p?p->slot:1;
}
unsigned AppTool_NextAxis(void)
{
  for (unsigned i=0;i<status(TOOL_ORIENTATION)->poses;++i)
    if (AppTool_Axis(i)==1) return 0;
  return 1;
}
int AppTool_PosIndex(unsigned slot)
{
  for (unsigned i=0;i<status(TOOL_TCP)->poses;++i)
    if (AppTool_Sample(TOOL_TCP,i)->slot==slot) return (int)i;
  return -1;
}
int AppTool_TcpComplete(void)
{
  for (unsigned row=0;row<AppTool_TcpGoal();++row) if (AppTool_PosIndex(row)<0) return 0;
  return 1;
}
float AppTool_PointError(ToolCalibrationKind k,unsigned index)
{
  return index<status(k)->poses && status(k)->quality.valid ? point_errors[start_of(k)+index] : -1.f;
}

/* ---- Library: RAM at once, flash while the drives are off ------------- */

static int drives_off(void)
{
  uint8_t on=dm_motor_runtime.control_enabled;
  for (unsigned i=0;i<DM_MOTOR_COUNT;++i) on|=dm_motor_runtime.enabled[i];
  return !on;
}
int AppTool_Unsaved(void) { return queued!=0; }
int AppTool_FlashFailed(void) { return flush_failed; }
int AppTool_Flush(void)
{
  if (!queued) return 1;
  if (!drives_off()) { flush_tried=0; return 0; }
  /* One attempt per disabled period: a failing flash is not retried every
   * frame.  The enable interlock keeps the drives off while it writes. */
  if (flush_tried || AppPersist_Busy() || !AppEnable_BeginToolChange()) return 0;
  flush_tried=1;
  while (queued && AppPersist_WriteTool(queue[0].op,queue[0].id,&queue[0].tool)) {
    --queued;
    memmove(queue,queue+1,queued*sizeof(*queue));
  }
  AppEnable_EndToolChange();
  flush_failed=queued!=0;
  return !queued;
}
/* Queued last: a write fails only if the flash does (it stays queued). */
static AppToolEdit queue_write(AppToolWrite op,unsigned id,const ArmNamedTool *tool)
{
  queue[queued].op=op;
  queue[queued].id=id;
  queue[queued].tool=*tool;
  ++queued;
  flush_tried=flush_failed=0;
  (void)AppTool_Flush();
  return flush_failed ? TOOL_EDIT_FLASH : TOOL_EDIT_OK;
}
/* Nothing is using the tool profile (see AppTool_Use).  Critical section. */
static int profile_unused(void)
{
  if (AppEnable_InProgress()) return 0;
  if (drives_off()) return 1;
  return eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE && !AppGravity_Owned() &&
         !AppMotion_Owned() && !AppSafety_Braking() && !AppLocalControl_SetupPending();
}
static AppToolEdit activate(unsigned id,const ArmNamedTool *entry)
{
  if (library.active==id && !memcmp(&library.applied,entry,sizeof(*entry))) return TOOL_EDIT_OK;
  if (queued==TOOL_WRITE_QUEUE) return TOOL_EDIT_UNSAVED;
  platform_enter_critical();
  const int unused=profile_unused();
  if (unused) {
    library.active=id;
    library.applied=*entry;
    ToolProfile_Apply(&entry->profile);
  }
  platform_exit_critical();
  return unused ? queue_write(APP_TOOL_ACTIVATE,id,entry) : TOOL_EDIT_BUSY;
}
AppToolEdit AppTool_Use(unsigned id)
{
  if (run.phase) return TOOL_EDIT_BUSY;
  if (id==TOOL_FLANGE_ID) return activate(id,&flange);
  if (id>=library.count || !library.tools[id].name[0]) return TOOL_EDIT_NAME;
  if (id==editing && AppTool_IsDirty()) return TOOL_EDIT_BUSY;
  return activate(id,&library.tools[id]);
}
AppToolEdit AppTool_Store(void)
{
  if (editing==TOOL_FLANGE_ID) return TOOL_EDIT_NAME;
  if (!AppTool_IsDirty()) return TOOL_EDIT_OK;
  if (queued==TOOL_WRITE_QUEUE) return TOOL_EDIT_UNSAVED;
  ArmNamedTool next=*AppTool_Draft();
  next.revision=library.tools[editing].revision+1;
  if (!next.revision) next.revision=1;
  library.tools[editing]=next;
  sessions[editing].draft=next;
  if (library.count<=editing) library.count=editing+1;
  return queue_write(APP_TOOL_STORE,editing,&next);
}
AppToolEdit AppTool_Name(const char *name,int create)
{
  if (!name || !ToolName_Valid(name) || !strcmp(name,"Flange")) return TOOL_EDIT_NAME;
  unsigned free_id=TOOL_LIBRARY_SIZE;
  for (unsigned i=0;i<TOOL_LIBRARY_SIZE;++i) {
    const ArmNamedTool *e=AppTool_Entry(i);
    if (!e) { if (free_id==TOOL_LIBRARY_SIZE) free_id=i; continue; }
    if ((create || i!=editing) && (!strcmp(e->name,name) || !strcmp(library.tools[i].name,name)))
      return TOOL_EDIT_NAME;
  }
  if (create) {
    if (free_id==TOOL_LIBRARY_SIZE) return TOOL_EDIT_FULL;
    ArmNamedTool t={0};
    if (create==2) t.profile=AppTool_Draft()->profile;
    strcpy(t.name,name);
    sessions[free_id].draft=t;
    return AppTool_Edit(free_id);
  }
  if (editing==TOOL_FLANGE_ID) return TOOL_EDIT_NAME;
  strcpy(sessions[editing].draft.name,name);
  return TOOL_EDIT_OK;
}
AppToolEdit AppTool_Manual(const ArmToolProfile *p)
{
  if (editing==TOOL_FLANGE_ID || !ToolProfile_Valid(p)) return TOOL_EDIT_NAME;
  sessions[editing].draft.profile=*p;
  return TOOL_EDIT_OK;
}
static void forget_session(void)
{
  for (unsigned k=0;k<TOOL_KIND_COUNT;++k) AppTool_Reset((ToolCalibrationKind)k);
  memset(&sessions[editing],0,sizeof(Session));
}
AppToolEdit AppTool_Discard(void)
{
  if (editing==TOOL_FLANGE_ID) return TOOL_EDIT_NAME;
  unsigned id=editing;
  forget_session();
  return AppTool_Edit(library.tools[id].name[0]?id:TOOL_FLANGE_ID);
}
AppToolEdit AppTool_Remove(void)
{
  if (editing==TOOL_FLANGE_ID || editing==library.active) return TOOL_EDIT_BUSY;
  AppToolEdit code=TOOL_EDIT_OK;
  if (library.tools[editing].name[0]) {
    if (queued==TOOL_WRITE_QUEUE) return TOOL_EDIT_UNSAVED;
    const ArmNamedTool old=library.tools[editing];
    memset(&library.tools[editing],0,sizeof(ArmNamedTool));
    code=queue_write(APP_TOOL_DELETE,editing,&old);
  }
  forget_session();
  (void)AppTool_Edit(TOOL_FLANGE_ID);
  return code;
}
/* ---- Samples ----------------------------------------------------------- */

static void invalidate(ToolCalibrationKind k)
{
  AppToolStatus *s=status(k);
  s->preview=s->verified=s->quality.valid=s->split_valid=s->paired=0;
}
int AppTool_DeleteSample(ToolCalibrationKind k, unsigned i)
{
  AppToolStatus *s=status(k);
  if (sampling(s) || i>=s->poses) return 0;
  unsigned pos=start_of(k)+i;
  memmove(points+pos,points+pos+1,(used-pos-1)*sizeof(*points));
  memmove(point_errors+pos,point_errors+pos+1,(used-pos-1)*sizeof(*point_errors));
  --used;
  --s->poses;
  invalidate(k);
  s->state=TOOL_IDLE;
  return 1;
}
/* Removes this tool's poses of one kind from the shared pool. */
static void drop_samples(ToolCalibrationKind k)
{
  AppToolStatus *s=status(k);
  const unsigned start=start_of(k), end=start+s->poses;
  memmove(points+start,points+end,(used-end)*sizeof(*points));
  memmove(point_errors+start,point_errors+end,(used-end)*sizeof(*point_errors));
  used-=s->poses;
  s->poses=0;
  invalidate(k);
}

static void window_begin(enum WindowUse use, unsigned index, unsigned slot)
{
  memset(&window,0,sizeof(window));
  window.start_ms=platform_now_ms();
  window.use=use;
  window.index=index;
  window.slot=slot;
}
/* One poll of the steadiness window: -1 not steady (or not holding), 0 still
 * collecting, 1 *pose holds the window's average. */
static int window_step(ToolCalibrationKind k, ToolSample *pose)
{
  const int automatic=window.use==AUTO_POINT;
  AppMotionLocalStatus moving={0};
  if (automatic) AppMotion_LocalStatus(&moving);
  ToolSample sample;
  uint32_t counts[7];
  int fresh = 1;
  platform_enter_critical();
  const uint32_t now = platform_now_ms();
  int valid = dm_motor_runtime.zero_valid && !AppSafety_Braking() && !AppSafety_TorqueLimitMask();
  if (automatic) /* arrived and holding in the routine's own move */
    valid = valid && eth_udp_command.control_mode == DM_ETH_CONTROL_NRT_JOINT && moving.owned &&
            moving.state == ARM_DONE && moving.id == run.motion_id;
  else
    valid = valid && RobotController_OperationalStatus() == ROBOT_STATUS_IDLE_HOLD &&
            eth_udp_command.control_mode == DM_ETH_CONTROL_IDLE;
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

  if (!valid || now-window.start_ms > 2000U || (window.n && now-window.last_ms > 100U)) return -1;
  if (!fresh) return 0;
  window.last_ms = now;
  for (unsigned j = 0; j < 7; ++j) {
    if (k == TOOL_PAYLOAD && (sample.q[j] < ArmGravity_Lower()[j] ||
                              sample.q[j] > ArmGravity_Upper()[j])) return -1;
    if (!window.n) window.anchor[j] = sample.q[j];
    if (fabsf(sample.q[j] - window.anchor[j]) > .005f) return -1;
    window.previous_count[j] = counts[j];
    window.sum.q[j] += sample.q[j];
    window.sum.torque[j] += sample.torque[j];
  }
  if (++window.n < 12 || now-window.start_ms < 450U) return 0;
  *pose = (ToolSample){0};
  for (unsigned j=0; j<7; ++j) {
    pose->q[j]=window.sum.q[j]/window.n;
    pose->torque[j]=window.sum.torque[j]/window.n;
  }
  return 1;
}
/* Another TCP point or taught axis follows this one. */
static int more_to_record(ToolCalibrationKind k)
{
  if (k==TOOL_TCP) return !AppTool_TcpComplete();
  if (k==TOOL_ORIENTATION) return AppTool_Method()==TOOL_AXES_ZX && status(k)->poses<2;
  return 0;
}
static void finish_capture(ToolCalibrationKind k, AppToolState state)
{
  status(k)->state=state;
  window.n=0;
  if (!hold.guide) return;
  hold.guide=0;
  /* Hand-guide again to the next point, or to fix a refused one. */
  if ((state!=TOOL_RECORDED && state!=TOOL_VERIFIED) || more_to_record(k))
    AppLocalControl_Request(APP_LOCAL_TOOL_FREE);
}

void AppTool_CancelSample(ToolCalibrationKind k)
{
  if (run.phase) AppTool_AutoStop();
  AppToolStatus *s=status(k);
  if (s->state==TOOL_CAPTURING || s->state==TOOL_HOLDING) {
    s->state=TOOL_IDLE;
    window.n=0;
    hold.guide=0;
  }
}

/* From hand-guiding the arm is held first; the sample starts once it rests
 * in the IDLE hold (hold_tick). */
static void start_record(ToolCalibrationKind k, enum WindowUse use, unsigned index, unsigned slot)
{
  AppToolStatus *s=status(k);
  if (editing==TOOL_FLANGE_ID || run.phase) return;
  if (use==RECORD_POINT && index==s->poses && used>=TOOL_SAMPLE_CAPACITY) {
    s->state=TOOL_FULL; return;
  }
  for (unsigned i=0;i<TOOL_KIND_COUNT;++i) AppTool_CancelSample((ToolCalibrationKind)i);
  hold.use=use;
  hold.index=index;
  hold.slot=slot;
  hold.since=platform_now_ms();
  hold.guide=RobotController_OperationalStatus()==ROBOT_STATUS_GRAVITY_FREE;
  if (hold.guide) {
    AppLocalControl_Request(APP_LOCAL_STOP);
    s->state=TOOL_HOLDING;
    return;
  }
  window_begin(use,index,slot);
  s->state=TOOL_CAPTURING;
}
static void hold_tick(ToolCalibrationKind k)
{
  if (platform_now_ms()-hold.since>6000U) { finish_capture(k,TOOL_UNSTEADY); return; }
  if (RobotController_OperationalStatus()!=ROBOT_STATUS_IDLE_HOLD) return;
  int still=1;
  platform_enter_critical();
  for (unsigned j=0;j<7;++j) still&=fabsf(dm_motors[j].velocity)<=.04f;
  platform_exit_critical();
  if (!still) return;
  window_begin(hold.use,hold.index,hold.slot);
  status(k)->state=TOOL_CAPTURING;
}
void AppTool_RecordAt(ToolCalibrationKind k,unsigned row)
{
  AppToolStatus *s=status(k);
  unsigned index=row,slot=0;
  if (k==TOOL_TCP) {
    if (row>=AppTool_TcpGoal()) return;
    int found=AppTool_PosIndex(row);
    index=found<0?s->poses:(unsigned)found;
    slot=row;
  } else if (k==TOOL_ORIENTATION) {
    if (row>1 || AppTool_Method()==TOOL_AXES_FLANGE || (AppTool_Method()==TOOL_AXES_Z && row!=1)) return;
    slot=row;
    for(index=0;index<s->poses;++index) if(AppTool_Axis(index)==slot) break;
  } else if (index>s->poses) return;
  start_record(k,RECORD_POINT,index,slot);
}
void AppTool_StartSample(ToolCalibrationKind k)
{
  unsigned row=status(k)->poses;
  if (k==TOOL_TCP) {
    for(row=0;row<AppTool_TcpGoal();++row) if(AppTool_PosIndex(row)<0) break;
    if(row==AppTool_TcpGoal()) {status(k)->state=TOOL_TARGET_COUNT;return;}
  } else if(k==TOOL_ORIENTATION) row=AppTool_NextAxis();
  AppTool_RecordAt(k,row);
}
void AppTool_CheckTcp(void)
{
  if (status(TOOL_TCP)->preview && status(TOOL_TCP)->quality.valid)
    start_record(TOOL_TCP,CHECK_TCP,0,0);
}
void AppTool_SampleTick(ToolCalibrationKind k)
{
  auto_tick();
  AppToolStatus *s = status(k);
  if (s->state == TOOL_HOLDING) { hold_tick(k); return; }
  if (s->state != TOOL_CAPTURING) return;
  ToolSample pose;
  const int step = window_step(k, &pose);
  if (step < 0) { finish_capture(k, TOOL_UNSTEADY); return; }
  if (!step) return;
  const unsigned start=start_of(k),pos=start+window.index;
  if (k==TOOL_TCP) {
    ArmIkPose a,b;
    const float zero[3]={0};
    ArmIk_ToolPose(pose.q,zero,zero,&a,NULL,NULL);
    for(unsigned i=0;i<s->poses;++i) {
      if(window.use==RECORD_POINT && window.index==i) continue;
      ArmIk_ToolPose(points[start+i].q,zero,zero,&b,NULL,NULL);
      float trace=0;
      for(unsigned m=0;m<3;++m) for(unsigned n=0;n<3;++n) trace+=a.rotation[m][n]*b.rotation[m][n];
      if(trace>2.99878f) { finish_capture(k,TOOL_REPEAT);return; }
    }
    if(window.use==CHECK_TCP) {
      ArmIk_ToolPose(pose.q,s->proposed.tcp_m,zero,&a,NULL,NULL);
      float error2=0;
      for(unsigned j=0;j<3;++j) { float e=a.position[j]-s->quality.center[j];error2+=e*e; }
      s->validation_m=sqrtf(error2);
      s->verified=1;
      finish_capture(k,TOOL_VERIFIED);
      return;
    }
  }
  if (window.index==s->poses) {
    memmove(points+pos+1,points+pos,(used-pos)*sizeof(*points));
    memmove(point_errors+pos+1,point_errors+pos,(used-pos)*sizeof(*point_errors));
    ++s->poses; ++used;
  }
  pose.slot=(uint8_t)window.slot;
  points[pos]=pose;
  invalidate(k);
  finish_capture(k, TOOL_RECORDED);
}
void AppTool_Solve(ToolCalibrationKind k)
{
  AppToolStatus *s = status(k);
  if (run.phase) return;
  invalidate(k);
  s->proposed = AppTool_Draft()->profile;
  s->rms = 0;
  if (k==TOOL_TCP && s->poses!=AppTool_TcpGoal()) { s->state=TOOL_TARGET_COUNT; return; }
  ToolFitStatus fit=TOOL_NEED_POSES;
  if (k==TOOL_ORIENTATION) {
    const ToolSample *z=NULL,*x=NULL;
    for (unsigned i=0;i<s->poses;++i) {
      if (AppTool_Axis(i)) z=AppTool_Sample(k,i);
      else x=AppTool_Sample(k,i);
    }
    ToolAxesMethod method=AppTool_Method();
    if (method==TOOL_AXES_FLANGE) { memset(s->proposed.rpy_rad,0,sizeof(s->proposed.rpy_rad));fit=TOOL_OK; }
    else if (!z || (method==TOOL_AXES_ZX && !x)) { s->state=TOOL_TARGET_COUNT;return; }
    else fit=ToolCalibration_Orient(method==TOOL_AXES_ZX?x:NULL,z,&s->proposed,&s->rms);
  } else {
    const ToolSample *rows=AppTool_Sample(k,0);
    /* Measured unloaded torques replace the arm model only for every pose. */
    int paired=k==TOOL_PAYLOAD && s->poses;
    for(unsigned i=0;paired && i<s->poses;++i) paired=rows[i].paired;
    s->paired=(uint8_t)paired;
    fit=ToolCalibration_Estimate(k,rows,s->poses,paired,&s->proposed,&s->quality,point_errors+start_of(k));
    s->rms=s->quality.rms;
    if(k==TOOL_PAYLOAD && s->poses>=10) {
      const unsigned half=s->poses/2;
      s->split_valid=1;
      for(unsigned j=0;j<2;++j) {
        ArmToolProfile tmp=s->proposed;
        ToolFitReport part;
        if (ToolCalibration_Estimate(k,rows+(j?half:0),j?s->poses-half:half,paired,&tmp,&part,NULL)!=TOOL_OK)
          s->split_valid=0;
        s->half_mass[j]=tmp.mass_kg;
      }
    }
  }
  if (fit == TOOL_OK) { s->state = TOOL_FIT_READY; s->preview = 1; }
  else s->state = fit == TOOL_NEED_POSES ? TOOL_MORE : fit == TOOL_POSE_SPREAD ? TOOL_SPREAD : TOOL_RESIDUAL;
}
void AppTool_Reset(ToolCalibrationKind k)
{
  if (k==TOOL_PAYLOAD && run.phase) AppTool_AutoStop();
  AppToolStatus *s = status(k);
  drop_samples(k);
  *s=(AppToolStatus){.state=TOOL_RESET_READY,.preview=1,.proposed=AppTool_Draft()->profile};
  if (k==TOOL_TCP) memset(s->proposed.tcp_m,0,sizeof(s->proposed.tcp_m));
  else if (k==TOOL_ORIENTATION) memset(s->proposed.rpy_rad,0,sizeof(s->proposed.rpy_rad));
  else {
    s->proposed.mass_kg=0;
    memset(s->proposed.com_m,0,sizeof(s->proposed.com_m));
  }
}

void AppTool_Save(ToolCalibrationKind k)
{
  AppToolStatus *s=status(k);
  if (!s->preview || editing==TOOL_FLANGE_ID) return;
  ArmToolProfile *p=&sessions[editing].draft.profile;
  if (k==TOOL_PAYLOAD) {
    p->mass_kg=s->proposed.mass_kg;
    memcpy(p->com_m,s->proposed.com_m,sizeof(p->com_m));
  } else if(k==TOOL_TCP) memcpy(p->tcp_m,s->proposed.tcp_m,sizeof(p->tcp_m));
  else memcpy(p->rpy_rad,s->proposed.rpy_rad,sizeof(p->rpy_rad));
  s->state=TOOL_DRAFT_READY;
}

/* ---- Automatic payload identification ---------------------------------- */

/* Wrist offsets (J5, J6, J7) from the pattern centre: a serpentine over
 * J6 x J7 and one J5 pose.  With J1-J4 still, the shoulder and elbow torques
 * carry the mass and the wrist torques the centre of mass; with the firmware
 * model this conditions the fit at any start pose (checked before moving).
 * Only the wrist turning keeps the swept volume close to the tool. */
static const float wrist_pattern[TOOL_AUTO_POSES][3]={
  {0,0,0},{0,0,1.f},{0,.6f,1.f},{0,.6f,0},{0,.6f,-1.f},
  {0,0,-1.f},{0,-.6f,-1.f},{0,-.6f,0},{0,-.6f,1.f},{.5f,-.6f,1.f}
};
static const float wrist_span[3]={.5f,.6f,1.f};
/* An unknown tool must not swing into the forearm: |J6| stays below this. */
#define TOOL_AUTO_WRIST_BEND 1.4f
#define TOOL_AUTO_LIMIT_MARGIN .1f /* rad inside the wrist limits; J1-J4 0.02 */
#define TOOL_AUTO_SPREAD_MIN .05f  /* 5x the fit's own rejection (0.01) */
#define TOOL_AUTO_BASELINE_RAD .1f /* a baseline belongs to a start this close */
#define TOOL_AUTO_PAIR_RAD .017453293f /* paired poses agree within 1 deg */
/* J1-J4 stay where they are (off a joint stop by 0.02 rad, the limits of the
 * gravity model's samples); the wrist pattern is shifted inside its limits. */
static void plan(const float q0[7], float target[TOOL_AUTO_POSES][7])
{
  const float *lower=ArmGravity_Lower(), *upper=ArmGravity_Upper();
  float centre[7];
  for (unsigned j=0;j<7;++j) {
    const float margin=j<4 ? .02f : TOOL_AUTO_LIMIT_MARGIN+wrist_span[j-4];
    float lo=lower[j]+margin, hi=upper[j]-margin;
    if (j==5) { lo=fmaxf(lo,-TOOL_AUTO_WRIST_BEND+wrist_span[1]); hi=fminf(hi,TOOL_AUTO_WRIST_BEND-wrist_span[1]); }
    centre[j]=lo>hi ? .5f*(lo+hi) : fminf(fmaxf(q0[j],lo),hi);
  }
  for (unsigned i=0;i<TOOL_AUTO_POSES;++i)
    for (unsigned j=0;j<7;++j) target[i][j]=centre[j]+(j>=4 ? wrist_pattern[i][j-4] : 0.f);
}
static void measured(float q[7])
{
  platform_enter_critical();
  for (unsigned j=0;j<7;++j)
    q[j]=(dm_motors[j].position-dm_motor_runtime.zero_offset[j])*DM_MOTOR_DIRECTION(j);
  platform_exit_critical();
}
static int near_pose(const float a[7], const float b[7], float tolerance)
{
  for (unsigned j=0;j<7;++j) if (!(fabsf(a[j]-b[j])<=tolerance)) return 0;
  return 1;
}
/* An enabled, settled IDLE hold that no PC motion or local mode owns. */
static int auto_ready(float q[7])
{
  platform_enter_critical();
  const uint32_t now=platform_now_ms();
  int ok=dm_motor_runtime.zero_valid && dm_motor_runtime.control_enabled &&
         RobotController_OperationalStatus()==ROBOT_STATUS_IDLE_HOLD &&
         eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE && !AppSafety_Stopping() &&
         !AppGravity_Owned() && !AppMotion_Owned() && !AppSafety_TorqueLimitMask();
  for (unsigned j=0;j<7;++j) {
    q[j]=(dm_motors[j].position-dm_motor_runtime.zero_offset[j])*DM_MOTOR_DIRECTION(j);
    ok=ok && dm_motor_runtime.enabled[j] && dm_motors[j].state==1 && dm_motors[j].feedback_count &&
       (int32_t)(now-dm_motors[j].feedback_tick)<=30 && fabsf(dm_motors[j].velocity)<=.04f &&
       isfinite(q[j]);
  }
  platform_exit_critical();
  return ok;
}
int AppTool_BaselineReady(void)
{
  if (!baseline.valid) return 0;
  float q[7];
  measured(q);
  return near_pose(q,baseline.start,TOOL_AUTO_BASELINE_RAD);
}
int AppTool_AutoActive(void) { return run.phase!=AUTO_OFF; }
static int auto_move(const float target[7])
{
  AppMotion_FeedLocal();
  if (!AppLocalControl_RequestMove(target,TOOL_AUTO_SPEED_RAD_S)) return 0;
  AppLocalMoveReply reply;
  AppLocalControl_MoveReply(&reply);
  run.request=reply.requested;
  run.phase=AUTO_MOVE;
  run.since=platform_now_ms();
  return 1;
}
/* Every end holds the arm where it is (a controlled stop while moving); a
 * partial run is not a fit, its poses are dropped. */
static void auto_fail(ToolRunResult result, uint8_t detail)
{
  AppLocalControl_EndMoves();
  run.phase=AUTO_OFF;
  AppToolStatus *s=status(TOOL_PAYLOAD);
  if (!run.empty) drop_samples(TOOL_PAYLOAD);
  s->auto_result=(uint8_t)result;
  s->auto_detail=detail;
  s->state=TOOL_AUTO_STOPPED;
}
static void auto_finish(void)
{
  AppLocalControl_EndMoves();
  run.phase=AUTO_OFF;
  status(TOOL_PAYLOAD)->auto_result=TOOL_RUN_OK;
  if (!run.empty) { AppTool_Solve(TOOL_PAYLOAD); return; }
  memcpy(baseline.start,run.start,sizeof(baseline.start));
  memcpy(baseline.target,run.target,sizeof(baseline.target));
  baseline.valid=1;
  status(TOOL_PAYLOAD)->state=TOOL_BASELINE_READY;
}
static void auto_store(const ToolSample *pose)
{
  if (run.empty) { baseline.pose[run.pose]=*pose; return; }
  AppToolStatus *s=status(TOOL_PAYLOAD);
  ToolSample p=*pose;
  p.slot=run.pose;
  if (run.paired && near_pose(p.q,baseline.pose[run.pose].q,TOOL_AUTO_PAIR_RAD)) {
    memcpy(p.unloaded,baseline.pose[run.pose].torque,sizeof(p.unloaded));
    p.paired=1;
  }
  const unsigned pos=start_of(TOOL_PAYLOAD)+s->poses;
  memmove(points+pos+1,points+pos,(used-pos)*sizeof(*points));
  memmove(point_errors+pos+1,point_errors+pos,(used-pos)*sizeof(*point_errors));
  points[pos]=p;
  ++s->poses;
  ++used;
}
/* The session ended under the routine: a STOP (LCD, PC) or a failed move. */
static void auto_lost(const AppMotionLocalStatus *m)
{
  if (m->state==ARM_CANCELLED) auto_fail(TOOL_RUN_STOPPED,0);
  else auto_fail(TOOL_RUN_FAILED,m->state==ARM_FAILED ? (uint8_t)(0x40U | m->reason) : 0U);
}
static void auto_tick(void)
{
  if (!run.phase) return;
  AppMotion_FeedLocal();
  const uint32_t now=platform_now_ms();
  AppLocalMoveReply reply;
  AppMotionLocalStatus moving;
  AppLocalControl_MoveReply(&reply);
  AppMotion_LocalStatus(&moving);
  if (run.phase==AUTO_MOVE) {
    if (reply.processed!=run.request) {
      if (now-run.since>1000U) auto_fail(TOOL_RUN_REFUSED,INFRABOT_REPLY_BUSY);
      return;
    }
    if (reply.result) { auto_fail(TOOL_RUN_REFUSED,reply.result); return; }
    run.motion_id=reply.id;
    if (!moving.owned || moving.id!=reply.id || moving.state==ARM_FAILED) { auto_lost(&moving); return; }
    if (moving.state!=ARM_DONE) {
      if (now-run.since>45000U) auto_fail(TOOL_RUN_FAILED,0x40U|ARM_MOTION_TIMEOUT);
      return;
    }
    if (run.returning) { auto_finish(); return; }
    run.phase=AUTO_SAMPLE;
    run.attempts=0;
    run.retry_at=now;
    window_begin(AUTO_POINT,run.pose,0);
    return;
  }
  if (!moving.owned || moving.state!=ARM_DONE) { auto_lost(&moving); return; }
  if ((int32_t)(now-run.retry_at)<0) return;
  ToolSample pose;
  const int step=window_step(TOOL_PAYLOAD,&pose);
  if (step<0) {
    /* A swinging tool settles within a few seconds; one that keeps moving
     * (touching something, a cable pulling) ends the run. */
    if (++run.attempts>=12U) { auto_fail(TOOL_RUN_UNSTEADY,0); return; }
    run.retry_at=now+250U;
    window_begin(AUTO_POINT,run.pose,0);
    return;
  }
  if (!step) return;
  auto_store(&pose);
  status(TOOL_PAYLOAD)->auto_pose=++run.pose;
  if (run.pose>=TOOL_AUTO_POSES) run.returning=1;
  if (!auto_move(run.returning ? run.start : run.target[run.pose]))
    auto_fail(TOOL_RUN_REFUSED,INFRABOT_REPLY_BUSY);
}
int AppTool_AutoStart(int empty)
{
  AppToolStatus *s=status(TOOL_PAYLOAD);
  if (run.phase || editing==TOOL_FLANGE_ID) return 0;
  for (unsigned k=0;k<TOOL_KIND_COUNT;++k) AppTool_CancelSample((ToolCalibrationKind)k);
  float q0[7];
  if (!auto_ready(q0)) {
    s->state=TOOL_AUTO_REFUSED;
    return 0;
  }
  /* The unloaded run measures the bare arm: the model must not add a tool. */
  if (empty && library.active!=TOOL_FLANGE_ID) {
    s->auto_result=TOOL_RUN_TOOL_ACTIVE;
    s->state=TOOL_AUTO_REFUSED;
    return 0;
  }
  memset(&run,0,sizeof(run));
  run.empty=(uint8_t)(empty!=0);
  memcpy(run.start,q0,sizeof(run.start));
  if (!empty && baseline.valid && near_pose(q0,baseline.start,TOOL_AUTO_BASELINE_RAD)) {
    /* The same poses as the unloaded run, for one-to-one differences. */
    memcpy(run.target,baseline.target,sizeof(run.target));
    run.paired=1;
  } else plan(q0,run.target);
  if (ToolCalibration_PayloadSpread((const float (*)[7])run.target,TOOL_AUTO_POSES)<TOOL_AUTO_SPREAD_MIN) {
    s->auto_result=TOOL_RUN_POSE;
    s->state=TOOL_AUTO_REFUSED;
    return 0;
  }
  if (!empty) {
    if (used-s->poses+TOOL_AUTO_POSES>TOOL_SAMPLE_CAPACITY) { s->state=TOOL_FULL; return 0; }
    drop_samples(TOOL_PAYLOAD);
  } else baseline.valid=0;
  s->auto_pose=0;
  s->auto_result=TOOL_RUN_OK;
  s->auto_detail=0;
  s->state=TOOL_AUTO_RUNNING;
  if (!auto_move(run.target[0])) { auto_fail(TOOL_RUN_REFUSED,INFRABOT_REPLY_BUSY); return 0; }
  return 1;
}
void AppTool_AutoStop(void)
{
  if (run.phase) auto_fail(TOOL_RUN_STOPPED,0);
}
