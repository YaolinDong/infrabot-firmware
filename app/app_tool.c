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
#include "infrabot/protocol.h"
#include "dm_runtime.h"
#include "eth_state.h"
#include "platform.h"
#include "robot_controller.h"
#include <math.h>
#include <stdio.h>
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
/* Only the LCD task enters the solver. Do not put the QR workspace on its
 * stack along with the Jacobian, libm and preempted floating-point state. */
static ToolFitWorkspace fit_workspace;
static const ArmNamedTool flange={.name="Flange"};
static unsigned editing=TOOL_FLANGE_ID;
enum WindowUse { RECORD_POINT, CHECK_TCP, AUTO_POINT };

static ArmToolLibrary library=ARM_TOOL_LIBRARY_DEFAULT;
static volatile uint32_t frame_key;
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

/* Joint coordinates in radians. The first centre is the H7C MoveIt ready
 * pose, also used for entry and return. Both halves vary shoulder, elbow
 * and wrist. J1 rotates about gravity and stays fixed during acquisition. */
static const float payload_poses[TOOL_AUTO_POSES][7]={
  /* J1    J2    J3    J4    J5    J6    J7 */
  {0.f, .70f,   0.f, .80f,  0.f,  0.f,  0.f},
  {0.f,1.10f,  .40f,1.00f, .40f,-.55f,-.90f},
  {0.f, .35f, -.40f,1.20f, .40f,-.55f,-.90f},
  {0.f, .35f, -.40f,1.00f,-.40f,  0.f,  0.f},
  {0.f, .45f,   0.f, .55f, .40f, .55f, .90f},
  {0.f, .70f,   0.f, .80f, .40f, .55f, .90f},
  {0.f,1.10f,   0.f,1.20f,-.40f,  0.f, .90f},
  {0.f,1.10f,   0.f, .70f,  0.f, .55f,  0.f},
  {0.f, .35f,  .40f,1.20f,-.40f,  0.f,-.90f},
  {0.f,1.10f,   0.f, .80f,-.40f,-.55f,-.90f}
};
static const float home[7]={0};

static struct {
  ToolAutoPhase phase;
  uint8_t pose, attempts;
  uint8_t approach_issue, approach_joint;
  uint32_t wait_started, last_fast;
  float approach_q[7]; /* measured position at the start of the final leg */
  ToolSample increasing; /* private until the second approach succeeds */
  uint32_t request, motion_id, since, retry_at;
} run;
static void auto_tick(void);

void AppTool_Load(void)
{
  AppPersist_LoadTools(&library);
  queued=flush_failed=flush_tried=0;
  ToolProfile_Apply(&library.applied.profile);
  frame_key=infrabot_tool_frame_key(library.applied.profile.tcp_m,library.applied.profile.rpy_rad);
  (void)AppTool_Edit(library.active);
}

const ArmToolLibrary *AppTool_Library(void) { return &library; }
uint32_t AppTool_FrameKey(void) { return frame_key; }
void AppTool_Snapshot(ArmToolLibrary *out, uint8_t *pending, uint8_t *failed)
{
  platform_enter_critical();
  *out=library;
  *pending=queued!=0;
  *failed=queued!=0 && flush_failed;
  platform_exit_critical();
}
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
  return editing<TOOL_LIBRARY_SIZE && memcmp(AppTool_Draft(),&library.tools[editing],sizeof(ArmNamedTool));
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
/* Enqueue in the same critical section as the RAM update. Never write
 * flash or compute the wire CRC while interrupts are masked. */
static void queue_write(AppToolWrite op,unsigned id,const ArmNamedTool *tool)
{
  queue[queued].op=op;
  queue[queued].id=id;
  queue[queued].tool=*tool;
  ++queued;
  flush_tried=flush_failed=0;
}
static AppToolEdit flush_edit(void)
{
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
  const uint32_t key=infrabot_tool_frame_key(entry->profile.tcp_m,entry->profile.rpy_rad);
  platform_enter_critical();
  const int unused=profile_unused();
  if (unused) {
    library.active=id;
    library.applied=*entry;
    ToolProfile_Apply(&entry->profile);
    frame_key=key;
    queue_write(APP_TOOL_ACTIVATE,id,entry);
  }
  platform_exit_critical();
  return unused ? flush_edit() : TOOL_EDIT_BUSY;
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
  if (editing>=TOOL_LIBRARY_SIZE) return TOOL_EDIT_NAME;
  if (!AppTool_IsDirty()) return TOOL_EDIT_OK;
  if (queued==TOOL_WRITE_QUEUE) return TOOL_EDIT_UNSAVED;
  ArmNamedTool next=*AppTool_Draft();
  next.revision=library.tools[editing].revision+1;
  if (!next.revision) next.revision=1;
  platform_enter_critical();
  library.tools[editing]=next;
  sessions[editing].draft=next;
  if (library.count<=editing) library.count=editing+1;
  queue_write(APP_TOOL_STORE,editing,&next);
  platform_exit_critical();
  return flush_edit();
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
  if (editing>=TOOL_LIBRARY_SIZE) return TOOL_EDIT_NAME;
  unsigned id=editing;
  forget_session();
  return AppTool_Edit(library.tools[id].name[0]?id:TOOL_FLANGE_ID);
}
AppToolEdit AppTool_Remove(void)
{
  if (editing>=TOOL_LIBRARY_SIZE || editing==library.active) return TOOL_EDIT_BUSY;
  AppToolEdit code=TOOL_EDIT_OK;
  if (library.tools[editing].name[0]) {
    if (queued==TOOL_WRITE_QUEUE) return TOOL_EDIT_UNSAVED;
    const ArmNamedTool old=library.tools[editing];
    platform_enter_critical();
    memset(&library.tools[editing],0,sizeof(ArmNamedTool));
    queue_write(APP_TOOL_DELETE,editing,&old);
    platform_exit_critical();
    code=flush_edit();
  }
  forget_session();
  (void)AppTool_Edit(TOOL_FLANGE_ID);
  return code;
}
/* Do not silently replace a local draft, even if its page has been closed. */
int AppTool_RemoteConflict(unsigned id)
{
  if (id>=TOOL_LIBRARY_SIZE) return 0;
  const Session *s=&sessions[id];
  if (s->draft.name[0] && memcmp(&s->draft,&library.tools[id],sizeof(s->draft))) return 1;
  for (unsigned k=0;k<TOOL_KIND_COUNT;++k)
    if (s->status[k].preview && s->status[k].state!=TOOL_DRAFT_READY) return 1;
  return 0;
}

/* id == TOOL_LIBRARY_SIZE creates a new tool. A NULL profile removes a
 * saved tool. Check capacity and geometry before touching the local draft.
 * Restore the editor selection even on a duplicate name or flash fault. */
AppToolEdit AppTool_RemoteWrite(unsigned *id,const char *name,const ArmToolProfile *profile)
{
  const unsigned before=editing;
  const int create=*id==TOOL_LIBRARY_SIZE;
  if (*id>TOOL_LIBRARY_SIZE || run.phase || AppTool_RemoteConflict(*id)) return TOOL_EDIT_BUSY;
  if (queued==TOOL_WRITE_QUEUE) return TOOL_EDIT_UNSAVED;
  if (profile && !ToolProfile_Valid(profile)) return TOOL_EDIT_NAME;
  if (!create && !library.tools[*id].name[0]) return TOOL_EDIT_NAME;
  AppToolEdit result;
  if (create) {
    if (!profile) return TOOL_EDIT_NAME;
    result=AppTool_Name(name,1);
  } else {
    result=AppTool_Edit(*id);
    if (result==TOOL_EDIT_OK)
      result=profile ? AppTool_Name(name,0) : AppTool_Remove();
  }
  if (profile && result==TOOL_EDIT_OK) {
    *id=editing;
    (void)AppTool_Manual(profile);
    result=AppTool_Store();
  }
  editing=AppTool_Entry(before)?before:TOOL_FLANGE_ID;
  return result;
}

/* ---- Samples ----------------------------------------------------------- */

static void invalidate(ToolCalibrationKind k)
{
  AppToolStatus *s=status(k);
  s->preview=s->verified=s->split_valid=0;
  s->quality=(ToolFitReport){0};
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
/* A manual IDLE hold can retain the exact feed-forward present at STOP,
 * even after switching tools. Check the actual command, not the tool name.
 * Never change holding torque to make a manual sample eligible. */
static int bare_hold(const float command[7], const float ff[7])
{
  int zero=1;
  for (unsigned j=0;j<7;++j) if (ff[j]!=0.f) zero=0;
  if (zero) return 1;
  float bare[7];
  if (!ArmGravity_BareStatic(command,bare)) return 0;
  for (unsigned j=0;j<7;++j)
    if (!isfinite(ff[j]) || fabsf(ff[j]-bare[j])>.02f) return 0;
  return 1;
}
enum { WINDOW_LOADED_HOLD=-2 };
/* A negative result rejects this window, 0 continues collecting and 1
 * returns the average in *pose. */
static int window_step(ToolCalibrationKind k, ToolSample *pose)
{
  const int automatic=window.use==AUTO_POINT;
  const int manual_payload=k==TOOL_PAYLOAD && !automatic;
  float command[7],ff[7];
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
    if (manual_payload) {
      command[j]=(dm_motor_runtime.command_position[j]-dm_motor_runtime.zero_offset[j])*sign;
      ff[j]=dm_motor_runtime.stopped[j] ? 0.f : eth_udp_command.target_torque[j];
    }
    counts[j] = dm_motors[j].feedback_count;
    fresh &= counts[j] != window.previous_count[j];
    valid &= dm_motor_runtime.enabled[j] && dm_motors[j].state == 1 &&
             counts[j] && (int32_t)(now-dm_motors[j].feedback_tick) <= 30 &&
             fabsf(dm_motors[j].velocity) <= .04f && isfinite(sample.q[j]) &&
             isfinite(sample.torque[j]);
  }
  platform_exit_critical();

  if (!valid || now-window.start_ms > 2000U || (window.n && now-window.last_ms > 100U)) return -1;
  if (manual_payload && !bare_hold(command,ff)) return WINDOW_LOADED_HOLD;
  if (!fresh) return 0;
  /* The retry delay cannot count towards continuous time at rest. */
  if (automatic && !window.n) window.start_ms = now;
  window.last_ms = now;
  for (unsigned j = 0; j < 7; ++j) {
    if (k == TOOL_PAYLOAD && (sample.q[j] < ArmGravity_Lower()[j] ||
                              sample.q[j] > ArmGravity_Upper()[j])) return -1;
    if (automatic && fabsf(sample.q[j]-payload_poses[window.index][j])>.05f)
      return -1;
    if (!window.n) window.anchor[j] = sample.q[j];
    if (fabsf(sample.q[j] - window.anchor[j]) > .005f) return -1;
    window.previous_count[j] = counts[j];
    window.sum.q[j] += sample.q[j];
    window.sum.torque[j] += sample.torque[j];
  }
  const uint32_t required_ms = run.phase == TOOL_AUTO_HOLD ? TOOL_NEUTRAL_HOLD_MS : 450U;
  if (++window.n < 12 || now-window.start_ms < required_ms) return 0;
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
static int distinct_pose(const float first[7],const float second[7])
{
  ArmIkPose a,b;
  const float zero[3]={0};
  ArmIk_ToolPose(first,zero,zero,&a,NULL,NULL);
  ArmIk_ToolPose(second,zero,zero,&b,NULL,NULL);
  float trace=0;
  for (unsigned m=0;m<3;++m) for (unsigned n=0;n<3;++n) trace+=a.rotation[m][n]*b.rotation[m][n];
  return trace<=2.99878f;
}

void AppTool_SampleTick(ToolCalibrationKind k)
{
  auto_tick();
  AppToolStatus *s = status(k);
  if (s->state == TOOL_HOLDING) { hold_tick(k); return; }
  if (s->state != TOOL_CAPTURING) return;
  ToolSample pose;
  const int step = window_step(k, &pose);
  if (step==WINDOW_LOADED_HOLD) { finish_capture(k,TOOL_LOADED_HOLD); return; }
  if (step < 0) { finish_capture(k, TOOL_UNSTEADY); return; }
  if (!step) return;
  const unsigned start=start_of(k),pos=start+window.index;
  if (k==TOOL_TCP) {
    for(unsigned i=0;i<s->poses;++i) {
      if(window.use==RECORD_POINT && window.index==i) continue;
      if (!distinct_pose(pose.q,points[start+i].q)) { finish_capture(k,TOOL_REPEAT);return; }
    }
    if(window.use==CHECK_TCP) {
      ArmIkPose a;
      const float zero[3]={0};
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
  if (k==TOOL_PAYLOAD) {
    s->proposed.mass_kg=0.f;
    memset(s->proposed.com_m,0,sizeof(s->proposed.com_m));
  }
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
    fit=ToolCalibration_EstimateWithWorkspace(&fit_workspace,k,rows,s->poses,
                                              &s->proposed,&s->quality,point_errors+start_of(k));
    s->rms=s->quality.rms;
    if(fit==TOOL_OK && k==TOOL_PAYLOAD && s->poses>=10) {
      const unsigned half=s->poses/2;
      s->split_valid=1;
      for(unsigned j=0;j<2;++j) {
        ArmToolProfile tmp=s->proposed;
        ToolFitReport part;
        if (ToolCalibration_EstimateWithWorkspace(&fit_workspace,k,rows+(j?half:0),
                                                  j?s->poses-half:half,&tmp,&part,NULL)!=TOOL_OK)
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
  if (!s->preview || editing==TOOL_FLANGE_ID || (k==TOOL_PAYLOAD && s->quality.issues)) return;
  ArmToolProfile *p=&sessions[editing].draft.profile;
  if (k==TOOL_PAYLOAD) {
    p->mass_kg=s->proposed.mass_kg;
    memcpy(p->com_m,s->proposed.com_m,sizeof(p->com_m));
  } else if(k==TOOL_TCP) memcpy(p->tcp_m,s->proposed.tcp_m,sizeof(p->tcp_m));
  else memcpy(p->rpy_rad,s->proposed.rpy_rad,sizeof(p->rpy_rad));
  s->state=TOOL_DRAFT_READY;
}

/* ---- Automatic payload identification ---------------------------------- */

#define TOOL_AUTO_SPREAD_MIN .05f
static float approach_angle(unsigned pose, unsigned j, int side)
{
  return payload_poses[pose][j]+(j ? side*TOOL_APPROACH_RAD : 0.f);
}

/* Validate every waypoint before requesting any movement. Joint limits do
 * not account for the mounted tool, obstacles or the path from the start. */
static int plan(void)
{
  const float *lower=ArmGravity_Lower(), *upper=ArmGravity_Upper();
  for (unsigned j=0; j<7; ++j)
    if (!(lower[j]<=home[j] && home[j]<=upper[j])) return 0;
  for (unsigned i=0; i<TOOL_AUTO_POSES; ++i) {
    for (int side=-1;side<=1;++side) {
      for (unsigned j=0; j<7; ++j) {
        const float q=approach_angle(i,j,side);
        const float margin=j<4 ? .02f : .1f;
        if (!isfinite(q) || q<lower[j]+margin || q>upper[j]-margin ||
            (j==5 && fabsf(q)>1.4f)) return 0;
      }
    }
  }
  return ToolCalibration_PayloadSpreadWithWorkspace(&fit_workspace,payload_poses,TOOL_AUTO_POSES)>=TOOL_AUTO_SPREAD_MIN;
}

/* An enabled, settled IDLE hold that no PC motion or local mode owns. */
static int auto_ready(void)
{
  platform_enter_critical();
  const uint32_t now=platform_now_ms();
  int ok=dm_motor_runtime.zero_valid && dm_motor_runtime.control_enabled &&
         RobotController_OperationalStatus()==ROBOT_STATUS_IDLE_HOLD &&
         eth_udp_command.control_mode==DM_ETH_CONTROL_IDLE && !AppSafety_Stopping() &&
         !AppGravity_Owned() && !AppMotion_Owned() && !AppSafety_TorqueLimitMask();
  for (unsigned j=0;j<7;++j) {
    const float q=(dm_motors[j].position-dm_motor_runtime.zero_offset[j])*DM_MOTOR_DIRECTION(j);
    ok=ok && dm_motor_runtime.enabled[j] && dm_motors[j].state==1 && dm_motors[j].feedback_count &&
       (int32_t)(now-dm_motors[j].feedback_tick)<=30 && fabsf(dm_motors[j].velocity)<=.04f &&
       isfinite(q) && isfinite(dm_motors[j].torque) &&
       q>=ArmGravity_Lower()[j]-ARM_IK_SEED_MARGIN_RAD &&
       q<=ArmGravity_Upper()[j]+ARM_IK_SEED_MARGIN_RAD;
  }
  platform_exit_critical();
  return ok;
}
int AppTool_RemoteReady(void)
{
  if (run.phase || AppLocalControl_SetupPending() ||
      eth_maintenance.pending || eth_maintenance.waiting || eth_maintenance.profile_pending ||
      AppEnable_InProgress() || AppPersist_Busy() || AppSafety_Stopping() ||
      AppMotion_Owned() || AppGravity_Owned() ||
      eth_udp_command.control_mode!=DM_ETH_CONTROL_IDLE) return 0;
  for (unsigned k=0;k<TOOL_KIND_COUNT;++k) if (sampling(status(k))) return 0;
  return drives_off() || auto_ready();
}
int AppTool_AutoActive(void) { return run.phase!=TOOL_AUTO_IDLE; }
ToolAutoPhase AppTool_AutoPhase(void) { return run.phase; }

static int auto_move(ToolAutoPhase phase, const float target[7])
{
  const int final_leg=phase==TOOL_AUTO_INCREASING || phase==TOOL_AUTO_DECREASING;
  const float speed=final_leg ? TOOL_SAMPLE_SPEED_RAD_S : TOOL_TRANSIT_SPEED_RAD_S;
  AppMotion_FeedLocal();
  if (!AppLocalControl_RequestMove(target,speed,run.motion_id)) return 0;
  AppLocalMoveReply reply;
  AppLocalControl_MoveReply(&reply);
  run.request=reply.requested;
  run.phase=phase;
  run.approach_issue=run.approach_joint=0;
  run.since=platform_now_ms();
  return 1;
}
/* Every end holds the arm where it is (a controlled stop while moving); a
 * partial run is not a fit, its poses are dropped. */
static void auto_fail(ToolRunResult result, uint8_t detail)
{
  AppLocalControl_EndMoves();
  AppToolStatus *s=status(TOOL_PAYLOAD);
  s->auto_failed_phase=(uint8_t)run.phase;
  run.phase=TOOL_AUTO_IDLE;
  drop_samples(TOOL_PAYLOAD);
  s->auto_result=(uint8_t)result;
  s->auto_detail=detail;
  s->state=TOOL_AUTO_STOPPED;
  printf("PAYLOAD stopped done=%u phase=%u result=%u detail=%u joint=%u\r\n",
         s->auto_pose,s->auto_failed_phase,s->auto_result,s->auto_detail,s->auto_joint);
}
static void auto_finish(void)
{
  AppLocalControl_EndMoves();
  run.phase=TOOL_AUTO_IDLE;
  AppToolStatus *s=status(TOOL_PAYLOAD);
  s->auto_result=TOOL_RUN_OK;
  AppTool_Solve(TOOL_PAYLOAD);
  const ToolFitReport *q=&s->quality;
  printf("PAYLOAD fit=%s poses=%u rms_mNm=%ld issues=%u rms_joint=%u joint_mNm=%ld "
         "omitted_joint=%u shift_g=%ld\r\n",s->preview?"OK":"REJECT",s->poses,
         lroundf(s->rms*1000),q->issues,q->rms_joint+1U,lroundf(q->joint_rms*1000),
         q->omitted_joint+1U,lroundf(q->mass_shift_kg*1000));
}
static void auto_store(const ToolSample *pose)
{
  AppToolStatus *s=status(TOOL_PAYLOAD);
  ToolSample p=*pose;
  p.slot=run.pose;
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
static void auto_next(ToolAutoPhase phase,const float q[7])
{
  if (!auto_move(phase,q)) auto_fail(TOOL_RUN_REFUSED,INFRABOT_REPLY_BUSY);
}

/* The tool stays mounted for both directions. The transfer ends at this
 * offset, then the slow final leg goes to the same centre on both passes. */
static void auto_offset(ToolAutoPhase phase)
{
  float q[7];
  for (unsigned j=0;j<7;++j) q[j]=approach_angle(run.pose,j,phase==TOOL_AUTO_BELOW ? -1 : 1);
  auto_next(phase,q);
}

/* A latched DONE does not prove the arm is still at the offset when the
 * 30 Hz tool task wakes. Capture the actual start of each final leg.
 * A hard fault on any joint takes priority over a brief speed excursion. */
static uint8_t approach_snapshot(uint8_t *joint, float *speed)
{
  const int side=run.phase==TOOL_AUTO_BELOW ? -1 : 1;
  uint8_t issue=0;
  *joint=0;
  *speed=0.f;
  platform_enter_critical();
  const uint32_t now=platform_now_ms();
  if (!dm_motor_runtime.zero_valid || AppSafety_Braking() || AppSafety_TorqueLimitMask() ||
      eth_udp_command.control_mode!=DM_ETH_CONTROL_NRT_JOINT) {
    platform_exit_critical();
    return TOOL_SETTLE_CONTROL;
  }
  for (unsigned j=0;j<7;++j) {
    run.approach_q[j]=(dm_motors[j].position-dm_motor_runtime.zero_offset[j])*DM_MOTOR_DIRECTION(j);
    const float dq=fabsf(dm_motors[j].velocity);
    if (!dm_motor_runtime.enabled[j] || dm_motors[j].state!=1)
      issue=TOOL_SETTLE_DRIVE;
    else if (!dm_motors[j].feedback_count || (int32_t)(now-dm_motors[j].feedback_tick)>30)
      issue=TOOL_SETTLE_STALE;
    else if (!isfinite(run.approach_q[j]) || !isfinite(dq) || !isfinite(dm_motors[j].torque))
      issue=TOOL_SETTLE_INVALID;
    else if (fabsf(run.approach_q[j]-approach_angle(run.pose,j,side))>APP_LOCAL_MOVE_POSITION_RAD)
      issue=TOOL_SETTLE_POSITION;
    else if (dq>APP_LOCAL_MOVE_VELOCITY_RAD_S && dq>*speed)
      issue=TOOL_SETTLE_SPEED;
    else continue;
    *joint=(uint8_t)(j+1);
    if (issue!=TOOL_SETTLE_SPEED) break;
    *speed=dq;
  }
  platform_exit_critical();
  return issue;
}

/* Keep the same commanded offset, never send a second move to it. A
 * transient speed miss must be followed by the full original dwell.
 * The control task covers the intervals between UI observations. */
static int approach_ready(uint32_t now,uint8_t settling_mask)
{
  uint8_t joint;
  float speed;
  const uint8_t issue=approach_snapshot(&joint,&speed);
  if (issue && issue!=TOOL_SETTLE_SPEED) {
    status(TOOL_PAYLOAD)->auto_joint=joint;
    auto_fail(TOOL_RUN_UNSTEADY,issue);
    return 0;
  }
  if (issue || settling_mask) {
    if (!joint) {
      for (unsigned i=0;i<7;++i)
        if (settling_mask & (1U<<i)) { joint=(uint8_t)(i+1); break; }
    }
    if (!run.approach_issue) {
      run.wait_started=run.last_fast=now;
      if (issue)
        printf("PAYLOAD wait pose=%u phase=%u joint=%u speed_mrad_s=%ld\r\n",
               run.pose+1U,(unsigned)run.phase,joint,lroundf(speed*1000.f));
      else
        printf("PAYLOAD wait pose=%u phase=%u joint=%u unsettled_mask=0x%02X\r\n",
               run.pose+1U,(unsigned)run.phase,joint,settling_mask);
    }
    if (issue) run.last_fast=now;
    if (issue || joint!=run.approach_joint)
      run.approach_issue=issue ? issue : TOOL_SETTLE_DWELL;
    run.approach_joint=joint;
  }
  if (!run.approach_issue) return 1;
  if (now-run.wait_started>=TOOL_APPROACH_RESAMPLE_MS) {
    status(TOOL_PAYLOAD)->auto_joint=run.approach_joint;
    auto_fail(TOOL_RUN_UNSTEADY,run.approach_issue);
    return 0;
  }
  if (issue || settling_mask || now-run.last_fast<APP_LOCAL_MOVE_DWELL_MS) return 0;
  printf("PAYLOAD settled pose=%u phase=%u wait_ms=%lu\r\n",run.pose+1U,(unsigned)run.phase,
         (unsigned long)(now-run.wait_started));
  return 1;
}

static void auto_arrived(uint32_t now,uint8_t settling_mask)
{
  switch (run.phase) {
    case TOOL_AUTO_APPROACH:
      auto_offset(TOOL_AUTO_BELOW);
      return;
    case TOOL_AUTO_BELOW:
    case TOOL_AUTO_ABOVE:
      if (!approach_ready(now,settling_mask)) return;
      auto_next(run.phase==TOOL_AUTO_BELOW ? TOOL_AUTO_INCREASING : TOOL_AUTO_DECREASING,
                payload_poses[run.pose]);
      return;
    case TOOL_AUTO_INCREASING: run.phase=TOOL_AUTO_SAMPLE_UP; break;
    case TOOL_AUTO_DECREASING: run.phase=TOOL_AUTO_SAMPLE_DOWN; break;
    case TOOL_AUTO_RETURN: run.phase=TOOL_AUTO_HOLD; break;
    case TOOL_AUTO_HOME: auto_finish(); return;
    default: auto_fail(TOOL_RUN_FAILED,0); return;
  }
  run.attempts=0;
  run.retry_at=now;
  /* The neutral dwell after all pairs uses centre 0, never centre 10. */
  window_begin(AUTO_POINT,run.phase==TOOL_AUTO_HOLD ? 0 : run.pose,0);
}

/* The MCU log retains both raw window means, including refused pairs.
 * Emit one short integer-only line per window from the LCD task. */
static void log_side(const ToolSample *p,int increasing)
{
  long q[7],tau[7];
  for (unsigned j=0;j<7;++j) {
    q[j]=lroundf(p->q[j]*1.e6f);
    tau[j]=lroundf(p->torque[j]*1.e6f);
  }
  printf("PAYLOAD pose=%u side=%s q_urad=%ld,%ld,%ld,%ld,%ld,%ld,%ld "
         "tau_uNm=%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n",run.pose+1U,increasing?"up":"down",
         q[0],q[1],q[2],q[3],q[4],q[5],q[6],tau[0],tau[1],tau[2],tau[3],tau[4],tau[5],tau[6]);
}

static void auto_sample(ToolSample *pose)
{
  const int increasing=run.phase==TOOL_AUTO_SAMPLE_UP;
  log_side(pose,increasing);
  for (unsigned j=0;j<7;++j) {
    const float travel=pose->q[j]-run.approach_q[j];
    if ((j && (increasing ? travel : -travel)<.02f) ||
        (!increasing && fabsf(pose->q[j]-run.increasing.q[j])>TOOL_PAIR_TOLERANCE_RAD)) {
      printf("PAYLOAD pair rejected pose=%u side=%s joint=%u travel_mrad=%ld gap_mrad=%ld\r\n",
             run.pose+1U,increasing?"up":"down",j+1U,lroundf(travel*1000.f),
             increasing ? 0L : lroundf(fabsf(pose->q[j]-run.increasing.q[j])*1000.f));
      auto_fail(TOOL_RUN_PAIR,(uint8_t)(j+1));
      return;
    }
  }
  if (increasing) {
    run.increasing=*pose;
    auto_offset(TOOL_AUTO_ABOVE);
    return;
  }
  /* Give each direction equal weight even if its steady window had more
   * feedback frames. Keep one editable row per completed pair. */
  for (unsigned j=0;j<7;++j) {
    pose->q[j]=.5f*(run.increasing.q[j]+pose->q[j]);
    pose->torque[j]=.5f*(run.increasing.torque[j]+pose->torque[j]);
  }
  auto_store(pose);
  status(TOOL_PAYLOAD)->auto_pose=++run.pose;
  if (run.pose==TOOL_AUTO_POSES) auto_next(TOOL_AUTO_RETURN,payload_poses[0]);
  else auto_offset(TOOL_AUTO_BELOW);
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
  if (run.phase!=TOOL_AUTO_SAMPLE_UP && run.phase!=TOOL_AUTO_SAMPLE_DOWN && run.phase!=TOOL_AUTO_HOLD) {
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
    auto_arrived(now,moving.settling_mask);
    return;
  }
  if (!moving.owned || moving.id!=run.motion_id || moving.state!=ARM_DONE) { auto_lost(&moving); return; }
  if ((int32_t)(now-run.retry_at)<0) return;
  ToolSample pose;
  const int step=window_step(TOOL_PAYLOAD,&pose);
  if (step<0) {
    /* A swinging tool settles within a few seconds; one that keeps moving
     * (touching something, a cable pulling) ends the run. */
    if (++run.attempts>=12U) { auto_fail(TOOL_RUN_UNSTEADY,TOOL_SETTLE_WINDOW); return; }
    run.retry_at=now+250U;
    window_begin(AUTO_POINT,window.index,0);
    return;
  }
  if (!step) return;
  if (run.phase==TOOL_AUTO_HOLD) {
    /* This extra settled window belongs only to the return, not the fit. */
    auto_next(TOOL_AUTO_HOME,home);
    return;
  }
  auto_sample(&pose);
}
int AppTool_AutoStart(void)
{
  AppToolStatus *s=status(TOOL_PAYLOAD);
  if (run.phase || editing==TOOL_FLANGE_ID) return 0;
  for (unsigned k=0;k<TOOL_KIND_COUNT;++k) AppTool_CancelSample((ToolCalibrationKind)k);
  s->auto_result=TOOL_RUN_OK;
  s->auto_detail=0;
  s->auto_failed_phase=s->auto_joint=0;
  if (!auto_ready()) {
    s->state=TOOL_AUTO_REFUSED;
    return 0;
  }
  if (used-s->poses+TOOL_AUTO_POSES>TOOL_SAMPLE_CAPACITY) { s->state=TOOL_FULL; return 0; }
  memset(&run,0,sizeof(run));
  if (!plan()) {
    s->auto_result=TOOL_RUN_POSE;
    s->state=TOOL_AUTO_REFUSED;
    return 0;
  }
  if (!auto_move(TOOL_AUTO_APPROACH,payload_poses[0])) {
    s->auto_result=TOOL_RUN_REFUSED;
    s->auto_detail=INFRABOT_REPLY_BUSY;
    s->state=TOOL_AUTO_REFUSED;
    return 0;
  }
  drop_samples(TOOL_PAYLOAD);
  s->auto_pose=0;
  s->state=TOOL_AUTO_RUNNING;
  return 1;
}
void AppTool_AutoStop(void)
{
  if (run.phase) auto_fail(TOOL_RUN_STOPPED,0);
}
