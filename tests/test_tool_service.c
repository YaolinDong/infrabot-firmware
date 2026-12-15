/* SPDX-License-Identifier: Apache-2.0 */
#include "tool_fixture.h"
#include "app_tool_service.h"

static uint32_t request_id;
static InfrabotToolReply library(void)
{
  InfrabotToolReply r;
  AppToolInfo_Snapshot(&r);
  return r;
}
static InfrabotToolCommand command(uint8_t op, unsigned id)
{
  const InfrabotToolReply lib = library();
  InfrabotToolCommand q = {.magic = INFRABOT_MAGIC_TOOL_COMMAND,
                           .version = INFRABOT_TOOL_V1,
                           .op = op,
                           .request_id = ++request_id,
                           .library_key = infrabot_tool_library_key(&lib),
                           .id = (uint8_t)id};
  if (op == INFRABOT_TOOL_UPDATE) q.record = lib.saved[id];
  return q;
}
static InfrabotToolResult exchange(InfrabotToolCommand q, unsigned port, int can_edit)
{
  q.crc32 = infrabot_crc32(&q, sizeof(q) - 4);
  InfrabotToolResult r;
  assert(AppToolService_Handle(&q, 123, port, can_edit, &r) == sizeof(r));
  assert(r.magic == INFRABOT_MAGIC_TOOL_RESULT && r.version == 1 && r.op == q.op);
  assert(r.request_id == q.request_id && r.serial == q.serial && r.crc32 == infrabot_crc32(&r, sizeof(r) - 4));
  assert(!q.ticket || r.ticket == q.ticket);
  return r;
}
static InfrabotToolResult send(InfrabotToolCommand q)
{
  return exchange(q, 42, 1);
}
static void prepare(InfrabotToolCommand *q)
{
  const InfrabotToolResult r = send(*q);
  assert(r.status == INFRABOT_TOOL_PREPARED && r.ticket && send(*q).ticket == r.ticket);
  q->ticket = r.ticket;
  q->serial = 1;
}
static void submit(InfrabotToolCommand *q)
{
  prepare(q);
  assert(send(*q).status == INFRABOT_TOOL_RUNNING && AppToolService_Busy());
}
static InfrabotToolResult execute(InfrabotToolCommand q, int busy)
{
  submit(&q);
  feedback_frame();
  AppToolService_Tick(busy);
  assert(!AppToolService_Busy());
  ++q.serial;
  return send(q);
}
static void write_tests(void)
{
  InfrabotToolCommand q = command(INFRABOT_TOOL_ADD, 8);
  strcpy(q.record.name, "Gripper");
  q.record.mass_kg = .61f;
  q.record.tcp_m[2] = .117f;
  q.record.rpy_rad[2] = .5f;
  InfrabotToolResult r;
  assert(!AppToolService_Handle(&q, 123, 42, 1, &r)); /* CRC */
  assert(exchange(q, 42, 0).status == INFRABOT_TOOL_BUSY);
  assert(execute(q, 1).status == INFRABOT_TOOL_BUSY); /* LCD owns the editor */
  q.request_id = ++request_id;
  prepare(&q);
  assert(!writes && !AppToolService_Busy());
  assert(exchange(q, 55, 1).status == INFRABOT_TOOL_EXPIRED);
  InfrabotToolCommand bad = q;
  bad.record.mass_kg += 1;
  assert(send(bad).status == INFRABOT_TOOL_EXPIRED);
  clock_ms += 501;
  assert(send(q).status == INFRABOT_TOOL_EXPIRED && !writes);
  q.request_id = ++request_id;
  q.ticket = q.serial = 0;
  prepare(&q);
  AppToolService_Abort();
  assert(send(q).status == INFRABOT_TOOL_EXPIRED);
  q.request_id = ++request_id;
  q.ticket = q.serial = 0;
  submit(&q);
  assert(send(q).status == INFRABOT_TOOL_RUNNING);
  assert(send(command(INFRABOT_TOOL_SWITCH, 8)).status == INFRABOT_TOOL_BUSY);
  AppToolService_Tick(0);
  r = send(q);
  assert(!r.status && r.id == 0 && r.record.revision == 1 && r.record.mass_kg == .61f);
  assert(writes == 1 && send(q).record.revision == 1 && writes == 1);
  assert(library().active_id == 8);
  bad = command(INFRABOT_TOOL_ADD, 8);
  bad.record = q.record;
  assert(execute(bad, 0).status == INFRABOT_TOOL_INVALID);
  bad = command(INFRABOT_TOOL_UPDATE, 0);
  bad.record.mass_kg = NAN;
  assert(execute(bad, 0).status == INFRABOT_TOOL_INVALID && writes == 1);
  bad = command(INFRABOT_TOOL_UPDATE, 0);
  bad.record.revision = 2;
  assert(execute(bad, 0).status == INFRABOT_TOOL_CHANGED && writes == 1);
  q = command(INFRABOT_TOOL_SWITCH, 0);
  assert(!execute(q, 0).status && library().active_id == 0 && writes == 2);
  assert(execute(command(INFRABOT_TOOL_REMOVE, 0), 0).status == INFRABOT_TOOL_BUSY);
  assert(execute(command(INFRABOT_TOOL_REMOVE, 8), 0).status == INFRABOT_TOOL_INVALID);
  q = command(INFRABOT_TOOL_UPDATE, 0);
  q.record.mass_kg = .63f;
  strcpy(q.record.name, "Test");
  bad = command(INFRABOT_TOOL_SWITCH, 8);
  can_write = 0;
  r = execute(q, 0);
  assert(!r.status && r.flags == (INFRABOT_TOOL_PENDING | INFRABOT_TOOL_FLASH_FAILED));
  assert(library().applied.mass_kg == .61f && library().saved[0].revision == 2);
  assert(execute(bad, 0).status == INFRABOT_TOOL_CHANGED);
  can_write = 1;
  enabled = 1;
  publish_arm();
  assert(!AppTool_Flush());
  r = execute(command(INFRABOT_TOOL_SWITCH, 0), 0);
  assert(!r.status && r.flags == INFRABOT_TOOL_PENDING && !strcmp(r.record.name, "Test"));
  assert(r.record.mass_kg == .63f && r.record.revision == 2 && writes == 2);
  assert(AppTool_Edit(0) == TOOL_EDIT_OK && AppTool_Name("LCD", 0) == TOOL_EDIT_OK);
  assert(execute(command(INFRABOT_TOOL_UPDATE, 0), 0).status == INFRABOT_TOOL_DRAFT);
  assert(AppTool_IsDirty() && !strcmp(AppTool_Draft()->name, "LCD"));
  assert(AppTool_Discard() == TOOL_EDIT_OK);
  enabled = 0;
  publish_arm();
  assert(AppTool_Flush() && writes == 4 && !library().flags);
}


/* Old clients can still generate perfectly valid CRCs. Reject every retired
 * command before reserving a ticket, both at rest and while enabled. */
static void unsupported_operations(void)
{
  const unsigned before=writes;
  const ArmToolLibrary saved=*AppTool_Library();
  for (unsigned op=0;op<=255;++op) {
    if (op>=INFRABOT_TOOL_ADD && op<=INFRABOT_TOOL_SWITCH) continue;
    InfrabotToolCommand q=command(op,0);
    if (op==7) q.reserved[1]=0x80; /* legacy motion confirmation at byte 26 */
    if (op==6) q.reserved[0]=4;    /* legacy point count at byte 25 */
    InfrabotToolResult r=send(q);
    assert(r.status==INFRABOT_TOOL_INVALID && !r.ticket && !AppToolService_Busy());
    q.ticket=123;
    q.serial=1;
    assert(send(q).status==INFRABOT_TOOL_INVALID);
    AppToolService_Tick(0);
  }
  InfrabotToolCommand q=command(INFRABOT_TOOL_SWITCH,8);
  q.reserved_data[335]=1;
  assert(send(q).status==INFRABOT_TOOL_INVALID);
  q.reserved_data[335]=0;
  q.reserved[1]=0x80;
  assert(send(q).status==INFRABOT_TOOL_INVALID);
  assert(!AppToolService_Busy() && writes==before && !move_count && !AppTool_AutoActive());
  for (unsigned i=0;i<APP_LOCAL_ACTIONS;++i) assert(!local_requests[i]);
  assert(!memcmp(AppTool_Library(),&saved,sizeof(saved)));
}
static void cancellation_tests(void)
{
  InfrabotToolCommand q=command(INFRABOT_TOOL_SWITCH,8);
  prepare(&q);
  AppToolService_Tick(1);
  assert(send(q).status==INFRABOT_TOOL_EXPIRED);
  q=command(INFRABOT_TOOL_SWITCH,8);
  submit(&q);
  q.cancel=1;
  assert(send(q).status==INFRABOT_TOOL_STOPPED);
  AppToolService_Tick(0);
  assert(send(q).status==INFRABOT_TOOL_STOPPED);
  q=command(INFRABOT_TOOL_SWITCH,8);
  submit(&q);
  for (unsigned i=0;i<3;++i) {
    clock_ms+=200;
    ++q.serial;
    assert(send(q).status==INFRABOT_TOOL_RUNNING);
  }
  AppToolService_Tick(0);
  assert(send(q).status==INFRABOT_TOOL_EXPIRED);
  assert(library().active_id==0 && writes==4);
}
int main(void)
{
  AppTool_Load();
  assert(!AppToolService_Online());
  AppToolService_Tick(0);
  assert(AppToolService_Online());
  clock_ms+=INFRABOT_TOOL_LEASE_MS+1;
  assert(!AppToolService_Online());
  AppToolService_Tick(0);
  assert(AppToolService_Online());
  enabled=0;
  dm_motor_runtime.zero_valid=1;
  memcpy(arm_q,pivot_q[0],sizeof(arm_q));
  publish_arm();
  unsupported_operations();
  write_tests();
  cancellation_tests();
  enabled=1;
  publish_arm();
  unsupported_operations();
  mode_status=ROBOT_STATUS_GRAVITY_FREE;
  assert(execute(command(INFRABOT_TOOL_SWITCH,8),0).status==INFRABOT_TOOL_NOT_READY);
  mode_status=ROBOT_STATUS_IDLE_HOLD;
  enabled=0;
  publish_arm();
  assert(!execute(command(INFRABOT_TOOL_SWITCH, 8), 0).status);
  assert(!execute(command(INFRABOT_TOOL_REMOVE, 0), 0).status && !library().saved[0].name[0]);
  assert(writes==6 && !move_count);
  puts("Tool service: edits only, old opcodes rejected, ownership, expiry, flash and drafts OK");
}
