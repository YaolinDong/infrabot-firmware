/* SPDX-License-Identifier: Apache-2.0 */
#include "app_tool_service.h"
#include "app_tool.h"
#include "app_tool_info.h"
#include "platform.h"
#include <string.h>

/* Ethernet (higher priority) prepares and queues a single immutable request.
 * The tool task owns WORKING until it publishes the result. A repeated poll
 * cannot start the operation again, even after a lost final acknowledgement. */
enum Stage { EMPTY, OFFER, QUEUED, WORKING, DONE };
static struct {
  volatile enum Stage stage;
  uint32_t ip, ticket, serial, last_ms, queued_ms;
  uint16_t port;
  volatile uint8_t cancel;
  InfrabotToolCommand command;
  InfrabotToolResult result;
} job;
static uint32_t ticket_sequence;
static volatile uint32_t worker_ms;
static volatile uint8_t worker_started;
static InfrabotToolReply snapshot;
static InfrabotToolResult result; /* tool task only */

int AppToolService_Busy(void)
{
  return job.stage == QUEUED || job.stage == WORKING;
}
int AppToolService_Online(void)
{
  return worker_started && (uint32_t)(platform_now_ms() - worker_ms) <= INFRABOT_TOOL_LEASE_MS;
}
void AppToolService_Abort(void)
{
  platform_enter_critical();
  if (job.stage == OFFER)
    job.stage = EMPTY;
  else if (AppToolService_Busy())
    job.cancel = 1;
  platform_exit_critical();
}
static int expired(uint32_t now)
{
  return (uint32_t)(now - job.last_ms) > INFRABOT_TOOL_LEASE_MS;
}
static int same_body(const InfrabotToolCommand *q)
{
  const size_t start = offsetof(InfrabotToolCommand, library_key);
  return q->op == job.command.op && !memcmp((const uint8_t *)q + start, (const uint8_t *)&job.command + start,
                                            offsetof(InfrabotToolCommand, crc32) - start);
}

static uint8_t accept(const InfrabotToolCommand *q, uint32_t ip, uint16_t port, int allowed,
                      InfrabotToolResult *r)
{
  /* Reject retired opcodes before allocating a ticket or claiming any resource. */
  static const uint8_t zero[sizeof(q->reserved_data)] = {0};
  if (q->op < INFRABOT_TOOL_ADD || q->op > INFRABOT_TOOL_SWITCH ||
      q->cancel > 1 || !q->request_id || (q->ticket == 0) != (q->serial == 0) ||
      (q->cancel && !q->ticket) || memcmp(q->reserved, zero, sizeof(q->reserved)) ||
      memcmp(q->reserved_data, zero, sizeof(q->reserved_data)))
    return INFRABOT_TOOL_INVALID;
  const uint32_t now = platform_now_ms();
  const int same =
      job.stage != EMPTY && job.ip == ip && job.port == port && job.command.request_id == q->request_id;
  if (!q->ticket) {
    if (!allowed) return INFRABOT_TOOL_BUSY;
    if (same) {
      if (!same_body(q) || job.stage != OFFER || expired(now)) return INFRABOT_TOOL_EXPIRED;
    } else {
      if (AppToolService_Busy() || (job.stage == OFFER && !expired(now))) return INFRABOT_TOOL_BUSY;
      job.command = *q;
      job.ip = ip;
      job.port = port;
      job.serial = 0;
      job.cancel = 0;
      job.last_ms = now;
      /* Short-lived freshness challenge, not a credential. */
      if (!ticket_sequence) ticket_sequence = (uint32_t)platform_now_us();
      if (!++ticket_sequence) ++ticket_sequence;
      job.ticket = ticket_sequence;
      job.stage = OFFER;
    }
    r->ticket = job.ticket;
    return INFRABOT_TOOL_PREPARED;
  }
  if (!same || q->ticket != job.ticket || !same_body(q)) return INFRABOT_TOOL_EXPIRED;
  if (job.stage == DONE) {
    *r = job.result;
    return r->status;
  }
  if (q->cancel || !allowed || expired(now)) {
    AppToolService_Abort();
    return q->cancel ? INFRABOT_TOOL_STOPPED : INFRABOT_TOOL_EXPIRED;
  }
  if (job.cancel) return INFRABOT_TOOL_STOPPED;
  if (q->serial == job.serial + 1U) {
    job.serial = q->serial;
    job.last_ms = now;
    if (job.stage == OFFER) {
      job.queued_ms = now;
      job.result = (InfrabotToolResult){0};
      job.stage = QUEUED;
    }
  } else if (q->serial != job.serial)
    return INFRABOT_TOOL_EXPIRED;
  return INFRABOT_TOOL_RUNNING;
}

uint16_t AppToolService_Handle(const InfrabotToolCommand *q, uint32_t ip, uint16_t port, int may_write,
                               InfrabotToolResult *r)
{
  if (q->magic != INFRABOT_MAGIC_TOOL_COMMAND || q->version != INFRABOT_TOOL_V1 ||
      q->crc32 != infrabot_crc32(q, offsetof(InfrabotToolCommand, crc32)))
    return 0;
  memset(r, 0, sizeof(*r));
  r->status = accept(q, ip, port, may_write, r);
  /* A cached final result replaces the whole response body. Bind it to
   * this poll after the copy, including its ticket and serial. */
  if (q->ticket) r->ticket = q->ticket;
  r->magic = INFRABOT_MAGIC_TOOL_RESULT;
  r->version = INFRABOT_TOOL_V1;
  r->op = q->op;
  r->request_id = q->request_id;
  r->serial = q->serial;
  r->crc32 = infrabot_crc32(r, offsetof(InfrabotToolResult, crc32));
  return sizeof(*r);
}

static uint8_t edit(const InfrabotToolCommand *q)
{
  unsigned id = q->id;
  const int create = q->op == INFRABOT_TOOL_ADD;
  const int use = q->op == INFRABOT_TOOL_SWITCH;
  const int remove = q->op == INFRABOT_TOOL_REMOVE;
  if (id > TOOL_FLANGE_ID || (create && id != TOOL_FLANGE_ID) || (!use && !create && id == TOOL_FLANGE_ID))
    return INFRABOT_TOOL_INVALID;
  if (!create && id != TOOL_FLANGE_ID && !snapshot.saved[id].name[0]) return INFRABOT_TOOL_CHANGED;
  if (AppTool_RemoteConflict(id)) return INFRABOT_TOOL_DRAFT;
  if (remove && snapshot.active_id == id) return INFRABOT_TOOL_BUSY;
  AppToolEdit rc;
  if (use)
    rc = AppTool_Use(id);
  else if (remove)
    rc = AppTool_RemoteWrite(&id, NULL, NULL);
  else {
    const InfrabotToolRecord *p = &q->record;
    if (p->revision != (create ? 0 : snapshot.saved[id].revision)) return INFRABOT_TOOL_CHANGED;
    if (!ToolName_Valid(p->name)) return INFRABOT_TOOL_INVALID;
    ArmToolProfile profile = {.mass_kg = p->mass_kg};
    memcpy(profile.com_m, p->com_m, sizeof(p->com_m));
    memcpy(profile.tcp_m, p->tcp_m, sizeof(p->tcp_m));
    memcpy(profile.rpy_rad, p->rpy_rad, sizeof(p->rpy_rad));
    rc = AppTool_RemoteWrite(&id, p->name, &profile);
  }
  switch (rc) {
  case TOOL_EDIT_BUSY: return INFRABOT_TOOL_BUSY;
  case TOOL_EDIT_NAME: return INFRABOT_TOOL_INVALID;
  case TOOL_EDIT_FULL: return INFRABOT_TOOL_FULL;
  case TOOL_EDIT_UNSAVED: return INFRABOT_TOOL_UNSAVED;
  case TOOL_EDIT_OK:
  case TOOL_EDIT_FLASH: break; /* change is already in RAM */
  default: return INFRABOT_TOOL_FAILED;
  }
  AppToolInfo_Snapshot(&snapshot);
  result.flags = snapshot.flags;
  result.id = remove ? snapshot.active_id : (uint8_t)id;
  result.record = remove || use ? snapshot.applied : snapshot.saved[id];
  return INFRABOT_TOOL_OK;
}

static uint8_t apply_edit(const InfrabotToolCommand *q)
{
  if (!AppTool_RemoteReady()) return INFRABOT_TOOL_NOT_READY;
  AppToolInfo_Snapshot(&snapshot);
  if (infrabot_tool_library_key(&snapshot) != q->library_key) return INFRABOT_TOOL_CHANGED;
  if (job.cancel || expired(platform_now_ms())) return INFRABOT_TOOL_STOPPED;
  return edit(q);
}

void AppToolService_Tick(int local_busy)
{
  const uint32_t now = platform_now_ms();
  worker_ms = now;
  worker_started = 1;
  if (local_busy && job.stage == OFFER) AppToolService_Abort();
  if (job.stage != QUEUED) return;
  job.stage = WORKING;
  result = (InfrabotToolResult){0};
  if (job.cancel) result.status = INFRABOT_TOOL_STOPPED;
  else if (expired(now) || (uint32_t)(now - job.queued_ms) > INFRABOT_TOOL_LEASE_MS)
    result.status = INFRABOT_TOOL_EXPIRED;
  else if (local_busy) result.status = INFRABOT_TOOL_BUSY;
  else result.status = apply_edit(&job.command);

  /* Keep the complete reply for a lost acknowledgement. An edit that
   * already reached RAM must not be repeated after a late STOP. */
  platform_enter_critical();
  job.result = result;
  job.stage = DONE;
  platform_exit_critical();
}
