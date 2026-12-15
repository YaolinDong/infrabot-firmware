/* SPDX-License-Identifier: Apache-2.0 */
#include "app_tool_info.h"
#include "app_tool.h"
#include <string.h>

_Static_assert(TOOL_NAME_BYTES == INFRABOT_TOOL_NAME_BYTES &&
               TOOL_LIBRARY_SIZE == INFRABOT_TOOL_SLOTS &&
               TOOL_FLANGE_ID == INFRABOT_TOOL_FLANGE, "tool library wire limits");

static void encode(InfrabotToolRecord *out, const ArmNamedTool *tool)
{
  /* No data after the name terminator, including after a shorter rename. */
  for (unsigned i=0; i+1<sizeof(out->name) && tool->name[i]; ++i) out->name[i]=tool->name[i];
  out->revision=tool->revision;
  out->mass_kg=tool->profile.mass_kg;
  memcpy(out->com_m,tool->profile.com_m,sizeof(out->com_m));
  memcpy(out->tcp_m,tool->profile.tcp_m,sizeof(out->tcp_m));
  memcpy(out->rpy_rad,tool->profile.rpy_rad,sizeof(out->rpy_rad));
}

uint16_t AppToolInfo_Reply(const InfrabotToolRequest *request, InfrabotToolReply *reply)
{
  if (request->magic!=INFRABOT_MAGIC_TOOL_REQUEST || request->version!=INFRABOT_TOOL_V1 ||
      request->reserved || request->crc32!=infrabot_crc32(request,offsetof(InfrabotToolRequest,crc32)))
    return 0U;
  AppToolInfo_Snapshot(reply);
  reply->request_id=request->request_id;
  reply->crc32=infrabot_crc32(reply,offsetof(InfrabotToolReply,crc32));
  return sizeof(*reply);
}

void AppToolInfo_Snapshot(InfrabotToolReply *reply)
{
  ArmToolLibrary snapshot;
  uint8_t pending,failed;
  AppTool_Snapshot(&snapshot,&pending,&failed);
  memset(reply,0,sizeof(*reply));
  reply->magic=INFRABOT_MAGIC_TOOL_REPLY;
  reply->version=INFRABOT_TOOL_V1;
  reply->active_id=(uint8_t)snapshot.active;
  reply->flags=(pending ? INFRABOT_TOOL_PENDING : 0U) | (failed ? INFRABOT_TOOL_FLASH_FAILED : 0U);
  const ArmToolProfile *profile=&snapshot.applied.profile;
  reply->frame_key=infrabot_tool_frame_key(profile->tcp_m,profile->rpy_rad);
  encode(&reply->applied,&snapshot.applied);
  for (unsigned i=0;i<TOOL_LIBRARY_SIZE;++i)
    if (snapshot.tools[i].name[0]) encode(&reply->saved[i],&snapshot.tools[i]);
}
