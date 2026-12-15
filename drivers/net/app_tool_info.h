/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include "infrabot/protocol.h"

/* Read-only DMTQ. Never claims an endpoint, applies a draft or flushes flash. */
uint16_t AppToolInfo_Reply(const InfrabotToolRequest *request, InfrabotToolReply *reply);
/* Same encoding for a local compare-and-swap. No checksum or request id. */
void AppToolInfo_Snapshot(InfrabotToolReply *reply);
