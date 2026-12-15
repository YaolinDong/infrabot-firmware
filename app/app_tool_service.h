/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include "infrabot/protocol.h"

/* Ethernet task. Validate and publish one edit. Never write flash
 * on this stack. The endpoint and transaction ticket also own its polls. */
uint16_t AppToolService_Handle(const InfrabotToolCommand *request, uint32_t ip, uint16_t port, int may_write,
                               InfrabotToolResult *reply);
int AppToolService_Busy(void);
int AppToolService_Online(void); /* LCD or headless worker has ticked recently */
void AppToolService_Abort(void); /* STOP and DISABLE invalidate even an offer */

/* Tool task, once per frame. A local editor or modal dialog takes priority. */
void AppToolService_Tick(int local_busy);
