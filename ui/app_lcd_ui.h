/* SPDX-License-Identifier: Apache-2.0 */
/* Copyright (c) 2026 Yaolin Dong */
#ifndef APP_LCD_UI_H
#define APP_LCD_UI_H

#include "FreeRTOS.h"

/* Low-priority owner of the tool library and calibration solver. Runs
 * without display or touch I/O when the panel is disabled or unavailable. */
BaseType_t AppLcdUi_CreateTask(void);

#endif /* APP_LCD_UI_H */
