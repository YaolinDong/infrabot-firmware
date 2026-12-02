/* SPDX-License-Identifier: Apache-2.0 */
/* Shared LCD settings workflow. Values are integers in display units;
 * the embedded printf configuration does not require floating-point IO. */
static const char *const tool_state_text[] = {
  [TOOL_IDLE] = "Ready", [TOOL_CAPTURING] = "Sampling...",
  [TOOL_RECORDED] = "Pose recorded", [TOOL_FIT_READY] = "Preview: review before saving",
  [TOOL_RESET_READY] = "Preview: reset to bare flange",
  [TOOL_SAVED] = "Saved", [TOOL_UNSTEADY] = "Need fresh, stationary IDLE hold",
  [TOOL_FULL] = "Pose list full", [TOOL_MORE] = "Record at least five poses",
  [TOOL_SPREAD] = "Change wrist orientation", [TOOL_RESIDUAL] = "Fit rejected: check samples",
  [TOOL_DISABLE_FIRST] = "Support arm and disable drives to save",
  [TOOL_SAVE_ERROR] = "Flash save failed"
};

static void ToolPage_Row(unsigned y, const char *label, uint16_t color)
{
  SmallUi_Label((AppLcd_PhysicalWidth()-480U)/2U+8U, y, label, color, UI_BG);
}

static void ToolPage_Profile(const char *label, unsigned y, const ArmToolProfile *p)
{
  const int payload = tool_kind == TOOL_PAYLOAD;
  const float *v = payload ? p->com_m : p->tcp_m;
  char line[96];
  if (payload)
    snprintf(line, sizeof(line), "%s  %ld g   CoM mm: %ld %ld %ld", TR(label),
             lroundf(p->mass_kg*1000), lroundf(v[0]*1000), lroundf(v[1]*1000), lroundf(v[2]*1000));
  else
    snprintf(line, sizeof(line), "%s  TCP mm: %ld %ld %ld", TR(label),
             lroundf(v[0]*1000), lroundf(v[1]*1000), lroundf(v[2]*1000));
  ToolPage_Row(y, line, UI_TEXT);
}

static void SmallUi_PaintToolButton(unsigned x, unsigned y, unsigned width, const char *label, uint16_t color)
{
  SmallUi_RoundRect(x, y, width, 40, 6, color);
  SmallUi_Center(x, y+12, width, label, UI_TEXT, color);
}

static void ToolPage_Frame(uint8_t was_touched)
{
  const unsigned left = (AppLcd_PhysicalWidth()-480U)/2U;
  const unsigned bottom = AppLcd_PhysicalHeight()-46U;
  const AppToolStatus *s = AppTool_Status(tool_kind);
  const AppToolState before = s->state;
  const char *const buttons[] = {"Record", "Solve", "Reset", "Save"};
  if (ui_touch.touched && !was_touched && ui_touch.x >= left && ui_touch.x < left+480U) {
    const unsigned x = ui_touch.x-left;
    if (ui_touch.y < 40U && x < 74U) {
      AppTool_CancelSample(tool_kind);
      tool_open = 0;
      return;
    }
    if (ui_touch.y < 40U && x >= 400U) {
      AppTool_CancelSample(tool_kind);
      AppLocalControl_Request(APP_LOCAL_STOP);
    }
    if (ui_touch.y >= bottom && s->state != TOOL_CAPTURING) {
      switch (x / 120U) {
        case 0: AppTool_StartSample(tool_kind); break;
        case 1: AppTool_Solve(tool_kind); break;
        case 2: AppTool_Reset(tool_kind); break;
        case 3: AppTool_Save(tool_kind); break;
      }
    }
  }
  AppTool_SampleTick(tool_kind);
  if (!tool_redraw && s->state == before) return;
  tool_redraw = 0;
  AppLcd_FillRect(0, 0, AppLcd_PhysicalWidth(), AppLcd_PhysicalHeight(), UI_BG);
  SmallUi_PaintToolButton(left, 0, 72, "<", UI_BUTTON);
  SmallUi_PaintToolButton(left+400, 0, 80, TR("STOP"), S_STOP);
  SmallUi_Label(left+88, 12, TR(tool_kind == TOOL_TCP ? "TCP calibration" : "Payload ID"), UI_HEADER, UI_BG);
  ToolPage_Row(49, TR(tool_kind == TOOL_TCP ? "Touch one fixed point from different angles"
                                            : "Hold still, tool clear, no external force"), UI_DIM);
  char line[80];
  snprintf(line, sizeof(line), "%s  %u/%u", TR("Poses"), s->poses, TOOL_MAX_POSES);
  ToolPage_Row(76, line, UI_TEXT);
  ToolPage_Profile("Active", 101, AppTool_Active());
  if (s->preview) ToolPage_Profile("Preview", 126, &s->proposed);
  if (s->state == TOOL_FIT_READY || s->state == TOOL_RESIDUAL || (s->preview && s->rms > 0.f)) {
    if (tool_kind == TOOL_TCP) {
      const long tenths_mm = lroundf(s->rms*10000);
      snprintf(line, sizeof(line), "RMS: %ld.%ld mm", tenths_mm/10, tenths_mm%10);
    } else snprintf(line, sizeof(line), "RMS: %ld mNm", lroundf(s->rms*1000));
    ToolPage_Row(151, line, UI_TEXT);
  }
  ToolPage_Row(186, TR(tool_state_text[s->state]), UI_YELLOW);
  for (unsigned i = 0; i < 4; ++i)
    SmallUi_PaintToolButton(left+i*120, bottom, 116, TR(buttons[i]), i==3 && s->preview ? UI_BUTTON_GO : UI_BUTTON);
}
