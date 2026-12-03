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

/* The motion row stays above the original four calibration buttons on both
 * panels. Use the same 4 px gaps in hit testing and painting. */
static const char *ToolPage_Hint(uint8_t mode, uint8_t pending, const AppLocalControlStatus *local)
{
  if (pending) return "Waiting for controller";
  if (tool_guide_requested && local->action == APP_LOCAL_TOOL_FREE && local->result)
    return AppLocalControl_Message(local);
  switch (mode) {
    case ROBOT_STATUS_DISABLED:
    case ROBOT_STATUS_PROFILE_REQUIRED: return "Enable J1-J7 with MIT on the Arm page";
    case ROBOT_STATUS_GRAVITY_FREE: {
      AppGravityStatus gravity;
      AppGravity_Status(&gravity);
      return gravity.entry_permille < 1000U ? "Support tool; wait for hand-guide ramp" :
                                              "Support tool while moving; tap Hold here at the pose";
    }
    case ROBOT_STATUS_RECOVERY:
    case ROBOT_STATUS_STOPPING: return "Keep supporting tool until IDLE HOLD";
    case ROBOT_STATUS_IDLE_HOLD:
      return tool_kind == TOOL_TCP ? "Record at the fixed point; support tool before guiding" :
                                     "Record hands off; support tool before guiding";
    default: return "Check arm mode; STOP returns a moving arm to hold";
  }
}

static void ToolPage_Frame(uint8_t was_touched)
{
  const unsigned left = (AppLcd_PhysicalWidth()-480U)/2U;
  const unsigned bottom = AppLcd_PhysicalHeight()-46U;
  const unsigned motion_y = bottom-44U;
  const AppToolStatus *s = AppTool_Status(tool_kind);
  const AppToolState before = s->state;
  const uint8_t mode = RobotController_OperationalStatus();
  AppLocalControlStatus local;
  AppLocalControl_Status(&local);
  const uint16_t guide_bit = 1U << APP_LOCAL_TOOL_FREE;
  uint8_t pending = (local.pending_actions & (guide_bit | (1U << APP_LOCAL_STOP))) != 0;
  const uint8_t idle = mode == ROBOT_STATUS_IDLE_HOLD;
  const uint8_t can_hold = mode == ROBOT_STATUS_GRAVITY_FREE || mode == ROBOT_STATUS_GRAVITY_LOCK ||
                           mode == ROBOT_STATUS_JOINT_IMPEDANCE || mode == ROBOT_STATUS_CARTESIAN_IMPEDANCE ||
                           mode == ROBOT_STATUS_JOINT_ADMITTANCE || mode == ROBOT_STATUS_CARTESIAN_ADMITTANCE;
  const char *const buttons[] = {"Record", "Solve", "Reset", "Save"};

  if (ui_touch.touched && !was_touched && ui_touch.x >= left && ui_touch.x < left+480U) {
    const unsigned x = ui_touch.x-left, y = ui_touch.y;
    if (y < 40U && x < 72U) {
      AppTool_CancelSample(tool_kind);
      if (tool_guide_requested && (mode == ROBOT_STATUS_GRAVITY_FREE || (local.pending_actions & guide_bit)))
        AppLocalControl_Request(APP_LOCAL_STOP);
      tool_open = 0;
      return;
    }
    if (y < 40U && x >= 400U) {
      AppTool_CancelSample(tool_kind);
      AppLocalControl_Request(APP_LOCAL_STOP);
      tool_guide_requested = 0;
      pending = 1;
    } else if (y >= motion_y && y < motion_y+40U) {
      if (x < 236U && idle && !pending && before != TOOL_CAPTURING) {
        AppLocalControl_Request(APP_LOCAL_TOOL_FREE);
        tool_guide_requested = pending = 1;
      } else if (x >= 240U && x < 476U && (can_hold || (local.pending_actions & guide_bit))) {
        AppTool_CancelSample(tool_kind);
        AppLocalControl_Request(APP_LOCAL_STOP);
        tool_guide_requested = 0;
        pending = 1;
      }
    } else if (y >= bottom && y < bottom+40U && x%120U < 116U && before != TOOL_CAPTURING) {
      switch (x / 120U) {
        case 0: if (idle && !pending) AppTool_StartSample(tool_kind); break;
        case 1: AppTool_Solve(tool_kind); break;
        case 2: AppTool_Reset(tool_kind); break;
        case 3: AppTool_Save(tool_kind); break;
      }
    }
  }
  AppTool_SampleTick(tool_kind);
  const char *hint = ToolPage_Hint(mode, pending, &local);
  static const char *last_hint;
  static uint8_t displayed_mode;
  if (!tool_redraw && s->state == before && displayed_mode == mode && last_hint == hint) return;
  displayed_mode = mode;
  last_hint = hint;
  tool_redraw = 0;
  AppLcd_FillRect(0, 0, AppLcd_PhysicalWidth(), AppLcd_PhysicalHeight(), UI_BG);
  SmallUi_PaintToolButton(left, 0, 72, "<", UI_BUTTON);
  SmallUi_PaintToolButton(left+400, 0, 80, TR("STOP"), S_STOP);
  SmallUi_Label(left+88, 12, TR(tool_kind == TOOL_TCP ? "TCP calibration" : "Payload ID"), UI_HEADER, UI_BG);
  ToolPage_Row(44, TR(hint), UI_DIM);
  char line[80];
  snprintf(line, sizeof(line), "%s  %u/%u     %s", TR("Poses"), s->poses, TOOL_MAX_POSES,
           TR(SmallUi_StateName(mode)));
  ToolPage_Row(64, line, UI_HEADER);
  ToolPage_Profile("Active", 85, AppTool_Active());
  if (s->preview) ToolPage_Profile("Preview", 106, &s->proposed);
  if (s->state == TOOL_FIT_READY || s->state == TOOL_RESIDUAL || (s->preview && s->rms > 0.f)) {
    if (tool_kind == TOOL_TCP) {
      const long tenths_mm = lroundf(s->rms*10000);
      snprintf(line, sizeof(line), "RMS: %ld.%ld mm", tenths_mm/10, tenths_mm%10);
    } else snprintf(line, sizeof(line), "RMS: %ld mNm", lroundf(s->rms*1000));
    ToolPage_Row(128, line, UI_TEXT);
  }
  ToolPage_Row(153, TR(tool_state_text[s->state]), UI_YELLOW);
  const int can_record = idle && !pending && s->state != TOOL_CAPTURING;
  SmallUi_PaintToolButton(left, motion_y, 236, TR("Hand-guide"), can_record ? UI_BUTTON : UI_TAB);
  SmallUi_PaintToolButton(left+240, motion_y, 236, TR("Hold here"), can_hold ? UI_BUTTON_GO : UI_TAB);
  for (unsigned i = 0; i < 4; ++i) {
    uint16_t color = i == 3 && s->preview ? UI_BUTTON_GO : UI_BUTTON;
    if (s->state == TOOL_CAPTURING || (i == 0 && !can_record)) color = UI_TAB;
    SmallUi_PaintToolButton(left+i*120, bottom, 116, TR(buttons[i]), color);
  }
}
