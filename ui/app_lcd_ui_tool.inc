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
  [TOOL_SAVE_ERROR] = "Flash save failed", [TOOL_TARGET_COUNT]="Check the selected point count",
  [TOOL_REPEAT]="Wrist angle repeated; change approach",
  [TOOL_VERIFIED]="Independent check complete", [TOOL_DRAFT_READY]="Result copied to draft",
  [TOOL_HOLDING]="Holding the arm, then sampling",
  [TOOL_AUTO_RUNNING]="Automatic motion",
  [TOOL_AUTO_STOPPED]="Stopped: the arm holds where it is",
  [TOOL_AUTO_REFUSED]="Start from a still IDLE hold",
  [TOOL_LOADED_HOLD]="Extra feed-forward. Use automatic ID"
};

/* One layout grid. On the 5in panel the content fills the area below the
 * standard navigation bar. Always map both edges for drawing and hit tests. */
static unsigned ToolX(unsigned x) { return UI_SMALL ? x : 10U + x*780U/480U; }
static unsigned ToolY(unsigned y) {
  return UI_SMALL ? y : UI_PAGE_Y + y*(AppLcd_PhysicalHeight()-UI_PAGE_Y)/272U;
}
#define T_BG     (UI_SMALL ? S_BG : UI_BG)
#define T_CARD   (UI_SMALL ? S_CARD : UI_BG)
#define T_TEXT   (UI_SMALL ? S_TEXT : UI_TEXT)
#define T_DIM    (UI_SMALL ? S_DIM : UI_DIM)
#define T_BLUE   S_START
#define T_BUTTON (UI_SMALL ? S_BUTTON : UI_BUTTON)
#define T_GO     (UI_SMALL ? S_GO : UI_BUTTON_GO)
#define T_STOP   (UI_SMALL ? S_STOP : APP_LCD_RGB565(150U,20U,20U))
#define T_LINE   (UI_SMALL ? S_LINE : UI_LINE)
#define T_TAB    (UI_SMALL ? S_BAR : UI_TAB)
#define T_ACTIVE S_SELECT
#define T_BOTTOM 230U

typedef struct { unsigned x,y; int paint,press; } ToolWidgets;

static int ToolHit(ToolWidgets w,unsigned x,unsigned y,unsigned width,unsigned height)
{
  return w.press && w.x>=ToolX(x) && w.x<ToolX(x+width) && w.y>=ToolY(y) && w.y<ToolY(y+height);
}
static void ToolBox(unsigned x,unsigned y,unsigned width,unsigned height,uint16_t bg)
{
  const unsigned left=ToolX(x),top=ToolY(y);
  const unsigned wide=ToolX(x+width)-left,high=ToolY(y+height)-top;
  if(UI_SMALL) SmallUi_RoundRect(left,top,wide,high,6U,bg);
  else AppLcd_FillRect(left,top,wide,high,bg);
}
static void ToolCard(unsigned y,unsigned height)
{
  if(UI_SMALL) SmallUi_Card(4,y,472,height,NULL);
  else {
    ToolBox(4,y,472,1,UI_LINE);
    ToolBox(4,y+height-1,472,1,UI_LINE);
  }
}
/* UTF-8 on the small screen, native 24 px Latin text on the large screen.
 * Even a long user-supplied name must stay inside its own column. */
static void ToolText(unsigned x,unsigned y,unsigned width,const char *text,uint16_t fg,uint16_t bg)
{
  const unsigned limit=ToolX(x+width);
  unsigned px=ToolX(x),py=ToolY(y);
  const unsigned size=UI_SMALL?16U:24U;
  for(uint16_t code; (code=AppLcdZh_Next(&text))!=0U;) {
    const unsigned cw=AppLcdZh_Width(code)*size/2U;
    if(px+cw>limit) {++small_text_cut;break;}
    if(UI_SMALL) SmallUi_Glyph(px,py,code,fg,bg);
    else AppLcd_DrawChar(px,py,(char)code,size,fg,bg);
    px+=cw;
  }
}
static void ToolLine(unsigned y,const char *line,uint16_t fg)
{
  ToolText(12,y,456,line,fg,T_CARD);
}
static void ToolCenter(unsigned x,unsigned y,unsigned width,const char *text,uint16_t fg,uint16_t bg)
{
  unsigned n=SmallUi_Width(text);
  unsigned offset=width>n?(width-n)/2U:0;
  ToolText(x+offset,y,width-offset,text,fg,bg);
}
static int ToolAction(ToolWidgets w,unsigned x,unsigned y,unsigned width,unsigned height,
                      const char *label,int enabled,uint16_t color)
{
  if(w.paint) {
    const uint16_t bg=enabled?color:T_TAB;
    ToolBox(x,y,width,height,bg);
    ToolCenter(x,y+(height-16U)/2U,width,label,enabled?T_TEXT:T_DIM,bg);
  }
  return enabled && ToolHit(w,x,y,width,height);
}
static int ToolButton(ToolWidgets w,unsigned x,unsigned y,unsigned width,unsigned height,
                      const char *label,int enabled)
{
  return ToolAction(w,x,y,width,height,label,enabled,T_BUTTON);
}
static void ToolPage_Title(char *title,size_t size)
{
  const char *label;
  switch(tool_page) {
    case TOOL_VIEW_PICK: label=TR("Preview tool");break;
    case TOOL_MANAGER: label=tool_intent==TOOL_KIND_COUNT ? TR("Tool library") : TR("Choose tool");break;
    case TOOL_KEYBOARD: label=tool_creating==2?TR("Duplicate"):tool_creating?TR("New tool"):TR("Rename");break;
    case TOOL_DETAIL: label=TR("Tool profile");break;
    case TOOL_DELETE: label=TR("Confirm delete");break;
    case TOOL_DISCARD: label=TR("Discard");break;
    default: {
      const char *name=AppTool_Draft()->name;
      if(tool_page==TOOL_MANUAL) label=TR("Manual input");
      else label=tool_kind==TOOL_PAYLOAD ? TR("Payload ID") :
                 tool_kind==TOOL_ORIENTATION ? TR("TCP axes") : TR("TCP calibration");
      if(UI_SMALL && SmallUi_Width(label)+24U+SmallUi_Width(name)>S_STATE_X-S_TITLE_X-4U)
        label=tool_page==TOOL_MANUAL?TR("Edit"):tool_kind==TOOL_PAYLOAD?TR("Load"):
              tool_kind==TOOL_ORIENTATION?TR("Axes"):"TCP";
      snprintf(title,size,"%s / %s",label,name);
      return;
    }
  }
  snprintf(title,size,"%s",label);
}
static void ToolPage_Header(void)
{
  static char previous[72];
  char title[72];
  ToolPage_Title(title,sizeof(title));
  if(!tool_redraw && !strcmp(previous,title)) return;
  strcpy(previous,title);
  if(UI_SMALL) {
    small_ui.count=0;
    small_ui.pressed=UINT8_MAX;
    ui_slots[SS_STATE].valid=0;
    SmallUi_DrawTopStatic(title);
  } else {
    AppLcd_FillRect(0,0,AppLcd_PhysicalWidth(),ToolY(S_TOP_H+1U),UI_BG);
    ui_slots[UI_SLOT_STATUS].valid=0;
    for(uint8_t i=0;i<UI_BUTTON_COUNT;++i)
      if(ui_buttons[i].page==UI_PAGE_COUNT) AppLcdUi_DrawButton(i,0);
    AppLcd_FillRect(0,UI_NAV_H,AppLcd_PhysicalWidth(),1,UI_LINE);
    ToolWidgets paint={.paint=1};
    ToolButton(paint,4,4,52,27,"< Back",1);
    ToolText(64,10,332,title,UI_HEADER,UI_BG);
    ToolAction(paint,400,4,76,27,"STOP",1,T_STOP);
  }
}
/* The health indicator must update even when the tool form is unchanged. */
static void ToolPage_LiveBar(uint8_t heartbeat)
{
  if(UI_SMALL) {
    AppTasksStatusSnapshot stat;
    InfrabotSafetyStatus stop={0};
    AppTasks_GetStatusSnapshot(&stat);
    taskENTER_CRITICAL();
    AppSafety_Report(&stop);
    taskEXIT_CRITICAL();
    SmallUi_DrawTopLive(&stat,stop.stop_reason,heartbeat);
  } else {
    static uint8_t lastbeat,lastmode;
    const uint8_t mode=RobotController_OperationalStatus();
    if(!ui_slots[UI_SLOT_STATUS].valid || heartbeat!=lastbeat || mode!=lastmode) {
      AppLcdUi_DrawNav(heartbeat);
      lastbeat=heartbeat;lastmode=mode;
    }
  }
}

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
             tool_kind == TOOL_PAYLOAD ? "Support tool while moving; tap Hold here at the pose" :
                                         "At the pose, tap the row: it holds and records";
    }
    case ROBOT_STATUS_RECOVERY:
    case ROBOT_STATUS_STOPPING: return "Keep supporting tool until IDLE HOLD";
    case ROBOT_STATUS_IDLE_HOLD:
      if (tool_kind==TOOL_ORIENTATION) {
        if (AppTool_Status(tool_kind)->poses==2 ||
            (AppTool_Method()==TOOL_AXES_Z && AppTool_Status(tool_kind)->poses && AppTool_Axis(0)))
          return "Required axes recorded";
        return AppTool_NextAxis() ? "Align tool +Z with base +Z, then record" :
                                    "Align tool +X with base +X, then record";
      }
      return tool_kind == TOOL_TCP ? "Hand-guide the tip onto one fixed point, tap the row" :
                                     "Record hands off; support tool before guiding";
    default: return "Check arm mode; STOP returns a moving arm to hold";
  }
}
static const char *ToolEditMessage(void)
{
  switch (tool_edit) {
    case TOOL_EDIT_BUSY: return "Stop motion: change tools in IDLE HOLD or disabled";
    case TOOL_EDIT_NAME: return "Use a unique name, 1 to 13 characters";
    case TOOL_EDIT_FULL: return "Tool library full";
    case TOOL_EDIT_FLASH: return "Flash save failed";
    case TOOL_EDIT_UNSAVED: return "Disable drives once to write the queued changes";
    default: break;
  }
  if (AppTool_FlashFailed()) return "Flash save failed; retried at the next disable";
  if (AppTool_Unsaved()) return "Tool changes pending. Flash writes when disabled";
  return "";
}

static void ToolPage_KeyStart(unsigned op)
{
  tool_creating=op;
  tool_lowercase=0;
  tool_edit=TOOL_EDIT_OK;
  snprintf(tool_name_input,sizeof(tool_name_input),"%s",op ? "" : AppTool_Draft()->name);
  tool_page=TOOL_KEYBOARD;
}

static void ToolPage_PageKeys(ToolWidgets w,unsigned *first,unsigned count,unsigned per,int enabled)
{
  if(*first>=count) *first=count ? (count-1)/per*per : 0;
  if(count<=per) return;
  if(ToolButton(w,324,40,46,28,"<",enabled && *first>=per)) *first-=per;
  if(ToolButton(w,430,40,46,28,">",enabled && *first+per<count)) *first+=per;
  if(w.paint) {
    char line[24];snprintf(line,sizeof(line),"%u/%u",*first/per+1,(count+per-1)/per);
    ToolCenter(370,46,60,line,T_TEXT,T_BG);
  }
}
static void ToolPage_OpenEntry(void)
{
  if(tool_edit!=TOOL_EDIT_OK) return;
  if(tool_intent!=TOOL_KIND_COUNT) {
    const ToolCalibrationKind next=tool_intent;
    tool_intent=TOOL_KIND_COUNT;
    OpenTool(next);
  } else tool_page=TOOL_DETAIL;
}
static void ToolPage_Catalog(ToolWidgets w,int can_use)
{
  const ArmToolLibrary *lib=AppTool_Library();
  const int view=tool_page==TOOL_VIEW_PICK;
  const int choosing=tool_intent!=TOOL_KIND_COUNT;
  unsigned ids[TOOL_LIBRARY_SIZE+1]={TOOL_FLANGE_ID},count=choosing?0:1;
  for(unsigned i=0;i<TOOL_LIBRARY_SIZE;++i)
    if(view ? lib->tools[i].name[0]!=0 : AppTool_Entry(i)!=NULL) ids[count++]=i;
  if(w.paint) {
    char line[80];
    snprintf(line,sizeof(line),"%s   %s   %ld g",TR("Active tool"),
             lib->active==TOOL_FLANGE_ID?TR("Flange"):lib->applied.name,
             lroundf(lib->applied.profile.mass_kg*1000));
    ToolText(6,46,316,line,UI_HEADER,T_BG);
    const char *msg=ToolEditMessage();
    const char *hint=view?TR("Preview only. The active tool stays the same"):
                     choosing?TR("Select or create a tool to calibrate"):TR("Tap a row to edit. Use switches the active tool");
    ToolText(6,208,468,(!view && *msg)?TR(msg):hint,(!view && *msg)?UI_YELLOW:T_DIM,T_BG);
    if(!count) {
      ToolCard(74,126);
      ToolLine(105,TR("No custom tools yet"),T_TEXT);
      ToolLine(139,TR("Name a tool to start calibration"),T_DIM);
    }
  }
  ToolPage_PageKeys(w,&tool_catalog_first,count,4,1);
  for(unsigned i=tool_catalog_first;i<count && i<tool_catalog_first+4;++i) {
    const unsigned id=ids[i],y=74U+(i-tool_catalog_first)*33U;
    const ArmNamedTool *t=view && id<TOOL_LIBRARY_SIZE ? &lib->tools[id] : AppTool_Entry(id);
    const int dirty=id<TOOL_LIBRARY_SIZE && !view && memcmp(t,&lib->tools[id],sizeof(*t));
    const int active=id==lib->active && !memcmp(t,&lib->applied,sizeof(*t));
    const int selected=view ? (tool_view_id==(int)id || (tool_view_id<0 && active)) : active;
    const uint16_t bg=selected ? S_LIVE_BG : T_CARD;
    if(w.paint) {
      char text[28];
      ToolBox(4,y,348,30,bg);
      ToolText(12,y+7,123,id==TOOL_FLANGE_ID?TR("Flange"):t->name,T_TEXT,bg);
      snprintf(text,sizeof(text),"%ld g",lroundf(t->profile.mass_kg*1000));
      ToolText(135,y+7,76,text,T_TEXT,bg);
      if(dirty) ToolText(216,y+7,108,TR("Draft"),UI_YELLOW,bg);
      else if(active) ToolText(216,y+7,108,TR("In use"),UI_GREEN,bg);
      else if(t->revision) {
        snprintf(text,sizeof(text),"r%u",t->revision);
        ToolText(216,y+7,108,text,T_DIM,bg);
      }
      ToolText(332,y+7,16,">",T_DIM,bg);
    }
    const int open=view || choosing || active || dirty;
    const char *label=view?TR("View"):choosing?TR("Select"):open?TR("Details"):TR("Use tool");
    const int action=ToolAction(w,356,y,120,30,label,open || can_use,open?T_BUTTON:T_BLUE);
    if(action && !open) {
      tool_edit=AppTool_Use(id);
      return;
    }
    if(action || ToolHit(w,4,y,348,30)) {
      if(view) {tool_view_id=(int)id;tool_open=0;}
      else {tool_edit=AppTool_Edit(id);ToolPage_OpenEntry();}
      return;
    }
  }
  if(view) {
    if(ToolAction(w,4,T_BOTTOM,472,38,TR("Follow active tool"),1,T_BLUE)) {tool_view_id=-1;tool_open=0;}
  } else {
    const int free_slot=count<TOOL_LIBRARY_SIZE+(choosing?0U:1U);
    if(ToolAction(w,4,T_BOTTOM,472,38,free_slot?TR("+ New tool"):TR("Tool library full"),free_slot,T_BLUE))
      ToolPage_KeyStart(1);
  }
}

static void ToolPage_Name(ToolWidgets w)
{
  static const char *const rows[]={"1234567890","QWERTYUIOP","ASDFGHJKL-","ZXCVBNM_ "};
  const unsigned n=strlen(tool_name_input);
  if(w.paint) {
    char line[56];
    ToolBox(4,40,472,31,T_CARD);
    snprintf(line,sizeof(line),"%s   %s_",TR("Tool name"),tool_name_input);
    ToolText(12,47,395,line,UI_HEADER,T_CARD);
    snprintf(line,sizeof(line),"%u/13",n);
    ToolText(424,47,48,line,T_DIM,T_CARD);
    ToolText(6,208,468,tool_edit==TOOL_EDIT_OK?TR("Letters, numbers, space, - and _"):TR(ToolEditMessage()),
             tool_edit==TOOL_EDIT_OK?T_DIM:UI_YELLOW,T_BG);
  }
  for(unsigned r=0;r<4;++r) {
    for(unsigned col=0;rows[r][col];++col) {
      char ch=rows[r][col];
      if(tool_lowercase && ch>='A' && ch<='Z') ch=(char)(ch-'A'+'a');
      const char label[2]={ch,0};
      if(ToolButton(w,4+col*47,75+r*33,ch==' '?96:44,30,ch==' '?TR("Space"):label,n+1<sizeof(tool_name_input))) {
        tool_name_input[n]=ch;tool_name_input[n+1]=0;tool_edit=TOOL_EDIT_OK;
      }
    }
  }
  if(ToolButton(w,4,T_BOTTOM,68,38,tool_lowercase?"ABC":"abc",1)) tool_lowercase=!tool_lowercase;
  if(ToolButton(w,76,T_BOTTOM,70,38,TR("Clear"),n>0)) {tool_name_input[0]=0;tool_edit=TOOL_EDIT_OK;}
  if(ToolButton(w,150,T_BOTTOM,74,38,TR("DEL"),n>0)) {tool_name_input[n-1]=0;tool_edit=TOOL_EDIT_OK;}
  if(ToolAction(w,228,T_BOTTOM,248,38,tool_creating?TR("Create draft"):TR("Rename"),n>0,T_GO)) {
    tool_edit=AppTool_Name(tool_name_input,tool_creating);
    ToolPage_OpenEntry();
  }
}

static void ToolPage_Count(ToolWidgets w)
{
  unsigned min=4;
  for(unsigned slot=4;slot<TOOL_TCP_MAX;++slot) if(AppTool_PosIndex(slot)>=0) min=slot+1;
  if(w.paint) {
    ToolCard(40,73);
    ToolLine(53,TR("TCP position points"),UI_HEADER);
    ToolLine(82,TR("Use four or more wrist orientations at one point"),T_DIM);
  }
  for(unsigned i=0;i<6;++i) {
    const unsigned n=i+4;
    char label[4];snprintf(label,sizeof(label),"%u",n);
    if(ToolAction(w,4+(i%3)*159,121+(i/3)*50,154,44,label,n>=min,n==tool_goal?T_ACTIVE:T_BUTTON))
      tool_goal=n;
  }
  if(ToolAction(w,4,T_BOTTOM,472,38,TR("Confirm count"),1,T_GO) && AppTool_SetTcpGoal(tool_goal))
    tool_page=TOOL_ROWS;
}
static float ToolValue(unsigned field)
{
  if(field==0) return tool_manual.mass_kg*1000.f;
  if(field<4) return tool_manual.com_m[field-1]*1000.f;
  if(field<7) return tool_manual.tcp_m[field-4]*1000.f;
  return tool_manual.rpy_rad[field-7]*57.2957795f;
}
static void ToolPage_NumberLoad(void)
{
  AppLcdUi_Fixed(tool_number,sizeof(tool_number),ToolValue(tool_field),2);
  tool_input=NUMBER_LOADED;
}
static int ToolPage_NumberKeep(void)
{
  if(tool_input==NUMBER_LOADED) return 1;
  char *end;
  float v=strtof(tool_number,&end);
  if(end==tool_number || *end || !isfinite(v)) return 0;
  ArmToolProfile next=tool_manual;
  if(!tool_field) next.mass_kg=v*.001f;
  else if(tool_field<4) next.com_m[tool_field-1]=v*.001f;
  else if(tool_field<7) next.tcp_m[tool_field-4]=v*.001f;
  else next.rpy_rad[tool_field-7]=v*.01745329252f;
  if(!ToolProfile_Valid(&next)) return 0;
  tool_manual=next;
  return 1;
}
static void ToolPage_ChooseField(unsigned field)
{
  if(!ToolPage_NumberKeep()) {tool_edit=TOOL_EDIT_NAME;return;}
  tool_edit=TOOL_EDIT_OK;
  tool_field=field;
  ToolPage_NumberLoad();
}
static void ToolPage_Manual(ToolWidgets w)
{
  const char *const groups[]={TR("Load"),TR("TCP position"),TR("TCP axes")};
  const char *const fields[]={TR("Mass g"),TR("CoM X mm"),TR("CoM Y mm"),TR("CoM Z mm"),"X mm","Y mm","Z mm",
                              TR("Roll deg"),TR("Pitch deg"),TR("Yaw deg")};
  const unsigned start=tool_field<4?0:tool_field<7?4:7;
  const unsigned count=start?3:4;
  if(w.paint) ToolBox(4,40,472,28,T_TAB);
  for(unsigned i=0;i<3;++i) {
    const unsigned first=i==0?0:i==1?4:7;
    if(ToolAction(w,6+156*i,42,154,24,groups[i],1,first==start?T_BUTTON:T_TAB))
      ToolPage_ChooseField(first);
  }
  if(w.paint) ToolCard(76,146);
  for(unsigned i=0;i<count;++i) {
    const unsigned j=start+i,y=79+i*34;
    if(w.paint) {
      const int selected=j==tool_field;
      const uint16_t bg=selected?T_ACTIVE:T_CARD;
      char val[18];
      if(selected) snprintf(val,sizeof(val),"%s_",tool_number);
      else AppLcdUi_Fixed(val,sizeof(val),ToolValue(j),2);
      ToolBox(8,y,227,31,bg);
      ToolText(14,y+7,105,fields[j],selected?T_TEXT:T_DIM,bg);
      ToolText(116,y+7,119,val,T_TEXT,bg);
    }
    if(ToolHit(w,8,y,227,31)) ToolPage_ChooseField(j);
  }
  if(w.paint) {
    /* Keypad and field list share one card on the small display. */
    ToolBox(240,76,8,146,T_BG);
    if(start) ToolText(13,192,221,TR("Tap a value to replace"),T_DIM,T_CARD);
  }
  const char keys[]="123456789.0-";
  const unsigned n=strlen(tool_number);
  for(unsigned i=0;i<12;++i) {
    const char key=keys[i];
    char label[2]={key,0};
    int enabled=tool_input!=NUMBER_TYPED || n+1<sizeof(tool_number);
    if(key=='-') enabled=tool_field!=0 && (tool_number[0]=='-' || n+1<sizeof(tool_number));
    if(key=='.' && tool_input==NUMBER_TYPED && strchr(tool_number,'.')) enabled=0;
    if(ToolButton(w,248+i%3*77,76+i/3*30,74,27,key=='-'?"+/-":label,enabled)) {
      if(key=='-') {
        if(tool_number[0]=='-') memmove(tool_number,tool_number+1,n);
        else {memmove(tool_number+1,tool_number,n+1);tool_number[0]='-';}
        if(tool_input==NUMBER_LOADED) tool_input=NUMBER_SIGN;
      } else {
        /* The first digit replaces the field even when +/- was tapped first. */
        const unsigned at=tool_input==NUMBER_TYPED?n:(tool_input==NUMBER_SIGN && tool_number[0]=='-');
        tool_number[at]=key;tool_number[at+1]=0;
        tool_input=NUMBER_TYPED;
      }
      tool_edit=TOOL_EDIT_OK;
    }
  }
  if(ToolButton(w,248,196,112,26,TR("Clear"),n>0)) {
    tool_number[0]=0;tool_input=NUMBER_TYPED;tool_edit=TOOL_EDIT_OK;
  }
  if(ToolButton(w,364,196,112,26,TR("DEL"),n>0)) {
    tool_number[n-1]=0;tool_input=NUMBER_TYPED;tool_edit=TOOL_EDIT_OK;
  }
  if(ToolButton(w,4,T_BOTTOM,140,38,TR("Cancel"),1)) {tool_edit=TOOL_EDIT_OK;tool_page=TOOL_DETAIL;}
  if(ToolAction(w,148,T_BOTTOM,328,38,tool_edit==TOOL_EDIT_OK?TR("Keep as draft"):TR("Invalid value"),
                1,tool_edit==TOOL_EDIT_OK?T_GO:S_STOP)) {
    if(!ToolPage_NumberKeep()) {tool_edit=TOOL_EDIT_NAME;return;}
    tool_edit=AppTool_Manual(&tool_manual);
    if(tool_edit==TOOL_EDIT_OK) tool_page=TOOL_DETAIL;
  }
}

static void ToolPage_SaveAndUse(void)
{
  const unsigned id=AppTool_Editing();
  tool_edit=AppTool_Store();
  if(tool_edit==TOOL_EDIT_OK || tool_edit==TOOL_EDIT_FLASH) {
    const AppToolEdit used=AppTool_Use(id);
    if(used!=TOOL_EDIT_OK) tool_edit=used;
  }
}

/* Tabular triplets use the same columns in tool profiles and fit previews. */
static void ToolVector(unsigned y,const char *name,const float values[3],float scale)
{
  ToolText(12,y,144,name,T_DIM,T_CARD);
  for(unsigned j=0;j<3;++j) {
    char val[16];AppLcdUi_Fixed(val,sizeof(val),values[j]*scale,1);
    ToolText(166+j*104,y,100,val,T_TEXT,T_CARD);
  }
}
static void ToolPage_Detail(ToolWidgets w,int can_use)
{
  const ArmToolLibrary *lib=AppTool_Library();
  const ArmNamedTool *d=AppTool_Draft();
  const unsigned id=AppTool_Editing();
  const int editable=id!=TOOL_FLANGE_ID, dirty=AppTool_IsDirty();
  const int active=id==lib->active && !memcmp(&lib->applied,d,sizeof(*d));
  if(w.paint) {
    char line[80];
    ToolCard(40,87);
    ToolText(12,46,137,editable?d->name:TR("Flange"),UI_HEADER,T_CARD);
    snprintf(line,sizeof(line),"%ld g",lroundf(d->profile.mass_kg*1000));
    ToolText(166,46,100,line,T_TEXT,T_CARD);
    if(!d->revision) snprintf(line,sizeof(line),"%s",dirty?TR("Draft"):active?TR("In use"):TR("Read only page"));
    else snprintf(line,sizeof(line),"%s  r%u",dirty?TR("Draft"):active?TR("In use"):TR("Saved"),d->revision);
    ToolText(280,46,185,line,dirty?UI_YELLOW:active?UI_GREEN:T_DIM,T_CARD);
    ToolVector(67,TR("CoM XYZ mm"),d->profile.com_m,1000.f);
    ToolVector(87,"TCP XYZ mm",d->profile.tcp_m,1000.f);
    ToolVector(107,"RPY deg",d->profile.rpy_rad,57.2957795f);
    const char *msg=ToolEditMessage();
    if(*msg) ToolText(6,208,468,TR(msg),AppTool_FlashFailed()?UI_RED:UI_YELLOW,T_BG);
    else {
      snprintf(line,sizeof(line),"%s   %s",TR("Active tool"),
               lib->active==TOOL_FLANGE_ID?TR("Flange"):lib->applied.name);
      ToolText(6,208,468,can_use || (active&&!dirty)?line:TR("Stop motion: change tools in IDLE HOLD or disabled"),T_DIM,T_BG);
    }
  }
  if(ToolButton(w,4,132,108,34,TR("Payload ID"),editable)) OpenTool(TOOL_PAYLOAD);
  if(ToolButton(w,116,132,134,34,TR("TCP calibration"),editable)) OpenTool(TOOL_TCP);
  if(ToolButton(w,254,132,102,34,TR("TCP axes"),editable)) OpenTool(TOOL_ORIENTATION);
  if(ToolButton(w,360,132,116,34,TR("Manual input"),editable)) {
    tool_manual=d->profile;tool_field=0;ToolPage_NumberLoad();tool_edit=TOOL_EDIT_OK;tool_page=TOOL_MANUAL;
  }
  if(ToolButton(w,4,170,114,32,TR("Rename"),editable)) ToolPage_KeyStart(0);
  if(ToolButton(w,122,170,114,32,TR("Duplicate"),1)) ToolPage_KeyStart(2);
  if(ToolButton(w,240,170,116,32,TR("Discard"),editable && dirty)) tool_page=TOOL_DISCARD;
  if(ToolButton(w,360,170,116,32,TR("Delete"),editable && id!=lib->active)) tool_page=TOOL_DELETE;
  if(dirty) {
    if(ToolAction(w,4,T_BOTTOM,472,38,TR("Save and use"),editable && can_use,T_GO)) ToolPage_SaveAndUse();
  } else if(ToolAction(w,4,T_BOTTOM,472,38,active?TR("In use"):TR("Use this tool"),!active && can_use,T_GO))
    tool_edit=AppTool_Use(id);
}
static void ToolPage_ConfirmRemoval(ToolWidgets w)
{
  const int del=tool_page==TOOL_DELETE;
  if(w.paint) {
    ToolCard(40,155);
    ToolLine(58,AppTool_Draft()->name,UI_HEADER);
    ToolLine(99,del?TR("Delete this tool and its samples?"):TR("Discard this draft and its samples?"),UI_YELLOW);
    ToolLine(153,TR(ToolEditMessage()),T_DIM);
  }
  if(ToolButton(w,4,T_BOTTOM,234,38,TR("Cancel"),1)) tool_page=TOOL_DETAIL;
  if(ToolAction(w,242,T_BOTTOM,234,38,del?TR("Confirm delete"):TR("Discard"),1,T_STOP)) {
    const unsigned id=AppTool_Editing();
    tool_edit=del?AppTool_Remove():AppTool_Discard();
    if(tool_edit==TOOL_EDIT_OK) {
      if(del && tool_view_id==(int)id) tool_view_id=-1;
      tool_page=TOOL_MANAGER;tool_skip_library=tool_skip_profile=0;
    }
  }
}

static void ToolPage_Method(ToolWidgets w)
{
  const char *const names[]={TR("Flange"),"+Z","+Z / +X"};
  const char *const notes[]={TR("Use flange axes"),TR("Teach Z only"),TR("Teach Z then X")};
  if(w.paint) {
    ToolCard(40,83);
    ToolLine(54,tool_wizard?TR("2. Select TCP orientation method"):TR("TCP axes"),UI_HEADER);
    ToolLine(87,TR("Flange axes, teach Z, or teach Z then X"),T_TEXT);
  }
  for(unsigned i=0;i<3;++i) {
    const unsigned x=4+159*i;
    if(w.paint) ToolCenter(x,201,154,notes[i],T_DIM,T_BG);
    if(ToolAction(w,x,136,154,54,names[i],1,i==AppTool_Method()?T_ACTIVE:T_BUTTON)) {
      AppTool_SetMethod((ToolAxesMethod)i);
      tool_kind=TOOL_ORIENTATION;tool_first=0;tool_selected_row=UINT32_MAX;
      if(i==TOOL_AXES_FLANGE) {
        AppTool_Solve(TOOL_ORIENTATION);
        tool_page=TOOL_RESULT;
        if(tool_wizard) tool_kind=TOOL_TCP;
      } else tool_page=TOOL_ROWS;
      tool_previous_count=AppTool_Status(tool_kind)->poses;
      return;
    }
  }
  if(ToolButton(w,4,T_BOTTOM,472,38,tool_wizard?TR("Back to points"):TR("Cancel"),1)) {
    if(tool_wizard) {tool_kind=TOOL_TCP;tool_page=TOOL_ROWS;}
    else if(tool_skip_profile) tool_open=0;
    else tool_page=TOOL_DETAIL;
  }
}

static unsigned ToolPage_RowCount(void)
{
  if(tool_kind==TOOL_TCP) return AppTool_TcpGoal();
  if(tool_kind==TOOL_ORIENTATION) return AppTool_Method()==TOOL_AXES_ZX?2U:1U;
  return AppTool_Status(TOOL_PAYLOAD)->poses;
}
static int ToolPage_Index(unsigned row)
{
  if(tool_kind==TOOL_TCP) return AppTool_PosIndex(row);
  if(tool_kind==TOOL_ORIENTATION) {
    for(unsigned i=0;i<AppTool_Status(tool_kind)->poses;++i)
      if(AppTool_Axis(i)==(row==0)) return (int)i;
    return -1;
  }
  return (int)row;
}
static unsigned ToolPage_RowsPerPage(void) { return 4; }

static void ToolPoseText(const ToolSample *p,char *xyz,size_t n,char *angles,size_t m)
{
  ArmIkPose f;
  const float zero[3]={0};
  ArmIk_ToolPose(p->q,zero,zero,&f,NULL,NULL);
  char mm[3][14];
  for(unsigned j=0;j<3;++j) AppLcdUi_Fixed(mm[j],sizeof(mm[j]),f.position[j]*1000.f,1);
  snprintf(xyz,n,"%s  %s  %s",mm[0],mm[1],mm[2]);
  if(angles) {
    const float (*r)[3]=f.rotation;
    snprintf(angles,m,"%ld  %ld  %ld",lroundf(atan2f(r[2][1],r[2][2])*57.29578f),
             lroundf(atan2f(-r[2][0],hypotf(r[0][0],r[1][0]))*57.29578f),
             lroundf(atan2f(r[1][0],r[0][0])*57.29578f));
  }
}

static void ToolPage_SampleRow(unsigned y,unsigned row,int index)
{
  const int axes=tool_kind==TOOL_ORIENTATION;
  const int selected=tool_selected_row==row;
  const uint16_t bg=selected?T_ACTIVE:T_CARD;
  ToolBox(4,y,312,30,bg);
  char line[66];
  if(axes) snprintf(line,sizeof(line),"%s",row?"+X":"+Z");
  else snprintf(line,sizeof(line),"P%u",row+1);
  ToolText(10,y+7,46,line,index>=0?UI_HEADER:T_DIM,bg);
  if(selected) ToolBox(4,y+4,3,22,UI_YELLOW);
  if(index<0) {
    ToolText(58,y+7,246,TR("Not taught"),selected?T_TEXT:T_DIM,bg);
    return;
  }
  const ToolSample *p=AppTool_Sample(tool_kind,(unsigned)index);
  const float error=AppTool_PointError(tool_kind,(unsigned)index);
  if(tool_kind==TOOL_PAYLOAD) {
    if(error>=0.f) {
      char rms[14];AppLcdUi_Fixed(rms,sizeof(rms),error,3);
      snprintf(line,sizeof(line),"RMS %s Nm    %s",rms,TR("Joints"));
    } else {
      snprintf(line,sizeof(line),"%ld %ld %ld %ld %ld %ld %ld",lroundf(p->q[0]*57.29578f),
               lroundf(p->q[1]*57.29578f),lroundf(p->q[2]*57.29578f),lroundf(p->q[3]*57.29578f),
               lroundf(p->q[4]*57.29578f),lroundf(p->q[5]*57.29578f),lroundf(p->q[6]*57.29578f));
    }
  } else ToolPoseText(p,line,sizeof(line),NULL,0);
  if(tool_kind==TOOL_TCP && error>=0.f) {
    char mm[14];AppLcdUi_Fixed(mm,sizeof(mm),error*1000.f,1);
    ToolText(56,y+7,188,line,T_TEXT,bg);
    snprintf(line,sizeof(line),"%smm",mm);
    ToolText(250,y+7,66,line,UI_YELLOW,bg);
  } else ToolText(56,y+7,250,line,T_TEXT,bg);
}

static void ToolPage_Rows(ToolWidgets w,int can_record,const char *hint)
{
  const unsigned count=ToolPage_RowCount(),per=ToolPage_RowsPerPage();
  const AppToolStatus *s=AppTool_Status(tool_kind);
  const int editing=s->state!=TOOL_CAPTURING && s->state!=TOOL_HOLDING;
  if(w.paint) {
    char line[64];
    if(tool_kind==TOOL_PAYLOAD) snprintf(line,sizeof(line),"%s %u   %s",TR("Samples"),s->poses,TR("Tap for joints"));
    else {
      unsigned have=0;
      for(unsigned i=0;i<count;++i) have+=ToolPage_Index(i)>=0;
      snprintf(line,sizeof(line),"%s %u/%u   XYZ mm",TR("Poses"),have,count);
    }
    ToolText(6,46,tool_kind==TOOL_TCP?192:316,line,UI_HEADER,T_BG);
    const int notice=!editing || s->state==TOOL_UNSTEADY || s->state==TOOL_REPEAT ||
      s->state==TOOL_LOADED_HOLD || s->state==TOOL_FULL || s->state==TOOL_MORE ||
      s->state==TOOL_TARGET_COUNT || s->state==TOOL_SPREAD;
    ToolText(6,73,466,TR(notice?tool_state_text[s->state]:hint),notice?UI_YELLOW:T_DIM,T_BG);
    if(!count) {
      ToolCard(95,128);
      ToolLine(125,TR("No samples yet"),T_TEXT);
      ToolLine(165,TR("Add a pose or return for automatic ID"),T_DIM);
    }
  }
  if(tool_kind==TOOL_TCP && ToolButton(w,208,40,106,28,TR("Count"),editing)) {
    tool_goal=AppTool_TcpGoal();tool_page=TOOL_COUNT;return;
  }
  ToolPage_PageKeys(w,&tool_first,count,per,editing);
  for(unsigned r=tool_first;r<count && r<tool_first+per;++r) {
    const unsigned y=94+(r-tool_first)*33;
    const int index=ToolPage_Index(r);
    if(w.paint) ToolPage_SampleRow(y,r,index);
    if(ToolHit(w,4,y,312,30) && index>=0 && editing) {
      tool_selected_row=r;tool_page=TOOL_POINT_DETAIL;return;
    }
    if(ToolAction(w,320,y,88,30,index<0?TR("Record"):TR("Retake"),can_record && editing,index<0?T_BLUE:T_BUTTON) ||
       (index<0 && can_record && editing && ToolHit(w,4,y,312,30))) {
      tool_selected_row=r;
      AppTool_RecordAt(tool_kind,tool_kind==TOOL_ORIENTATION?(r==0):r);
      return;
    }
    if(ToolButton(w,412,y,64,30,TR("DEL"),editing && index>=0)) {
      if(AppTool_DeleteSample(tool_kind,(unsigned)index)) tool_selected_row=UINT32_MAX;
      return;
    }
  }
}

static void ToolPage_PointDetail(ToolWidgets w,int can_record)
{
  const int index=ToolPage_Index(tool_selected_row);
  if(index<0) {tool_page=TOOL_ROWS;return;}
  const ToolSample *p=AppTool_Sample(tool_kind,(unsigned)index);
  if(!p) {tool_page=TOOL_ROWS;return;}
  if(w.paint) {
    char line[80],q[16],tau[16];
    const float error=AppTool_PointError(tool_kind,(unsigned)index);
    ToolCard(40,184);
    snprintf(line,sizeof(line),"P%u   %s",tool_selected_row+1,TR("Joints"));
    ToolText(12,47,214,line,UI_HEADER,T_CARD);
    if(error>=0) {
      AppLcdUi_Fixed(q,sizeof(q),error*(tool_kind==TOOL_TCP?1000.f:1.f),2);
      snprintf(line,sizeof(line),"%s %s %s",TR("Residual"),q,tool_kind==TOOL_TCP?"mm":"Nm");
      ToolText(230,47,238,line,UI_YELLOW,T_CARD);
    }
    ToolText(12,71,195,"J    deg       Nm",T_DIM,T_CARD);
    for(unsigned j=0;j<7;++j) {
      AppLcdUi_Fixed(q,sizeof(q),p->q[j]*57.29578f,2);
      AppLcdUi_Fixed(tau,sizeof(tau),p->torque[j],3);
      snprintf(line,sizeof(line),"J%u %8s  %8s",j+1,q,tau);
      ToolText(12,90+j*18,195,line,T_TEXT,T_CARD);
    }
    char xyz[50],rpy[40];ToolPoseText(p,xyz,sizeof(xyz),rpy,sizeof(rpy));
    ToolBox(207,74,1,140,T_LINE);
    ToolText(221,82,244,"XYZ mm",T_DIM,T_CARD);
    ToolText(221,106,244,xyz,T_TEXT,T_CARD);
    ToolText(221,148,244,"RPY deg",T_DIM,T_CARD);
    ToolText(221,172,244,rpy,T_TEXT,T_CARD);
  }
  if(ToolButton(w,4,T_BOTTOM,234,38,TR("Samples"),1)) tool_page=TOOL_ROWS;
  if(ToolAction(w,242,T_BOTTOM,234,38,TR("Retake"),can_record,T_BLUE)) {
    AppTool_RecordAt(tool_kind,tool_kind==TOOL_ORIENTATION?(tool_selected_row==0):tool_selected_row);
    tool_page=TOOL_ROWS;
  }
}

static const char *ToolPage_Phase(char *buf,size_t n,const AppToolStatus *s)
{
  const ToolAutoPhase phase=AppTool_AutoPhase();
  switch(phase) {
    case TOOL_AUTO_APPROACH: return TR("Moving to neutral");
    case TOOL_AUTO_RETURN: return TR("Returning to neutral");
    case TOOL_AUTO_HOLD: return TR("Holding neutral before homing");
    case TOOL_AUTO_HOME: return TR("Returning J1-J7 to zero");
    default: {
      const int up=phase==TOOL_AUTO_BELOW || phase==TOOL_AUTO_INCREASING || phase==TOOL_AUTO_SAMPLE_UP;
      const int sample=phase==TOOL_AUTO_SAMPLE_UP || phase==TOOL_AUTO_SAMPLE_DOWN;
      const char *step=up?(sample?TR("Sampling up"):TR("Approach from below"))
                         :(sample?TR("Sampling down"):TR("Approach from above"));
      snprintf(buf,n,TR("Pose %u/%u   %s   %u/2"),(unsigned)s->auto_pose+1U,(unsigned)TOOL_AUTO_POSES,step,up?1U:2U);
      return buf;
    }
  }
}
static const char *ToolPage_Reason(char *buf,size_t n,const AppToolStatus *s)
{
  if(s->state==TOOL_RESIDUAL && s->quality.valid) return TR("Open Results for rejection details");
  if(s->state==TOOL_FULL || s->state==TOOL_SPREAD) return TR(tool_state_text[s->state]);
  if(s->state!=TOOL_AUTO_STOPPED && s->state!=TOOL_AUTO_REFUSED) return NULL;
  switch(s->auto_result) {
    case TOOL_RUN_STOPPED: return TR("Stopped by STOP");
    case TOOL_RUN_REFUSED: return TR("The controller refused the move");
    case TOOL_RUN_FAILED: return TR("A move failed; check the arm");
    case TOOL_RUN_UNSTEADY: return TR("The tool did not settle");
    case TOOL_RUN_POSE: return TR("Check calibration pose and limits");
    case TOOL_RUN_PAIR: snprintf(buf,n,TR("Stopped. J%u approaches disagree"),(unsigned)s->auto_detail);return buf;
    default: return TR("Start from a still IDLE hold");
  }
}

static void ToolPage_Auto(ToolWidgets w,int ready,const char *hint)
{
  const AppToolStatus *s=AppTool_Status(TOOL_PAYLOAD);
  const int running=AppTool_AutoActive();
  if(w.paint) {
    char line[92];
    const char *why=running?NULL:ToolPage_Reason(line,sizeof(line),s);
    const char *status=running?ToolPage_Phase(line,sizeof(line),s):
                       why?why:ready?TR("Keep tool mounted. Start in IDLE HOLD"):TR(hint);
    ToolText(6,45,468,status,running?UI_GREEN:why || !ready?UI_YELLOW:T_TEXT,T_BG);
    ToolCard(68,104);
    snprintf(line,sizeof(line),TR("Neutral > %u pose pairs > Neutral > Zero"),(unsigned)TOOL_AUTO_POSES);
    ToolLine(77,line,UI_HEADER);
    if(running) {
      for(unsigned i=0;i<TOOL_AUTO_POSES;++i) {
        const unsigned x=12+i*46;
        const uint16_t bg=i<s->auto_pose?T_GO:i==s->auto_pose?T_ACTIVE:T_TAB;
        ToolBox(x,102,41,30,bg);
        snprintf(line,sizeof(line),"%u",i+1);
        ToolCenter(x,109,41,line,i<=s->auto_pose?T_TEXT:T_DIM,bg);
      }
    } else ToolLine(108,TR("Clear the entire arm path. About 2 min"),UI_YELLOW);
    ToolLine(144,TR("Auto ID uses bare-arm gravity only"),T_DIM);
  }
  if(running) {
    if(ToolAction(w,4,178,472,46,TR("Stop"),1,T_STOP)) AppTool_AutoStop();
  } else if(ToolAction(w,4,178,472,46,TR("Start identification"),ready,T_BLUE)) AppTool_AutoStart();
}

/* Rejected data is reviewable. Never display the previous draft as a fit. */
static void ToolPage_PayloadRejected(const ToolFitReport *q)
{
  char line[96];
  ToolLine(50,TR("Load rejected. Tool unchanged"),UI_ORANGE);
  if(q->issues & TOOL_CHECK_JOINT_RMS) {
    snprintf(line,sizeof(line),TR("J%u RMS %ld mNm (limit %ld)"),q->rms_joint+1U,
             lroundf(q->joint_rms*1000),lroundf(q->joint_limit*1000));
    ToolLine(80,line,UI_YELLOW);
  } else if(q->valid) {
    snprintf(line,sizeof(line),"RMS mNm   %ld -> %ld",lroundf(q->bare_rms*1000),lroundf(q->rms*1000));
    ToolLine(80,line,T_TEXT);
  }
  if(q->issues & TOOL_CHECK_MASS_SHIFT) {
    snprintf(line,sizeof(line),TR("Omitting J%u shifts mass by %ld g (limit %ld)"),
             q->omitted_joint+1U,lroundf(q->mass_shift_kg*1000),lroundf(q->mass_limit_kg*1000));
    ToolLine(106,line,UI_YELLOW);
  } else if(q->issues & TOOL_CHECK_NO_REDUNDANCY) {
    snprintf(line,sizeof(line),TR("Cannot identify without J%u"),q->omitted_joint+1U);
    ToolLine(106,line,UI_YELLOW);
  } else ToolLine(106,TR(tool_state_text[AppTool_Status(TOOL_PAYLOAD)->state]),T_DIM);
  ToolLine(145,TR("Samples kept. Review or repeat ID"),T_TEXT);
}

static void ToolPage_Result(const AppToolStatus *s)
{
  char line[96];
  ToolCard(40,134);
  if(tool_kind==TOOL_PAYLOAD && !s->preview) {ToolPage_PayloadRejected(&s->quality);return;}
  if(tool_kind==TOOL_TCP && s->verified && s->validation_m>.005f)
    ToolLine(48,TR("Check exceeds 5 mm. Repeat the check"),UI_RED);
  else if(tool_kind==TOOL_TCP && (s->state==TOOL_CAPTURING || s->state==TOOL_HOLDING ||
                                  s->state==TOOL_REPEAT || s->state==TOOL_UNSTEADY))
    ToolLine(48,TR(tool_state_text[s->state]),UI_YELLOW);
  else if(s->preview) {
    ToolText(12,48,318,TR("Preview: review before saving"),UI_GREEN,T_CARD);
    if(tool_kind==TOOL_PAYLOAD) {
      snprintf(line,sizeof(line),"%ld g",lroundf(s->proposed.mass_kg*1000));
      ToolText(340,48,126,line,UI_HEADER,T_CARD);
    }
  } else ToolLine(48,TR(tool_state_text[s->state]),UI_ORANGE);
  if(tool_kind==TOOL_TCP) {
    if(s->preview) ToolVector(71,"TCP XYZ mm",s->proposed.tcp_m,1000.f);
    if(tool_wizard && s->preview) ToolVector(91,"RPY deg",AppTool_Status(TOOL_ORIENTATION)->proposed.rpy_rad,57.2957795f);
    if(s->quality.valid) {
      char a[14],b[14],c[14],d[14];
      AppLcdUi_Fixed(a,sizeof(a),s->rms*1000,2);AppLcdUi_Fixed(b,sizeof(b),s->quality.mean*1000,2);
      AppLcdUi_Fixed(c,sizeof(c),s->quality.max*1000,2);AppLcdUi_Fixed(d,sizeof(d),s->quality.min*1000,2);
      snprintf(line,sizeof(line),TR("mm   RMS %s   mean %s   min %s"),a,b,d);
      ToolLine(113,line,T_TEXT);
      const ToolSample *worst=AppTool_Sample(tool_kind,s->quality.worst);
      snprintf(line,sizeof(line),TR("Max %s mm   P%u"),c,worst?worst->slot+1U:0U);
      if(s->verified) {
        AppLcdUi_Fixed(c,sizeof(c),s->validation_m*1000,2);
        const size_t n=strlen(line);
        snprintf(line+n,sizeof(line)-n,"    %s %s mm",TR("Check"),c);
      }
      ToolLine(137,line,s->verified && s->validation_m>.005f?UI_RED:UI_YELLOW);
    }
  } else if(tool_kind==TOOL_PAYLOAD) {
    ToolVector(74,TR("CoM XYZ mm"),s->proposed.com_m,1000.f);
    if(s->quality.valid) {
      snprintf(line,sizeof(line),TR("RMS %ld -> %ld mNm   Max J%u / P%u  %ld mNm"),
               lroundf(s->quality.bare_rms*1000),lroundf(s->rms*1000),s->quality.peak_joint+1,
               s->quality.peak_pose+1,lroundf(s->quality.peak_joint_error*1000));
      ToolLine(105,line,T_TEXT);
      if(s->split_valid) {
        snprintf(line,sizeof(line),"%s   %ld / %ld g",TR("Half sets"),lroundf(s->half_mass[0]*1000),
                 lroundf(s->half_mass[1]*1000));
        ToolLine(137,line,T_DIM);
      }
    }
  } else if(s->preview) {
    ToolVector(83,"RPY deg",s->proposed.rpy_rad,57.2957795f);
    if(AppTool_Method()==TOOL_AXES_ZX) {
      char err[16];AppLcdUi_Fixed(err,sizeof(err),s->rms*57.29578f,2);
      snprintf(line,sizeof(line),"90 deg   %s %s deg",TR("Residual"),err);
      ToolLine(120,line,UI_YELLOW);
    }
  }
}

static void ToolPage_Back(void)
{
  switch(tool_page) {
    case TOOL_VIEW_PICK: case TOOL_MANAGER: tool_open=0;break;
    case TOOL_DETAIL:
      if(tool_skip_library) tool_open=0;
      else tool_page=TOOL_MANAGER;
      break;
    case TOOL_KEYBOARD:
      if(tool_creating==1 && tool_skip_library) tool_open=0;
      else tool_page=tool_creating==1?TOOL_MANAGER:TOOL_DETAIL;
      break;
    case TOOL_POINT_DETAIL: case TOOL_COUNT: tool_page=TOOL_ROWS;break;
    case TOOL_RESULT:
      if(tool_kind==TOOL_PAYLOAD) tool_page=TOOL_AUTO;
      else if(tool_kind==TOOL_TCP && tool_wizard && AppTool_Status(TOOL_TCP)->preview) tool_page=TOOL_METHOD;
      else tool_page=tool_kind==TOOL_ORIENTATION && AppTool_Method()==TOOL_AXES_FLANGE ? TOOL_METHOD:TOOL_ROWS;
      break;
    case TOOL_ROWS:
      if(tool_kind==TOOL_PAYLOAD) {tool_page=TOOL_AUTO;break;}
      if(tool_kind==TOOL_ORIENTATION) {tool_page=TOOL_METHOD;break;}
      /* fall through */
    case TOOL_AUTO: case TOOL_METHOD:
      if(tool_page==TOOL_METHOD && tool_wizard) {
        tool_kind=TOOL_TCP;tool_first=0;tool_selected_row=UINT32_MAX;tool_page=TOOL_ROWS;
      } else if(tool_skip_profile) tool_open=0;
      else tool_page=TOOL_DETAIL;
      break;
    default: tool_page=TOOL_DETAIL;break;
  }
  tool_edit=TOOL_EDIT_OK;
}

static void ToolPage_Calibration(ToolWidgets w,uint8_t mode,int ready,int guided,int hold,
                                 int can_use,const char *hint)
{
  const ToolPage page=tool_page;
  const AppToolStatus *s=AppTool_Status(tool_kind);
  const int busy=s->state==TOOL_CAPTURING || s->state==TOOL_HOLDING || AppTool_AutoActive();
  const unsigned y=page==TOOL_RESULT?181:T_BOTTOM;
  if(mode==ROBOT_STATUS_DISABLED || mode==ROBOT_STATUS_PROFILE_REQUIRED) {
    /* A navigation shortcut only. Enabling remains on the Arm page. */
    if(ToolButton(w,4,y,104,38,TR("Arm page"),!busy)) {
      if(UI_SMALL) {small_ui.page=SP_ARM;small_ui.view=0;}
      else ui_page=UI_PAGE_STATUS;
      tool_return_arm=1;
      tool_open=0;
      return;
    }
  } else if(ToolButton(w,4,y,104,38,TR("Hand-guide"),ready && !busy)) {
    AppLocalControl_Request(APP_LOCAL_TOOL_FREE);tool_guide_requested=1;return;
  }
  if(ToolButton(w,112,y,104,38,TR("Hold here"),hold && !AppTool_AutoActive())) {
    AppTool_CancelSample(tool_kind);AppLocalControl_Request(APP_LOCAL_STOP);tool_guide_requested=0;return;
  }

  if(page==TOOL_AUTO) {
    ToolPage_Auto(w,ready,hint);
    if(ToolButton(w,220,y,126,38,TR("Samples"),!busy)) {
      tool_first=0;tool_selected_row=UINT32_MAX;tool_page=TOOL_ROWS;
    }
    if(ToolButton(w,350,y,126,38,TR("Results"),!busy && (s->preview || s->quality.valid)))
      tool_page=TOOL_RESULT;
    return;
  }

  if(page==TOOL_RESULT) {
    if(w.paint) ToolPage_Result(s);
    if(ToolButton(w,220,y,126,38,TR("Worst point"),s->quality.valid && !busy)) {
      unsigned row=s->quality.worst;
      if(tool_kind==TOOL_TCP) row=AppTool_Sample(tool_kind,row)->slot;
      tool_selected_row=row;tool_first=row/ToolPage_RowsPerPage()*ToolPage_RowsPerPage();
      tool_page=TOOL_ROWS;return;
    }
    if(tool_kind==TOOL_TCP) {
      if(ToolButton(w,350,y,126,38,TR("Check new pose"),ready && s->preview && !busy)) AppTool_CheckTcp();
    } else if(tool_kind==TOOL_PAYLOAD) {
      if(ToolButton(w,350,y,126,38,TR("Payload ID"),!busy)) tool_page=TOOL_AUTO;
    }
    if(ToolButton(w,4,T_BOTTOM,108,38,TR("Samples"),!busy)) {
      tool_first=0;tool_page=tool_kind==TOOL_ORIENTATION && AppTool_Method()==TOOL_AXES_FLANGE?TOOL_METHOD:TOOL_ROWS;
    }
    const int with_axes=tool_wizard && tool_kind==TOOL_TCP;
    const int valid=!busy && s->preview && !s->quality.issues && (!s->verified || s->validation_m<=.005f) &&
                    (!with_axes || AppTool_Status(TOOL_ORIENTATION)->preview);
    const int draft=ToolButton(w,116,T_BOTTOM,156,38,TR("Keep as draft"),valid);
    const int use=ToolAction(w,276,T_BOTTOM,200,38,TR("Save and use"),valid && can_use,T_GO);
    if(draft || use) {
      AppTool_Save(tool_kind);
      if(with_axes) AppTool_Save(TOOL_ORIENTATION);
      tool_edit=TOOL_EDIT_OK;
      if(use) ToolPage_SaveAndUse();
      tool_page=TOOL_DETAIL;
    }
    return;
  }

  ToolPage_Rows(w,ready || (guided && tool_kind!=TOOL_PAYLOAD),hint);
  if(tool_kind==TOOL_PAYLOAD && ToolButton(w,220,y,106,38,TR("Add pose"),ready && !busy)) {
    AppTool_StartSample(tool_kind);
    return;
  }
  const unsigned x=tool_kind==TOOL_PAYLOAD?330:220;
  const char *label=tool_kind==TOOL_TCP?TR("Next: orientation"):
                    tool_kind==TOOL_ORIENTATION?TR("Review TCP"):TR("Compute payload");
  const int complete=tool_kind==TOOL_TCP?AppTool_TcpComplete():
                     tool_kind==TOOL_PAYLOAD?s->poses>=TOOL_PAYLOAD_MIN:
                     ToolPage_Index(0)>=0 && (ToolPage_RowCount()==1 || ToolPage_Index(1)>=0);
  if(ToolAction(w,x,y,476-x,38,label,!busy && complete && (ready || guided || mode==ROBOT_STATUS_DISABLED),T_BLUE)) {
    AppTool_Solve(tool_kind);
    if(tool_kind==TOOL_TCP && s->preview) tool_page=TOOL_METHOD;
    else {
      tool_page=TOOL_RESULT;
      if(tool_kind==TOOL_ORIENTATION && tool_wizard && s->preview) tool_kind=TOOL_TCP;
    }
  }
}

static void ToolPage_Content(ToolWidgets w,uint8_t mode,int pending,int hold,const char *hint)
{
  const int ready=mode==ROBOT_STATUS_IDLE_HOLD && !pending;
  const int guided=mode==ROBOT_STATUS_GRAVITY_FREE && !pending;
  const int can_use=ready || (!pending && (mode==ROBOT_STATUS_DISABLED || mode==ROBOT_STATUS_PROFILE_REQUIRED));
  switch(tool_page) {
    case TOOL_MANAGER:case TOOL_VIEW_PICK:ToolPage_Catalog(w,can_use);break;
    case TOOL_KEYBOARD:ToolPage_Name(w);break;
    case TOOL_DETAIL:ToolPage_Detail(w,can_use);break;
    case TOOL_DELETE:case TOOL_DISCARD:ToolPage_ConfirmRemoval(w);break;
    case TOOL_MANUAL:ToolPage_Manual(w);break;
    case TOOL_COUNT:ToolPage_Count(w);break;
    case TOOL_METHOD:ToolPage_Method(w);break;
    case TOOL_POINT_DETAIL:ToolPage_PointDetail(w,ready);break;
    default:ToolPage_Calibration(w,mode,ready,guided,hold,can_use,hint);break;
  }
}

/* An explicit navigation event cancels sampling before a scheduled tick can
 * queue a new movement. The 5in navigation bar only handles tab hits here. */
static void ToolPage_Frame(uint8_t was_touched)
{
  const int press=ui_touch.touched && !was_touched;
  ToolWidgets w={.x=ui_touch.x,.y=ui_touch.y,.press=press};
  const uint8_t mode=RobotController_OperationalStatus();
  AppLocalControlStatus local;AppLocalControl_Status(&local);
  const uint16_t guide_bit=1U<<APP_LOCAL_TOOL_FREE;
  const int pending=(local.pending_actions&(guide_bit|(1U<<APP_LOCAL_STOP)))!=0;
  const int free_mode=mode==ROBOT_STATUS_GRAVITY_FREE || (local.pending_actions&guide_bit);
  const int hold=free_mode || mode==ROBOT_STATUS_GRAVITY_LOCK || mode==ROBOT_STATUS_JOINT_IMPEDANCE ||
    mode==ROBOT_STATUS_CARTESIAN_IMPEDANCE || mode==ROBOT_STATUS_JOINT_ADMITTANCE ||
    mode==ROBOT_STATUS_CARTESIAN_ADMITTANCE;
  const AppToolStatus *s=AppTool_Status(tool_kind);
  const AppToolState before=s->state;
  const uint8_t pose=s->auto_pose;
  const ToolAutoPhase phase=AppTool_AutoPhase();
  const int top=press && w.y>=ToolY(0) && w.y<ToolY(S_TOP_H);
  const int back=top && w.x<ToolX(UI_SMALL?48:56);
  const int stop=top && w.x>=ToolX(S_STOP_X);
  const uint8_t nav=press && !UI_SMALL && w.y<UI_NAV_H ?
                    AppLcdUi_HitButton(w.x,w.y):UI_NO_BUTTON;
  if(back || stop || nav!=UI_NO_BUTTON) {
    AppTool_CancelSample(tool_kind);
    if(stop || (tool_guide_requested && free_mode)) AppLocalControl_Request(APP_LOCAL_STOP);
    tool_guide_requested=0;
    if(nav!=UI_NO_BUTTON) {
      if(ui_buttons[nav].page==UI_PAGE_COUNT) {
        if(ui_buttons[nav].action!=UI_ACT_TAB_INFO || ui_page!=UI_PAGE_INFO)
          (void)AppLcdUi_HandleTouch(0);
        tool_open=0;
      }
    } else if(back) ToolPage_Back();
    tool_redraw=1;w.press=0;
  }
  if(!tool_open) return;
  if(w.press && tool_page==TOOL_AUTO && AppTool_AutoActive()) {
    ToolPage_Auto(w,0,NULL);
    w.press=0;
  }
  (void)AppTool_Flush();
  AppTool_SampleTick(tool_kind);
  s=AppTool_Status(tool_kind);
  static uint8_t was_running;
  if(tool_page==TOOL_AUTO && ((!tool_redraw && was_running) || before==TOOL_AUTO_RUNNING) && !AppTool_AutoActive() &&
     (s->state==TOOL_FIT_READY || s->state==TOOL_RESIDUAL || s->state==TOOL_SPREAD)) {
    tool_page=TOOL_RESULT;tool_redraw=1;w.press=0;
  }
  was_running=AppTool_AutoActive();
  if(tool_page==TOOL_ROWS && before==TOOL_CAPTURING && s->state==TOOL_RECORDED) {
    const unsigned per=ToolPage_RowsPerPage();
    if(tool_kind==TOOL_TCP && !AppTool_TcpComplete()) {
      for(unsigned r=0;r<AppTool_TcpGoal();++r) if(AppTool_PosIndex(r)<0) {tool_selected_row=r;break;}
    } else if(tool_kind==TOOL_PAYLOAD && s->poses>tool_previous_count) tool_selected_row=s->poses-1;
    if(tool_selected_row!=UINT32_MAX) tool_first=tool_selected_row/per*per;
  }
  static uint8_t lastmode,last_pending,last_unsaved,last_failed;
  static const char *last_hint;
  const uint8_t unsaved=AppTool_Unsaved(),failed=AppTool_FlashFailed();
  if(!unsaved && !failed && (tool_edit==TOOL_EDIT_FLASH || tool_edit==TOOL_EDIT_UNSAVED)) tool_edit=TOOL_EDIT_OK;
  const char *hint=ToolPage_Hint(mode,pending,&local);
  const int changed=tool_previous_count!=s->poses || s->state!=before || s->auto_pose!=pose ||
    phase!=AppTool_AutoPhase() || last_unsaved!=unsaved || last_failed!=failed || last_pending!=pending;
  tool_previous_count=s->poses;
  if(tool_redraw || press || changed || mode!=lastmode || last_hint!=hint) {
    lastmode=mode;last_hint=hint;last_unsaved=unsaved;last_failed=failed;last_pending=pending;
    if(w.press) ToolPage_Content(w,mode,pending,hold,hint);
    if(!tool_open) return;
    w.paint=1; w.press=0;
    const unsigned body=ToolY(S_TOP_H+1U);
    AppLcd_FillRect(0,body,AppLcd_PhysicalWidth(),AppLcd_PhysicalHeight()-body,T_BG);
    ToolPage_Header();
    ToolPage_Content(w,mode,pending,hold,ToolPage_Hint(mode,pending,&local));
    tool_redraw=0;
  }
  ToolPage_LiveBar((uint8_t)((HAL_GetTick()/500U)&1U));
}
