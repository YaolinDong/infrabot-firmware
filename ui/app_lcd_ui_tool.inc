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
  else if (tool_kind==TOOL_ORIENTATION)
    snprintf(line,sizeof(line),"%s  RPY deg: %ld %ld %ld",TR(label),
             lroundf(p->rpy_rad[0]*57.29578f), lroundf(p->rpy_rad[1]*57.29578f), lroundf(p->rpy_rad[2]*57.29578f));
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

/* Render and hit-test with the same rectangles, including on the 480 px panel. */
typedef struct { unsigned left,x,y; int paint,press; } ToolWidgets;
static int ToolButton(ToolWidgets w, unsigned x, unsigned y, unsigned width, unsigned height,
                      const char *label, int enabled)
{
  if (w.paint) {
    const uint16_t bg=enabled ? UI_BUTTON : UI_TAB;
    SmallUi_RoundRect(w.left+x,y,width,height,5,bg);
    SmallUi_Center(w.left+x,y+(height-16)/2,width,label,enabled?UI_TEXT:UI_DIM,bg);
  }
  return w.press && enabled && w.x>=x && w.x<x+width && w.y>=y && w.y<y+height;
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
  if (AppTool_Unsaved()) return "In use now; written to flash when drives are disabled";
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

static void ToolPage_Catalog(ToolWidgets w)
{
  const ArmToolLibrary *lib=AppTool_Library();
  const unsigned bottom=AppLcd_PhysicalHeight()-44U, per=(bottom-74U)/32U;
  const int view=tool_page==TOOL_VIEW_PICK;
  unsigned ids[TOOL_LIBRARY_SIZE+1]={TOOL_FLANGE_ID}, count=1;
  for (unsigned id=0;id<TOOL_LIBRARY_SIZE;++id)
    if(view ? lib->tools[id].name[0]!=0 : AppTool_Entry(id)!=NULL) ids[count++]=id;
  if(tool_first>=count) tool_first=((count-1)/per)*per;
  if(w.paint) {
    char line[80];snprintf(line,sizeof(line),"%s: %s r%u",TR("Active"),lib->applied.name,lib->applied.revision);
    ToolPage_Row(43,line,UI_HEADER);
    ToolPage_Row(bottom-20,view ? TR("RGB: tool X/Y/Z   Yellow: center of mass") : TR(ToolEditMessage()),UI_DIM);
  }
  for(unsigned i=tool_first;i<count && i<tool_first+per;++i) {
    unsigned id=ids[i], y=65U+32U*(i-tool_first);
    const ArmNamedTool *t=view && id<TOOL_LIBRARY_SIZE ? &lib->tools[id] : AppTool_Entry(id);
    if(w.paint) {
      char line[48];snprintf(line,sizeof(line),"%s   r%u%s",t->name,t->revision,id==lib->active && !memcmp(t,&lib->applied,sizeof(*t))?" *":"");
      ToolPage_Row(y+6,line,UI_TEXT);
    }
    if(ToolButton(w,312,y,164,29,view?TR("View"):TR("Open tool"),1)) {
      if(view) {tool_view_id=(int)id;tool_open=0;}
      else {tool_edit=AppTool_Edit(id);tool_page=TOOL_DETAIL;}
      return;
    }
  }
  if(ToolButton(w,0,bottom,62,39,"<",tool_first>0)) tool_first-=per;
  if(ToolButton(w,64,bottom,62,39,">",tool_first+per<count)) tool_first+=per;
  if(view) {
    if(ToolButton(w,136,bottom,340,39,TR("Follow active tool"),1)) {tool_view_id=-1;tool_open=0;}
  } else if(ToolButton(w,136,bottom,340,39,TR("New tool"),count<=TOOL_LIBRARY_SIZE)) ToolPage_KeyStart(1);
}

static void ToolPage_Name(ToolWidgets w)
{
  static const char *const rows[]={"1234567890","QWERTYUIOP","ASDFGHJKL-","ZXCVBNM_ "};
  unsigned n=strlen(tool_name_input);
  if (w.paint) {
    char title[64];
    snprintf(title,sizeof(title),"%s: %s_",TR("Tool name"),tool_name_input);
    ToolPage_Row(42,title,UI_HEADER);
  }
  for (unsigned r=0; r<4; ++r) {
    for (unsigned col=0; rows[r][col]; ++col) {
      char ch=rows[r][col];
      if (tool_lowercase && ch>='A' && ch<='Z') ch=(char)(ch-'A'+'a');
      const char label[2]={ch,0};
      if (ToolButton(w,col*48,62+r*35,45,32,ch==' '?"SP":label,n+1<sizeof(tool_name_input))) {
        tool_name_input[n]=ch; tool_name_input[n+1]=0; tool_edit=TOOL_EDIT_OK;
      }
    }
  }
  const unsigned bottom=AppLcd_PhysicalHeight()-42U;
  if (w.paint) ToolPage_Row(bottom-22,TR(ToolEditMessage()),UI_YELLOW);
  if (ToolButton(w,0,bottom,106,38,"Aa",1)) tool_lowercase=!tool_lowercase;
  if (ToolButton(w,110,bottom,112,38,TR("DEL"),n>0)) tool_name_input[n-1]=0;
  if (ToolButton(w,230,bottom,246,38,tool_creating?TR("Create draft"):TR("Rename"),n>0)) {
    tool_edit=AppTool_Name(tool_name_input,tool_creating);
    if (tool_edit==TOOL_EDIT_OK) { tool_page=TOOL_DETAIL; tool_first=0; }
  }
}

static void ToolPage_Count(ToolWidgets w)
{
  unsigned min=4;
  for (unsigned slot=4;slot<TOOL_TCP_MAX;++slot) if(AppTool_PosIndex(slot)>=0) min=slot+1;
  if (w.paint) {
    char line[64];
    snprintf(line,sizeof(line),"%s: %u",TR("TCP position points"),tool_goal);
    ToolPage_Row(61,line,UI_HEADER);
    ToolPage_Row(95,TR("Use four or more wrist orientations at one point"),UI_TEXT);
  }
  if (ToolButton(w,8,134,102,42,"-",tool_goal>min)) --tool_goal;
  if (ToolButton(w,118,134,102,42,"+",tool_goal<TOOL_TCP_MAX)) ++tool_goal;
  if (ToolButton(w,242,134,230,42,TR("Confirm count"),1) && AppTool_SetTcpGoal(tool_goal))
    tool_page=TOOL_ROWS;
}

static void ToolPage_SampleRow(unsigned y, unsigned i, const ToolSample *p)
{
  char a[70],b[70];
  if (tool_kind==TOOL_PAYLOAD) {
    snprintf(a,sizeof(a),"#%u q(deg) %ld %ld %ld %ld %ld %ld %ld",i+1,
      lroundf(p->q[0]*57.29578f),lroundf(p->q[1]*57.29578f),lroundf(p->q[2]*57.29578f),
      lroundf(p->q[3]*57.29578f),lroundf(p->q[4]*57.29578f),lroundf(p->q[5]*57.29578f),lroundf(p->q[6]*57.29578f));
    snprintf(b,sizeof(b),"cNm %ld %ld %ld %ld %ld %ld %ld",
      lroundf(p->torque[0]*100),lroundf(p->torque[1]*100),lroundf(p->torque[2]*100),
      lroundf(p->torque[3]*100),lroundf(p->torque[4]*100),lroundf(p->torque[5]*100),lroundf(p->torque[6]*100));
  } else {
    ArmIkPose flange;
    const float zero[3]={0};
    ArmIk_ToolPose(p->q,zero,zero,&flange,NULL,NULL);
    const float (*r)[3]=flange.rotation;
    char xyz[3][14];
    for (unsigned j=0; j<3; ++j) AppLcdUi_Fixed(xyz[j],sizeof(xyz[j]),flange.position[j]*1000.f,1);
    snprintf(a,sizeof(a),"P%u %sXYZ mm: %s %s %s",tool_kind==TOOL_TCP?p->slot+1U:(AppTool_Axis(i)?1U:2U),
      tool_kind==TOOL_ORIENTATION?(AppTool_Axis(i)?"+Z ":"+X "):"",
      xyz[0],xyz[1],xyz[2]);
    snprintf(b,sizeof(b),"RPY deg: %ld %ld %ld",lroundf(atan2f(r[2][1],r[2][2])*57.29578f),
      lroundf(atan2f(-r[2][0],hypotf(r[0][0],r[1][0]))*57.29578f),lroundf(atan2f(r[1][0],r[0][0])*57.29578f));
  }
  float residual=AppTool_PointError(tool_kind,i);
  if(residual>=0.f) {
    char error[14];AppLcdUi_Fixed(error,sizeof(error),tool_kind==TOOL_TCP?1000.f*residual:residual,2);
    if(tool_kind==TOOL_PAYLOAD) snprintf(b,sizeof(b),"RMS %s Nm   %s",error,TR("Tap for joints"));
    else {
      size_t n=strlen(b);snprintf(b+n,sizeof(b)-n,"  e %s mm",error);
    }
  }
  ToolPage_Row(y,a,UI_TEXT);
  ToolPage_Row(y+16,b,UI_DIM);
}

static unsigned ToolPage_RowsPerPage(void)
{
  const unsigned state_y=AppLcd_PhysicalHeight()-46U-44U-22U;
  return (state_y-85U)/36U;
}

static void ToolPage_NumberLoad(void)
{
  const float values[]={tool_manual.mass_kg,tool_manual.com_m[0],tool_manual.com_m[1],tool_manual.com_m[2],
    tool_manual.tcp_m[0],tool_manual.tcp_m[1],tool_manual.tcp_m[2],tool_manual.rpy_rad[0],
    tool_manual.rpy_rad[1],tool_manual.rpy_rad[2]};
  const float scale=tool_field<7?1000.f:57.2957795f;
  AppLcdUi_Fixed(tool_number,sizeof(tool_number),values[tool_field]*scale,2);
  tool_number_changed=0;
}
static int ToolPage_NumberKeep(void)
{
  if(!tool_number_changed) return 1;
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
static void ToolPage_Manual(ToolWidgets w)
{
  static const char *const fields[]={"Mass g","CoM X mm","CoM Y mm","CoM Z mm",
    "TCP X mm","TCP Y mm","TCP Z mm","Roll deg","Pitch deg","Yaw deg"};
  if(w.paint) {
    char line[64];snprintf(line,sizeof(line),"%s  %s",fields[tool_field],tool_number);
    ToolPage_Row(49,line,UI_HEADER);
    ToolPage_Row(77,tool_edit==TOOL_EDIT_OK?TR("Edit values then finish to draft"):TR("Invalid value"),UI_YELLOW);
  }
  const unsigned bottom=AppLcd_PhysicalHeight()-43;
  const char keys[]="1234567890.-";
  for(unsigned i=0;i<12;++i) {
    char key[]={keys[i],0};
    if(ToolButton(w,(i%6)*80,101+(i/6)*36,76,32,key,strlen(tool_number)+1<sizeof(tool_number))) {
      size_t n=strlen(tool_number);tool_number[n]=key[0];tool_number[n+1]=0;tool_number_changed=1;
    }
  }
  if(ToolButton(w,0,177,115,34,TR("Clear"),1)) {tool_number[0]=0;tool_number_changed=1;}
  if(ToolButton(w,120,177,115,34,TR("DEL"),tool_number[0]!=0)) {tool_number[strlen(tool_number)-1]=0;tool_number_changed=1;}
  int prev=ToolButton(w,0,bottom,95,39,"<",tool_field>0);
  int next=ToolButton(w,101,bottom,95,39,">",tool_field<9);
  int finish=ToolButton(w,206,bottom,270,39,TR("Finish to draft"),1);
  if(prev||next||finish) {
    if(!ToolPage_NumberKeep()) {tool_edit=TOOL_EDIT_NAME;return;}
    tool_edit=TOOL_EDIT_OK;
    if(finish) {tool_edit=AppTool_Manual(&tool_manual);tool_page=TOOL_DETAIL;}
    else {tool_field=next?tool_field+1:tool_field-1;ToolPage_NumberLoad();}
  }
}
/* Saving a draft also makes it the active tool: one step, as on other arms.
 * Both apply at once in IDLE HOLD; flash follows at the next disable. */
static void ToolPage_SaveAndUse(void)
{
  const unsigned id=AppTool_Editing();
  tool_edit=AppTool_Store();
  if(tool_edit==TOOL_EDIT_OK || tool_edit==TOOL_EDIT_FLASH) {
    const AppToolEdit used=AppTool_Use(id);
    if(used!=TOOL_EDIT_OK) tool_edit=used;
  }
}
static void ToolPage_Detail(ToolWidgets w)
{
  const ArmToolLibrary *lib=AppTool_Library();
  const ArmNamedTool *d=AppTool_Draft();
  const unsigned id=AppTool_Editing(),bottom=AppLcd_PhysicalHeight()-42;
  const int editable=id!=TOOL_FLANGE_ID;
  const int active=id==lib->active && !memcmp(&lib->applied,id==TOOL_FLANGE_ID?d:&lib->tools[id],sizeof(*d));
  if(w.paint) {
    char line[85];snprintf(line,sizeof(line),"%s: %s r%u   %s r%u%s",TR("Active"),lib->applied.name,
        lib->applied.revision,TR("Draft"),d->revision,AppTool_IsDirty()?" *":"");ToolPage_Row(43,line,UI_HEADER);
    snprintf(line,sizeof(line),"%ld g   CoM mm %ld / %ld / %ld",lroundf(d->profile.mass_kg*1000),
      lroundf(d->profile.com_m[0]*1000),lroundf(d->profile.com_m[1]*1000),lroundf(d->profile.com_m[2]*1000));
    ToolPage_Row(62,line,UI_TEXT);
    snprintf(line,sizeof(line),"TCP mm %ld / %ld / %ld   RPY %ld / %ld / %ld deg",
      lroundf(d->profile.tcp_m[0]*1000),lroundf(d->profile.tcp_m[1]*1000),lroundf(d->profile.tcp_m[2]*1000),
      lroundf(d->profile.rpy_rad[0]*57.29578f),lroundf(d->profile.rpy_rad[1]*57.29578f),lroundf(d->profile.rpy_rad[2]*57.29578f));
    ToolPage_Row(82,line,UI_TEXT);
    ToolPage_Row(bottom-22,TR(ToolEditMessage()),AppTool_FlashFailed()?UI_RED:UI_YELLOW);
  }
  if(ToolButton(w,0,104,155,32,TR("Payload ID"),editable)) OpenTool(TOOL_PAYLOAD);
  if(ToolButton(w,160,104,155,32,TR("TCP calibration"),editable)) OpenTool(TOOL_TCP);
  if(ToolButton(w,320,104,156,32,TR("Manual input"),editable)) {
    tool_manual=d->profile;tool_field=0;ToolPage_NumberLoad();tool_edit=TOOL_EDIT_OK;tool_page=TOOL_MANUAL;
  }
  if(ToolButton(w,0,140,116,32,TR("Rename"),editable)) ToolPage_KeyStart(0);
  if(ToolButton(w,120,140,116,32,TR("Duplicate"),1)) ToolPage_KeyStart(2);
  if(ToolButton(w,240,140,116,32,TR("DEL"),editable && id!=lib->active)) tool_page=TOOL_DELETE;
  if(ToolButton(w,360,140,116,32,TR("Discard"),editable && AppTool_IsDirty())) tool_page=TOOL_DISCARD;
  if(AppTool_IsDirty()) {
    if(ToolButton(w,0,bottom,476,39,TR("Save and use"),editable)) ToolPage_SaveAndUse();
  } else if(ToolButton(w,0,bottom,476,39,active?TR("In use"):TR("Use this tool"),!active))
    tool_edit=AppTool_Use(id);
}

static void ToolPage_ConfirmRemoval(ToolWidgets w)
{
  const int del=tool_page==TOOL_DELETE;
  if(w.paint) {
    ToolPage_Row(60,del?TR("Delete this tool and its samples?"):TR("Discard this draft and its samples?"),UI_YELLOW);
    ToolPage_Row(92,TR(ToolEditMessage()),UI_DIM);
  }
  if(ToolButton(w,8,140,220,40,TR("Cancel"),1)) tool_page=TOOL_DETAIL;
  if(ToolButton(w,240,140,228,40,del?TR("Confirm delete"):TR("Discard"),1)) {
    const unsigned id=AppTool_Editing();
    tool_edit=del?AppTool_Remove():AppTool_Discard();
    if(tool_edit==TOOL_EDIT_OK) {
      if(del && tool_view_id==(int)id) tool_view_id=-1;
      tool_page=TOOL_MANAGER;tool_first=0;
    }
  }
}

static void ToolPage_Method(ToolWidgets w)
{
  const char *const names[]={"Flange","+Z","+ZX"};
  if(w.paint) {
    ToolPage_Row(51,TR("2. Select TCP orientation method"),UI_HEADER);
    ToolPage_Row(77,TR("Flange axes, teach Z, or teach Z then X"),UI_DIM);
  }
  for(unsigned i=0;i<3;++i) if(ToolButton(w,160*i,114,154,48,names[i],1)) {
    AppTool_SetMethod((ToolAxesMethod)i);
    tool_kind=TOOL_ORIENTATION;tool_first=0;
    if(i==TOOL_AXES_FLANGE) {
      AppTool_Solve(TOOL_ORIENTATION);
      tool_page=TOOL_RESULT;
      if(tool_wizard) tool_kind=TOOL_TCP;
    } else tool_page=TOOL_ROWS;
    tool_previous_count=AppTool_Status(tool_kind)->poses;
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
static void ToolPage_Rows(ToolWidgets w,int can_record)
{
  unsigned count=ToolPage_RowCount(),per=ToolPage_RowsPerPage();
  const AppToolStatus *s=AppTool_Status(tool_kind);
  const int editing=s->state!=TOOL_CAPTURING && s->state!=TOOL_HOLDING;
  if(tool_first>=count) tool_first=count?((count-1)/per)*per:0;
  if(w.paint) {
    unsigned visible=s->poses;
    if(tool_kind==TOOL_ORIENTATION) {
      visible=0;
      for(unsigned r=0;r<count;++r) visible+=ToolPage_Index(r)>=0;
    }
    char line[50];snprintf(line,sizeof(line),"%s %u / %u",TR("Poses"),visible,count);
    if(tool_kind==TOOL_PAYLOAD) snprintf(line,sizeof(line),"%s %u",TR("Poses"),s->poses);
    ToolPage_Row(47,line,UI_HEADER);
  }
  if(tool_kind==TOOL_TCP && ToolButton(w,136,40,105,27,TR("Count"),editing)) {
    tool_goal=AppTool_TcpGoal();tool_page=TOOL_COUNT;return;
  }
  if(ToolButton(w,350,40,57,27,"<",tool_first>0 && editing)) tool_first-=per;
  if(ToolButton(w,414,40,62,27,">",tool_first+per<count && editing)) tool_first+=per;
  for(unsigned r=tool_first;r<count && r<tool_first+per;++r) {
    unsigned y=85+(r-tool_first)*36;
    int index=ToolPage_Index(r);
    if(w.paint) {
      if(index>=0) ToolPage_SampleRow(y,(unsigned)index,AppTool_Sample(tool_kind,(unsigned)index));
      else {
        char label[32];
        snprintf(label,sizeof(label),"P%u  %s",r+1,tool_kind==TOOL_ORIENTATION?(r?"+X":"+Z"):TR("Not taught"));
        ToolPage_Row(y+7,label,UI_DIM);
      }
    }
    if(w.paint && tool_selected_row==r) AppLcd_FillRect(w.left,y,4,32,UI_YELLOW);
    if(w.press && w.x<332 && w.y>=y && w.y<y+32 && index>=0 && editing) {
      tool_selected_row=r;tool_page=TOOL_POINT_DETAIL;return;
    }
    if(ToolButton(w,336,y,79,32,index<0?TR("Record"):TR("Retake"),can_record && editing)) {
      tool_selected_row=r;
      AppTool_RecordAt(tool_kind,tool_kind==TOOL_ORIENTATION?(r==0):r);
      return;
    }
    if(ToolButton(w,418,y,58,32,TR("DEL"),editing && index>=0)) {
      AppTool_DeleteSample(tool_kind,(unsigned)index);return;
    }
  }
}

static void ToolPage_PointDetail(ToolWidgets w)
{
  int index=ToolPage_Index(tool_selected_row);
  if(index<0) {tool_page=TOOL_ROWS;return;}
  const ToolSample *p=AppTool_Sample(tool_kind,(unsigned)index);
  if(!p) {tool_page=TOOL_ROWS;return;}
  if(w.paint) {
    char line[80],q[16],tau[16];
    const float error=AppTool_PointError(tool_kind,(unsigned)index);
    if(error>=0) {
      AppLcdUi_Fixed(q,sizeof(q),error*(tool_kind==TOOL_TCP?1000.f:1.f),2);
      snprintf(line,sizeof(line),"P%u   %s %s %s",tool_selected_row+1,TR("Residual"),q,tool_kind==TOOL_TCP?"mm":"Nm");
    } else snprintf(line,sizeof(line),"P%u",tool_selected_row+1);
    ToolPage_Row(46,line,UI_HEADER);
    for(unsigned j=0;j<7;++j) {
      AppLcdUi_Fixed(q,sizeof(q),p->q[j]*57.29578f,2);AppLcdUi_Fixed(tau,sizeof(tau),p->torque[j],3);
      snprintf(line,sizeof(line),"J%u   %s deg     %s Nm",j+1,q,tau);ToolPage_Row(69+j*20,line,UI_TEXT);
    }
  }
  const unsigned y=AppLcd_PhysicalHeight()-43;
  if(ToolButton(w,0,y,235,39,TR("Samples"),1)) tool_page=TOOL_ROWS;
  if(ToolButton(w,240,y,236,39,TR("Retake"),RobotController_OperationalStatus()==ROBOT_STATUS_IDLE_HOLD)) {
    AppTool_RecordAt(tool_kind,tool_kind==TOOL_ORIENTATION?(tool_selected_row==0):tool_selected_row);
    tool_page=TOOL_ROWS;
  }
}

/* Starting now moves the whole arm, including both transit legs. */
static void ToolPage_Auto(ToolWidgets w,int ready)
{
  const AppToolStatus *s=AppTool_Status(TOOL_PAYLOAD);
  const int running=AppTool_AutoActive();
  if(w.paint) {
    char line[90];
    ToolPage_Row(43,TR("Clear the entire arm path. About 2 min"),UI_HEADER);
    snprintf(line,sizeof(line),TR("Neutral > %u pose pairs > Neutral > Zero"),(unsigned)TOOL_AUTO_POSES);
    ToolPage_Row(62,line,UI_TEXT);
    if(running) {
      const char *stage;
      const ToolAutoPhase phase=AppTool_AutoPhase();
      switch (phase) {
        case TOOL_AUTO_APPROACH: stage=TR("Moving to neutral"); break;
        case TOOL_AUTO_RETURN: stage=TR("Returning to neutral"); break;
        case TOOL_AUTO_HOLD: stage=TR("Holding neutral before homing"); break;
        case TOOL_AUTO_HOME: stage=TR("Returning J1-J7 to zero"); break;
        default: {
          const int up=phase==TOOL_AUTO_BELOW || phase==TOOL_AUTO_INCREASING || phase==TOOL_AUTO_SAMPLE_UP;
          const int sample=phase==TOOL_AUTO_SAMPLE_UP || phase==TOOL_AUTO_SAMPLE_DOWN;
          const char *step=up ? (sample ? TR("Sampling up") : TR("Approach from below"))
                              : (sample ? TR("Sampling down") : TR("Approach from above"));
          snprintf(line,sizeof(line),TR("Pose %u/%u   %s   %u/2"),(unsigned)s->auto_pose+1U,
                   (unsigned)TOOL_AUTO_POSES,step,up?1U:2U);
          stage=line;
          break;
        }
      }
      ToolPage_Row(81,stage,UI_YELLOW);
    } else if (s->state==TOOL_AUTO_STOPPED && s->auto_result==TOOL_RUN_PAIR) {
      snprintf(line,sizeof(line),TR("Stopped. J%u approaches disagree"),(unsigned)s->auto_detail);
      ToolPage_Row(81,line,UI_ORANGE);
    } else if((s->state==TOOL_AUTO_STOPPED || s->state==TOOL_AUTO_REFUSED) && s->auto_result) {
      static const char *const why[]={"","Stopped by STOP","The controller refused the move",
        "A move failed; check the arm","The tool did not settle","Check calibration pose and limits"};
      ToolPage_Row(81,TR(s->auto_result<sizeof(why)/sizeof(*why)?why[s->auto_result]:""),UI_ORANGE);
    } else if (s->state==TOOL_RESIDUAL && s->quality.valid) {
      ToolPage_Row(81,TR("Open Results for rejection details"),UI_ORANGE);
    } else ToolPage_Row(81,TR("Keep tool mounted. Start in IDLE HOLD"),UI_DIM);
    ToolPage_Row(142,TR("Auto ID uses bare-arm gravity only"),UI_DIM);
  }
  if(running) {
    if(ToolButton(w,0,100,476,38,TR("Stop"),1)) AppTool_AutoStop();
  } else if(ToolButton(w,0,100,476,38,TR("Start identification"),ready)) AppTool_AutoStart();
}

/* A refused fit is diagnostic only. Do not show the old draft as the
 * newly measured mass, or offer a way to save the rejected candidate. */
static void ToolPage_PayloadRejected(const ToolFitReport *q)
{
  char line[96];
  ToolPage_Row(42,TR("Load rejected. Tool unchanged"),UI_ORANGE);
  if (q->issues & TOOL_CHECK_JOINT_RMS) {
    snprintf(line,sizeof(line),TR("J%u RMS %ld mNm (limit %ld)"),q->rms_joint+1U,
             lroundf(q->joint_rms*1000),lroundf(q->joint_limit*1000));
    ToolPage_Row(63,line,UI_YELLOW);
  } else if (q->valid) {
    snprintf(line,sizeof(line),"RMS mNm %ld -> %ld",lroundf(q->bare_rms*1000),lroundf(q->rms*1000));
    ToolPage_Row(63,line,UI_TEXT);
  }
  if (q->issues & TOOL_CHECK_MASS_SHIFT) {
    snprintf(line,sizeof(line),TR("Omitting J%u shifts mass by %ld g (limit %ld)"),
             q->omitted_joint+1U,lroundf(q->mass_shift_kg*1000),lroundf(q->mass_limit_kg*1000));
    ToolPage_Row(84,line,UI_YELLOW);
  } else if (q->issues & TOOL_CHECK_NO_REDUNDANCY) {
    snprintf(line,sizeof(line),TR("Cannot identify without J%u"),q->omitted_joint+1U);
    ToolPage_Row(84,line,UI_YELLOW);
  }
  ToolPage_Row(105,TR("Samples kept. Review or repeat ID"),UI_TEXT);
}

static void ToolPage_Result(ToolWidgets w,int ready)
{
  const AppToolStatus *s=AppTool_Status(tool_kind);
  if(w.paint && tool_kind==TOOL_PAYLOAD && !s->preview) {
    ToolPage_PayloadRejected(&s->quality);
  } else if(w.paint) {
    char line[90];
    ToolPage_Profile(s->preview?"Preview":"Draft",42,s->preview?&s->proposed:&AppTool_Draft()->profile);
    if(tool_kind==TOOL_TCP && tool_wizard) {
      const float *r=AppTool_Status(TOOL_ORIENTATION)->proposed.rpy_rad;
      snprintf(line,sizeof(line),"RPY deg  %ld / %ld / %ld",lroundf(r[0]*57.29578f),lroundf(r[1]*57.29578f),lroundf(r[2]*57.29578f));
      ToolPage_Row(60,line,UI_DIM);
    }
    if(s->quality.valid && tool_kind==TOOL_TCP) {
      char a[14],b[14],c[14],d[14];
      AppLcdUi_Fixed(a,sizeof(a),s->rms*1000,2);AppLcdUi_Fixed(b,sizeof(b),s->quality.mean*1000,2);
      AppLcdUi_Fixed(c,sizeof(c),s->quality.max*1000,2);AppLcdUi_Fixed(d,sizeof(d),s->quality.min*1000,2);
      snprintf(line,sizeof(line),"mm: RMS %s  mean %s  min %s",a,b,d);ToolPage_Row(81,line,UI_TEXT);
      snprintf(line,sizeof(line),"max %s mm  P%u",c,AppTool_Sample(tool_kind,s->quality.worst)->slot+1);
      if(s->verified) {AppLcdUi_Fixed(c,sizeof(c),s->validation_m*1000,2);
        size_t n=strlen(line);snprintf(line+n,sizeof(line)-n,"   %s %s mm",TR("Check"),c);}
      ToolPage_Row(101,line,UI_YELLOW);
    } else if(s->quality.valid && tool_kind==TOOL_PAYLOAD) {
      snprintf(line,sizeof(line),"RMS mNm %ld -> %ld",lroundf(s->quality.bare_rms*1000),lroundf(s->rms*1000));
      ToolPage_Row(65,line,UI_TEXT);
      snprintf(line,sizeof(line),"max J%u / P%u: %ld mNm",s->quality.peak_joint+1,s->quality.peak_pose+1,
        lroundf(s->quality.peak_joint_error*1000));ToolPage_Row(85,line,UI_YELLOW);
      if(s->split_valid) {snprintf(line,sizeof(line),"%s %ld / %ld g",TR("Half sets"),lroundf(s->half_mass[0]*1000),
         lroundf(s->half_mass[1]*1000));ToolPage_Row(104,line,UI_TEXT);}
    } else if(tool_kind==TOOL_ORIENTATION) {
      char err[16];AppLcdUi_Fixed(err,sizeof(err),s->rms*57.29578f,2);
      snprintf(line,sizeof(line),"90deg error: %s deg",err);ToolPage_Row(78,line,UI_TEXT);
    }
  }
  if(ToolButton(w,0,125,150,30,TR("Worst point"),s->quality.valid && s->state!=TOOL_CAPTURING)) {
    unsigned row=s->quality.worst;
    if(tool_kind==TOOL_TCP) row=AppTool_Sample(tool_kind,row)->slot;
    tool_selected_row=row;tool_first=row/ToolPage_RowsPerPage()*ToolPage_RowsPerPage();tool_page=TOOL_ROWS;
  }
  if(tool_kind==TOOL_TCP && ToolButton(w,155,125,160,30,TR("Check new pose"),ready && s->preview && s->state!=TOOL_CAPTURING))
    AppTool_CheckTcp();
}

static void ToolPage_Frame(uint8_t was_touched)
{
  const unsigned left=(AppLcd_PhysicalWidth()-480U)/2U,bottom=AppLcd_PhysicalHeight()-46U,motion_y=bottom-44U;
  int press=ui_touch.touched && !was_touched && ui_touch.x>=left && ui_touch.x<left+480U;
  ToolWidgets w={left,press?(unsigned)ui_touch.x-left:0,ui_touch.y,0,press};
  uint8_t mode=RobotController_OperationalStatus();
  AppLocalControlStatus local;AppLocalControl_Status(&local);
  const uint16_t guide_bit=1U<<APP_LOCAL_TOOL_FREE;
  const int pending=(local.pending_actions & (guide_bit|(1U<<APP_LOCAL_STOP)))!=0;
  const int ready=mode==ROBOT_STATUS_IDLE_HOLD && !pending;
  /* TCP points and taught axes record from hand-guiding too (hold first). */
  const int guided=mode==ROBOT_STATUS_GRAVITY_FREE && !pending;
  const int can_hold=mode==ROBOT_STATUS_GRAVITY_FREE || mode==ROBOT_STATUS_GRAVITY_LOCK ||
    mode==ROBOT_STATUS_JOINT_IMPEDANCE || mode==ROBOT_STATUS_CARTESIAN_IMPEDANCE ||
    mode==ROBOT_STATUS_JOINT_ADMITTANCE || mode==ROBOT_STATUS_CARTESIAN_ADMITTANCE;
  const AppToolStatus *s=AppTool_Status(tool_kind);
  AppToolState before=s->state;
  const uint8_t auto_pose=s->auto_pose;
  const ToolAutoPhase phase=AppTool_AutoPhase();
  if(press && w.y<40 && (w.x<72 || w.x>=400)) {
    /* Ends a sample, a one-tap record or the automatic routine; the STOP
     * button also stops whatever else moves the arm. */
    AppTool_CancelSample(tool_kind);
    if(w.x>=400 || (tool_guide_requested && (mode==ROBOT_STATUS_GRAVITY_FREE || (local.pending_actions&guide_bit))))
      AppLocalControl_Request(APP_LOCAL_STOP);
    tool_guide_requested=0;
    if(w.x<72) {
      switch(tool_page) {
        case TOOL_VIEW_PICK:case TOOL_MANAGER:tool_open=0;break;
        case TOOL_DETAIL:tool_first=0;tool_page=TOOL_MANAGER;break;
        case TOOL_KEYBOARD:tool_page=tool_creating==1?TOOL_MANAGER:TOOL_DETAIL;break;
        case TOOL_POINT_DETAIL:tool_page=TOOL_ROWS;break;
        case TOOL_ROWS:tool_page=tool_kind==TOOL_PAYLOAD?TOOL_AUTO:TOOL_DETAIL;break;
        case TOOL_METHOD:
          if(tool_wizard) {tool_kind=TOOL_TCP;tool_first=0;tool_page=TOOL_ROWS;}
          else tool_page=TOOL_DETAIL;
          break;
        case TOOL_RESULT:tool_page=tool_kind==TOOL_PAYLOAD?TOOL_AUTO:TOOL_ROWS;break;
        default:tool_page=TOOL_DETAIL;break;
      }
    }
    tool_redraw=1;w.press=0;
  }
  if(!tool_open) return;
  /* Consume the displayed Stop button before a dwell can dispatch the
   * next move or a finished run can replace this page under the finger. */
  if(w.press && tool_page==TOOL_AUTO && AppTool_AutoActive()) {
    ToolPage_Auto(w,ready);
    w.press=0;
  }
  /* Library changes reach flash as soon as every drive is disabled. */
  const int was_unsaved=AppTool_Unsaved(),was_failed=AppTool_FlashFailed();
  (void)AppTool_Flush();
  AppTool_SampleTick(tool_kind);
  s=AppTool_Status(tool_kind);
  /* Show the result or the reason it cannot be used. A STOP stays here. */
  static uint8_t was_running;
  if(tool_page==TOOL_AUTO && (was_running || before==TOOL_AUTO_RUNNING) && !AppTool_AutoActive() &&
     (s->state==TOOL_FIT_READY || s->state==TOOL_RESIDUAL || s->state==TOOL_SPREAD)) {
    w.press=0;
    tool_page=TOOL_RESULT;
    tool_redraw=1;
  }
  was_running=(uint8_t)AppTool_AutoActive();
  int changed=tool_previous_count!=s->poses || s->state!=before || s->auto_pose!=auto_pose || phase!=AppTool_AutoPhase() ||
              was_unsaved!=AppTool_Unsaved() || was_failed!=AppTool_FlashFailed();
  tool_previous_count=s->poses;
  static uint8_t lastmode;
  static const char *last_hint;
  const char *hint=ToolPage_Hint(mode,pending,&local);
  if(!tool_redraw && !press && !changed && mode==lastmode && last_hint==hint) return;
  lastmode=mode;last_hint=hint;
  /* Process the edge once, then paint the resulting page with its current data. */
  for(unsigned pass=w.press?0:1;pass<2;++pass) {
    w.paint=pass==1; w.press=pass==0;
    s=AppTool_Status(tool_kind);
    if(w.paint) {
      AppLcd_FillRect(0,0,AppLcd_PhysicalWidth(),AppLcd_PhysicalHeight(),UI_BG);
      SmallUi_PaintToolButton(left,0,72,"<",UI_BUTTON);
      SmallUi_PaintToolButton(left+400,0,80,TR("STOP"),S_STOP);
      const char *title=tool_page==TOOL_VIEW_PICK?"Preview tool":tool_page==TOOL_MANAGER?"Tool library":
        tool_page==TOOL_KEYBOARD?"Tool name":tool_page==TOOL_DETAIL?"Tool profile":
        tool_page==TOOL_MANUAL?"Manual input":tool_kind==TOOL_PAYLOAD?"Payload ID":"TCP calibration";
      char header[64];snprintf(header,sizeof(header),"%s | %s",TR(title),AppTool_Draft()->name);
      SmallUi_Label(left+80,12,header,UI_HEADER,UI_BG);
    }
    switch(tool_page) {
      case TOOL_MANAGER:case TOOL_VIEW_PICK:ToolPage_Catalog(w);continue;
      case TOOL_KEYBOARD:ToolPage_Name(w);continue;
      case TOOL_DETAIL:ToolPage_Detail(w);continue;
      case TOOL_DELETE:case TOOL_DISCARD:ToolPage_ConfirmRemoval(w);continue;
      case TOOL_MANUAL:ToolPage_Manual(w);continue;
      case TOOL_COUNT:ToolPage_Count(w);continue;
      case TOOL_METHOD:ToolPage_Method(w);continue;
      case TOOL_POINT_DETAIL:ToolPage_PointDetail(w);continue;
      default:break;
    }
    const ToolPage page=tool_page;
    const int collecting=s->state==TOOL_CAPTURING || s->state==TOOL_HOLDING || AppTool_AutoActive();
    if(ToolButton(w,0,motion_y,236,40,TR("Hand-guide"),ready && !collecting)) {
      AppLocalControl_Request(APP_LOCAL_TOOL_FREE);tool_guide_requested=1;continue;
    }
    if(ToolButton(w,240,motion_y,236,40,TR("Hold here"),!AppTool_AutoActive() && (can_hold || (local.pending_actions&guide_bit)))) {
      AppTool_CancelSample(tool_kind);AppLocalControl_Request(APP_LOCAL_STOP);tool_guide_requested=0;continue;
    }
    if(page==TOOL_RESULT) ToolPage_Result(w,ready);
    else if(page==TOOL_AUTO) ToolPage_Auto(w,ready);
    else ToolPage_Rows(w,ready || (guided && tool_kind!=TOOL_PAYLOAD));
    if(w.paint && page==TOOL_ROWS) ToolPage_Row(68,TR(hint),UI_DIM);
    if(w.paint) {
      char line[96];snprintf(line,sizeof(line),"%s | %s",TR(SmallUi_StateName(mode)),TR(tool_state_text[s->state]));
      ToolPage_Row(motion_y-21,line,UI_YELLOW);
    }
    if(collecting) continue;
    if(page==TOOL_AUTO) {
      /* The fitted result, the measured poses, and hand-guided poses. */
      if(ToolButton(w,0,bottom,236,40,TR("Samples"),s->poses>0)) {tool_first=0;tool_page=TOOL_ROWS;}
      if(ToolButton(w,240,bottom,236,40,TR("Results"),s->preview || s->quality.valid)) tool_page=TOOL_RESULT;
    } else if(page==TOOL_RESULT) {
      if(ToolButton(w,0,bottom,202,40,TR("Samples"),1)) tool_page=TOOL_ROWS;
      int valid=s->preview && !s->quality.issues && (!s->verified || s->validation_m<=.005f);
      if(tool_wizard && tool_kind==TOOL_TCP) valid=valid && AppTool_Status(TOOL_ORIENTATION)->preview;
      if(ToolButton(w,208,bottom,268,40,TR("Finish to draft"),valid)) {
        AppTool_Save(tool_kind);
        if(tool_wizard && tool_kind==TOOL_TCP) AppTool_Save(TOOL_ORIENTATION);
        tool_page=TOOL_DETAIL;
      }
    } else {
      if(tool_kind==TOOL_PAYLOAD && ToolButton(w,0,bottom,224,40,TR("Add pose"),ready)) AppTool_StartSample(tool_kind);
      const char *label=tool_kind==TOOL_TCP?"Next: orientation":tool_kind==TOOL_ORIENTATION?"Review TCP":"Compute payload";
      const int complete=tool_kind!=TOOL_TCP || AppTool_TcpComplete();
      if(ToolButton(w,230,bottom,246,40,TR(label),complete && (ready || guided || mode==ROBOT_STATUS_DISABLED))) {
        AppTool_Solve(tool_kind);
        if(tool_kind==TOOL_TCP && s->preview) tool_page=TOOL_METHOD;
        else {
          tool_page=TOOL_RESULT;
          if(tool_kind==TOOL_ORIENTATION && tool_wizard && s->preview) tool_kind=TOOL_TCP;
        }
      }
    }
  }
  tool_redraw=0;
}
