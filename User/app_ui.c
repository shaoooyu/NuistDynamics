#include "app_ui.h"

#include "app_control.h"
#include "app_debug.h"
#include "app_fault.h"
#include "app_storage.h"
#include "app_config.h"
#include "app_capture.h"
#include "app_identify.h"
#include "config.h"
#include "driver_comm.h"
#include "driver_imu.h"
#include "driver_key.h"
#include "driver_motor.h"
#include "driver_tft.h"
#include "main.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define UI_ROWS 19U
#define UI_TOP 8U
#define UI_COLS 18U
#define UI_RETRY_MS 100U
#define UI_FAULT_PAGE_ROWS 5U
#define DEG_PER_RAD 57.2957795131f
/* One alignment grid across all pages; color carries focus and health only. */
#define UI_MUTED       0xA535U
#define UI_ACCENT      0x6E9FU
#define UI_TEXT        0xFFFFU
#define UI_PANEL       0x10C4U
#define UI_SELECTED    0x19ABU
#define UI_GOOD        0x5EACU
#define UI_WARNING     0xFDC8U
#define UI_STATE_OFF    0x3186U
#define UI_STATE_ON     0x1B68U
#define UI_STATE_WAIT   0x8B20U
#define UI_STATE_FAULT  0xA145U

typedef enum {
    PAGE_HOME, PAGE_MENU, PAGE_PARAMS, PAGE_LOOP,
    PAGE_DIAG, PAGE_SLOTS, PAGE_CALIBRATION, PAGE_PROFILES, PAGE_EXPERIMENT, PAGE_MARGIN, PAGE_REAR
} ui_page_t;

typedef tft_ui_band_t ui_row_t;

typedef struct {
    app_control_mode_t mode;
    unsigned dynamic_mode;
    app_momentum_debug_t momentum;
    unsigned momentum_mode;
    bool balance_requested;
    uint32_t faults;
    driver_imu_data_t imu;
    driver_motor_feedback_t motor[DRIVER_MOTOR_COUNT];
    uint16_t vbus_mv;
    driver_motor_protocol_feedback_t rear;
    bool rear_prepared, rear_stopped, rear_busy;
    app_control_rear_status_t rear_control;
    driver_comm_command_t command;
    bool motor_stop_valid;
    driver_motor_stop_reason_t motor_stop_reason;
    uint16_t motor_stop_status;
    uint32_t now;
} ui_snapshot_t;

static ui_page_t page;
static unsigned int selection;
static unsigned int fault_page;
static unsigned int fault_pages;
static unsigned int step_index;
static double edit_value;
static double edit_original;
static bool editing;
static bool balance_start_armed;
static bool loading_slot;
static bool refresh_needed;
static uint32_t last_refresh;
static const char *notice;
static ui_snapshot_t snapshot;
static ui_row_t wanted[UI_ROWS];
static ui_row_t displayed[UI_ROWS];
static bool displayed_valid[UI_ROWS];
static ui_row_t submitted;
static unsigned int submitted_row;
static unsigned int scan_row;
static bool drawing;
static bool retry_wait;
static uint32_t retry_since;

static const double steps[] = {0.000001, 0.00001, 0.0001, 0.001, 0.01, 0.1, 1.0, 10.0};

/* Page content is kept as data wherever the navigation and the drawing use
 * the same labels.  This avoids a second copy of the menu tree silently
 * drifting away from the key handler. */
typedef struct {
    const char *label;
    const char *description;
} ui_list_item_t;

typedef enum {
    ROOT_PARAMS,
    ROOT_STATUS,
    ROOT_DIAGNOSTICS,
    ROOT_PROFILES,
    ROOT_FOC_PREPARE
} ui_root_action_t;

typedef struct {
    ui_list_item_t item;
    ui_root_action_t action;
} ui_root_item_t;

static const ui_root_item_t root_items[] = {
    {{"CONTROL", "Actual / draft"}, ROOT_PARAMS},
    {{"STATUS", "Live measurements"}, ROOT_STATUS},
    {{"DIAG", "Links and faults"}, ROOT_DIAGNOSTICS},
    {{"PROFILE", "Save / load slots"}, ROOT_PROFILES},
    {{"EXPERIMENT", "Host coordinated"}, ROOT_FOC_PREPARE}
};

static const struct {
    uint32_t mask;
    const char *text;
} fault_labels[] = {
    {APP_FAULT_IMU_TIMEOUT, "IMU TIMEOUT"},
    {APP_FAULT_MOTOR_TIMEOUT, "MOTOR TIMEOUT"},
    {APP_FAULT_MOTOR_ERROR, "MOTOR ERROR"},
    {APP_FAULT_CONTROL, "CONTROL OUTPUT"},
    {APP_FAULT_FALL, "FALL / ARM ANGLE"},
    {APP_FAULT_OVERSPEED, "WHEEL OVERSPEED"},
    {APP_FAULT_ARMING_TIMEOUT, "ARMING TIMEOUT"}
};

static void capture_snapshot(void)
{
    /* Only copy data while interrupts are masked. Sample time after copying
     * timestamps; format strings and submit TFT work with interrupts enabled. */
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    snapshot.mode = app_control_mode;
    snapshot.dynamic_mode = app_balance_dynamic_mode();
    snapshot.momentum = app_balance_debug.momentum;
    snapshot.momentum_mode = (unsigned)app_balance_current_tuning()->momentum.mode;
    snapshot.balance_requested = app_control_balance_requested();
    snapshot.faults = app_fault_flags;
    snapshot.imu = driver_imu_data;
    for (unsigned int i = 0; i < DRIVER_MOTOR_COUNT; ++i) {
        snapshot.motor[i] = driver_motor_feedback[i];
    }
    snapshot.rear = driver_motor_protocol_feedback[DRIVER_MOTOR_REAR_WHEEL];
    snapshot.rear_prepared = driver_motor_prepared_for(DRIVER_MOTOR_REAR_WHEEL);
    snapshot.rear_stopped = driver_motor_stopped_for(DRIVER_MOTOR_REAR_WHEEL);
    snapshot.rear_busy = driver_motor_busy_for(DRIVER_MOTOR_REAR_WHEEL);
    snapshot.rear_control = app_control_rear_status();
    snapshot.command = driver_comm_command;
    snapshot.vbus_mv = driver_motor_protocol_feedback[DRIVER_MOTOR_REACTION_WHEEL].vbus_mv;
    /* Copy only the frozen fields used on screen, not the full CAN report. */
    snapshot.motor_stop_valid = driver_motor_diag.first_stop.valid != 0U;
    snapshot.motor_stop_reason = driver_motor_diag.first_stop.reason;
    snapshot.motor_stop_status = driver_motor_diag.first_stop.peer.status;
    snapshot.now = HAL_GetTick();
    __set_PRIMASK(irq_state);
}

static bool fresh(bool valid, uint32_t timestamp, uint32_t timeout)
{
    return valid && (uint32_t)(snapshot.now - timestamp) <= timeout;
}

static const char *link_state(bool valid, uint32_t timestamp, uint32_t timeout)
{
    return !valid ? "--" : fresh(valid, timestamp, timeout) ? "OK" : "OLD";
}

static const char *mode_name(void)
{
    switch (snapshot.mode) {
    case APP_CONTROL_STOP: return "STOP";
    case APP_CONTROL_ARMING: return "ARMING";
    case APP_CONTROL_BALANCE: return "BALANCE";
    case APP_CONTROL_FAULT: return "FAULT";
    case APP_CONTROL_PREPARING: return "FOC INIT";
    case APP_CONTROL_REAR_TEST: return "REAR";
    default: return "UNKNOWN";
    }
}

static bool has_fault(void)
{
    return snapshot.faults != 0U || snapshot.mode == APP_CONTROL_FAULT ||
           snapshot.motor[DRIVER_MOTOR_REACTION_WHEEL].fault;
}

/* Screen labels fit one 18-character row; meanings match the UART reasons. */
static const char *motor_stop_text(void)
{
    switch (snapshot.motor_stop_reason) {
    case MOTOR_STOP_CAN_ERROR: return "CAN ERROR";
    case MOTOR_STOP_SCHEDULER_GAP: return "CONTROL TICK GAP";
    case MOTOR_STOP_TX_TIMEOUT: return "CAN TX TIMEOUT";
    case MOTOR_STOP_FEEDBACK_TIMEOUT: return "M1 FEEDBACK LOST";
    case MOTOR_STOP_ACK_TIMEOUT: return "M1 ACK TIMEOUT";
    case MOTOR_STOP_START_TIMEOUT: return "M1 START TIMEOUT";
    case MOTOR_STOP_OVERSPEED: return "WHEEL OVERSPEED";
    case MOTOR_STOP_TX_REJECTED: return "CAN TX REJECTED";
    case MOTOR_STOP_CONFIRM_TIMEOUT: return "M1 STOP TIMEOUT";
    case MOTOR_STOP_BRAKE_TIMEOUT: return "M1 BRAKE TIMEOUT";
    default: return "M1 STOP / OTHER";
    }
}

static const char *fault_summary(void)
{
    for (unsigned int i = 0U; i < sizeof(fault_labels) / sizeof(fault_labels[0]); ++i) {
        if (!(snapshot.faults & fault_labels[i].mask)) continue;
        if ((fault_labels[i].mask == APP_FAULT_MOTOR_ERROR ||
             fault_labels[i].mask == APP_FAULT_MOTOR_TIMEOUT) && snapshot.motor_stop_valid)
            return motor_stop_text();
        return fault_labels[i].text;
    }
    if (snapshot.motor[DRIVER_MOTOR_REACTION_WHEEL].fault)
        return snapshot.motor_stop_valid ? motor_stop_text() : "MOTOR ERROR";
    return "UNKNOWN FAULT";
}

/* Fields own pixel bounds and alignment, independently of DMA strip size. */
static void field(unsigned int index, unsigned int slot, unsigned int x,
                  unsigned int width, uint16_t color, tft_ui_align_t align,
                  const char *text)
{
    if (index >= UI_ROWS || slot >= TFT_UI_SPANS) return;
    tft_ui_span_t *s = &wanted[index].spans[slot];
    memset(s, 0, sizeof(*s));
    s->x = (uint16_t)x;
    s->width = (uint16_t)width;
    s->fg = color;
    s->align = align;
    (void)snprintf(s->text, sizeof(s->text), "%.*s", (int)(width / 12U), text);
}

static void row(unsigned int index, uint16_t color, const char *format, ...)
{
    if (index >= UI_ROWS || format == NULL) return;
    char text[UI_COLS + 1U];
    va_list args;
    va_start(args, format);
    (void)vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    memset(&wanted[index], 0, sizeof(wanted[index]));
    field(index, 0U, 12U, 216U, color, TFT_UI_LEFT, text);
    wanted[index].spans[0].compact = color == UI_MUTED;
}

static void number(char *out, size_t capacity, double value, unsigned int decimals);

/* A numeric field is two strips high. Long values fall back as a whole to
 * regular type; no sign or significant digit is silently clipped. */
static void metric(unsigned int index, unsigned int slot, unsigned int x,
                   unsigned int width, float value, unsigned int decimals,
                   bool valid, uint16_t color)
{
    char text[16];
    number(text, sizeof(text), valid ? value : NAN, decimals);
    if (strlen(text) * 12U > width) strcpy(text, "OVR");
    field(index, slot, x, width, valid && isfinite(value) ? color : UI_WARNING,
          TFT_UI_RIGHT, text);
    tft_ui_span_t *s = &wanted[index].spans[slot];
    s->large = strlen(text) * 20U <= width;
    s->bold = true;
    if (s->large) {
        wanted[index + 1U].spans[slot] = *s;
        wanted[index + 1U].spans[slot].part = 1U;
    }
}

/* newlib-nano has no float printf. Bound before casting, retaining the sign
 * of negative fractional numbers, including values rounded to zero. */
static void number(char *out, size_t capacity, double value, unsigned int decimals)
{
    static const unsigned long powers[] = {1UL, 10UL, 100UL, 1000UL, 10000UL, 100000UL, 1000000UL};
    unsigned long scale = powers[decimals];
    /* Scale in double so six decimals still round correctly near 999. */
    double magnitude = fabs(value) * (double)scale;
    if (!isfinite(value)) {
        (void)snprintf(out, capacity, "--");
    } else if (!isfinite(magnitude) || magnitude > 999999999.0) {
        (void)snprintf(out, capacity, "OVR");
    } else {
        unsigned long rounded = (unsigned long)(magnitude + 0.5);
        if (decimals == 0U) {
            (void)snprintf(out, capacity, "%s%lu", signbit(value) ? "-" : "+", rounded);
        } else {
            (void)snprintf(out, capacity, "%s%lu.%0*lu", signbit(value) ? "-" : "+",
                           rounded / scale, (int)decimals, rounded % scale);
        }
    }
}

static void section(unsigned int index, const char *title, const char *detail)
{
    row(index, UI_MUTED, "");
    field(index, 0U, 12U, 132U, UI_ACCENT, TFT_UI_LEFT, title);
    field(index, 1U, 144U, 84U, UI_MUTED, TFT_UI_RIGHT, detail);
    wanted[index].spans[0].compact = true;
    wanted[index].spans[1].compact = true;
}

static const char *control_title(void);
static const char *page_title(void)
{
    switch (page) {
    case PAGE_HOME: return app_balance_current_tuning()->lqr.mode==2 ? "LQR ON" : snapshot.dynamic_mode == 2U ? "DYN ON" : snapshot.dynamic_mode == 1U ? "DYN SH" : "DYN OFF";
    case PAGE_MENU: return "MENU";
    case PAGE_PARAMS: return "CONTROL";
    case PAGE_EXPERIMENT: return "EXPERIMENT";
    case PAGE_REAR: return "REAR MOTOR";
    case PAGE_MARGIN: return "MARGINS";
    case PAGE_LOOP: return control_title();
    case PAGE_DIAG: return "DIAGNOSTICS";
    case PAGE_SLOTS: return "SLOTS";
    case PAGE_CALIBRATION: return "CALIB";
    case PAGE_PROFILES: return "PROFILE";
    default: return "NUIST";
    }
}

static void header(void)
{
    /* Eleven native large cells fit DIAGNOSTICS without abbreviation. */
    field(0U, 0U, 10U, page == PAGE_HOME ? 120U : 220U,
          UI_TEXT, TFT_UI_LEFT, page_title());
    wanted[0].spans[0].large = page!=PAGE_HOME || strlen(page_title())<=6;
    wanted[0].spans[0].bold = true;
    if(wanted[0].spans[0].large) { wanted[1].spans[0] = wanted[0].spans[0]; wanted[1].spans[0].part = 1U; }
    wanted[1].rule = true;
    wanted[1].short_rule = true;
    wanted[1].rule_color = UI_ACCENT;
    if (page == PAGE_HOME) {
        /* FOC reports bus voltage even while stopped; only feedback age gates it. */
        bool valid = fresh(snapshot.motor[DRIVER_MOTOR_REACTION_WHEEL].valid,
                           snapshot.motor[DRIVER_MOTOR_REACTION_WHEEL].timestamp_ms,
                           MOTOR_TIMEOUT_MS);
        char voltage[8] = "-- V";
        if (valid) {
            unsigned int centivolts = ((unsigned int)snapshot.vbus_mv + 5U) / 10U;
            (void)snprintf(voltage, sizeof(voltage), "%u.%02uV",
                           centivolts / 100U, centivolts % 100U);
        }
        field(0U, 1U, 144U, 84U, valid ? UI_TEXT : UI_WARNING,
              TFT_UI_CENTER, voltage);
        wanted[0].spans[1].bold = true;
        /* Voltage and unit fit the existing 84px field at the 12px font size. */
        wanted[0].spans[1].compact = false;
    }
}

static void footer(const char *left, const char *right)
{
    row(18U, UI_MUTED, "");
    field(18U, 0U, 12U, 120U, UI_MUTED, TFT_UI_LEFT, left);
    field(18U, 1U, 144U, 84U, UI_MUTED, TFT_UI_RIGHT, right);
    wanted[18U].spans[0].compact = true;
    wanted[18U].spans[1].compact = true;
    /* Compact cells are 10 px, so restore text clipped by field's 12 px default. */
    snprintf(wanted[18U].spans[0].text,sizeof(wanted[18U].spans[0].text),"%.12s",left);
    snprintf(wanted[18U].spans[1].text,sizeof(wanted[18U].spans[1].text),"%.8s",right);
}

static bool control_field_selected(void);
static void navigation_footer(void)
{
    if(page==PAGE_REAR) {
        footer(editing ? "L/R STEP" : "< BACK",
               selection==0 ? "OK INIT" : selection==1 ? "OK STOP" : selection==2 ? "OK CLEAR" : editing ? "OK APPLY" : "OK EDIT");
        return;
    }
    bool parameter_list = page == PAGE_CALIBRATION || control_field_selected();
    footer(editing ? "L/R STEP" : "< BACK",
           editing ? "OK DONE" : parameter_list ? "OK EDIT" : "OK OPEN");
}

static void item(unsigned int index, unsigned int item_index, const char *text)
{
    row(index, UI_TEXT, "%s", text);
    size_t length = strlen(text);
    if (length > 0U && text[length - 1U] == '>') {
        --length;
        while (length > 0U && text[length - 1U] == ' ') --length;
        wanted[index].spans[0].text[length] = '\0';
        wanted[index].spans[0].width = 192U;
        field(index, 1U, 216U, 12U, UI_MUTED, TFT_UI_RIGHT, ">");
    }
    wanted[index].spans[0].bold = selection == item_index;
    wanted[index].selected = selection == item_index;
    wanted[index].rule_color = UI_ACCENT;
}

static void go(ui_page_t next, unsigned int selected)
{
    page = next;
    fault_page = 0U;
    fault_pages = 1U;
    balance_start_armed = false;
    editing = false;
    selection = selected;
    notice = NULL;
    refresh_needed = true;
}

/* CONTROL navigation is a tree; field indices refer to the shared descriptors. */
typedef struct { const char *label; int field, child, action; } control_item_t;
typedef struct { const char *title; const control_item_t *items; unsigned count, parent, parent_selection; } control_menu_t;
enum { CT_ROOT, CT_DYNAMIC, CT_DEFAULTS, CT_COEFF, CT_FILTER, CT_PID, CT_SPEED, CT_ANGLE, CT_RATE,
       CT_SPEED_ADV, CT_ANGLE_ADV, CT_RATE_ADV, CT_REFERENCE, CT_LIMITS, CT_DRAFT, CT_MOMENTUM, CT_EQUILIBRIUM };
#define CF(label,index) {label,index,-1,0}
#define CN(label,node) {label,-1,node,0}
#define CA(label,action) {label,-1,-1,action}
static const control_item_t ct_root[]={CN("Dynamic",CT_DYNAMIC),CN("Three-loop PID",CT_PID),CN("Reference",CT_REFERENCE),CN("Limits",CT_LIMITS),CN("Draft",CT_DRAFT),CN("Restore default",CT_DEFAULTS)};
static const control_item_t ct_dynamic[]={CF("Mode",23),CN("Coefficients",CT_COEFF),CN("Filters",CT_FILTER),CF("LQR 172 mode",53),CF("LQR wheel x",60),CF("LQR response x",61),CF("LQR feedback",65)};
static const control_item_t ct_defaults[]={CA("Cancel",1),CA("Confirm reset",2)};
static const control_item_t ct_coeff[]={CF("K",24),CF("W",25),CF("R high",26),CF("R low",27)};
static const control_item_t ct_filter[]={CF("Rate LP mode",29),CF("Rate LP cutoff",30),CF("Shelf cutoff",28)};
static const control_item_t ct_pid[]={CN("Wheel speed",CT_SPEED),CN("Roll angle",CT_ANGLE),CN("Roll rate",CT_RATE)};
static const control_item_t ct_speed[]={CF("Kp",0),CF("Ki",1),CF("Kd",2),CN("Advanced",CT_SPEED_ADV)};
static const control_item_t ct_angle[]={CF("Kp",7),CF("Ki",8),CF("Kd",9),CN("Advanced",CT_ANGLE_ADV)};
static const control_item_t ct_rate[]={CF("Kp",14),CF("Ki",15),CF("Kd",16),CN("Advanced",CT_RATE_ADV)};
static const control_item_t ct_speed_adv[]={CF("P/I/D terms",6),CF("Integral max",4),CF("D filter Hz",5)};
static const control_item_t ct_angle_adv[]={CF("P/I/D terms",13),CF("Integral max",11),CF("D filter Hz",12)};
static const control_item_t ct_rate_adv[]={CF("P/I/D terms",20),CF("Integral max",18),CF("D filter Hz",19)};
static const control_item_t ct_reference[]={CF("Upright trim",21),CF("Slow mode",32),CF("Slow Ki",33),CF("Wheel LP Hz",34),
    CF("Slow range deg",35),CF("Slow slew deg/s",36),CF("Quiet rate",37),CF("Quiet angle",38),CF("Quiet hold ms",39),
    CF("Observer mode",40),CF("Observer Hz",41),CF("Observer limit",42),CF("Observer slew",43),
    CF("Bias Ki",44),CF("Bias limit",45),CF("Motion gate",46),CF("Observer hold",47),CN("Reserve control",CT_MOMENTUM),CN("Equilibrium",CT_EQUILIBRIUM)};
static const control_item_t ct_equilibrium[]={CF("Mode",54),CF("Observer Hz",55),CF("Residual Ki",56),CF("Range deg",57),CF("Slew deg/s",58),CF("Residual deg",59),CF("Fast disturbance",62),CF("Moving handover",63),CF("Fast profile",64)};
static const control_item_t ct_momentum[]={CF("Mode",48),CF("Start fraction",49),CF("Full fraction",50),CF("Max gain",51),CF("Max slew deg/s",52)};
static const control_item_t ct_limits[]={CF("Speed trim",3),CF("Roll reference",22),CF("Rate reference",10),CF("Torque",17),CF("Wheel trip RPM",31)};
static const control_item_t ct_draft[]={CA("Validate",5),CA("Discard changes",6),CA("Review A / D",7)};
#define CM(title,items,parent,selection) {title,items,sizeof(items)/sizeof(items[0]),parent,selection}
static const control_menu_t control_menus[]={
    CM("CONTROL",ct_root,0,0), CM("DYNAMIC",ct_dynamic,CT_ROOT,0), CM("DEFAULTS",ct_defaults,CT_ROOT,5),
    CM("COEFF",ct_coeff,CT_DYNAMIC,1), CM("FILTERS",ct_filter,CT_DYNAMIC,2), CM("PID LOOPS",ct_pid,CT_ROOT,1),
    CM("SPEED PID",ct_speed,CT_PID,0), CM("ANGLE PID",ct_angle,CT_PID,1), CM("RATE PID",ct_rate,CT_PID,2),
    CM("SPEED ADV",ct_speed_adv,CT_SPEED,3), CM("ANGLE ADV",ct_angle_adv,CT_ANGLE,3), CM("RATE ADV",ct_rate_adv,CT_RATE,3),
    CM("REFERENCE",ct_reference,CT_ROOT,2), CM("LIMITS",ct_limits,CT_ROOT,3), CM("DRAFT",ct_draft,CT_ROOT,4),
    CM("RESERVE",ct_momentum,CT_REFERENCE,17), CM("EQUILIBRIUM",ct_equilibrium,CT_REFERENCE,18)
};
static unsigned control_node, edit_field;
static const char *control_title(void) { return control_menus[control_node].title; }
static bool control_field_selected(void) { return (page==PAGE_PARAMS || page==PAGE_LOOP) && control_menus[control_node].items[selection].field>=0; }
static const app_balance_tuning_t *shown_config(void) {
    return app_config_draft() ? app_config_draft() : app_balance_current_tuning();
}
static void control_go(unsigned node,unsigned selected) {
    control_node=node; go(node==CT_ROOT ? PAGE_PARAMS : PAGE_LOOP,selected);
}
static unsigned ident_profile=1;
static const char *const profile_items[]={"Save current >","Load profile >"};
static void result(const char *error) { notice=error ? error : "OK"; refresh_needed=true; }
static bool ensure_draft(void) {
    const char *e=app_config_owner()==CONFIG_UI ? NULL : app_config_begin(CONFIG_UI);
    if(e) result(e);
    return !e;
}
/* The descriptor distinguishes enums/bitsets from integer durations. Never
 * treat every integer as PID terms, or identify modes by field positions. */
static bool field_is_mode(const app_config_field_t *f) {
    return f->integer && !strcmp(f->unit,"OFF0_SH1_ON2");
}
static bool field_is_terms(const app_config_field_t *f) {
    return f->integer && !strcmp(f->unit,"P1_I2_D4");
}
static void begin_edit(void) {
    if(!ensure_draft()) return;
    edit_field=page==PAGE_CALIBRATION ? selection : (unsigned)control_menus[control_node].items[selection].field;
    edit_value=app_config_value(app_config_draft(),edit_field); edit_original=edit_value;
    step_index=0;
    for(unsigned i=0;i<sizeof(steps)/sizeof(steps[0]);++i)
        if(steps[i]<=app_config_fields[edit_field].step*1.001) step_index=i;
    editing=true;
}
static void handle_edit_key(driver_key_t key) {
    const app_config_field_t *f=&app_config_fields[edit_field];
    if(key==DRIVER_KEY_LEFT) step_index=(step_index+1)%8;
    else if(key==DRIVER_KEY_RIGHT) step_index=(step_index+7)%8;
    else if(key==DRIVER_KEY_UP || key==DRIVER_KEY_DOWN) {
        if(field_is_mode(f)) {
            /* Mode fields are a three-state selector.  Cycling avoids the
             * misleading OUT_OF_RANGE dead end at ON/OFF. */
            int next=(int)edit_value + (key==DRIVER_KEY_UP ? 1 : -1);
            if(next<0) next=2; else if(next>2) next=0;
            edit_value=(double)next;
            return;
        }
        double step=f->integer ? 1 : steps[step_index];
        double v=edit_value+(key==DRIVER_KEY_UP ? step : -step);
        if(v>=f->min && v<=f->max) edit_value=v;
        else result("OUT_OF_RANGE");
    } else if(key==DRIVER_KEY_CENTER) {
        char value[32]; snprintf(value,sizeof(value),"%.9g",edit_value);
        const char *e=edit_value==edit_original ? NULL : app_config_set(CONFIG_UI,f->name,value);
        result(e); if(!e) editing=false;
    }
}
/* Request metadata belongs to the UI, not the control state machine. */
static app_control_request_result_t log_request(app_debug_operation_t op,
                                               app_control_request_result_t result)
{
    app_debug_control_request(op, APP_SOURCE_UI, 0U, result);
    switch (result) {
    case APP_REQUEST_OK:
        if (op == APP_OP_CLEAR) notice = "CLEAR REQUESTED";
        break;
    case APP_REQUEST_NOT_INITIALIZED: notice = "CONTROL NOT READY"; break;
    case APP_REQUEST_PARAMETER_UPDATE: notice = "PARAM UPDATE BUSY"; break;
    case APP_REQUEST_RUN_ACTIVE: notice = "STOP BALANCE FIRST"; break;
    case APP_REQUEST_WRONG_MODE: notice = "CHECK CONTROL MODE"; break;
    case APP_REQUEST_MOTOR_BUSY: notice = "MOTOR BUSY"; break;
    case APP_REQUEST_NOT_STOPPED: notice = "MOTOR NOT STOPPED"; break;
    case APP_REQUEST_NOT_PREPARED: notice = "RUN FOC INIT FIRST"; break;
    case APP_REQUEST_DYNAMIC_CONFIG: notice = "CHECK DYNAMIC CONFIG"; break;
    case APP_REQUEST_DRIVER_REJECTED:
        notice = op == APP_OP_CLEAR ? "CLEAR REJECTED" : "MOTOR REJECTED";
        break;
    default: notice = "REQUEST FAILED"; break;
    }
    return result;
}

/* Rear requests use the same controller API as UART; never infer success
 * from a cached display or auto-calibrate on an UP press. */
static void rear_result(const char *error)
{
    if (!error) { notice=NULL; return; }
    if (!strcmp(error,"REAR_NOT_PREPARED_OR_STOPPED")) notice="RUN REAR INIT";
    else if (!strcmp(error,"REAR_STOP_PENDING")) notice="WAIT FOR REAR STOP";
    else if (!strcmp(error,"REAR_STOP_BEFORE_MODE_CHANGE")) notice="STOP REAR FIRST";
    else if (!strcmp(error,"REAR_FEEDBACK")) notice="CHECK REAR LINK";
    else if (!strcmp(error,"NEED_STOP") || !strcmp(error,"FLYWHEEL_ACTIVE")) notice="STOP BALANCE FIRST";
    else if (!strcmp(error,"REAR_NOT_STOPPED_OR_FAULT")) notice="CHECK LINK / CLEAR";
    else if (!strcmp(error,"APP_FAULT")) notice="CLEAR APP FAULT";
    else notice=error;
}
static void handle_rear_edit(driver_key_t key)
{
    if (key==DRIVER_KEY_LEFT) step_index=step_index==7 ? 5 : step_index+1;
    else if (key==DRIVER_KEY_RIGHT) step_index=step_index==5 ? 7 : step_index-1;
    else if (key==DRIVER_KEY_UP || key==DRIVER_KEY_DOWN) {
        double next=edit_value+(key==DRIVER_KEY_UP ? steps[step_index] : -steps[step_index]);
        if (fabs(next)<MOTOR_REAR_SPEED_LIMIT_RPM) edit_value=next;
        else notice="REAR RANGE";
    } else if (key==DRIVER_KEY_CENTER) {
        const char *error=app_control_rear_set_target((float)edit_value);
        rear_result(error);
        if (!error) editing=false;
    }
}

static void handle_home_key(driver_key_t key)
{
    if (key == DRIVER_KEY_CENTER) {
        /* Read current control state, not the last 20 Hz UI snapshot.
         * Stop/reset consumes this press; holding it cannot start again. */
        balance_start_armed = false;
        if (app_control_mode == APP_CONTROL_FAULT) {
            (void)log_request(APP_OP_STOP, app_control_request_balance(false));
            if (app_control_brake_after_overspeed()) notice = "FLYWHEEL BRAKING";
            else (void)log_request(APP_OP_CLEAR, app_control_clear_fault());
        } else if (app_control_balance_requested() ||
                   app_control_mode == APP_CONTROL_BALANCE ||
                   app_control_mode == APP_CONTROL_ARMING ||
                   app_control_mode == APP_CONTROL_PREPARING ||
                   app_control_mode == APP_CONTROL_REAR_TEST) {
            (void)log_request(APP_OP_STOP, app_control_request_balance(false));
        } else if (app_control_mode == APP_CONTROL_STOP) {
            bool can_start = !driver_motor_busy() && driver_motor_stopped();
            (void)log_request(APP_OP_STOP, app_control_request_balance(false));
            balance_start_armed = can_start;
        }
    } else if (key == DRIVER_KEY_CENTER_LONG) {
        bool start = balance_start_armed;
        balance_start_armed = false;
        if (start && app_control_mode == APP_CONTROL_STOP &&
            !app_control_balance_requested()) {
            (void)log_request(APP_OP_START, app_control_request_balance(true));
        }
    } else if (key == DRIVER_KEY_UP) {
        balance_start_armed=false;
        app_control_rear_status_t rear=app_control_rear_status();
        rear_result(app_control_rear_speed(rear.setpoint_rpm,0U));
    } else if (key == DRIVER_KEY_DOWN) {
        balance_start_armed=false;
        app_control_rear_stop();
        notice="REAR STOP REQUEST";
    } else if (key == DRIVER_KEY_LEFT) {
        go(PAGE_MENU, ROOT_PARAMS);
    } else if (key == DRIVER_KEY_RIGHT) {
        go(PAGE_DIAG, 0U);
    }
}

static unsigned menu_count(void) {
    if(page==PAGE_MENU) return 5;
    if(page==PAGE_PARAMS || page==PAGE_LOOP) return control_menus[control_node].count;
    if(page==PAGE_CALIBRATION) return APP_CONFIG_FIELD_COUNT;
    if(page==PAGE_PROFILES) return sizeof(profile_items)/sizeof(profile_items[0]);
    if(page==PAGE_SLOTS) return APP_STORAGE_SLOTS-1U;
    if(page==PAGE_EXPERIMENT) return 5;
    if(page==PAGE_REAR) return 4;
    return 0;
}
static void activate_selection(void) {
    if(page==PAGE_MENU) {
        static const ui_page_t pages[]={PAGE_PARAMS,PAGE_HOME,PAGE_DIAG,PAGE_PROFILES,PAGE_EXPERIMENT};
        if(selection==0) control_go(CT_ROOT,0); else go(pages[selection],0);
    } else if(page==PAGE_PARAMS || page==PAGE_LOOP) {
        const control_item_t *entry=&control_menus[control_node].items[selection];
        if(entry->field>=0) begin_edit();
        else if(entry->child>=0) control_go((unsigned)entry->child,0);
        else if(entry->action==1) control_go(CT_ROOT,5);
        else if(entry->action==2) {
            if(ensure_draft()) {
                const char *e=app_config_defaults(CONFIG_UI);
                if(e) result(e);
                else { control_go(CT_ROOT,5); notice="DEFAULT IN DRAFT"; }
            }
        } else if(entry->action==5) result(app_config_draft() ? app_config_validate(app_config_draft()) : "NO_DRAFT");
        else if(entry->action==6) result(app_config_cancel(CONFIG_UI));
        else go(PAGE_CALIBRATION,0);
    } else if(page==PAGE_CALIBRATION) begin_edit();
    else if(page==PAGE_PROFILES) {
        loading_slot=selection==1; go(PAGE_SLOTS,0);
    } else if(page==PAGE_SLOTS) {
        const char *e=loading_slot ? app_config_load(selection+1U) : app_config_save(selection+1U);
        result(e); if(!e) notice=loading_slot ? "PROFILE LOADED" : "PROFILE SAVED";
    }
    else if(page==PAGE_EXPERIMENT) {
        if(selection==0) { ident_profile=ident_profile%IDENT_PROFILE_MAX+1; }
        else if(selection==1) {
            if(!app_control_begin_parameter_update()) result("BUSY_STOP_REQUIRED");
            else { bool ok=app_identify_configure((uint8_t)ident_profile); app_control_end_parameter_update(); result(ok ? NULL : "UNSUPPORTED"); }
        } else if(selection==2) { uint32_t irq=__get_PRIMASK(); __disable_irq(); app_identify_abort(IDENT_USER); __set_PRIMASK(irq); result(NULL); }
        else if(selection==3) (void)log_request(APP_OP_INIT,app_control_request_prepare());
        else go(PAGE_REAR,0);
    }
}
static void handle_rear_action(void) {
    const char *error = NULL;
    if(selection==3) {
        edit_value=app_control_rear_status().setpoint_rpm;
        step_index=6; editing=true; return;
    }
    if(selection==0) error=app_control_rear_prepare();
    else if(selection==1) app_control_rear_stop();
    else error=app_control_rear_clear();
    rear_result(error);
    if(!error) selection=1;
}
static void handle_key(driver_key_t key) {
    if(key==DRIVER_KEY_NONE) return;
    refresh_needed=true; notice=NULL;
    if(key==DRIVER_KEY_CENTER_LONG) { if(page==PAGE_HOME) handle_home_key(key); return; }
    if(editing) { if(page==PAGE_REAR) handle_rear_edit(key); else handle_edit_key(key); return; }
    if(page==PAGE_HOME) { handle_home_key(key); return; }
    if(page==PAGE_DIAG || page==PAGE_MARGIN) {
        if(key==DRIVER_KEY_LEFT || key==DRIVER_KEY_CENTER) go(PAGE_MENU,0);
        else if(key==DRIVER_KEY_RIGHT) go(page==PAGE_DIAG ? PAGE_MARGIN : PAGE_DIAG,0);
        else if(page==PAGE_DIAG && (key==DRIVER_KEY_UP || key==DRIVER_KEY_DOWN)) fault_page=(fault_page+1)%fault_pages;
        return;
    }
    if(key==DRIVER_KEY_LEFT) {
        if(page==PAGE_PARAMS) {
            /* Exiting CONTROL commits slot 0 and applies under one STOP guard. */
            bool applied=app_config_owner()==CONFIG_UI;
            const char *e=applied ? app_config_apply(CONFIG_UI) : NULL;
            if(e) result(e);
            else { go(PAGE_MENU,0); notice=applied ? "CONTROL SAVED" : app_config_owner()==CONFIG_SERIAL ? "SERIAL DRAFT KEPT" : NULL; }
        } else if(page==PAGE_LOOP) {
            const control_menu_t *m=&control_menus[control_node]; control_go(m->parent,m->parent_selection);
        } else if(page==PAGE_CALIBRATION) control_go(CT_DRAFT,2);
        else if(page==PAGE_SLOTS) go(PAGE_PROFILES,loading_slot ? 1 : 0);
        else if(page==PAGE_REAR) go(PAGE_EXPERIMENT,4);
        else go(page==PAGE_MENU ? PAGE_HOME : PAGE_MENU,page==PAGE_PROFILES ? ROOT_PROFILES : 0);
        return;
    }
    unsigned count=menu_count(); if(!count) return;
    if(key==DRIVER_KEY_UP) selection=(selection+count-1)%count;
    else if(key==DRIVER_KEY_DOWN) selection=(selection+1)%count;
    else if(key==DRIVER_KEY_CENTER || key==DRIVER_KEY_RIGHT) {
        if(page==PAGE_REAR) handle_rear_action(); else activate_selection();
    }
}
static void home_page(void)
{
    bool imu_ok = fresh(snapshot.imu.valid, snapshot.imu.timestamp_ms, IMU_TIMEOUT_MS);
    bool host_ok = fresh(snapshot.command.valid, snapshot.command.timestamp_ms, COMMAND_TIMEOUT_MS);
    bool fly_ok = fresh(snapshot.motor[0].valid, snapshot.motor[0].timestamp_ms, MOTOR_TIMEOUT_MS) &&
                  isfinite(snapshot.motor[0].speed_rpm);
    bool rear_ok = fresh(snapshot.motor[1].valid, snapshot.motor[1].timestamp_ms, MOTOR_REAR_FEEDBACK_TIMEOUT_MS);

    /* Two full-width attitude instruments, then two pairs of measurements.
     * The six labels occur once. All measurements deliberately omit units. */
    field(3U, 0U, 12U, 48U, UI_MUTED, TFT_UI_LEFT, "ROLL");
    metric(2U, 1U, 72U, 156U, snapshot.imu.roll_rad * DEG_PER_RAD, 2U, imu_ok, UI_TEXT);
    field(6U, 0U, 12U, 48U, UI_MUTED, TFT_UI_LEFT, "GYRO");
    metric(5U, 1U, 72U, 156U, snapshot.imu.roll_rate_rad_s * DEG_PER_RAD, 2U, imu_ok, UI_TEXT);
    section(8U, page_title(), app_storage_has_saved() ? "FLASH" : "FACTORY");
    field(9U, 0U, 12U, 96U, UI_MUTED, TFT_UI_LEFT, "M1 FLY");
    field(9U, 1U, 132U, 96U, UI_MUTED, TFT_UI_LEFT, "M2 REAR");
    metric(10U, 0U, 12U, 100U, snapshot.motor[0].speed_rpm, 0U, fly_ok, UI_TEXT);
    metric(10U, 1U, 128U, 100U, snapshot.motor[1].speed_rpm, 0U, rear_ok, UI_TEXT);
    const char *rear_state=!snapshot.motor[1].valid ? "NO LINK" : !rear_ok ? "STALE" : snapshot.motor[1].fault ? "FAULT" :
        snapshot.rear_control.ground_braking ? "BRAKE" :
        snapshot.rear_control.speed_active ? (snapshot.rear_control.ready ? "RUN" : "START") :
        snapshot.motor[1].enabled ? "ENABLED" : snapshot.rear_prepared ? "READY" : "STOP";
    section(12U, "REAR", rear_state);
    field(13U, 0U, 12U, 96U, UI_MUTED, TFT_UI_LEFT, "SERVO");
    field(13U, 1U, 132U, 96U, UI_MUTED, TFT_UI_LEFT, "SET RPM");
    metric(14U, 0U, 12U, 100U, snapshot.command.steering_rad * DEG_PER_RAD, 2U, host_ok, UI_TEXT);
    metric(14U, 1U, 128U, 100U, snapshot.rear_control.speed_active ?
           snapshot.rear_control.target_rpm : snapshot.rear_control.setpoint_rpm, 1U, true, UI_TEXT);
    wanted[3U].spans[0].fg = wanted[6U].spans[0].fg = UI_ACCENT;
    wanted[3U].spans[0].bold = wanted[6U].spans[0].bold = true;
    /* Keep the request and actual mode in the existing rounded paired panel.
     * The panel color carries state; its shape comes from finish_layout.
     * This makes BAL OFF + STOP distinct from a pending ARMING request. */
    row(17U, UI_TEXT, "");
    field(17U, 0U, 12U, 100U,
          UI_TEXT,
          TFT_UI_CENTER, snapshot.balance_requested ? "BAL ON" : "BAL OFF");
    field(17U, 1U, 128U, 100U,
          UI_TEXT,
          TFT_UI_CENTER, mode_name());
    wanted[17U].spans[0].bold = true;
    wanted[17U].spans[1].bold = true;
    footer("U:RUN D:STOP", "L:M R:D");
    if (has_fault()) {
        row(16U, UI_WARNING, "%s", fault_summary());
        wanted[16U].bg = UI_STATE_FAULT;
        wanted[16U].spans[0].bold = true;
        footer("OK CLEAR", "R:DETAIL");
    }
    if (notice != NULL) row(18U, TFT_YELLOW, "%s", notice);
}

static void age_row(unsigned int index, const char *label, bool valid,
                    uint32_t timestamp, uint32_t timeout)
{
    uint32_t age = snapshot.now - timestamp;
    char text[12];
    if (!valid) strcpy(text, "--");
    else if (age > 99999U) strcpy(text, ">99999");
    else (void)snprintf(text, sizeof(text), "%lu", (unsigned long)age);
    field(index, 0U, 12U, 60U, UI_TEXT, TFT_UI_LEFT, label);
    field(index, 1U, 72U, 84U, UI_MUTED, TFT_UI_RIGHT, text);
    field(index, 2U, 180U, 48U,
          fresh(valid, timestamp, timeout) ? UI_GOOD : UI_WARNING,
          TFT_UI_RIGHT, link_state(valid, timestamp, timeout));
}

/* Keep fault rows out of the navigation footer. UP/DOWN pages through all
 * flags and the driver's frozen first-stop record, even if feedback is stale. */
static void diag_faults(void)
{
    const char *lines[sizeof(fault_labels) / sizeof(fault_labels[0]) + 5U];
    char unknown[UI_COLS + 1U], code[UI_COLS + 1U], status[UI_COLS + 1U];
    unsigned int count = 0U;
    uint32_t known = 0U;
    for (unsigned int i = 0U; i < sizeof(fault_labels) / sizeof(fault_labels[0]); ++i) {
        known |= fault_labels[i].mask;
        if (snapshot.faults & fault_labels[i].mask) lines[count++] = fault_labels[i].text;
    }
    if (snapshot.faults & ~known) {
        (void)snprintf(unknown, sizeof(unknown), "UNKNOWN 0x%08lX",
                       (unsigned long)(snapshot.faults & ~known));
        lines[count++] = unknown;
    }
    if (count == 0U && has_fault()) lines[count++] = fault_summary();
    if (snapshot.motor_stop_valid) {
        lines[count++] = "M1 FIRST STOP";
        lines[count++] = motor_stop_text();
        (void)snprintf(code, sizeof(code), "FOC CODE %u", (unsigned)(snapshot.motor_stop_status >> 8));
        (void)snprintf(status, sizeof(status), "FOC STATUS 0x%04X", (unsigned)snapshot.motor_stop_status);
        lines[count++] = code;
        lines[count++] = status;
    }
    fault_pages = count == 0U ? 1U : (count + UI_FAULT_PAGE_ROWS - 1U) / UI_FAULT_PAGE_ROWS;
    if (fault_page >= fault_pages) fault_page = 0U;
    section(12U, "FAULTS", has_fault() ? "ACTIVE" : snapshot.motor_stop_valid ? "RECORD" : "CLEAR");
    if (fault_pages > 1U) row(11U, UI_MUTED, "U/D faults %u/%u", fault_page + 1U, fault_pages);
    if (count == 0U) row(13U, UI_GOOD, "No active faults");
    for (unsigned int i = 0U; i < UI_FAULT_PAGE_ROWS; ++i) {
        unsigned int entry = fault_page * UI_FAULT_PAGE_ROWS + i;
        if (entry < count) row(13U + i, UI_WARNING, "%s", lines[entry]);
    }
}

static void diag_page(void)
{
    section(2U, "LINKS", "AGE ms");
    age_row(3U, "IMU", snapshot.imu.valid, snapshot.imu.timestamp_ms, IMU_TIMEOUT_MS);
    age_row(4U, "M1", snapshot.motor[0].valid, snapshot.motor[0].timestamp_ms, MOTOR_TIMEOUT_MS);
    age_row(5U, "M2", snapshot.motor[1].valid, snapshot.motor[1].timestamp_ms, MOTOR_REAR_FEEDBACK_TIMEOUT_MS);
    age_row(6U, "HOST", snapshot.command.valid, snapshot.command.timestamp_ms, COMMAND_TIMEOUT_MS);
    section(7U, "CONTROL", mode_name());
    for (unsigned int i = 0; i < DRIVER_MOTOR_COUNT; ++i) {
        bool valid = fresh(snapshot.motor[i].valid, snapshot.motor[i].timestamp_ms, MOTOR_TIMEOUT_MS);
        field(8U + i, 0U, 12U, 84U, UI_MUTED, TFT_UI_LEFT, i == 0U ? "M1" : "M2");
        field(8U + i, 1U, 96U, 132U,
              snapshot.motor[i].fault ? TFT_RED : UI_TEXT, TFT_UI_RIGHT,
              snapshot.motor[i].fault ? "FAULT" : !valid ? "NO DATA" :
              snapshot.motor[i].enabled ? "ENABLED" : "DISABLED");
    }
    bool host_ok = fresh(snapshot.command.valid, snapshot.command.timestamp_ms, COMMAND_TIMEOUT_MS);
    field(10U, 0U, 12U, 96U, UI_MUTED, TFT_UI_LEFT, "HOST RUN");
    field(10U, 1U, 132U, 96U, UI_TEXT, TFT_UI_RIGHT,
          !host_ok ? "--" : snapshot.command.run ? "ON" : "OFF");
    diag_faults();
    footer("< MENU", "MARGIN >");
}

static void root_menu_page(void)
{
    for (unsigned int i = 0U; i < sizeof(root_items) / sizeof(root_items[0]); ++i) {
        unsigned int r = 3U + i * 3U;
        item(r, i, root_items[i].item.label);
        row(r + 1U, UI_MUTED, "%s", root_items[i].item.description);
        field(r, 1U, 216U, 12U, UI_ACCENT, TFT_UI_RIGHT, ">");
        wanted[r].spans[0].width = 192U;
        wanted[r + 1U].selected = wanted[r].selected;
        wanted[r + 1U].rule_color = UI_ACCENT;
    }
}

static void control_value(char *out,size_t size,const app_config_field_t *f,double value);
static void review_page(void) {
    const app_balance_tuning_t *active=app_balance_current_tuning();
    const app_balance_tuning_t *draft=app_config_draft();
    const app_config_field_t *f=&app_config_fields[selection];
    section(2,"FIELD",editing ? "EDIT" : draft ? "DRAFT" : "ACTIVE");
    row(3,UI_MUTED,"%u/%u src=%u",selection+1,APP_CONFIG_FIELD_COUNT,app_config_owner());
    row(5,UI_ACCENT,"%s",f->label);
    row(6,UI_MUTED,"%.18s",f->name);
    if(strlen(f->name)>18) row(7,UI_MUTED,"%s",f->name+18);
    row(8,UI_MUTED,"%s",f->unit);
    char value[24];
    control_value(value,sizeof(value),f,app_config_value(active,selection));
    row(10,UI_TEXT,"A %s",value);
    control_value(value,sizeof(value),f,editing ? edit_value : app_config_value(draft ? draft : active,selection));
    row(11,UI_ACCENT,"D %s",value);
    row(12,UI_MUTED,"%.6g .. %.6g",(double)f->min,(double)f->max);
    row(14,UI_MUTED,"%s",selection==17 ? "Shared torque limit" : selection<21 ? (active->lqr.mode==2 || active->dynamic.mode==2 ? "Legacy comparison" : "PID: actual") : selection>=23 && selection<=28 ? (active->lqr.mode==2 ? "Legacy comparison" : active->dynamic.mode==0 ? "DYN: standby" : active->dynamic.mode==1 ? "DYN: comparison" : "DYN: actual") : "Common settings");
    if(editing && field_is_mode(f)) row(15,UI_MUTED,"U/D mode OK confirm");
    else if(editing) row(15,UI_MUTED,"Step %.6g",f->integer ? 1.0 : steps[step_index]);
    else row(15,UI_MUTED,"U/D field OK edit");
    row(16,UI_MUTED,"Exit: apply + save");
}
static const char *mode_text(float value) {
    return value==0 ? "OFF" : value==1 ? "SHADOW" : value==2 ? "ON" : "INVALID";
}
static const char *terms_text(unsigned bits) {
    static const char *const names[]={"NONE","P","I","PI","D","PD","ID","PID"};
    return bits<8 ? names[bits] : "INVALID";
}
/* Match the original two-strip cards: inline gain/value, one caption,
 * then a blank strip. Longer labels use the second strip for the value. */
static void control_number(char *out,size_t size,double value) {
    unsigned decimals=7;
    for(double magnitude=fabs(value);magnitude>=1 && decimals>2;magnitude/=10) --decimals;
    snprintf(out,size,"%.*f",(int)decimals,value);
    char *dot=strchr(out,'.');
    if(dot) { size_t n=strlen(out); while(n>(size_t)(dot-out)+3 && out[n-1]=='0') out[--n]=0; }
}
static void control_value(char *out,size_t size,const app_config_field_t *f,double value) {
    if(field_is_mode(f)) snprintf(out,size,"%s",mode_text((float)value));
    else if(field_is_terms(f)) snprintf(out,size,"%s",
        isfinite(value) && value>=0 && value<=7 && floor(value)==value ? terms_text((unsigned)value) : "INVALID");
    else if(f->integer) snprintf(out,size,"%.0f",value);
    else control_number(out,size,value);
}
static void params_page(void) {
    const control_menu_t *m=&control_menus[control_node];
    const app_balance_tuning_t *c=shown_config();
    const char *state=editing ? "EDIT" : app_config_owner()==CONFIG_SERIAL ? "SERIAL" : app_config_draft() ? "DRAFT" : "ACTIVE";
    const char *detail=control_node>=CT_PID && control_node<=CT_RATE_ADV ?
        (c->lqr.mode==2 || c->dynamic.mode==2 ? "Gains: comparison" : "PID control") :
        control_node==CT_DEFAULTS ? "Factory" : control_node<=CT_FILTER ? mode_text(c->dynamic.mode) : "Settings";
    section(2,detail,state);
    unsigned first=selection/4*4;
    for(unsigned i=first;i<m->count && i<first+4;++i) {
        const control_item_t *entry=&m->items[i]; unsigned r=4+(i-first)*3;
        item(r,i,entry->label);
        if(entry->field>=0) {
            const app_config_field_t *f=&app_config_fields[entry->field];
            bool active=editing && i==selection;
            double v=active ? edit_value : app_config_value(c,(unsigned)entry->field);
            char value[24];
            control_value(value,sizeof(value),f,v);
            bool inline_value=strlen(entry->label)<=5;
            unsigned value_row=inline_value ? r : r+1;
            if(inline_value) wanted[r].spans[0].width=60;
            else row(r+1,UI_MUTED,"");
            field(value_row,1,inline_value ? 72 : 84,inline_value ? 156 : 144,
                active ? UI_ACCENT : UI_TEXT,TFT_UI_RIGHT,value);
            wanted[value_row].spans[1].bold=selection==i;
            const char *unit=(field_is_mode(f) || field_is_terms(f)) ? "" : f->unit;
            if(inline_value) {
                if(active) { char step[24]; control_number(step,sizeof(step),f->integer ? 1 : steps[step_index]); row(r+1,UI_ACCENT,"Step %s",step); wanted[r+1].spans[0].compact=true; }
                else row(r+1,UI_MUTED,"%s",unit);
            } else {
                /* Long captions retain their full name; common units fit 6 cells. */
                field(r+1,0,12,72,UI_MUTED,TFT_UI_LEFT,unit);
                wanted[r+1].spans[0].compact=true;
            }
        } else {
            const char *caption="";
            if(entry->child==CT_DYNAMIC) caption=c->lqr.mode==2 ? "LQR / legacy" : mode_text(c->dynamic.mode);
            else if(entry->child==CT_PID) caption=c->lqr.mode==2 || c->dynamic.mode==2 ? "Gains: comparison" : "Actual output";
            else if(entry->child==CT_DEFAULTS) caption="Full config reset";
            else if(entry->child==CT_COEFF) caption="K / W / damping";
            else if(entry->child==CT_FILTER) caption="Feedback / shelf";
            else if(entry->child==CT_SPEED) caption="Reaction wheel";
            else if(entry->child==CT_ANGLE) caption="Body attitude";
            else if(entry->child==CT_RATE) caption="Damping loop";
            else if(entry->child>=CT_SPEED_ADV && entry->child<=CT_RATE_ADV) caption="Terms / I / D";
            else if(entry->child==CT_REFERENCE) caption="Upright trim";
            else if(entry->child==CT_LIMITS) caption="References / motor";
            else if(entry->child==CT_DRAFT) caption="Review / discard";
            else if(entry->child==CT_MOMENTUM) caption="Slow coordination";
            else if(entry->action==1) caption="Keep settings";
            else if(entry->action==2) caption="Replace all fields";
            else if(entry->action==5) caption="Check all fields";
            else if(entry->action==6) caption="Restore applied";
            else if(entry->action==7) caption="Actual / draft";
            row(r+1,UI_MUTED,"%s",caption);
            if(entry->child>=0 || entry->action==7) {
                wanted[r].spans[0].width=192;
                field(r,1,216,12,UI_MUTED,TFT_UI_RIGHT,">");
            }
        }
    }
    if(editing && field_is_mode(&app_config_fields[edit_field])) {
        row(16,UI_MUTED,"U/D mode OK confirm");
    } else if(editing) {
        char value[24]; control_number(value,sizeof(value),edit_value-edit_original);
        field(16,0,12,60,UI_MUTED,TFT_UI_LEFT,"Delta");
        field(16,1,72,156,UI_ACCENT,TFT_UI_RIGHT,value);
        if(strlen(m->items[selection].label)>5) { control_number(value,sizeof(value),app_config_fields[edit_field].integer ? 1 : steps[step_index]); row(17,UI_MUTED,"Step %s",value); }
    } else if(control_node==CT_ROOT) row(16,UI_MUTED,"Exit: apply + save");
    else if(control_node==CT_DEFAULTS) {
        row(11,UI_WARNING,"PID, trim, limits");
        row(12,UI_WARNING,"All will be reset");
        row(14,UI_MUTED,"Backups are kept");
        row(16,UI_MUTED,"Exit: apply + save");
    }
    if(m->count>4) row(17,UI_MUTED,"Page %u/%u  U/D",first/4+1,(m->count+3)/4);
}
static void profiles_page(void) {
    section(2,"PROFILE","FLASH");
    row(3,UI_MUTED,"Dynamic %s",mode_text(app_balance_current_tuning()->dynamic.mode));
    for(unsigned i=0;i<menu_count();++i) {
        item(5+i*3,i,profile_items[i]);
        row(6+i*3,UI_MUTED,i==0 ? "Copy to backup" : "Use as current");
        wanted[6+i*3].selected=selection==i;
    }
    row(13,UI_MUTED,"Backups 1-5");
    row(16,UI_MUTED,"Tune in CONTROL");
}
static void slots_page(void) {
    section(2,loading_slot ? "LOAD" : "SAVE","SLOT");
    for(unsigned i=0;i<APP_STORAGE_SLOTS-1U;++i) {
        app_balance_tuning_t c; bool exists=app_storage_read_slot(i+1U,&c); char label[19];
        snprintf(label,sizeof(label),"%u USER %s",i+1U,exists ? "SAVED" : "EMPTY"); item(4+i*2,i,label);
    }
    row(16,UI_MUTED,loading_slot ? "Load + auto save" : "Copy current here");
}
static void experiment_page(void) {
    uint32_t irq=__get_PRIMASK(); __disable_irq(); app_identify_snapshot_t i=app_identify_snapshot(); __set_PRIMASK(irq); app_capture_status_t c=app_capture_status();
    section(2,"EXPERIMENT","HOST");
    row(3,UI_MUTED,"phase %u cap %u",i.phase,c.state);
    item(5,0,"Next profile"); row(6,UI_TEXT,"Selected %u",ident_profile);
    item(8,1,"Configure profile"); item(10,2,"Abort excitation"); item(12,3,"FOC INIT");
    item(14,4,"REAR MOTOR >"); row(15,UI_MUTED,"Init / stop / RPM");
    row(16,UI_MUTED,"Abort keeps balance");
}
static const char *rear_result_text(uint8_t code) {
    static const char *const base[]={"--","REQUESTED","CALIBRATING","OK","REJECTED","FAILED","CANCELLED"};
    static const char *const cause[]={"INIT BUSY","INIT CANCELLED","CONTROL UNHEALTHY",
        "POWER LOCK","NOT STOPPED","FOC FAULT","ENCODER READ","SPEED INVALID",
        "NOT STATIONARY","ADC ZERO","ADC READ","VBUS RANGE","ZERO RESIDUAL","CHECK START"};
    if(code<sizeof(base)/sizeof(base[0])) return base[code];
    if(code>=16 && code-16U<sizeof(cause)/sizeof(cause[0])) return cause[code-16U];
    return "UNKNOWN RESULT";
}
static void rear_page(void) {
    driver_motor_feedback_t f=snapshot.motor[DRIVER_MOTOR_REAR_WHEEL];
    bool linked=fresh(f.valid,f.timestamp_ms,MOTOR_REAR_FEEDBACK_TIMEOUT_MS);
    section(2,"REAR FOC","NODE 1");
    const char *state=!f.valid ? "NO LINK" : !linked ? "STALE" : f.fault ? "FAULT" :
        snapshot.rear_control.speed_active ? (snapshot.rear_control.ready ? "RUNNING" : "STARTING") :
        snapshot.rear_busy ? "WORKING" : snapshot.rear_prepared ? "READY" : "NOT READY";
    row(3,linked && !f.fault ? UI_TEXT : UI_WARNING,"%s",state);
    row(4,UI_MUTED,"Link %s Stop %u",link_state(f.valid,f.timestamp_ms,MOTOR_REAR_FEEDBACK_TIMEOUT_MS),snapshot.rear_stopped);
    if(linked) {
        row(5,UI_TEXT,"Op %u Phase %u",snapshot.rear.setup_operation,snapshot.rear.init_phase);
        row(6,snapshot.rear.setup_result>=4 ? UI_WARNING : UI_TEXT,"%s",rear_result_text(snapshot.rear.setup_result));
        row(7,UI_MUTED,"FOC fault %u",snapshot.rear.status>>8);
    } else row(6,UI_MUTED,"Check power / CAN");
    item(9,0,"REAR INIT");
    item(11,1,"REAR STOP");
    item(13,2,"REAR CLEAR");
    item(15,3,"RPM");
    wanted[15].spans[0].width=48U;
    char target[20]; number(target,sizeof(target),editing ? edit_value : snapshot.rear_control.setpoint_rpm,1U);
    field(15,1,72,156,editing ? UI_ACCENT : UI_TEXT,TFT_UI_RIGHT,target);
    wanted[15].spans[1].bold=selection==3;
    if(editing) row(16,UI_MUTED,"U/D change %.1g",steps[step_index]);
    else row(16,UI_MUTED,"Home U run D stop");
}
static void margin_page(void) {
    app_control_margin_t m=app_control_margins();
    section(2,"MARGINS","READ");
    if(m.speed_valid) { row(4,UI_TEXT,"RPM+ %.5g",(double)m.speed_positive); row(5,UI_TEXT,"RPM- %.5g",(double)m.speed_negative); }
    else { row(4,UI_WARNING,"RPM+ --"); row(5,UI_WARNING,"RPM- --"); }
    row(3,UI_MUTED,"q raw %.5g",(double)snapshot.imu.roll_rate_rad_s);
    if(app_balance_debug.valid) row(6,UI_MUTED,"q used %.5g",(double)(app_balance_rate_filter_mode()==2 ? app_balance_debug.rate_filtered_rad_s : snapshot.imu.roll_rate_rad_s));
    else row(6,UI_MUTED,"q used --");
    row(7,UI_TEXT,"CMD+ %.5g Nm",(double)m.command_positive); row(8,UI_TEXT,"CMD- %.5g Nm",(double)m.command_negative);
    row(10,UI_MUTED,"Base ms %lu/%lu",(unsigned long)m.base_continuous_ms,(unsigned long)m.base_total_ms);
    row(11,UI_MUTED,"Final ms %lu/%lu",(unsigned long)m.final_continuous_ms,(unsigned long)m.final_total_ms);
    unsigned slow = (unsigned)app_balance_current_tuning()->slow.mode;
    row(13,UI_MUTED,"Slow: %s", slow==0U ? "OFF" : slow==1U ? "SHADOW" : "ON");
    const app_momentum_debug_t *r=&snapshot.momentum;
    row(14,UI_MUTED,"Reserve %s",snapshot.momentum_mode==2 ? "ON" : snapshot.momentum_mode==1 ? "SHADOW" : "OFF");
    if(r->flags&APP_MOMENTUM_VALID) {
        row(9,UI_MUTED,"Drift %.4g RPM/s",(double)r->trend_rpm_s);
        if(r->flags&APP_MOMENTUM_OUTWARD) row(12,UI_MUTED,"Trend ETA %.4g s",(double)r->outward_horizon_s);
        else row(12,UI_MUTED,"Trend ETA --");
        row(15,UI_MUTED,"x%.2f %s",(double)r->gain,(r->flags&APP_MOMENTUM_RANGE) ? "LIMIT" :
            (r->flags&APP_MOMENTUM_HELD) ? "HOLD" : "ADMITTED");
    } else row(15,UI_MUTED,"Reserve data --");
    app_capture_perf_t perf=app_capture_perf(); row(16,UI_MUTED,"Overruns %lu",(unsigned long)perf.overruns);
}
static void menu_page(void) {
    switch(page) {
    case PAGE_MENU: root_menu_page(); break;
    case PAGE_PARAMS: case PAGE_LOOP: params_page(); break;
    case PAGE_CALIBRATION: review_page(); break;
    case PAGE_PROFILES: profiles_page(); break;
    case PAGE_SLOTS: slots_page(); break;
    case PAGE_EXPERIMENT: experiment_page(); break;
    case PAGE_REAR: rear_page(); break;
    case PAGE_MARGIN: margin_page(); break;
    default: break;
    }
    navigation_footer();
    if(notice) {
        const char *line1=notice,*line2=strlen(notice)>18 ? notice+18 : "";
        if(!strcmp(notice,"BUSY_STOP_ACK_REQUIRED")) { line1="STOP / END CAPTURE"; line2="Wait for stop ACK"; }
        else if(!strcmp(notice,"DRAFT_CONFLICT")) { line1="Draft in use"; line2="Check draft source"; }
        else if(!strcmp(notice,"STALE_DRAFT")) { line1="Config has changed"; line2="Discard old draft"; }
        else if(!strcmp(notice,"FLASH_IO_ERROR")) { line1="FLASH SAVE FAILED"; line2="Kept old settings"; }
        row(16,TFT_YELLOW,"%.18s",line1); row(17,TFT_YELLOW,"%.18s",line2);
    }
}
/* Surfaces are applied after content so every strip, including blank space,
 * participates in damage tracking and erases on a page or font change. */
static void panel(unsigned int first, unsigned int last, bool paired, bool focus)
{
    for (unsigned int i = first; i <= last; ++i) {
        wanted[i].surface = paired ? 2U : 1U;
        wanted[i].surface_color = focus ? UI_SELECTED : UI_PANEL;
        wanted[i].surface_top = i == first;
        wanted[i].surface_bottom = i == last;
        wanted[i].selected = focus;
        wanted[i].rule_color = UI_ACCENT;
    }
}

static void home_layout(void)
{
    panel(0U, 0U, false, false);
    wanted[0].surface_x = 140U;
    wanted[0].surface_width = 92U;
    wanted[0].surface_color = UI_PANEL;
    panel(2U, 3U, false, false);
    panel(5U, 6U, false, false);
    panel(9U, 11U, true, false);
    panel(13U, 15U, true, false);
    /* Row 16 is reserved for the fault banner; otherwise it remains a gap. */
    panel(17U, 17U, true, false);
    wanted[17].surface_color = snapshot.balance_requested ? UI_STATE_ON : UI_STATE_OFF;
    wanted[17].surface_split_color = true;
    wanted[17].surface_right_color =
        snapshot.mode == APP_CONTROL_BALANCE ? UI_STATE_ON :
        (snapshot.mode == APP_CONTROL_ARMING || snapshot.mode == APP_CONTROL_PREPARING) ? UI_STATE_WAIT :
        snapshot.mode == APP_CONTROL_FAULT ? UI_STATE_FAULT : UI_STATE_OFF;
}

static void list_layout(unsigned int count, unsigned int first, unsigned int stride,
                        unsigned int last_offset)
{
    for (unsigned int i = 0U; i < count; ++i) {
        unsigned int first_row = first + stride * i;
        panel(first_row, first_row + last_offset, false, selection == i);
    }
}

static void diagnostics_layout(void)
{
    panel(3U, 6U, false, false);
    panel(8U, 10U, false, false);
    panel(13U, 17U, false, false);
}

static void finish_layout(void) {
    if(page==PAGE_HOME) home_layout();
    else if(page==PAGE_MENU) list_layout(5,3,3,1);
    else if(page==PAGE_DIAG) diagnostics_layout();
    else if(page==PAGE_REAR) { panel(3,7,false,false); list_layout(4,9,2,0); }
    else if(page==PAGE_PROFILES) list_layout(2,5,3,1);
    else if(page==PAGE_PARAMS || page==PAGE_LOOP) {
        unsigned first=selection/4*4;
        for(unsigned i=first;i<menu_count() && i<first+4;++i) panel(4+(i-first)*3,5+(i-first)*3,false,i==selection);
    } else if(page==PAGE_CALIBRATION) { panel(5,8,false,false); panel(10,12,false,editing); }
}
static void compose(void)
{
    capture_snapshot();
    for (unsigned int i = 0; i < UI_ROWS; ++i) {
        row(i, TFT_WHITE, "");
    }
    header();
    if (page == PAGE_HOME) {
        home_page();
    } else if (page == PAGE_DIAG) {
        diag_page();
    } else {
        menu_page();
    }
    finish_layout();
}

static void retire_row(uint32_t now_ms)
{
    if (!drawing) {
        return;
    }
    drawing = false;
    if (driver_tft_failed()) {
        displayed_valid[submitted_row] = false;
        retry_wait = true;
        retry_since = now_ms;
    } else {
        displayed[submitted_row] = submitted;
        displayed_valid[submitted_row] = true;
    }
}

static bool submit_next_row(void)
{
    for (unsigned int i = 0U; i < UI_ROWS; ++i) {
        unsigned int index = (scan_row + i) % UI_ROWS;
        if (!displayed_valid[index] ||
            memcmp(&wanted[index], &displayed[index], sizeof(wanted[index])) != 0) {
            if (!driver_tft_ui_strip((uint16_t)(UI_TOP + index * TFT_FONT_HEIGHT),
                                     &wanted[index])) {
                return false;
            }
            submitted = wanted[index];
            submitted_row = index;
            scan_row = (index + 1U) % UI_ROWS;
            drawing = true;
            return true;
        }
    }
    return true;
}

static void render(uint32_t now_ms)
{
    if (driver_tft_busy()) {
        return;
    }
    retire_row(now_ms);
    if (retry_wait && (uint32_t)(now_ms - retry_since) < UI_RETRY_MS) {
        return;
    }
    retry_wait = false;
    if (!submit_next_row()) {
        retry_wait = true;
        retry_since = now_ms;
    }
}

bool app_ui_init(void)
{
    driver_key_init();
    go(PAGE_HOME, 0U);

    drawing = false;
    retry_wait = false;
    scan_row = 0U;
    memset(displayed_valid, 0, sizeof(displayed_valid));
    return driver_tft_init();
}

void app_ui_process(uint32_t now_ms)
{
    driver_key_process(now_ms);
    handle_key(driver_key_get_event());
    driver_tft_process();
    if (refresh_needed || (uint32_t)(now_ms - last_refresh) >= UI_PERIOD_MS) {
        compose();
        last_refresh = now_ms;
        refresh_needed = false;
    }
    render(now_ms);
}
