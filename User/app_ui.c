#include "app_ui.h"

#include "app_control.h"
#include "app_debug.h"
#include "app_fault.h"
#include "app_storage.h"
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
    PAGE_DIAG, PAGE_SLOTS, PAGE_CALIBRATION, PAGE_PROFILES
} ui_page_t;

typedef tft_ui_band_t ui_row_t;

typedef struct {
    app_control_mode_t mode;
    unsigned dynamic_mode;
    bool balance_requested;
    uint32_t faults;
    driver_imu_data_t imu;
    driver_motor_feedback_t motor[DRIVER_MOTOR_COUNT];
    uint16_t vbus_mv;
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
static unsigned int loop_index;
static unsigned int field_index;
static unsigned int step_index;
static double edit_value;
static double edit_original;
static bool editing;
static bool balance_start_armed;
static app_balance_tuning_t draft;
static bool modified;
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

static const char *const loop_names[] = {"Wheel", "Roll angle", "Roll rate"};
static const char *const field_names[] = {"Kp", "Ki", "Kd", "Limit"};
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
    {{"TUNE", "Balance tuning"}, ROOT_PARAMS},
    {{"STATUS", "Live measurements"}, ROOT_STATUS},
    {{"DIAG", "Links and faults"}, ROOT_DIAGNOSTICS},
    {{"PROFILE", "Save / load slots"}, ROOT_PROFILES},
    {{"FOC INIT", "Wheel calibration"}, ROOT_FOC_PREPARE}
};

/* TUNE lists the three loops directly, followed by calibration. */
static const ui_list_item_t tune_items[] = {
    {"Wheel speed  >", "Reaction wheel"},
    {"Roll angle   >", "Body attitude"},
    {"Roll rate    >", "Damping loop"},
    {"Calib >", "Trim / ref limit"}
};

static const char *const calibration_items[] = {"Upright trim", "Roll ref max"};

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
    snapshot.balance_requested = app_control_balance_requested();
    snapshot.faults = app_fault_flags;
    snapshot.imu = driver_imu_data;
    for (unsigned int i = 0; i < DRIVER_MOTOR_COUNT; ++i) {
        snapshot.motor[i] = driver_motor_feedback[i];
    }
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

static const char *page_title(void)
{
    switch (page) {
    case PAGE_HOME: return snapshot.dynamic_mode == 2U ? "DYN ON" : snapshot.dynamic_mode == 1U ? "DYN SH" : "STATUS";
    case PAGE_MENU: return "MENU";
    case PAGE_PARAMS: return "TUNE";
    case PAGE_LOOP: return "LOOP";
    case PAGE_DIAG: return "DIAGNOSTICS";
    case PAGE_SLOTS: return "SLOTS";
    case PAGE_CALIBRATION: return "CALIB";
    case PAGE_PROFILES: return "PROFILES";
    default: return "NUIST";
    }
}

static void header(void)
{
    /* Eleven native large cells fit DIAGNOSTICS without abbreviation. */
    field(0U, 0U, 10U, page == PAGE_HOME ? 120U : 220U,
          UI_TEXT, TFT_UI_LEFT, page_title());
    wanted[0].spans[0].large = true;
    wanted[0].spans[0].bold = true;
    wanted[1].spans[0] = wanted[0].spans[0];
    wanted[1].spans[0].part = 1U;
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
    field(18U, 0U, 12U, 100U, UI_MUTED, TFT_UI_LEFT, left);
    field(18U, 1U, 128U, 100U, UI_MUTED, TFT_UI_RIGHT, right);
    wanted[18U].spans[0].compact = true;
    wanted[18U].spans[1].compact = true;
}

static void navigation_footer(void)
{
    bool parameter_list = page == PAGE_LOOP || page == PAGE_CALIBRATION;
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
    selection = next == PAGE_MENU ? ROOT_PARAMS : selected;
    notice = NULL;
    refresh_needed = true;
}

static float *parameter_at(unsigned int loop, unsigned int field)
{
    if (loop == 3U) {
        return &draft.upright_rad;
    }
    if (loop == 4U) {
        return &draft.roll_reference_limit_rad;
    }
    app_balance_pid_params_t *p = &draft.loop[loop];
    switch (field) {
    case 0: return &p->kp;
    case 1: return &p->ki;
    case 2: return &p->kd;
    default: return &p->output_limit;
    }
}

static float *parameter(void)
{
    return parameter_at(loop_index, field_index);
}

static float display_scale_for(unsigned int loop, unsigned int field)
{
    return loop >= 3U || (field == 3U && loop < 2U)
        ? DEG_PER_RAD : 1.0f;
}

static float display_scale(void)
{
    return display_scale_for(loop_index, field_index);
}

static const char *parameter_unit_for(unsigned int loop, unsigned int field)
{
    if (loop >= 3U) {
        return "deg";
    }
    if (field != 3U) {
        return "SI gain";
    }
    return loop == 0U ? "deg" : loop == 1U ? "deg/s" : "Nm";
}

static void begin_edit(void)
{
    edit_value = *parameter() * display_scale();
    edit_original = edit_value;
    step_index = 3U;
    editing = true;
    refresh_needed = true;
}

static const char *storage_error_text(app_storage_result_t result)
{
    return result == APP_STORAGE_BUSY ? "STOP BALANCE" :
           result == APP_STORAGE_INVALID ? "INVALID PARAM" : "SAVE FAILED";
}

static unsigned int menu_count(void)
{
    switch (page) {
    case PAGE_PARAMS: return sizeof(tune_items) / sizeof(tune_items[0]);
    case PAGE_CALIBRATION: return sizeof(calibration_items) / sizeof(calibration_items[0]);
    case PAGE_PROFILES: return 2U;
    case PAGE_SLOTS: return APP_STORAGE_SLOTS;
    case PAGE_LOOP: return 4U;
    case PAGE_MENU: return sizeof(root_items) / sizeof(root_items[0]);
    default: return 0U;
    }
}

static void handle_edit_key(driver_key_t key)
{
    unsigned int step_count = sizeof(steps) / sizeof(steps[0]);
    if (key == DRIVER_KEY_RIGHT) {
        step_index = (step_index + step_count - 1U) % step_count;
    } else if (key == DRIVER_KEY_LEFT) {
        step_index = (step_index + 1U) % step_count;
    } else if (key == DRIVER_KEY_UP || key == DRIVER_KEY_DOWN) {
        double next = edit_value +
            (key == DRIVER_KEY_UP ? steps[step_index] : -steps[step_index]);
        /* UI numeric range only, not a validated actuator safety limit. */
        float minimum = loop_index == 3U ? -180.0f : 0.0f;
        float maximum = loop_index == 3U ? 180.0f : 999.0f;
        edit_value = fmin(maximum, fmax(minimum, next));
    } else if (key == DRIVER_KEY_CENTER) {
        /* Avoid a degree/radian round trip modifying untouched values. */
        if (edit_value != edit_original) {
            *parameter() = edit_value / display_scale();
            modified = true;
        }
        editing = false;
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

static void handle_home_key(driver_key_t key)
{
    if (key == DRIVER_KEY_CENTER) {
        /* Read current control state, not the last 20 Hz UI snapshot.
         * Stop/reset consumes this press; holding it cannot start again. */
        balance_start_armed = false;
        if (app_control_mode == APP_CONTROL_FAULT) {
            (void)log_request(APP_OP_STOP, app_control_request_balance(false));
            (void)log_request(APP_OP_CLEAR, app_control_clear_fault());
        } else if (app_control_balance_requested() ||
                   app_control_mode == APP_CONTROL_BALANCE ||
                   app_control_mode == APP_CONTROL_ARMING ||
                   app_control_mode == APP_CONTROL_PREPARING) {
            (void)log_request(APP_OP_STOP, app_control_request_balance(false));
        } else if (app_control_mode == APP_CONTROL_STOP) {
            balance_start_armed = true;
        }
    } else if (key == DRIVER_KEY_CENTER_LONG) {
        bool start = balance_start_armed;
        balance_start_armed = false;
        if (start && app_control_mode == APP_CONTROL_STOP &&
            !app_control_balance_requested()) {
            (void)log_request(APP_OP_START, app_control_request_balance(true));
        }
    } else if (key == DRIVER_KEY_LEFT) {
        go(PAGE_MENU, ROOT_PARAMS);
    } else if (key == DRIVER_KEY_RIGHT) {
        go(PAGE_DIAG, 0U);
    }
}

static void handle_diag_key(driver_key_t key)
{
    if (key == DRIVER_KEY_CENTER || key == DRIVER_KEY_LEFT) {
        go(PAGE_MENU, ROOT_PARAMS);
    } else if (key == DRIVER_KEY_RIGHT) {
        go(PAGE_HOME, 0U);
    } else if (key == DRIVER_KEY_UP) {
        fault_page = (fault_page + fault_pages - 1U) % fault_pages;
    } else if (key == DRIVER_KEY_DOWN) {
        fault_page = (fault_page + 1U) % fault_pages;
    }
}

static void leave_settings_root(void)
{
    /* Only leaving the entire settings tree commits the draft. */
    if (!modified) {
        go(PAGE_MENU, ROOT_PARAMS);
        return;
    }

    app_storage_result_t result = app_storage_save(0U, &draft);
    if (result == APP_STORAGE_OK) {
        modified = false;
        go(PAGE_MENU, ROOT_PARAMS);
        notice = "DEFAULT SAVED";
    } else {
        notice = storage_error_text(result);
    }
}

static void handle_back_key(void)
{
    switch (page) {
    case PAGE_LOOP:
        go(PAGE_PARAMS, loop_index);
        break;
    case PAGE_CALIBRATION:
        go(PAGE_PARAMS, 3U);
        break;
    case PAGE_PARAMS:
        leave_settings_root();
        break;
    case PAGE_SLOTS:
        go(PAGE_PROFILES, loading_slot ? 1U : 0U);
        break;
    case PAGE_PROFILES:
        go(PAGE_MENU, ROOT_PARAMS);
        break;
    default:
        go(PAGE_HOME, 0U);
        break;
    }
}

static void activate_slot(void)
{
    app_balance_tuning_t tuning;
    if (loading_slot) {
        if (!app_storage_read_slot(selection, &tuning)) {
            notice = "EMPTY SLOT";
            return;
        }
    } else {
        app_storage_get_tuning(&tuning);
    }

    /* Loading makes this configuration the durable default; saving copies
     * current applied settings, never an abandoned draft. */
    app_storage_result_t result =
        app_storage_save(loading_slot ? 0U : selection, &tuning);
    if (result == APP_STORAGE_OK) {
        modified = false;
        go(PAGE_PROFILES, loading_slot ? 1U : 0U);
        notice = loading_slot ? "LOADED DEFAULT" : "SAVED";
    } else {
        notice = storage_error_text(result);
    }
}

static void activate_selection(void)
{
    switch (page) {
    case PAGE_MENU:
        switch (root_items[selection].action) {
        case ROOT_STATUS:
            go(PAGE_HOME, 0U);
            break;
        case ROOT_PARAMS:
            app_storage_get_tuning(&draft);
            modified = false;
            go(PAGE_PARAMS, 0U);
            break;
        case ROOT_DIAGNOSTICS:
            go(PAGE_DIAG, 0U);
            break;
        case ROOT_PROFILES:
            go(PAGE_PROFILES, 0U);
            break;
        case ROOT_FOC_PREPARE:
            if (log_request(APP_OP_INIT, app_control_request_prepare()) == APP_REQUEST_OK) go(PAGE_HOME, 0U);
            break;
        }
        break;
    case PAGE_PARAMS:
        if (selection < 3U) {
            loop_index = selection;
            go(PAGE_LOOP, 0U);
        } else {
            go(PAGE_CALIBRATION, 0U);
        }
        break;
    case PAGE_CALIBRATION:
        loop_index = 3U + selection;
        begin_edit();
        break;
    case PAGE_PROFILES:
        loading_slot = selection == 1U;
        go(PAGE_SLOTS, 0U);
        break;
    case PAGE_LOOP:
        field_index = selection;
        begin_edit();
        break;
    case PAGE_SLOTS:
        activate_slot();
        break;
    default:
        break;
    }
}

static void handle_list_key(driver_key_t key)
{
    unsigned int count = menu_count();
    if (count == 0U) {
        return;
    }
    if (key == DRIVER_KEY_UP) {
        selection = (selection + count - 1U) % count;
    } else if (key == DRIVER_KEY_DOWN) {
        selection = (selection + 1U) % count;
    } else if (key == DRIVER_KEY_CENTER || key == DRIVER_KEY_RIGHT) {
        activate_selection();
    }
}

static void handle_key(driver_key_t key)
{
    if (key == DRIVER_KEY_NONE) {
        return;
    }
    /* A hold originating on another page must not operate the page opened
     * by its initial short press. Only the home page consumes long presses. */
    if (key == DRIVER_KEY_CENTER_LONG) {
        if (page == PAGE_HOME) handle_home_key(key);
        refresh_needed = true;
        return;
    }
    refresh_needed = true;
    notice = NULL;

    if (editing) {
        handle_edit_key(key);
    } else if (page == PAGE_HOME) {
        handle_home_key(key);
    } else if (page == PAGE_DIAG) {
        handle_diag_key(key);
    } else if (key == DRIVER_KEY_LEFT) {
        handle_back_key();
    } else {
        handle_list_key(key);
    }
}

static void home_page(void)
{
    bool imu_ok = fresh(snapshot.imu.valid, snapshot.imu.timestamp_ms, IMU_TIMEOUT_MS);
    bool host_ok = fresh(snapshot.command.valid, snapshot.command.timestamp_ms, COMMAND_TIMEOUT_MS);
    bool fly_ok = fresh(snapshot.motor[0].valid, snapshot.motor[0].timestamp_ms, MOTOR_TIMEOUT_MS) &&
                  isfinite(snapshot.motor[0].speed_rpm);
    bool rear_ok = fresh(snapshot.motor[1].valid, snapshot.motor[1].timestamp_ms, MOTOR_TIMEOUT_MS);

    /* Two full-width attitude instruments, then two pairs of measurements.
     * The six labels occur once. All measurements deliberately omit units. */
    field(3U, 0U, 12U, 48U, UI_MUTED, TFT_UI_LEFT, "ROLL");
    metric(2U, 1U, 72U, 156U, snapshot.imu.roll_rad * DEG_PER_RAD, 2U, imu_ok, UI_TEXT);
    field(6U, 0U, 12U, 48U, UI_MUTED, TFT_UI_LEFT, "GYRO");
    metric(5U, 1U, 72U, 156U, snapshot.imu.roll_rate_rad_s * DEG_PER_RAD, 2U, imu_ok, UI_TEXT);
    section(8U, "MOTORS", "");
    field(9U, 0U, 12U, 96U, UI_MUTED, TFT_UI_LEFT, "M1 FLY");
    field(9U, 1U, 132U, 96U, UI_MUTED, TFT_UI_LEFT, "M2 REAR");
    metric(10U, 0U, 12U, 100U, snapshot.motor[0].speed_rpm, 0U, fly_ok, UI_TEXT);
    metric(10U, 1U, 128U, 100U, snapshot.motor[1].speed_rpm, 0U, rear_ok, UI_TEXT);
    section(12U, "HOST", "");
    field(13U, 0U, 12U, 96U, UI_MUTED, TFT_UI_LEFT, "SERVO");
    field(13U, 1U, 132U, 96U, UI_MUTED, TFT_UI_LEFT, "REAR");
    metric(14U, 0U, 12U, 100U, snapshot.command.steering_rad * DEG_PER_RAD, 2U, host_ok, UI_TEXT);
    metric(14U, 1U, 128U, 100U, snapshot.command.rear_motor_speed_rpm, 0U, host_ok, UI_TEXT);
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
    footer("", "L:M R:D");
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
    age_row(5U, "M2", snapshot.motor[1].valid, snapshot.motor[1].timestamp_ms, MOTOR_TIMEOUT_MS);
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
    footer("< MENU", "HOME >");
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

static void params_page(void)
{
    section(2U, "SETTINGS", modified ? "DRAFT" : "DEFAULT");
    for (unsigned int i = 0U; i < sizeof(tune_items) / sizeof(tune_items[0]); ++i) {
        unsigned int r = 4U + i * 3U;
        item(r, i, tune_items[i].label);
        row(r + 1U, UI_MUTED, "%s", tune_items[i].description);
    }
}

/* The value stays in its list row during editing. Six decimals preserve
 * the smallest selectable step; the caption carries units or edit step. */
static void parameter_value(unsigned int index, unsigned int item_index,
                            unsigned int loop, unsigned int parameter_field)
{
    bool active = editing && selection == item_index;
    char text[16];
    double value = active ? edit_value :
        *parameter_at(loop, parameter_field) * display_scale_for(loop, parameter_field);
    number(text, sizeof(text), value, 6U);
    field(index, 1U, 72U, 156U, active ? UI_ACCENT : UI_TEXT, TFT_UI_RIGHT, text);
    wanted[index].spans[1].bold = selection == item_index;
    if (active) {
        number(text, sizeof(text), steps[step_index], 6U);
        row(index + 1U, UI_MUTED, "Step %s", text + 1U);
    } else {
        row(index + 1U, UI_MUTED, "%s", parameter_unit_for(loop, parameter_field));
    }
}

static void calibration_page(void)
{
    section(2U, "CALIB", editing ? "EDIT" : modified ? "DRAFT" : "READY");
    for (unsigned int i = 0U; i < sizeof(calibration_items) / sizeof(calibration_items[0]); ++i) {
        unsigned int r = 4U + i * 6U;
        item(r, i, calibration_items[i]);
        parameter_value(r + 1U, i, 3U + i, 0U);
    }
}

static void profiles_page(void)
{
    section(2U, "PROFILES", "6");
    item(4U, 0U, "Save slot    >");
    row(5U, UI_MUTED, "Copy current");
    item(8U, 1U, "Load slot    >");
    row(9U, UI_MUTED, "Apply default");
}

static void loop_page(void)
{
    section(2U, loop_names[loop_index], editing ? "EDIT" : modified ? "DRAFT" : "ACTIVE");
    for (unsigned int i = 0U; i < 4U; ++i) {
        unsigned int r = 4U + i * 3U;
        item(r, i, field_names[i]);
        wanted[r].spans[0].width = 60U;
        parameter_value(r, i, loop_index, i);
    }
}

static void slots_page(void)
{
    section(2U, loading_slot ? "LOAD" : "SAVE", "PROFILE");
    for (unsigned int i = 0U; i < APP_STORAGE_SLOTS; ++i) {
        app_balance_tuning_t saved;
        bool exists = app_storage_read_slot(i, &saved);
        char label[19];
        if (i == 0U) {
            (void)snprintf(label, sizeof(label), "Default %s", exists ? "OK" : "EMPTY");
        } else {
            (void)snprintf(label, sizeof(label), "Slot %u %s", i + 1U,
                           exists ? "SAVED" : "EMPTY");
        }
        item(4U + 2U * i, i, label);
    }
    row(16U, UI_MUTED, "%s", loading_slot ? "Updates default" : "Copy current");
}

static void edit_change(void)
{
    /* Compare in display units against the value captured on entry. */
    double change = edit_value - edit_original;
    if (fabs(change) < 0.0000005) change = 0.0f;
    char text[16];
    number(text, sizeof(text), change, 6U);
    /* Leave one blank strip after the final parameter panel and before
     * the navigation footer. */
    field(16U, 0U, 12U, 72U, UI_MUTED, TFT_UI_LEFT, "Change");
    field(16U, 1U, 84U, 144U, UI_ACCENT, TFT_UI_RIGHT, text);
}

static void menu_page(void)
{
    switch (page) {
    case PAGE_MENU: root_menu_page(); break;
    case PAGE_PARAMS: params_page(); break;
    case PAGE_CALIBRATION: calibration_page(); break;
    case PAGE_PROFILES: profiles_page(); break;
    case PAGE_LOOP: loop_page(); break;
    case PAGE_SLOTS: slots_page(); break;
    default: break;
    }
    if (editing) edit_change();
    if (notice != NULL) {
        row(18U, TFT_YELLOW, "%s", notice);
    } else if (has_fault()) {
        row(18U, UI_WARNING, "%s", fault_summary());
        wanted[18U].bg = UI_STATE_FAULT;
    } else {
        navigation_footer();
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

static void finish_layout(void)
{
    if (page == PAGE_HOME) {
        home_layout();
    } else if (page == PAGE_MENU) {
        list_layout(sizeof(root_items) / sizeof(root_items[0]), 3U, 3U, 1U);
    } else if (page == PAGE_DIAG) {
        diagnostics_layout();
    } else if (page == PAGE_PARAMS) {
        list_layout(sizeof(tune_items) / sizeof(tune_items[0]), 4U, 3U, 1U);
    } else if (page == PAGE_PROFILES) {
        list_layout(2U, 4U, 4U, 1U);
    } else if (page == PAGE_CALIBRATION) {
        list_layout(2U, 4U, 6U, 2U);
    } else if (page == PAGE_LOOP) {
        list_layout(4U, 4U, 3U, 1U);
    } else if (page == PAGE_SLOTS) {
        list_layout(APP_STORAGE_SLOTS, 4U, 2U, 0U);
    }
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
    modified = false;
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
