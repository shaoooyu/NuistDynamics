/* Host HAL boundary simulation; no claim of bus, clock or motor validation. */
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "../User/app_foc_test.c"

static FDCAN_GlobalTypeDef registers;
FDCAN_HandleTypeDef hfdcan1 = {.Instance = &registers};
static uint32_t now_ms, pending_mask, aborted, drive_frames, stop_frames, setup_frames, last_id;
static uint32_t init_frames, arm_frames_sent;
static uint8_t last_payload[8], rx_payload[21];
static uint8_t rx_wire[8], sample_tag;
static FDCAN_RxHeaderTypeDef rx_header;
static bool rx_available, complete_tx = true;
static char input[512];
static char last_print[256];
static bool uart_tx_ok = true;
static FILE *capture_file;
uint32_t HAL_GetTick(void) { return now_ms; }
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *h) {
    (void)h;
    assert(!"Test application must use the peripheral initialized by CubeMX");
    return HAL_ERROR;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, const FDCAN_FilterTypeDef *f)
{ (void)h; assert(f->IdType == FDCAN_STANDARD_ID && f->FilterType == FDCAN_FILTER_RANGE);
  assert(f->FilterID1 == 0x281U && f->FilterID2 == 0x283U); return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{ (void)h; assert(a == FDCAN_REJECT);
  assert(b == a && c == FDCAN_REJECT_REMOTE && d == FDCAN_REJECT_REMOTE); return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b)
{ (void)h; (void)a; (void)b; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *h) { (void)h; return pending_mask ? 0U : 3U; }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, const FDCAN_TxHeaderTypeDef *f, const uint8_t *p)
{
    assert(pending_mask == 0U);
    assert(f->FDFormat == FDCAN_CLASSIC_CAN && f->BitRateSwitch == FDCAN_BRS_OFF);
    assert(f->IdType == FDCAN_STANDARD_ID && f->TxFrameType == FDCAN_DATA_FRAME);
    last_id = f->Identifier;
    if (last_id == 0x203U || last_id == 0x202U) {
        assert(f->DataLength == FDCAN_DLC_BYTES_8);
        memcpy(last_payload, p, 8);
        if (last_id == 0x203U) ++drive_frames;
        else {
            assert(p[1] == 5U);
            ++setup_frames;
            if (p[0] == SETUP_INIT) ++init_frames;
            if (p[0] == SETUP_ARM) ++arm_frames_sent;
        }
    } else {
        assert(last_id == 0x080U || last_id == 0x081U);
        assert(f->DataLength == FDCAN_DLC_BYTES_0);
        ++stop_frames;
    }
    pending_mask = complete_tx ? 0U : 1U;
    h->Instance->TXBTO = complete_tx ? 1U : 0U;
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *h) { (void)h; return 1U; }
uint32_t HAL_FDCAN_IsTxBufferMessagePending(const FDCAN_HandleTypeDef *h, uint32_t mask)
{ (void)h; return pending_mask & mask; }
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h, uint32_t mask)
{ (void)h; assert(mask == 1U); ++aborted; return HAL_OK; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h, uint32_t fifo)
{ (void)h; (void)fifo; return rx_available ? 1U : 0U; }
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo, FDCAN_RxHeaderTypeDef *f, uint8_t *p)
{ (void)h; (void)fifo; *f = rx_header; memcpy(p, rx_wire, 8); rx_available = false; return HAL_OK; }
uint16_t driver_uart_read(uint8_t *p, uint16_t capacity)
{ size_t n = strlen(input); assert(n <= capacity); memcpy(p, input, n); input[0] = 0; return (uint16_t)n; }
void driver_uart_get_stats(driver_uart_stats_t *s) { *s = (driver_uart_stats_t){.rx_running = true}; }
bool driver_uart_printf(const char *fmt, ...)
{ va_list ap; va_start(ap, fmt); int n = vsnprintf(last_print, sizeof(last_print), fmt, ap); va_end(ap);
  assert(n > 0 && n < 256); if (uart_tx_ok && capture_file) fputs(last_print, capture_file); return uart_tx_ok; }

static void reset_test(void)
{
    feedback = (feedback_t){0};
    mode = TEST_IDLE; reason = "idle";
    initialized = link_error = uart_error = false;
    stop_requested = 0U;
    started_ms = last_tick_ms = progress_ms = seen_feedback = 0U;
    stop_started_ms = tx_mask = tx_started_ms = 0U;
    next_sequence = first_sequence = sent_count = ack_sequence = 0U;
    pulse_started = ack_seen = running_seen = stop_inflight = abort_requested = false;
    emergency_stop = stop_transmitted = false;
    prompt_pending = status_pending = false;
    print_ms = uart_errors_seen = uart_dropped_seen = 0U;
    setup_sent = false;
    requested_operation = setup_goal = OP_NONE;
    stop_confirmed = false;
    stop_feedback_count = stop_acked_ms = sample_tag = 0U;
    setup_sequence = 0U;
    setup_started_ms = setup_tx_ms = setup_feedback_count = setup_frames = 0U;
    now_ms = pending_mask = aborted = drive_frames = stop_frames = last_id = 0U;
    init_frames = arm_frames_sent = 0U;
    registers = (FDCAN_GlobalTypeDef){0}; hfdcan1.ErrorCode = 0U;
    uart_tx_ok = true; rx_available = false; complete_tx = true;
    input[0] = 0;
    /* Hardware-boundary fixture: MX_FDCAN1_Init has already run in main. */
    hfdcan1.Init = (FDCAN_InitTypeDef){
        .AutoRetransmission = DISABLE, .FrameFormat = FDCAN_FRAME_CLASSIC,
        .StdFiltersNbr = 2U, .ExtFiltersNbr = 0U
    };
    FDCAN_InitTypeDef generated_init = hfdcan1.Init;
    assert(app_foc_test_init());
    assert(memcmp(&hfdcan1.Init, &generated_init, sizeof(generated_init)) == 0);
}
static void command(const char *s) { strcpy(input, s); app_foc_test_process(); }
static void tick(void) { now_ms += 2U; app_foc_test_tick(); }
static void feedback_frame(unsigned kind)
{
    rx_header = (FDCAN_RxHeaderTypeDef){WHEEL_FAST + kind, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME,
                                       FDCAN_DLC_BYTES_8, FDCAN_BRS_OFF, FDCAN_CLASSIC_CAN};
    if (kind == 1) {
        wheel_operation(rx_wire, rx_payload[12], rx_payload[13], rx_payload[16],
                        wheel_u16(rx_payload+14), wheel_u16(rx_payload+17));
    } else if (kind == 2) {
        wheel_put16(rx_wire, wheel_u16(rx_payload+2));
        wheel_put16(rx_wire+2, wheel_u16(rx_payload+19));
    } else {
        wheel_fast(rx_wire, wheel_i16(rx_payload)*2, (int32_t)(wheel_u16(rx_payload+8) |
                   ((uint32_t)wheel_u16(rx_payload+10)<<16)), wheel_u16(rx_payload+4),
                   wheel_u16(rx_payload+6));
    }
    rx_available = true;
    app_foc_test_rx(FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
}
static void snapshot(void)
{
    feedback_frame(1); feedback_frame(2); feedback_frame(0);
}
static void report(uint16_t seq, uint16_t flags)
{
    const uint8_t data[8] = {0xD0, 0x07, 0xF6, 0xFF, (uint8_t)seq, (uint8_t)(seq >> 8),
                            (uint8_t)flags, (uint8_t)(flags >> 8)};
    memset(rx_payload, 0, sizeof(rx_payload));
    memcpy(rx_payload, data, 8);
    rx_payload[19] = 0x80U; rx_payload[20] = 0xBBU; /* 48000 mV */
    snapshot();
}
static void good_feedback(void) { report(wheel_u16(last_payload + 6), 0xE7U); }

static void setup_report(uint8_t op, uint8_t result, uint16_t seq, uint16_t flags)
{
    report(0U, flags | SPEED_FLAG);
    rx_payload[12] = op; rx_payload[13] = result;
    rx_payload[14] = (uint8_t)seq; rx_payload[15] = (uint8_t)(seq >> 8);
    rx_payload[17] = (uint8_t)FOC_TEST_ILIMIT_MA;
    rx_payload[18] = (uint8_t)(FOC_TEST_ILIMIT_MA >> 8);
    snapshot();
}

static void drain_export(void)
{
    for (unsigned i = 0U; export_pending && i < FOC_TEST_SAMPLES + 10U; ++i)
        app_foc_test_process();
    assert(!export_pending);
}
static void confirm_stop(void) { report(0U, 0U); tick(); tick(); drain_export(); }

static void boot_ready(void)
{
    tick();
    assert(last_id == 0x202U && last_payload[0] == 0U && last_payload[1] == 5U);
    report(0U, 0U); tick();
    assert(mode == TEST_INIT && init_frames == 1U && arm_frames_sent == 0U);
    setup_report(1U, 3U, 1U, ALIGNED_FLAG); tick();
    assert(mode == TEST_IDLE && strcmp(reason, "init_ok") == 0);
    assert(drive_frames == 0U && arm_frames_sent == 0U);
}

/* Exercise recovery if the peer loses alignment after boot preparation. */
static void start_pulse(void)
{
    boot_ready(); command("g"); tick();
    assert(last_id == 0x202U && last_payload[0] == 0U);
    setup_report(0U, 0U, 41U, 0U); tick();
    const uint8_t init_frame[8] = {1, 5, 42, 0, (uint8_t)FOC_TEST_ILIMIT_MA,
                                 (uint8_t)(FOC_TEST_ILIMIT_MA >> 8), 0, 0};
    assert(memcmp(last_payload, init_frame, 8) == 0 && drive_frames == 0U);
    setup_report(1U, 2U, 42U, 0U); tick();
    assert(mode == TEST_INIT && drive_frames == 0U);
    setup_report(1U, 3U, 42U, ALIGNED_FLAG); tick();
    assert(last_payload[0] == 2U && wheel_u16(last_payload + 2) == 43U);
    setup_report(2U, 3U, 43U, ALIGNED_FLAG | SESSION_FLAG); tick();
    assert(mode == TEST_ACTIVE && last_id == 0x203U && drive_frames == 1U);
}

static void wait_arm(void)
{
    reset_test(); boot_ready(); command("g"); tick();
    setup_report(2U, 3U, 99U, ALIGNED_FLAG); tick();
    assert(mode == TEST_ARM && setup_sent && drive_frames == 0U);
}

static void arm_stuff_error(void)
{
    registers.PSR = 0x711U;
    registers.ECR = 0x10100U;
    hfdcan1.ErrorCode = HAL_FDCAN_ERROR_PROTOCOL_ARBT;
    app_foc_test_error(0U);
}

static void init_only_start(void)
{
    reset_test(); boot_ready(); command("i");
    command("g"); /* A later request before TIM7 cannot upgrade init to run. */
    tick();
    setup_report(0U, 0U, 41U, 0U); tick();
    assert(mode == TEST_INIT && init_frames == 2U && arm_frames_sent == 0U);
    assert(wheel_u16(last_payload + 2) == 42U && drive_frames == 0U);
}

static void test_boot_preparation(void)
{
    reset_test();
    boot_ready();
    for (unsigned i = 0; i < 100U; ++i) tick();
    assert(drive_frames == 0U && stop_frames == 0U && init_frames == 1U);
    /* Boot calibration is automatic, bounded and cannot be upgraded by g.
     * Calibration may power the motor; there must be no ARM/current targets. */
    reset_test(); tick(); report(0U, 0U); tick();
    assert(mode == TEST_INIT && init_frames == 1U);
    for (unsigned i = 0; i < 7500U; ++i) {
        if (i % 10U == 0U) setup_report(1U, 2U, 1U, POWERED_FLAG);
        if (i == 100U) command("g");
        tick();
    }
    assert(mode == TEST_INIT && init_frames == 1U && drive_frames == 0U);
    setup_report(1U, 3U, 2U, ALIGNED_FLAG); tick();
    assert(mode == TEST_INIT); /* Wrong sequence cannot finish preparation. */
    setup_report(1U, 3U, 1U, ALIGNED_FLAG); tick();
    assert(mode == TEST_IDLE && strcmp(reason, "init_ok") == 0);
    for (unsigned i = 0; i < 100U; ++i) tick();
    assert(arm_frames_sent == 0U && drive_frames == 0U && init_frames == 1U);
    /* Each later run uses the current peer sequence and keeps calibration. */
    for (unsigned i = 0; i < 2U; ++i) {
        command("g"); tick();
        setup_report(1U, 3U, (uint16_t)(1U + i), ALIGNED_FLAG); tick();
        assert(mode == TEST_ARM && wheel_u16(last_payload + 2) == 2U + i);
        setup_report(2U, 3U, (uint16_t)(2U + i), ALIGNED_FLAG | SESSION_FLAG); tick();
        assert(mode == TEST_ACTIVE && init_frames == 1U);
        command("s"); tick(); tick(); confirm_stop();
        assert(mode == TEST_DONE && stop_confirmed);
    }
    /* A warm peer still receives INIT to apply the requested run limit. */
    reset_test(); tick(); setup_report(2U, 3U, 65535U, ALIGNED_FLAG); tick();
    assert(mode == TEST_INIT && wheel_u16(last_payload + 2) == 0U && init_frames == 1U);
    setup_report(1U, 3U, 0U, ALIGNED_FLAG); tick();
    assert(mode == TEST_IDLE && arm_frames_sent == 0U && drive_frames == 0U);
    /* STOP and failures end boot preparation without an automatic retry. */
    reset_test(); tick(); report(0U, 0U); tick(); command("s"); tick();
    setup_report(1U, 3U, 1U, ALIGNED_FLAG); tick(); tick();
    assert(mode == TEST_DONE && stop_confirmed && arm_frames_sent == 0U);
    for (unsigned i = 0; i < 100U; ++i) tick();
    assert(init_frames == 1U && drive_frames == 0U);
    reset_test(); tick(); report(0U, 0U); tick();
    setup_report(1U, 5U, 1U, FAULT_FLAG); tick(); tick(); confirm_stop();
    for (unsigned i = 0; i < 100U; ++i) tick();
    assert(mode == TEST_FAILED && init_frames == 1U && arm_frames_sent == 0U);
    reset_test(); tick(); report(0U, 0U); tick();
    for (unsigned i = 0; i < 51U; ++i) tick();
    assert(last_id == ESTOP_ID && strcmp(reason, "setup_feedback_timeout") == 0);
}

static void test_pulse_and_transport(void)
{
    reset_test(); start_pulse();
    const uint8_t first[8] = {0, 0, 0, 0, 43, 0, 1, 0};
    assert(memcmp(last_payload, first, 8) == 0);
    uint32_t start = now_ms;
    const uint32_t total = FOC_TEST_BASELINE_MS + FOC_TEST_DURATION_MS + FOC_TEST_COAST_MS;
    while ((uint32_t)(now_ms - start) < total) {
        good_feedback();
        if (now_ms - start == 100U) command("ggg");
        tick();
    }
    assert(drive_frames == total / 2U && stop_frames == 1U && last_id == 0x081U);
    tick(); assert(mode == TEST_STOPPING && stop_transmitted && !stop_confirmed);
    confirm_stop(); assert(mode == TEST_DONE && stop_confirmed);
    for (unsigned i = 0; i < 100U; ++i) tick();
    assert(drive_frames == total / 2U && stop_frames == 1U);
    assert(feedback.iq_ma == 4000 && feedback.vq_mv == -10 && feedback.vbus_mv == 48000U);

    reset_test(); start_pulse();
    now_ms = UINT32_MAX - 40U;
    started_ms = progress_ms = last_tick_ms = now_ms;
    next_sequence = first_sequence = 65534U; sent_count = 0U;
    tick(); assert(wheel_u16(last_payload + 6) == 65534U);
    for (unsigned i = 0; i < 40U; ++i) { good_feedback(); tick(); }
    assert(mode == TEST_ACTIVE && ack_seen && next_sequence == 39U);

    reset_test(); command("g!"); tick();
    assert(drive_frames == 0U && last_id == 0x080U); /* Stop wins a batch. */

    reset_test(); start_pulse();
    for (unsigned i = 0; i < 25U; ++i) tick();
    assert(last_id == 0x080U && strcmp(reason, "feedback_or_ack_timeout") == 0);

    reset_test(); start_pulse(); good_feedback(); tick();
    for (unsigned i = 0; i < 25U; ++i) { report(1U, 0xE7U); tick(); }
    assert(last_id == 0x080U); /* Live frames with frozen execution sequence. */

    reset_test(); start_pulse(); report(0U, 0x0F08U); tick();
    assert(drive_frames == 1U && last_id == 0x080U);

    reset_test(); start_pulse(); report(0U, 0x0004U); tick();
    assert(last_id == 0x080U); /* FOC not CANARM'ed. */

    reset_test(); start_pulse(); complete_tx = false; good_feedback(); tick();
    command("s"); tick();
    assert(aborted == 1U && stop_frames == 0U);
    pending_mask = 0U; complete_tx = true; tick();
    assert(drive_frames == 2U && stop_frames == 1U && last_id == 0x081U);
    confirm_stop(); assert(mode == TEST_DONE);

    reset_test(); start_pulse(); complete_tx = false; good_feedback(); tick();
    for (unsigned i = 0; i < 13U; ++i) tick();
    assert(mode == TEST_FAILED && !stop_transmitted && drive_frames == 2U);
    assert(strcmp(reason, "stop_unconfirmed") == 0);

    reset_test(); start_pulse(); app_foc_test_error(0U); tick();
    assert(last_id == 0x080U);
    confirm_stop(); command("g"); tick(); assert(drive_frames == 1U);

    reset_test(); start_pulse(); app_foc_test_uart_error(); tick();
    assert(last_id == 0x080U);

    reset_test(); start_pulse(); now_ms += 12U; app_foc_test_tick();
    assert(last_id == 0x080U && strcmp(reason, "tick_late") == 0);

    reset_test(); start_pulse(); good_feedback();
    uint32_t count = feedback.count;
    rx_header.DataLength = 0U; rx_available = true; app_foc_test_rx(0U);
    assert(feedback.count == count);
    app_foc_test_rx(FDCAN_IT_RX_FIFO0_MESSAGE_LOST); tick();
    assert(last_id == 0x080U);
    /* Reject unsupported frame formats. v4 feedback has no version byte. */
    reset_test(); tick(); report(0U, 0U);
    count = feedback.count;
    rx_header.IdType = FDCAN_EXTENDED_ID;
    rx_available = true; app_foc_test_rx(0U); assert(feedback.count == count);
    rx_header.IdType = FDCAN_STANDARD_ID; rx_header.FDFormat = FDCAN_FD_CAN;
    rx_available = true; app_foc_test_rx(0U); assert(feedback.count == count);
    rx_payload[17] = 1U; rx_payload[18] = 0U;
    snapshot(); assert(feedback.count == count + 1U && feedback.ilimit_ma == 1U);

}

static void test_setup_and_stop_feedback(void)
{
    /* A configuration ACK must match both operation and sequence. */
    reset_test(); boot_ready(); command("g"); tick(); report(0U, 0U); tick();
    setup_report(2U, 3U, 1U, 5U); tick(); assert(mode == TEST_INIT);
    setup_report(1U, 3U, 2U, 5U); tick(); assert(mode == TEST_INIT);
    setup_report(1U, 2U, 1U, 0U); tick();
    uint32_t setups = setup_frames;
    for (unsigned i = 0; i < 100U; ++i) { setup_report(1U, 2U, 1U, 0U); tick(); }
    assert(drive_frames == 0U && setup_frames == setups); /* No repeat INIT. */
    setup_report(1U, 4U, 1U, 0U); tick(); assert(last_id == 0x080U);

    /* Stop during calibration cancels the chain; a late INIT OK cannot ARM. */
    reset_test(); boot_ready(); command("g"); tick(); report(0U, 0U); tick();
    command("s"); tick(); setup_report(1U, 3U, 1U, 4U); tick(); tick();
    assert(mode == TEST_DONE && drive_frames == 0U && last_id == 0x081U);

    /* CLEAR is explicit and uses the queried sequence, including wraparound. */
    command("c"); tick(); setup_report(1U, 5U, 65535U, 0x0E08U); tick();
    const uint8_t clear_frame[8] = {3, 5, 0, 0, 0, 0, 0, 0};
    assert(last_id == 0x202U && memcmp(last_payload, clear_frame, 8) == 0);
    setup_report(3U, 3U, 0U, 0U); tick();
    assert(mode == TEST_IDLE && drive_frames == 0U);

    reset_test(); boot_ready(); command("g"); tick(); report(0U, 0x0D08U); tick();
    assert(mode == TEST_FAILED && drive_frames == 0U && last_payload[0] == 0U);

    reset_test();
    for (unsigned i = 0; i < 501U; ++i) tick();
    assert(mode == TEST_FAILED && strcmp(reason, "query_timeout") == 0 && drive_frames == 0U);

    reset_test(); boot_ready(); command("g"); tick(); report(0U, 0U); tick();
    now_ms += 32000U; app_foc_test_tick();
    assert(last_id == 0x080U && strcmp(reason, "setup_timeout") == 0);

    /* Signed mechanical speed from v2, plus the complete status formatting. */
    report(0U, 0U);
    rx_payload[8] = 0x2E; rx_payload[9] = 0xFB;
    rx_payload[10] = rx_payload[11] = 0xFF;
    snapshot();
    assert(feedback.rpm_x10 == -1234);
    command("?");

    /* An aligned, stopped FOC goes straight to ARM; no new calibration. */
    reset_test(); boot_ready(); command("g"); tick();
    setup_report(2U, 3U, 99U, ALIGNED_FLAG); tick();
    assert(mode == TEST_ARM && last_payload[0] == 2U && wheel_u16(last_payload + 2) == 100U);
    setup_report(2U, 3U, 100U, ALIGNED_FLAG | SESSION_FLAG); tick();
    assert(mode == TEST_ACTIVE && drive_frames == 1U && !stop_confirmed);

    /* INIT remains bounded separately but must retain a complete heartbeat. */
    reset_test(); boot_ready(); command("g"); tick(); report(0U, 0U); tick();
    for (unsigned i = 0; i < 51U; ++i) tick();
    assert(last_id == 0x080U && strcmp(reason, "setup_feedback_timeout") == 0);

    /* A real-length initialization with 20 ms heartbeat must not time out
     * under the short running watchdog, nor send any target prematurely. */
    reset_test(); boot_ready(); command("g"); tick(); report(0U, 0U); tick();
    for (unsigned i = 0; i < 7500U; ++i) {
        if (i % 10U == 0U) { setup_report(1U, 2U, 1U, POWERED_FLAG); }
        tick();
    }
    assert(mode == TEST_INIT && drive_frames == 0U);
    setup_report(1U, 3U, 1U, ALIGNED_FLAG); tick();
    setup_report(2U, 3U, 2U, ALIGNED_FLAG | SESSION_FLAG); tick();
    assert(mode == TEST_ACTIVE && drive_frames == 1U);

    /* STOP ACK alone is insufficient; a running or powered sample cannot confirm. */
    reset_test(); start_pulse(); command("s"); tick(); tick();
    assert(stop_transmitted && mode == TEST_STOPPING && !stop_confirmed);
    for (unsigned i = 0; i < 26U; ++i) { report(1U, 0xA7U); tick(); }
    assert(mode == TEST_FAILED && strcmp(reason, "stop_feedback_timeout") == 0);

    reset_test(); start_pulse(); command("s"); tick(); tick();
    report(0U, 0U); rx_payload[16] = 3U; snapshot(); tick();
    assert(mode == TEST_STOPPING && !stop_confirmed); /* Init still settling. */
    confirm_stop(); assert(mode == TEST_DONE && stop_confirmed);

    /* INIT OK while still in a phase must not start the target stream. */
    reset_test(); boot_ready(); command("g"); tick(); report(0U, 0U); tick();
    setup_report(1U, 3U, 1U, ALIGNED_FLAG);
    rx_payload[16] = 3U; snapshot(); tick();
    assert(drive_frames == 0U && strcmp(reason, "setup_status_invalid") == 0);

}

static void test_can_error_recovery(void)
{
    reset_test(); boot_ready(); command("g"); tick();
    setup_report(2U, 3U, 99U, ALIGNED_FLAG); tick();
    assert(mode == TEST_ARM && drive_frames == 0U);
    registers.PSR = 3U;
    registers.ECR = 8U | (2U << 8);
    hfdcan1.ErrorCode = 0x100U;
    app_foc_test_error(FDCAN_IT_ARB_PROTOCOL_ERROR);
    registers.PSR = 0x80U; registers.ECR = 0xFFU; hfdcan1.ErrorCode = 0x200U;
    app_foc_test_error(FDCAN_IT_BUS_OFF);
    tick();
    assert(last_id == 0x080U && drive_frames == 0U && strcmp(reason, "can_error") == 0);
    /* Reproduce the bench ARM-reset error. No current until a NEW, matching
     * complete ARM OK; no replay of ARM and no reuse of pre-error feedback. */
    wait_arm();
    uint32_t arm_frames = setup_frames;
    setup_report(2U, 3U, 100U, ALIGNED_FLAG | SESSION_FLAG);
    arm_stuff_error();
    assert(!link_error && hfdcan1.ErrorCode == 0U && arm_rx_glitch_seen);
    tick(); assert(mode == TEST_ARM && drive_frames == 0U && setup_frames == arm_frames);
    setup_report(2U, 3U, 99U, ALIGNED_FLAG | SESSION_FLAG); tick();
    assert(mode == TEST_ARM && drive_frames == 0U);
    setup_report(2U, 3U, 100U, ALIGNED_FLAG | SESSION_FLAG); tick();
    assert(mode == TEST_ACTIVE && drive_frames == 1U && setup_frames == arm_frames);
    good_feedback(); tick(); command("s"); tick(); tick(); confirm_stop();
    assert(mode == TEST_DONE && stop_confirmed);

    /* The same stuff error while running, or a second one during ARM, stops. */
    reset_test(); start_pulse(); arm_stuff_error(); tick();
    assert(link_error && last_id == 0x080U);
    wait_arm(); arm_stuff_error(); arm_stuff_error(); tick();
    assert(link_error && last_id == 0x080U && drive_frames == 0U);

    /* Recovery must not extend the heartbeat deadline or start without ACK. */
    wait_arm(); arm_stuff_error();
    for (unsigned i = 0; i < 51U; ++i) tick();
    assert(last_id == 0x080U && drive_frames == 0U && strcmp(reason, "setup_feedback_timeout") == 0);
    wait_arm(); now_ms += ARM_CAN_RESET_WINDOW_MS + 1U; arm_stuff_error(); tick();
    assert(link_error && last_id == 0x080U && drive_frames == 0U);

    /* Other stages, error types, elevated counters and severe flags are fatal. */
    const test_mode_t other_modes[] = {TEST_QUERY, TEST_INIT, TEST_CLEAR};
    for (unsigned i = 0; i < sizeof(other_modes) / sizeof(other_modes[0]); ++i) {
        wait_arm(); mode = other_modes[i]; arm_stuff_error(); tick();
        assert(link_error && last_id == 0x080U && drive_frames == 0U);
    }
    for (unsigned i = 0; i < 8U; ++i) {
        wait_arm();
        registers.PSR = 0x711U; registers.ECR = 0x10100U;
        hfdcan1.ErrorCode = HAL_FDCAN_ERROR_PROTOCOL_ARBT;
        uint32_t flags = 0U;
        switch (i) {
        case 0: registers.PSR |= FDCAN_PSR_BO; break;
        case 1: registers.PSR |= FDCAN_PSR_EP; break;
        case 2: registers.ECR |= 8U; break;
        case 3: registers.ECR = 2U << 8; break;
        case 4: registers.PSR = 3U; break; /* ACK error */
        case 5: hfdcan1.ErrorCode |= HAL_FDCAN_ERROR_PROTOCOL_DATA; break;
        case 6: flags = FDCAN_IT_RX_FIFO0_MESSAGE_LOST; break;
        default: flags = FDCAN_IT_BUS_OFF; break;
        }
        app_foc_test_error(flags); tick();
        assert(link_error && last_id == 0x080U && drive_frames == 0U);
    }
}

static void test_manual_initialization(void)
{
    /* Init-only ends with confirmed calibration and output off. It never
     * queues ARM or current, even if g/i arrive while calibration is busy. */
    init_only_start();
    for (unsigned i = 0; i < 100U; ++i) {
        setup_report(1U, 2U, 42U, POWERED_FLAG);
        command("ig"); tick();
    }
    assert(init_frames == 2U && arm_frames_sent == 0U && drive_frames == 0U);
    setup_report(1U, 3U, 42U, ALIGNED_FLAG); tick();
    assert(mode == TEST_IDLE && strcmp(reason, "init_ok") == 0 && sent_count == 0U);
    for (unsigned i = 0; i < 100U; ++i) tick();
    assert(mode == TEST_IDLE && arm_frames_sent == 0U && drive_frames == 0U);
    command("g"); tick(); setup_report(1U, 3U, 42U, ALIGNED_FLAG); tick();
    assert(mode == TEST_ARM && init_frames == 2U && arm_frames_sent == 1U);
    setup_report(2U, 3U, 43U, ALIGNED_FLAG | SESSION_FLAG); tick();
    assert(mode == TEST_ACTIVE && drive_frames == 1U);
    command("i"); tick(); assert(mode == TEST_ACTIVE && requested_operation == OP_NONE);

    /* Already calibrated: i still applies the run limit via INIT, never ARM.
     * In a mixed batch i wins over g; c and STOP have higher precedence. */
    reset_test(); boot_ready(); command("gi"); tick();
    setup_report(1U, 3U, 42U, ALIGNED_FLAG); tick();
    assert(mode == TEST_INIT && init_frames == 2U && arm_frames_sent == 0U);
    setup_report(1U, 3U, 43U, ALIGNED_FLAG); tick();
    assert(mode == TEST_IDLE && strcmp(reason, "init_ok") == 0 && drive_frames == 0U);
    command("icg"); tick(); setup_report(1U, 3U, 42U, ALIGNED_FLAG); tick();
    assert(mode == TEST_CLEAR && arm_frames_sent == 0U);
    reset_test(); boot_ready(); command("isg"); tick();
    assert(last_id == STOP_ID && init_frames == 1U && drive_frames == 0U);

    /* Cancelled, failed, stale or still-powered INIT cannot become init_ok. */
    init_only_start(); command("s"); tick();
    setup_report(1U, 3U, 42U, ALIGNED_FLAG); tick(); tick();
    assert(mode == TEST_DONE && arm_frames_sent == 0U && drive_frames == 0U);
    init_only_start(); setup_report(1U, 3U, 41U, ALIGNED_FLAG); tick();
    assert(mode == TEST_INIT && arm_frames_sent == 0U);
    setup_report(1U, 5U, 42U, FAULT_FLAG); tick();
    assert(last_id == ESTOP_ID && arm_frames_sent == 0U && drive_frames == 0U);
    init_only_start(); setup_report(1U, 3U, 42U, ALIGNED_FLAG | SESSION_FLAG); tick();
    assert(last_id == ESTOP_ID && strcmp(reason, "setup_status_invalid") == 0);
    init_only_start(); setup_report(1U, 3U, 42U, ALIGNED_FLAG | POWERED_FLAG); tick();
    assert(last_id == ESTOP_ID && drive_frames == 0U);
    init_only_start();
    for (unsigned i = 0; i < 51U; ++i) tick();
    assert(last_id == ESTOP_ID && strcmp(reason, "setup_feedback_timeout") == 0);
    reset_test(); boot_ready(); command("i"); tick(); report(0U, 0x0E08U); tick();
    assert(mode == TEST_FAILED && init_frames == 1U && arm_frames_sent == 0U);
}

static void speed_report(int32_t rpm_x10, uint16_t flags)
{
    report(wheel_u16(last_payload + 6), flags);
    uint32_t raw = (uint32_t)rpm_x10;
    for (unsigned i = 0U; i < 4U; ++i) rx_payload[8U + i] = (uint8_t)(raw >> (8U * i));
    snapshot();
}

static void start_selected(unsigned profile)
{
    reset_test(); boot_ready();
    char selection[3] = {(char)('1' + profile), 'g', 0};
    command(selection); tick(); /* Selecting cannot start in the same batch. */
    assert(selected_profile == profile && requested_operation == OP_NONE && mode == TEST_IDLE);
    command("g"); tick();
    setup_report(1U, 3U, 10U, ALIGNED_FLAG); tick();
    setup_report(2U, 3U, 11U, ALIGNED_FLAG | SESSION_FLAG); tick();
    assert(mode == TEST_ACTIVE && run_profile == profile && wheel_u16(last_payload) == 0U);
}

static void test_calibration_profiles_and_export(void)
{
    for (unsigned profile = 0U; profile < 6U; ++profile) {
        start_selected(profile);
        unsigned baseline = 0U, drive = 0U, coast = 0U;
        while (mode == TEST_ACTIVE) {
            uint32_t elapsed = now_ms - started_ms;
            int32_t current = wheel_i16(last_payload) * 2;
            if (elapsed < FOC_TEST_BASELINE_MS) { assert(current == 0); ++baseline; }
            else if (elapsed < FOC_TEST_BASELINE_MS + run_duration_ms) {
                assert(current == profile_current((uint8_t)profile)); ++drive;
            } else { assert(current == 0); ++coast; }
            good_feedback();
            if (elapsed == 100U) command("6g"); /* Busy selection is not queued. */
            tick();
        }
        assert(run_profile == profile && selected_profile == profile);
        assert(baseline == FOC_TEST_BASELINE_MS / 2U && drive == profile_duration((uint8_t)profile) / 2U);
        assert(coast == FOC_TEST_COAST_MS / 2U && last_id == STOP_ID);
        assert(capture_count == baseline + drive + coast && !capture_active);
        assert(capture[baseline - 1U].stage == STAGE_BASELINE);
        assert(capture[baseline].stage == STAGE_DRIVE);
        assert(capture[baseline].target_ma == profile_current((uint8_t)profile));
        assert(capture[baseline + drive].stage == STAGE_COAST);
        tick(); report(0U, 0U); tick();
        assert(capture_finished && capture_stop_ok && export_pending);
        command("g"); tick(); assert(requested_operation == OP_NONE && mode == TEST_DONE);
        uart_tx_ok = false;
        uint32_t index = export_index; uint8_t header = export_header;
        app_foc_test_process(); assert(export_index == index && export_header == header);
        uart_tx_ok = true;
        drain_export();
        assert(strstr(last_print, "# foc_cal_end ") != NULL);
        command("d"); assert(export_pending && export_index == 0U);
        drain_export();
        if (profile == 0U) {
            capture_file = fopen("build/foc_capture.csv", "w");
            assert(capture_file);
            command("d"); drain_export(); fclose(capture_file); capture_file = NULL;
        }
    }
}

static void test_calibration_guards(void)
{
    /* Refuse target streaming if fresh ARM ACK has invalid or moving speed. */
    for (unsigned kind = 0U; kind < 3U; ++kind) {
        wait_arm();
        setup_report(2U, 3U, 100U, ALIGNED_FLAG | SESSION_FLAG);
        if (kind == 0U) rx_payload[6] &= (uint8_t)~SPEED_FLAG;
        else {
            uint32_t rpm = kind == 1U ? FOC_TEST_START_RPM_X10 + 1 : (uint32_t)(-FOC_TEST_START_RPM_X10 - 1);
            for (unsigned i = 0U; i < 4U; ++i) rx_payload[8U+i] = (uint8_t)(rpm >> (8U*i));
        }
        snapshot(); tick();
        assert(drive_frames == 0U && last_id == STOP_ID && strcmp(reason, "start_speed_invalid_or_moving") == 0);
    }
    /* Both signed limits, including INT32_MIN; a later good sample cannot hide a trip. */
    const int32_t limits[] = {FOC_TEST_TRIP_RPM_X10, -FOC_TEST_TRIP_RPM_X10, INT32_MIN};
    for (unsigned i = 0U; i < 3U; ++i) {
        reset_test(); start_pulse();
        speed_report(limits[i], 0xE7U); good_feedback(); tick();
        assert(last_id == ESTOP_ID && strcmp(reason, "overspeed") == 0);
        confirm_stop(); assert(strcmp(capture_reason, "overspeed") == 0);
    }
    reset_test(); start_pulse(); report(wheel_u16(last_payload + 6), 0xA7U); tick();
    assert(last_id == ESTOP_ID && strcmp(reason, "speed_invalid") == 0);
    reset_test(); start_pulse(); speed_report(FOC_TEST_START_RPM_X10 + 1, 0xE7U); tick();
    assert(last_id == ESTOP_ID && strcmp(reason, "baseline_moving") == 0);
    reset_test(); start_pulse();
    capture_count = FOC_TEST_SAMPLES; good_feedback(); tick();
    assert(last_id == ESTOP_ID && strcmp(reason, "capture_full") == 0);

    /* At a stage boundary, a delayed accepted sequence still means baseline. */
    reset_test(); start_pulse();
    while ((uint32_t)(now_ms - started_ms) < FOC_TEST_BASELINE_MS) { good_feedback(); tick(); }
    uint16_t delayed = (uint16_t)(first_sequence + stage_offset[STAGE_DRIVE] - 1U);
    report(delayed, 0xE7U);
    assert(capture[capture_count - 1U].stage == STAGE_BASELINE && capture[capture_count - 1U].target_ma == 0);
    good_feedback(); assert(capture[capture_count - 1U].stage == STAGE_DRIVE);
    uint32_t n = capture_count;
    /* Independent status updates are never additional capture samples. */
    feedback_frame(1);
    assert(capture_count == n);
    command("s"); tick(); tick(); report(0U, 0U); tick();
    assert(capture_finished && capture_count == n);
    assert(strcmp(capture_reason, "manual_stop") == 0);
    drain_export();

    /* Zero-current observation still enforces speed/sequence/link protection. */
    start_selected(2U);
    while ((uint32_t)(now_ms - started_ms) < FOC_TEST_BASELINE_MS + run_duration_ms) { good_feedback(); tick(); }
    assert(wheel_i16(last_payload) == 0);
    speed_report(-FOC_TEST_TRIP_RPM_X10, 0xE7U); tick();
    assert(last_id == ESTOP_ID && strcmp(reason, "overspeed") == 0);
}

static void test_large_current_export(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        start_selected(0U);
        good_feedback();
        uint32_t count = capture_count;
        uint16_t iq = (uint16_t)(sign * 25000);
        uint16_t vq = (uint16_t)(-sign * 20001);
        rx_payload[0] = (uint8_t)iq; rx_payload[1] = (uint8_t)(iq >> 8);
        rx_payload[2] = (uint8_t)vq; rx_payload[3] = (uint8_t)(vq >> 8);
        snapshot();
        assert(feedback.iq_ma == sign * 50000 && feedback.vq_mv == -sign * 20001 && feedback.vbus_mv == 48000U);
        assert(capture_count == count + 1U);
        assert((int32_t)capture[count].iq_2ma * 2 == sign * 50000);
        assert(capture[count].vq_mv == -sign * 20001 && capture[count].vbus_mv == 48000U);
        command("s"); tick(); tick(); report(0U, 0U); tick();
        assert(capture_finished && export_pending);
        export_header = 3U; export_index = count;
        app_foc_test_process();
        assert(strstr(last_print, sign > 0 ? ",50000,-20001,48000," : ",-50000,20001,48000,"));
    }
}

static void test_bipolar_profiles(void)
{
    for (unsigned p = 6U; p <= 7U; ++p) {
        start_selected(p);
        int16_t first = p == 6U ? FOC_TEST_HIGH_CURRENT_MA : -FOC_TEST_HIGH_CURRENT_MA;
        while (mode == TEST_ACTIVE) {
            uint32_t elapsed = now_ms - started_ms;
            int16_t expected = 0;
            if (elapsed >= FOC_TEST_BASELINE_MS && elapsed < FOC_TEST_BASELINE_MS + run_duration_ms)
                expected = elapsed < FOC_TEST_BASELINE_MS + run_duration_ms / 2U ? first : -first;
            assert(wheel_i16(last_payload) * 2 == expected);
            good_feedback();
            assert(capture[capture_count - 1].target_ma == expected);
            tick();
        }
        assert(stage_offset[STAGE_DRIVE] < stage_offset[STAGE_REVERSE]);
        assert(stage_offset[STAGE_REVERSE] < stage_offset[STAGE_COAST]);
        confirm_stop();
        assert(stop_confirmed && strcmp(capture_reason, "completed") == 0);
    }
}


#if FOC_TEST_PLATEAU
static void plateau_feedback(int rpm)
{
    memset(rx_payload, 0, sizeof(rx_payload));
    wheel_put16(rx_payload + 4, wheel_u16(last_payload + 6));
    wheel_put16(rx_payload + 6, 0xe7);
    wheel_put16(rx_payload + 8, (uint16_t)rpm);
    wheel_put16(rx_payload + 10, rpm < 0 ? UINT16_MAX : 0);
    snapshot();
}

static void test_plateau_profiles(void)
{
    for (unsigned p = 0; p < 8; ++p) {
        start_selected(p);
        int sign = p < 4 ? 1 : -1;
        while (mode == TEST_ACTIVE) {
            uint32_t elapsed = now_ms - started_ms;
            int speed = elapsed > FOC_TEST_BASELINE_MS + 500 ? sign*6700 : 0;
            plateau_feedback(speed);
            int target = wheel_i16(last_payload)*2;
            if (reached_plateau) {
                int expected = now_ms - plateau_start_ms < PLATEAU_MS ? profile_current(p) : 0;
                assert(target == expected);
            } else {
                assert(target == (elapsed < FOC_TEST_BASELINE_MS ? 0 : sign*6000));
            }
            tick();
        }
        assert(reached_plateau && capture_count > 0 && !capture_trip);
        confirm_stop();
        assert(stop_confirmed && strcmp(capture_reason, "completed") == 0);
    }
    const int speed[] = {0, -1200, 8000};
    const char *why[] = {"spinup_timeout", "wrong_direction", "overspeed"};
    for (unsigned i = 0; i < 3; ++i) {
        start_selected(0);
        while (mode == TEST_ACTIVE) {
            int rpm = stage_offset[STAGE_DRIVE] == UINT16_MAX ? 0 : speed[i];
            plateau_feedback(rpm);
            tick();
        }
        assert(last_id == ESTOP_ID && strcmp(reason, why[i]) == 0);
    }
}
#endif

int main(void)
{
#if FOC_TEST_PLATEAU
    test_plateau_profiles();
    puts("Eight plateau profiles, timeout, wrong direction and overspeed passed");
#else
    test_boot_preparation();
    test_pulse_and_transport();
    test_setup_and_stop_feedback();
    test_can_error_recovery();
    test_manual_initialization();
    test_calibration_profiles_and_export();
    test_calibration_guards();
    test_large_current_export();
    test_bipolar_profiles();
    puts("FOC CAN: handshake/stop regression, six calibration profiles, capture/export and speed guards passed");
#endif
    return 0;
}
