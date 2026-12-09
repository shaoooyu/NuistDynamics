/* Exercise the real UART dispatcher/recorder with fake control and transport. */
#include <assert.h>
#include <string.h>
#include "../User/app_debug.c"

test_dwt_t test_dwt;
test_core_debug_t test_core_debug;
uint32_t SystemCoreClock = 170000000U;
volatile app_control_mode_t app_control_mode;
volatile float app_control_torque_nm;
volatile uint32_t app_fault_flags;
volatile driver_imu_data_t driver_imu_data;
volatile driver_motor_feedback_t driver_motor_feedback[DRIVER_MOTOR_COUNT];
volatile driver_motor_protocol_feedback_t driver_motor_protocol_feedback[DRIVER_MOTOR_COUNT];
volatile driver_motor_diag_t driver_motor_diag;
app_balance_debug_t app_balance_debug;
static app_balance_tuning_t tuning;
static unsigned filter_mode;
static unsigned dynamic_mode;
unsigned app_balance_dynamic_mode(void) { return dynamic_mode; }
const char *app_balance_dynamic_blocker(void) { return NULL; }
bool app_balance_set_dynamic(unsigned mode) { dynamic_mode=mode;return true; }
unsigned app_balance_rate_filter_mode(void) { return filter_mode; }
bool app_balance_set_rate_filter(unsigned mode) { filter_mode=mode;return true; }
static bool tx_busy, reject_tx, prepared = true, stopped = true, busy, requested, complete_on_read;
static unsigned starts, stops, prepares, clears, uart_restarts;
static uint32_t uart_errors, rx_dropped, tx_aborts;
bool driver_uart_init(void) { ++uart_restarts; return true; }
bool driver_motor_busy(void) { return busy; }
static app_control_request_result_t mock_admission;
static app_control_start_check_t mock_check;
app_control_request_result_t app_control_request_balance(bool enable)
{
    if (mock_admission != APP_REQUEST_OK) return mock_admission;
    if (enable) ++starts; else ++stops;
    requested = enable;
    return APP_REQUEST_OK;
}
app_control_request_result_t app_control_request_prepare(void)
{
    if (mock_admission == APP_REQUEST_OK) ++prepares;
    return mock_admission;
}
app_control_request_result_t app_control_clear_fault(void)
{
    if (mock_admission == APP_REQUEST_OK) ++clears;
    return mock_admission;
}
void app_control_check_start(app_control_start_check_t *c) { *c = mock_check; }
const app_balance_tuning_t *app_balance_current_tuning(void) { return &tuning; }
bool driver_motor_prepared(void) { return prepared; }
bool driver_motor_stopped(void) { return stopped; }
bool app_control_balance_requested(void) { return requested; }
void driver_motor_get_diag(driver_motor_diag_t *diag) { *diag = driver_motor_diag; }
static uint32_t now, irq, mock_tick_cycles;
static char incoming[2048], wire_output[65536];
static size_t incoming_count, output_count;

uint32_t HAL_GetTick(void) { test_dwt.CYCCNT += mock_tick_cycles; return now; }
uint32_t __get_PRIMASK(void) { return irq; }
void __disable_irq(void) { irq = 1U; }
void __set_PRIMASK(uint32_t value) { irq = value; }
void driver_uart_discard_rx(void) { incoming_count = 0U; }
void driver_uart_process(void) {}
bool driver_uart_can_write(void) { return !tx_busy; }
uint16_t driver_uart_read(uint8_t *data, uint16_t capacity)
{
    if (complete_on_read) { tx_busy = false; complete_on_read = false; }
    size_t n = incoming_count < capacity ? incoming_count : capacity;
    memcpy(data, incoming, n);
    incoming_count -= n;
    memmove(incoming, incoming + n, incoming_count);
    return (uint16_t)n;
}
bool driver_uart_write(const uint8_t *data, uint16_t length)
{
    assert(length <= DRIVER_UART_TX_CAPACITY);
    if (tx_busy || reject_tx) return false;
    assert(output_count + length < sizeof(wire_output));
    memcpy(wire_output + output_count, data, length);
    output_count += length;
    wire_output[output_count] = '\0';
    return true;
}
bool driver_uart_puts(const char *text)
{
    return driver_uart_write((const uint8_t *)text, (uint16_t)strlen(text));
}
void driver_uart_get_stats(driver_uart_stats_t *stats)
{
    *stats = (driver_uart_stats_t){.tx_busy = tx_busy, .rx_running = true, .uart_errors = uart_errors, .rx_dropped_bytes = rx_dropped, .tx_aborts = tx_aborts};
}
static void command(const char *text)
{
    incoming_count = strlen(text);
    assert(incoming_count < sizeof(incoming));
    memcpy(incoming, text, incoming_count);
    do { app_debug_process(); } while (incoming_count);
}
static void setup(void)
{
    output_count = incoming_count = 0U;
    wire_output[0] = '\0';
    app_control_mode = APP_CONTROL_STOP;
    filter_mode=0;
    dynamic_mode=0;
    app_fault_flags = 0U;
    app_control_torque_nm = 0.0f;
    tx_busy = reject_tx = busy = requested = complete_on_read = false;
    mock_admission = APP_REQUEST_OK;
    mock_check = (app_control_start_check_t){0};
    prepared = stopped = true;
    starts = stops = prepares = clears = uart_restarts = 0U;
    uart_errors = rx_dropped = tx_aborts = 0U;
    tuning = (app_balance_tuning_t){.loop = {{0}, {2, 0, 0, 0.5f}, {1, 0, 0, MOTOR_TORQUE_LIMIT_NM}}};
    now = 100U;
    mock_tick_cycles = 0U;
    test_dwt.CYCCNT = now * 170000U;
    driver_imu_data = (driver_imu_data_t){.valid = true, .timestamp_ms = now};
    driver_motor_feedback[0] = (driver_motor_feedback_t){.valid = true, .timestamp_ms = now};
    driver_motor_protocol_feedback[0] = (driver_motor_protocol_feedback_t){
        .iq_ma = -1234, .vq_mv = -1501, .vbus_mv = 48000, .status = 0xE7, .ilimit_ma = 12000,
        .applied_control_sequence = 65535, .setup_operation = 2, .setup_result = 3};
    driver_motor_diag = (driver_motor_diag_t){.setup_state = 4, .tx_control = 99,
        .rx_valid = 100, .last_control_iq_ma = -1250, .last_control_sequence = 0, .ack_age_ms = UINT32_MAX};
    assert(app_debug_init());
    assert(app_capture_init());
}
static void sample_tick(void)
{
    now += CONTROL_PERIOD_MS;
    test_dwt.CYCCNT += 170000U * CONTROL_PERIOD_MS;
    driver_imu_data.timestamp_ms = now;
    driver_imu_data.publish_cycles = test_dwt.CYCCNT;
    ++driver_imu_data.sequence;
    driver_motor_feedback[0].timestamp_ms = now;
    app_capture_control_begin();
    test_dwt.CYCCNT += 100U;
    app_capture_control_end();
}
static void drain(void)
{
    for (unsigned i = 0U; i < 256U; ++i) app_debug_process();
}
static void clear_output(void) { output_count = 0U; wire_output[0] = '\0'; }
static void expect(const char *text) { if (!strstr(wire_output, text)) { puts(wire_output); puts(text); assert(0); } }

static void test_perf(void)
{
    setup();
    app_capture_perf_t p = app_capture_perf();
    assert(p.available && p.ticks == 0U && p.period_min_cycles == 0U);
    /* Timing works without sampling and across the 32-bit DWT wrap. */
    test_dwt.CYCCNT = UINT32_MAX - 49U;
    app_capture_control_begin(); test_dwt.CYCCNT += 100U; app_capture_control_end();
    p = app_capture_perf();
    assert(p.ticks == 1U && p.span_max_cycles == 100U && p.period_min_cycles == 0U);
    const uint32_t budget = (SystemCoreClock / 1000U) * CONTROL_PERIOD_MS;
    test_dwt.CYCCNT += budget - 100U;
    app_capture_control_begin(); test_dwt.CYCCNT += budget; app_capture_control_end();
    p = app_capture_perf();
    assert(p.ticks == 2U && p.period_min_cycles == budget && p.period_max_cycles == budget);
    assert(p.span_max_cycles == budget && p.overruns == 1U);
    test_dwt.CYCCNT += 77U;
    app_capture_control_begin(); test_dwt.CYCCNT += 10U; app_capture_control_end();
    p = app_capture_perf();
    assert(p.period_max_cycles == budget + 77U && p.overruns == 1U);
    assert(app_capture_status().state == APP_CAPTURE_EMPTY);

    /* Backpressure freezes the report, not the measurement or control path. */
    tx_busy = true; command("@21 perf\n");
    sample_tick();
    tx_busy = false; reject_tx = true; drain(); assert(output_count == 0U);
    reject_tx = false; drain();
    expect("# S uart"); expect("# S perf available=1 ticks=3 "); expect("id=21 result=end");
    assert(!strstr(wire_output, "# S foc"));
    assert(app_capture_perf().ticks == 4U);
    command("perf reset\n"); drain(); expect("scope=timing");
    assert(app_capture_perf().ticks == 0U && app_capture_perf().overruns == 0U);

    /* Include recorder overhead while preserving CSV's narrower work metric. */
    command("capture control\n");
    mock_tick_cycles = 17U;
    sample_tick();
    mock_tick_cycles = 0U;
    p = app_capture_perf();
    assert(p.ticks == 1U && p.span_max_cycles >= 134U);
    command("perf reset\n");
    assert(app_capture_status().state == APP_CAPTURE_RUNNING && app_capture_status().count == 1U);
    for (unsigned i = 1U; i < APP_DEBUG_SAMPLES; ++i) sample_tick();
    assert(app_capture_status().state == APP_CAPTURE_READY);
    sample_tick(); /* Timing continues after buffer fills. */
    assert(app_capture_perf().ticks == APP_DEBUG_SAMPLES);
    command("capture fetch\n");
    sample_tick(); /* And during export. */
    assert(app_capture_perf().ticks == APP_DEBUG_SAMPLES + 1U);
    drain(); expect("work_max_cycles=100 "); expect("# end\r\n");
    irq = 1U; (void)app_capture_perf(); app_capture_perf_reset(); assert(irq == 1U); irq = 0U;
}

static void test_stream(void)
{
    /* Only the explicit supported rates are commands; there are no aliases. */
    const char *removed[] = {"capture stream\n", "capture stream fast\n", "capture stream long\n",
                            "capture stream 50\n", "capture stream 0\n", "capture stream 501\n",
                            "capture stream 250 full\n"};
    for (unsigned i = 0U; i < sizeof(removed) / sizeof(removed[0]); ++i) {
        setup(); command(removed[i]); drain(); expect("UNKNOWN_COMMAND");
        assert(app_capture_status().state == APP_CAPTURE_EMPTY && output.kind == JOB_NONE);
    }
    setup(); command("capture stream 500\n"); drain(); expect("divider=1 ");
    for (unsigned i = 0U; i < 48U; ++i) {
        sample_tick(); drain(); assert(app_capture_status().count == i + 1U);
    }
    command("capture stop\n"); drain();
    expect("# stream_end samples=48 dropped=0 ticks=48 ");
    expect("iq_cmd_ma,iq_ma,foc_status,ilimit_ma,tx_seq,ack_seq");
    assert(app_capture_status().state == APP_CAPTURE_DONE);
    FILE *full_file = fopen("build/debug_stream_500.csv", "wb"); assert(full_file);
    fwrite(wire_output, 1U, output_count, full_file); fclose(full_file);

    setup(); command("capture stream 500\n"); drain(); tx_busy = true;
    for (unsigned i = 0U; i < APP_DEBUG_SAMPLES + 3U; ++i) sample_tick();
    assert(app_capture_status().count == APP_DEBUG_SAMPLES && app_capture_status().dropped == 3U);
    assert(app_capture_perf().ticks == APP_DEBUG_SAMPLES + 3U);
    command("capture stop\n"); tx_busy = false; drain();
    expect("# stream_end samples=4 dropped=3 ticks=7 ");
    assert(app_capture_status().state == APP_CAPTURE_DONE);

    /* Fast mode retains every second tick; exercise ring reuse and export. */
    setup(); command("@91 capture stream 250\n"); drain();
    expect("divider=2 ");
    for (unsigned i = 0; i < 96U; ++i) {
        sample_tick(); drain();
        assert(app_capture_status().count == (i + 2U) / 2U);
    }
    command("capture stop\n"); drain();
    expect("# stream_end samples=48 dropped=0 ticks=96 "); expect("id=91 result=end");
    assert(app_capture_status().state == APP_CAPTURE_DONE);
    FILE *fast_file = fopen("build/debug_stream_fast.csv", "wb"); assert(fast_file);
    fwrite(wire_output, 1U, output_count, fast_file); fclose(fast_file);

    setup(); command("@90 capture stream 100\n"); drain();
    expect("# debug_stream_v1 "); expect("divider=5 ");
    assert(app_capture_status().state == APP_CAPTURE_STREAMING);
    for (unsigned i = 0; i < 48U * APP_DEBUG_STREAM_100_DIVIDER; ++i) {
        sample_tick(); drain();
    }
    assert(app_capture_status().count == 48U && app_capture_status().dropped == 0U);
    command("capture status\n"); drain(); expect("state=streaming samples=48");
    command("capture stop\n"); drain();
    assert(output.kind == JOB_NONE && app_capture_status().state == APP_CAPTURE_DONE);
    expect("# stream_end samples=48 dropped=0 ticks=240 "); expect("# end\r\n"); expect("id=90 result=end");
    FILE *file = fopen("build/debug_stream.csv", "wb"); assert(file);
    fwrite(wire_output, 1U, output_count, file); fclose(file);
    command("capture fetch\n"); drain(); expect("NO_FROZEN_CAPTURE");
    command("capture control\n"); assert(app_capture_status().state == APP_CAPTURE_RUNNING);

    /* Full queue drops newest records; retries retain the exact oldest row. */
    setup(); command("capture stream 100\n"); drain();
    tx_busy = true;
    for (unsigned i = 0; i < (APP_DEBUG_SAMPLES + 3U) * APP_DEBUG_STREAM_100_DIVIDER; ++i) sample_tick();
    app_capture_status_t status = app_capture_status();
    assert(status.count == APP_DEBUG_SAMPLES && status.queued == APP_DEBUG_SAMPLES && status.dropped == 3U);
    char row_a[512], row_b[512];
    assert(app_capture_stream_peek(row_a, sizeof(row_a)) > 0);
    tx_busy = false; reject_tx = true; drain();
    assert(app_capture_stream_peek(row_b, sizeof(row_b)) > 0 && strcmp(row_a, row_b) == 0);
    assert(app_capture_status().queued == APP_DEBUG_SAMPLES);
    reject_tx = false; drain(); expect(row_a);
    for (unsigned i = 0; i < APP_DEBUG_STREAM_100_DIVIDER; ++i) sample_tick();
    command("capture stop\n"); drain();
    expect("# stream_end samples=5 dropped=3 ticks=40 ");
    assert(app_capture_status().state == APP_CAPTURE_DONE && app_capture_status().queued == 0U);
    file = fopen("build/debug_stream_dropped.csv", "wb"); assert(file);
    fwrite(wire_output, 1U, output_count, file); fclose(file);

    /* Active stream owns export. Ordinary operations and STOP remain usable. */
    setup(); command("capture stream 500\n"); drain(); expect("divider=1 ");
    command("capture control\ncapture stream 100\ncapture clear\n"); drain();
    expect("CAPTURE_BUSY"); expect("OUTPUT_BUSY");
    assert(app_capture_status().state == APP_CAPTURE_STREAMING);
    tx_busy = true;
    for (unsigned i = 0; i < 20U; ++i) command("info\n");
    command("balance stop\n"); assert(stops == 1U);
    tx_busy = false; drain();
    command("output cancel\n"); drain();
    assert(output.kind == JOB_NONE && app_capture_status().state == APP_CAPTURE_EMPTY);
    expect("result=cancelled"); assert(!strstr(wire_output, "# stream_end"));

    /* Stopping before even the header is sent still produces a valid empty file. */
    setup(); tx_busy = true; command("capture stream 100\ncapture stop\n");
    assert(app_capture_status().state == APP_CAPTURE_DRAINING);
    tx_busy = false; drain(); expect("# debug_stream_v1 ");
    expect("# stream_end samples=0 dropped=0 ticks=0 "); expect("# end\r\n");
    clear_output(); command("capture stream 100\n"); drain(); sample_tick();
    command("capture stop\n"); drain(); expect("# stream_end samples=1 dropped=0 ticks=1 ");
    assert(irq == 0U);
}

/* Independent bitwise CRC oracle for emitted frames, including padding. */
static uint32_t reference_crc32(const uint8_t *data, size_t size)
{
    uint32_t crc = UINT32_MAX;
    while (size--) {
        crc ^= *data++;
        for (unsigned bit = 0; bit < 8U; ++bit)
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
    }
    return crc ^ UINT32_MAX;
}

static uint32_t read_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void binary_fixture(const char *path, unsigned samples, unsigned reason, unsigned dropped)
{
    const char *start = strstr(wire_output, "NDB1");
    assert(start);
    size_t offset = (size_t)(start - wire_output);
    assert((output_count - offset) % 100U == 0U);
    unsigned found = 0U, ends = 0U, seq = 0U;
    for (; offset < output_count; offset += 100U) {
        const uint8_t *f = (const uint8_t *)wire_output + offset;
        assert(memcmp(f, "NDB1", 4U) == 0 && f[4] == 1U);
        assert(read_u32(f + 8U) == seq++);
        assert(read_u32(f + 96U) == reference_crc32(f, 96U));
        unsigned length = f[6] | (unsigned)f[7] << 8;
        assert(length <= 84U);
        for (unsigned i = length + 12U; i < 96U; ++i) assert(f[i] == 0U);
        if (f[5] == APP_CAPTURE_BINARY_SAMPLE) {
            ++found; assert(length == 84U);
            assert(f[80] == 0x8F && f[81] == 0xFD); /* -625, command -1250 mA */
            assert(f[82] == 0x97 && f[83] == 0xFD); /* -617, feedback -1234 mA */
            assert(f[92] == 0x23 && f[93] == 0xFA); /* -1501 mV */
            assert(f[94] == 0x80 && f[95] == 0xBB); /* 48000 mV */
        }
        if (f[5] == APP_CAPTURE_BINARY_END) {
            ++ends;
            assert(offset + 100U == output_count);
            assert(read_u32(f + 16U) == reason);
            assert(read_u32(f + 20U) == samples);
            assert(read_u32(f + 24U) == dropped);
        }
    }
    assert(found == samples && ends == 1U);
    FILE *file = fopen(path, "wb"); assert(file);
    fwrite(wire_output, 1U, output_count, file); fclose(file);
}

static void test_binary(void)
{
    assert(reference_crc32((const uint8_t *)"123456789", 9U) == 0xCBF43926U);
    const unsigned rates[] = {100, 250, 500};
    for (unsigned i = 0U; i < 3U; ++i) {
        char cmd[80];
        setup(); snprintf(cmd, sizeof(cmd), "capture stream %u csv\n", rates[i]);
        command(cmd); drain(); expect("# debug_stream_v1 ");
        assert(!binary.active && !binary.pending);
        command("capture stop\n"); drain(); expect("# end\r\n");
        setup(); snprintf(cmd, sizeof(cmd), "@9001 capture stream %u bin\n", rates[i]);
        tx_busy = true; command(cmd);
        assert(binary.pending && !binary.active && output_count == 0U);
        tx_busy = false; app_debug_process();
        expect("result=ok format=bin"); assert(!binary.active);
        tx_busy = true; drain(); assert(!binary.active); /* Wait for startup DMA. */
        tx_busy = false; drain();
        assert(binary.active && binary.began);
        unsigned divider = 500U / rates[i];
        for (unsigned tick = 0; tick < 48U * divider; ++tick) {
            sample_tick(); drain();
        }
        command("@81 capture status\n@82 balance stop\n"); drain();
        assert(stops == 1U);
        command("@9002 capture stop\n"); drain();
        assert(!binary.active && output.kind == JOB_NONE && app_capture_status().state == APP_CAPTURE_DONE);
        char path[80]; snprintf(path, sizeof(path), "build/debug_binary_%u.bin", rates[i]);
        binary_fixture(path, 48U, 0U, 0U);
        clear_output(); command("status\n"); drain(); expect("# S status");
    }

    setup(); command("@9001 capture stream 500 bin\n"); drain();
    reject_tx = true;
    for (unsigned i = 0; i < APP_DEBUG_SAMPLES + 3U; ++i) sample_tick();
    uint32_t seq = binary.sequence;
    uint8_t first[84], retry[84];
    assert(app_capture_stream_peek_binary(first));
    drain(); assert(binary.sequence == seq && app_capture_status().queued == APP_DEBUG_SAMPLES);
    assert(app_capture_stream_peek_binary(retry) && memcmp(first, retry, 84U) == 0);
    command("@9002 capture stop\n"); reject_tx = false; drain();
    binary_fixture("build/debug_binary_dropped.bin", 4U, 0U, 3U);

    /* Cancellation during a partially submitted metadata line completes that
     * frozen message, then sends framed replies and a cancellation END. */
    setup(); command("@9001 capture stream 500 bin\n");
    while (!binary.text_length) app_debug_process();
    uint16_t offset = binary.text_offset;
    reject_tx = true; drain(); assert(binary.text_offset == offset);
    sample_tick(); sample_tick();
    command("@9000 output cancel\n");
    assert(binary.ending && app_capture_status().state == APP_CAPTURE_EMPTY);
    reject_tx = false; drain();
    binary_fixture("build/debug_binary_cancel.bin", 0U, 1U, 0U);
    assert(!binary.active && output.kind == JOB_NONE);
    clear_output(); command("capture stream 500 csv\n"); drain(); expect("# debug_stream_v1 ");

    setup(); tx_busy = true;
    command("@9001 capture stream 500 bin\n@9002 capture stop\n");
    tx_busy = false; drain();
    binary_fixture("build/debug_binary_empty.bin", 0U, 0U, 0U);
    setup(); tx_busy = true;
    command("capture stream 500 bin\noutput cancel\n");
    tx_busy = false; drain(); expect("result=cancelled");
    assert(!strstr(wire_output, "NDB1") && output.kind == JOB_NONE);

    /* END submission alone must not release the port. Also preserve STOP
     * admission while replies are congested and suppress raw error newlines. */
    setup(); command("capture stream 500 bin\n"); drain();
    tx_busy = true;
    for (unsigned i = 0; i < 20U; ++i) command("info\n");
    command("balance stop\n"); assert(stops == 1U);
    ++tx_aborts; app_debug_process();
    tx_busy = false; drain();
    command("capture stop\n");
    while (!binary.finishing) app_debug_process();
    tx_busy = true; drain(); assert(binary.active && output.kind == JOB_STREAM);
    tx_busy = false; app_debug_process(); assert(!binary.active && output.kind == JOB_NONE);
    binary_fixture("build/debug_binary_replies.bin", 0U, 0U, 0U);

    setup(); command("capture stream 500 bin\n"); drain();
    command("capture stop\n");
    while (!binary.finishing) app_debug_process();
    /* No intervening process call after END completion: next request works. */
    command("capture stream 250 csv\n"); drain();
    assert(output.kind == JOB_STREAM && !binary.active);
    assert(app_capture_status().state == APP_CAPTURE_STREAMING);
    command("capture stop\n"); drain();
    setup(); command("capture stream 500 bin\n"); drain();
    command("capture stop\n");
    while (!binary.finishing) app_debug_process();
    size_t before = output_count;
    tx_busy = complete_on_read = true;
    app_debug_process(); /* DMA completion occurs while parsing RX. */
    assert(output_count == before && binary.finishing);
    app_debug_process();
    assert(output_count == before && !binary.active && output.kind == JOB_NONE);
}

#if APP_IDENTIFICATION_ENABLE
static void expect_ident_start(const char *expected, bool accepted)
{
    char request[] = "@9003 ident start";
    dispatch(request);
    assert(console.head != console.tail);
    const char *response = console.replies[(console.head - 1U) % REPLY_COUNT];
    assert(strstr(response, expected));
    if (!accepted) {
        assert(strstr(response, "code=IDENT_NOT_READY"));
        assert(strstr(response, "start_limit_rpm=500\r\n"));
        assert(app_identify_snapshot().phase == IDENT_PREPARED);
        assert(app_identify_snapshot().run_id == 0U);
    } else assert(app_identify_snapshot().phase == IDENT_BASELINE);
    drain();
    assert(irq == 0U);
}

static void test_ident_start_guards(void)
{
    setup(); app_identify_init(); tuning.loop[0].kp = 0.00005f;
    command("ident configure 2\n"); drain();
    command("ident record\n"); drain();
    assert(binary.active && output.stage == 4U+APP_CAPTURE_IDENT_META_ROWS);
    expect_ident_start("reason=NOT_BALANCING", false);
    app_control_mode = APP_CONTROL_BALANCE; requested = true;
    driver_motor_feedback[0].enabled = true;
    const float rejected_speeds[] = {780.2f, 744.1f, 500.0f, -500.0f, -780.2f};
    for (unsigned i=0; i<sizeof(rejected_speeds)/sizeof(rejected_speeds[0]); ++i) {
        driver_motor_feedback[0].speed_rpm = rejected_speeds[i];
        expect_ident_start("reason=WHEEL_SPEED", false);
    }
    driver_motor_feedback[0].speed_rpm = 0.0f;
    driver_imu_data.valid = false;
    expect_ident_start("reason=IMU_NOT_FRESH", false);
    driver_imu_data.valid = true;
    tuning.loop[1].kp += 1.0f;
    expect_ident_start("reason=TUNING_CHANGED", false);
    tuning.loop[1].kp -= 1.0f;
    for (unsigned i=0; i<(APP_DEBUG_SAMPLES*3U+3U)/4U; ++i) sample_tick();
    expect_ident_start("reason=CAPTURE_BACKLOG", false);
    assert(app_capture_identification_ready());
    driver_motor_feedback[0].speed_rpm = -499.0f;
    expect_ident_start("result=accepted ident=baseline run_id=9003", true);
    command("ident abort\n"); drain();
    command("capture stop\n"); drain();
    app_identify_init();
}
#endif

int main(void)
{
    setup();command("rate filter on\n");drain();expect("rate_filter=2");assert(filter_mode==2);
    app_control_mode=APP_CONTROL_BALANCE;
    command("rate filter off\n");drain();expect("FILTER_STOP_FIRST_OR_DISABLED");assert(filter_mode==2);
    setup();stopped=false;command("rate filter on\n");drain();assert(filter_mode==0);
    setup();assert(app_capture_stream_start(1));command("rate filter on\n");drain();assert(filter_mode==0);
    app_capture_clear();
#if APP_IDENTIFICATION_ENABLE
    for (unsigned profile = 9; profile <= IDENT_PROFILE_MAX; ++profile) {
        char cmd[40], response[64];
        setup(); app_identify_init();
        snprintf(cmd, sizeof(cmd), "ident configure %u\n", profile);
        command(cmd); drain();
        snprintf(response, sizeof(response), "ident=configured profile=%u", profile);
        expect(response);
        assert(app_identify_snapshot().profile == profile);
        assert(app_identify_snapshot().phase == IDENT_PREPARED);
        if (profile >= 11U) {
            char metadata[512];
            command("ident record\n"); drain();
            int length=app_capture_identification_meta(1U,metadata,sizeof(metadata));
            assert(length>0 && (size_t)length<sizeof(metadata));
            if (profile<=12) {
                assert(strstr(metadata,"version=2 period_ticks=10000 bins=11,14,60"));
                assert(strstr(metadata,"tone_peak_nm=0.006 cycles=6"));
                assert(strstr(metadata,profile==11U ? "phase_rad=0,2.0943951024,4.1887902048" : "phase_rad=1.5707963268,0,3.1415926536"));
            } else if (profile<=16) {
                assert(strstr(metadata,"version=3 period_ticks=10000 bins=11,"));
                assert(strstr(metadata,profile>=15 ? "tone_peaks_nm=0.006,0.009" : "tone_peaks_nm=0.006,0.006"));
            } else if (profile<=20 || profile==22) {
                assert(strstr(metadata,"version=4 kind=phase_blocks"));
                assert(strstr(metadata,"starts_ticks=10000,51000"));
                assert(strstr(metadata,profile==19 || profile==20 ? "order=BA" : "order=AB"));
                assert(strstr(metadata,profile==17 || profile==19 ? "bins=11 " : "bins=14 "));
                assert(strstr(metadata,profile==22 ? "tone_peak_nm=0.018 " : "tone_peak_nm=0.006 "));
                assert(strstr(metadata,"total_ticks=92000 "));
            } else {
                assert(strstr(metadata,"version=5 kind=amplitude_blocks"));
                assert(strstr(metadata,"order=AABB"));
                assert(strstr(metadata,"tone_peaks_nm=0.006,0.018,0.018,0.006"));
                assert(strstr(metadata,"starts_ticks=10000,51000,92000,133000"));
                assert(strstr(metadata,"total_ticks=174000"));
            }
            sample_tick(); drain();
            command("capture stop\n"); drain();
            char fixture[100];
            snprintf(fixture,sizeof(fixture),"build/identification_profile_%u.bin",profile);
            binary_fixture(fixture,1U,0U,0U);
        }
        clear_output(); /* Binary payload contains NULs; subsequent reply is text. */
        app_control_mode = APP_CONTROL_BALANCE;
        command(cmd); drain(); expect("IDENT_STOP_FIRST");
    }
    test_ident_start_guards();
#endif
    test_binary();
    test_perf();
    test_stream();
    /* Only complete, exact lines execute. CRLF does not duplicate a command. */
    setup(); command("@42 balance sta"); assert(starts == 0U);
    command("rt\r\n"); assert(starts == 1U); drain();
    expect("id=42 result=accepted operation=balance.start");
    app_control_mode = APP_CONTROL_BALANCE; stopped = false; drain();
    assert(!strstr(wire_output, "result=done"));
    command("balance start extra\nc\n@4294967296 status\n"); drain();
    assert(starts == 1U); expect("UNKNOWN_COMMAND"); expect("BAD_ID");

    setup(); command("  @7\tcheck  \r\n"); drain(); expect("check ready=1");
    assert(!strstr(wire_output, "=FAIL") && !strstr(wire_output, "prepared=OK"));
    driver_imu_data.roll_rad = BALANCE_ARM_ROLL_RAD;
    mock_admission = APP_REQUEST_NOT_PREPARED; mock_check.blockers = APP_START_ANGLE;
    clear_output(); command("balance start\ncheck\n"); drain();
    assert(starts == 0U); expect("MOTOR_NOT_PREPARED"); expect("angle=FAIL");
    driver_imu_data.roll_rad = NAN;
    mock_check.blockers = APP_START_IMU;
    clear_output(); command("check\n"); drain(); expect("imu=FAIL");

    /* Failed checks retain their row across rejected sends and omit passing
     * criteria. Numeric failures include the actual value and limit. */
    setup(); mock_check.blockers = APP_START_ANGLE | APP_START_SPEED;
    mock_check.roll_error_rad = 0.3f; mock_check.wheel_rpm = 123.0f;
    command("check\n"); reject_tx = true; drain();
    reject_tx = false; drain(); expect("angle=FAIL"); expect("abs_limit_deg=");
    expect("speed=FAIL wheel_rpm=123"); assert(!strstr(wire_output, "imu=OK"));

    setup(); command("status\n"); drain();
    expect("reason=NONE"); expect("enabled=0"); expect("ack_age_ms=NA");
    expect("# S motion"); expect("iq_cmd_ma=-1250 iq_ma=-1234");
    assert(!strstr(wire_output, "# S can") && !strstr(wire_output, "vq_mv="));
    assert(!strstr(wire_output, "torque_nm=") && !strstr(wire_output, "roll_deg="));
    clear_output(); driver_motor_diag.ack_age_ms = 7U;
    command("status\n"); drain(); expect("ack_age_ms=7");
    clear_output(); command("status detail\n"); drain();
    expect("vq_mv=-1501 vbus_mv=48000"); expect("# S can"); expect("# S uart"); expect("torque_nm=");

    setup(); command("motor init\n"); assert(prepares == 1U);
    mock_admission = APP_REQUEST_WRONG_MODE; command("motor init\n"); drain(); expect("WRONG_MODE"); assert(prepares == 1U);
    mock_admission = APP_REQUEST_OK; command("fault clear\n"); drain(); assert(clears == 1U);
    expect("result=accepted operation=fault.clear");
    now += 45000U; drain();
    assert(!strstr(wire_output, "result=timeout") && !strstr(wire_output, "result=done"));

    /* STOP remains actionable with a full reply queue. Acceptance never
     * claims that physical output-off feedback has already arrived. */
    setup(); app_control_mode = APP_CONTROL_BALANCE; requested = true; stopped = false;
    tx_busy = true; command("help\n");
    for (unsigned i = 0; i < REPLY_COUNT + 4U; ++i) command("info\n");
    command("@99 balance stop\n"); assert(stops == 1U && !requested);
    tx_busy = false; drain(); expect("TX_BACKLOG");
    assert(!strstr(wire_output, "result=done"));
    command("log show\n"); drain(); expect("id=99 source=console operation=balance.stop result=OK");

    /* Rejected and interrupted input never becomes a different executable line. */
    setup(); char too_long[200]; memset(too_long, 'x', sizeof(too_long));
    memcpy(too_long + 150, "balance start\n", 14); too_long[164] = '\0';
    command(too_long); drain(); assert(starts == 0U); expect("INVALID_LINE");
    command("balance sta"); now += INPUT_TIMEOUT_MS; app_debug_process();
    command("rt\n"); drain(); assert(starts == 0U); expect("LINE_TIMEOUT");
    command("balance sta"); ++uart_errors; app_debug_process();
    command("rt\n"); drain(); assert(starts == 0U); expect("RX_LOSS");
    driver_imu_data.timestamp_ms = now; driver_motor_feedback[0].timestamp_ms = now;
    command("balance start\n"); assert(starts == 1U);

    setup(); command("balance sta"); ++rx_dropped; app_debug_process();
    command("rt\n"); drain(); assert(starts == 0U); expect("RX_LOSS");
    clear_output(); ++tx_aborts; ++uart_errors; app_debug_process(); drain();
    assert(strncmp(wire_output, "\r\n", 2U) == 0); expect("RX_LOSS");

    /* Capture survives export and ordinary console messages may interleave. */
    setup(); command("capture control\n"); assert(app_capture_status().state == APP_CAPTURE_RUNNING);
    for (unsigned i = 0; i < APP_DEBUG_SAMPLES; ++i) sample_tick();
    assert(app_capture_status().state == APP_CAPTURE_READY); command("capture fetch\n");
    command("@8 capture status\n"); drain();
    assert(app_capture_status().state == APP_CAPTURE_READY && output.kind == JOB_NONE); expect("# end\r\n");
    expect("# debug_v3 "); expect("iq_cmd_ma,iq_ma,foc_status");
    expect(",-1250,-1234,231,12000,0,65535,-1501,48000\r\n");
    FILE *capture_file = fopen("build/debug_capture.csv", "wb"); assert(capture_file);
    fwrite(wire_output, 1U, output_count, capture_file); fclose(capture_file);
    clear_output(); command("capture fetch\n"); drain(); expect("# end\r\n");
    command("capture clear\n"); assert(app_capture_status().state == APP_CAPTURE_EMPTY && app_capture_status().count == 0U);

    /* CAN v4 full-scale values survive compact storage and CSV export in mA. */
    for (int sign = -1; sign <= 1; sign += 2) {
        setup();
        driver_motor_diag.last_control_iq_ma = sign * 40000;
        driver_motor_protocol_feedback[0].iq_ma = -sign * 50000;
        command("capture control\n"); sample_tick(); command("capture stop\n"); drain();
        clear_output(); command("capture fetch\n"); drain();
        expect(sign > 0 ? ",40000,-50000,231,12000,0,65535,-1501,48000\r\n" :
                          ",-40000,50000,231,12000,0,65535,-1501,48000\r\n");
    }

    /* The console owns export scheduling: a rejected DMA submission retries
     * the same row, frozen data cannot be replaced, and cancel permits reuse. */
    setup(); command("capture control\n"); sample_tick(); command("capture stop\n"); drain();
    assert(app_capture_status().state == APP_CAPTURE_READY && app_capture_status().count == 1U);
    clear_output(); command("capture fetch\n");
    reject_tx = true; app_debug_process(); assert(output.row == 0U);
    command("capture clear\ncapture long\n");
    assert(app_capture_status().state == APP_CAPTURE_READY && app_capture_status().count == 1U);
    reject_tx = false; drain(); expect("OUTPUT_BUSY"); expect("CAPTURE_BUSY");
    expect("# debug_v3 "); expect("samples=1 "); expect("# end\r\n");
    const char *header = strstr(wire_output, "# debug_v3 ");
    assert(header && !strstr(header + 1, "# debug_v3 "));
    command("capture fetch\noutput cancel\n"); drain();
    assert(output.kind == JOB_NONE && app_capture_status().count == 1U);
    command("capture long\n");
    for (unsigned i = 0; i < (APP_DEBUG_SAMPLES - 1U) * APP_DEBUG_LONG_DIVIDER + 1U; ++i) sample_tick();
    assert(app_capture_status().state == APP_CAPTURE_READY);
    clear_output(); command("capture fetch\n"); drain(); expect("divider=10 ");

    setup(); command("capture imu\n"); sample_tick();
    app_capture_control_begin(); app_capture_control_end(); /* Same IMU frame. */
    assert(app_capture_status().count == 1U);
    command("capture stop\n"); drain();
    char row_a[DRIVER_UART_TX_CAPACITY], row_b[DRIVER_UART_TX_CAPACITY];
    int row_size = app_capture_format_row(4U, row_a, sizeof(row_a));
    assert(row_size > 0 && row_size == app_capture_format_row(4U, row_b, sizeof(row_b)));
    assert(strcmp(row_a, row_b) == 0); /* Formatting has no cursor side effects. */
    assert(app_capture_format_row(6U, row_a, sizeof(row_a)) == 0);

    /* Status report is frozen once, remains retryable after DMA rejection. */
    setup(); tx_busy = true; command("status detail\n");
    driver_motor_protocol_feedback[0].iq_ma = 999;
    driver_motor_protocol_feedback[0].vq_mv = 999;
    driver_motor_protocol_feedback[0].vbus_mv = 123;
    tx_busy = false; reject_tx = true; drain(); assert(output_count == 0U);
    reject_tx = false; drain(); expect("iq_cmd_ma=-1250 iq_ma=-1234 vq_mv=-1501 vbus_mv=48000");
    expect("result=end");

    /* First application fault is captured before PID/output reset and stays
     * independent of cleared runtime faults, logs, parameters and later faults. */
    setup(); app_control_mode = APP_CONTROL_BALANCE; app_control_torque_nm = 0.25f;
    driver_motor_diag.ack_age_ms = 5U;
    driver_imu_data.roll_rad = 0.3f; tuning.loop[2].kp = 9.0f;
    sample_tick();
    app_debug_fault(APP_FAULT_FALL);
    assert(first_fault.valid && first_fault.report.torque == 0.25f);
    assert(first_fault.report.perf.ticks == 1U);
    app_capture_perf_reset(); sample_tick(); sample_tick();
    app_control_torque_nm = 0.0f; tuning.loop[2].kp = 0.0f;
    driver_motor_diag.ack_age_ms = 23U;
    app_control_mode = APP_CONTROL_STOP;
    app_debug_fault(APP_FAULT_CONTROL);
    command("log clear\nfault show\n"); drain();
    expect("# F valid=1 source=control cause=0x10"); expect("kp=9"); expect("torque_nm=0.25");
    expect("vq_mv=-1501 vbus_mv=48000"); expect("# S can"); expect("# S uart"); expect("ack_age_ms=5");
    expect("# S perf available=1 ticks=1 ");
    assert(first_fault.cause == APP_FAULT_FALL);
    app_fault_flags = APP_FAULT_FALL; command("fault forget\n"); drain(); assert(first_fault.valid);
    app_fault_flags = 0U; command("fault forget\n"); assert(!first_fault.valid);

    setup(); driver_motor_diag.first_stop = (driver_motor_stop_diag_t){.valid = 1U,
        .reason = MOTOR_STOP_ACK_TIMEOUT, .peer = {.iq_ma = 123, .rpm_x10 = 3000}};
    app_debug_motor_stop(); driver_motor_diag.first_stop.peer.iq_ma = 0;
    app_debug_fault(APP_FAULT_MOTOR_ERROR);
    assert(first_fault.source == 1U && first_fault.cause == MOTOR_STOP_ACK_TIMEOUT);
    assert(first_fault.report.can.first_stop.peer.iq_ma == 123);
    command("fault show\n"); drain(); expect("reason=ACK_TIMEOUT");

    /* Log filtering does not suppress critical retention. Export gaps are
     * explicit; sequence and timestamp wrap do not stop iteration. */
    setup(); command("log follow on\nlog level error\n"); drain(); clear_output();
    app_debug_mode_changed(APP_CONTROL_STOP, APP_CONTROL_ARMING);
    app_debug_fault(APP_FAULT_IMU_TIMEOUT); drain();
    expect("event=fault"); assert(!strstr(wire_output, "event=mode"));
    command("log follow off\nlog level info\n"); drain(); clear_output();
    tx_busy = true; command("log show\n");
    for (unsigned i = 0; i < EVENT_COUNT + 8U; ++i) app_debug_mode_changed(0U, 1U);
    tx_busy = false; drain(); expect("# E gap="); expect("result=end");
    setup(); history.next = UINT32_MAX - 2U; history.count = 0U; now = UINT32_MAX - 1U;
    for (unsigned i = 0; i < 5U; ++i) { app_debug_mode_changed(0U, 1U); ++now; }
    command("log show\n"); drain(); expect("seq=0 "); expect("result=end");
    assert(irq == 0U);
    /* Ordinary input floods are counted, not logged once per rejected line. */
    setup(); app_debug_fault(APP_FAULT_IMU_TIMEOUT); tx_busy = true;
    for (unsigned i = 0; i < 200U; ++i) command("info\n");
    assert(history.count == 2U); /* boot and the fault */
    now += 1000U; tx_busy = false; drain(); command("log show\n"); drain();
    expect("event=fault"); expect("event=input_rejected");
    assert(history.count == 3U);

    setup(); command("info\n"); drain(); expect("protocol=3"); expect("can_protocol=5");
    puts("Console framing, operations, congestion, logs, fault retention and CSV passed");
    return 0;
}
