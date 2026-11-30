#include "driver_imu.h"

#include "main.h"
#include "usart.h"

#include <math.h>
#include <string.h>

/* CH040 UART protocol (HiPNUC programming manual, firmware 1.5.5-1.7.0):
 *
 *   5A A5 | payload length (uint16, little endian) | CRC16 (LE) | payload
 *
 * CRC16 is CRC-CCITT, polynomial 0x1021, initial value zero.  The CRC covers
 * the two header bytes, the two length bytes and the complete payload.  The
 * factory 0x91 payload is 76 bytes and contains floats in little-endian order.
 */
#define IMU_DMA_SIZE             256U
#define CH040_MAX_PAYLOAD        512U
#define CH040_PREFIX_SIZE        4U
#define CH040_CRC_SIZE           2U
#define CH040_PAYLOAD_OFFSET     (CH040_PREFIX_SIZE + CH040_CRC_SIZE)
#define CH040_FRAME_MAX_SIZE     (CH040_PAYLOAD_OFFSET + CH040_MAX_PAYLOAD)
#define CH040_IMUSOL_TAG         0x91U
#define CH040_IMUSOL_SIZE        76U

#define IMU_DEG_TO_RAD           0.01745329251994329577f

typedef struct {
    uint8_t dma[IMU_DMA_SIZE];
    uint16_t dma_pos;
    uint8_t frame[CH040_FRAME_MAX_SIZE];
    uint16_t frame_pos;
    uint16_t expected_size;
    bool initialized;
    bool rx_running;
} imu_state_t;

volatile driver_imu_data_t driver_imu_data;
static imu_state_t imu;
static volatile uint32_t valid_frames;

static uint16_t imu_crc16_update(uint16_t crc, const uint8_t *data,
                                   uint32_t size)
{
    while (size-- != 0U) {
        crc ^= (uint16_t)data[0] << 8;
        ++data;
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) != 0U
                ? (uint16_t)((crc << 1) ^ 0x1021U)
                : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static uint16_t imu_crc16(const uint8_t *prefix, const uint8_t *payload,
                            uint16_t payload_size)
{
    uint16_t crc = imu_crc16_update(0U, prefix, CH040_PREFIX_SIZE);
    return imu_crc16_update(crc, payload, payload_size);
}

static float read_float_le(const uint8_t *src)
{
    float value;
    memcpy(&value, src, sizeof(value));
    return value;
}

static bool valid_float(float value)
{
    return isfinite(value) != 0;
}

static void publish_data(const driver_imu_data_t *data)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    driver_imu_data = *data;
#if APP_BALANCE_LATENCY || APP_CONTROL_PHASE_SYNC
    if (data->valid) driver_imu_data.publish_cycles = DWT->CYCCNT;
#endif
    __set_PRIMASK(primask);
}

static void reset_parser(void)
{
    imu.frame_pos = 0U;
    imu.expected_size = 0U;
}

static void parse_imusol(const uint8_t *payload, uint16_t payload_size)
{
    /* The tag byte is included in the documented 76-byte payload. */
    if (payload_size < CH040_IMUSOL_SIZE || payload[0] != CH040_IMUSOL_TAG) {
        return;
    }

    float acc[3];
    float gyr[3];
    float eul[3];
    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        acc[axis] = read_float_le(&payload[12U + 4U * axis]);
        gyr[axis] = read_float_le(&payload[24U + 4U * axis]);
        eul[axis] = read_float_le(&payload[48U + 4U * axis]);
        if (!valid_float(acc[axis]) || !valid_float(gyr[axis]) ||
            !valid_float(eul[axis])) {
            return;
        }
    }

    driver_imu_data_t sample = {
        /* Body roll follows sensor Pitch (eul[1]), near zero when upright.
         * CH0X0 datasheet 1.6, section 7.1: Pitch rotates about sensor X.
         * Sensor Roll is near +/-180 deg in this mounting, so near upright
         * increasing Pitch corresponds to negative sensor-X angular rate. */
        .roll_rad = eul[1] * IMU_DEG_TO_RAD,
        .roll_rate_rad_s = -gyr[0] * IMU_DEG_TO_RAD,
        .timestamp_ms = HAL_GetTick(),
        .sequence = valid_frames + 1U,
        .publish_cycles = DWT->CYCCNT,
        .valid = true
    };

    publish_data(&sample);
    ++valid_frames;
}

static void parse_frame(void)
{
    uint16_t payload_size = (uint16_t)imu.frame[2] |
                            ((uint16_t)imu.frame[3] << 8);
    uint16_t received_crc = (uint16_t)imu.frame[4U] |
                            ((uint16_t)imu.frame[5U] << 8);
    uint16_t calculated_crc = imu_crc16(imu.frame,
                                          &imu.frame[CH040_PAYLOAD_OFFSET],
                                          payload_size);

    if (calculated_crc == received_crc) {
        parse_imusol(&imu.frame[CH040_PAYLOAD_OFFSET], payload_size);
    }
}

static void feed_byte(uint8_t byte)
{
    if (imu.frame_pos == 0U) {
        if (byte == 0x5AU) {
            imu.frame[imu.frame_pos++] = byte;
        }
        return;
    }

    if (imu.frame_pos == 1U) {
        if (byte == 0xA5U) {
            imu.frame[imu.frame_pos++] = byte;
        } else if (byte == 0x5AU) {
            /* Treat a repeated preamble as the beginning of a new frame. */
            imu.frame[0] = byte;
        } else {
            reset_parser();
        }
        return;
    }

    if (imu.frame_pos >= CH040_FRAME_MAX_SIZE) {
        reset_parser();
        return;
    }
    imu.frame[imu.frame_pos++] = byte;

    if (imu.frame_pos == CH040_PREFIX_SIZE) {
        uint16_t payload_size = (uint16_t)imu.frame[2] |
                                ((uint16_t)imu.frame[3] << 8);
        if (payload_size == 0U || payload_size > CH040_MAX_PAYLOAD) {
            reset_parser();
            return;
        }
        imu.expected_size = (uint16_t)(CH040_PAYLOAD_OFFSET + payload_size);
    }

    if (imu.expected_size != 0U && imu.frame_pos == imu.expected_size) {
        parse_frame();
        reset_parser();
    }
}

static bool start_rx(void)
{
    imu.dma_pos = 0U;
    reset_parser();
    __HAL_UART_CLEAR_FLAG(&huart2, UART_CLEAR_OREF | UART_CLEAR_NEF |
                          UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_IDLEF);
    __HAL_UART_SEND_REQ(&huart2, UART_RXDATA_FLUSH_REQUEST);
    imu.rx_running = HAL_UARTEx_ReceiveToIdle_DMA(
        &huart2, imu.dma, IMU_DMA_SIZE) == HAL_OK;
    return imu.rx_running;
}

bool driver_imu_init(void)
{
    memset(&imu, 0, sizeof(imu));
    driver_imu_data_t empty = {0};
    publish_data(&empty);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
    imu.initialized = true;
    return start_rx();
}

bool driver_imu_reset(void)
{
    if (!imu.initialized) {
        return false;
    }

    imu.rx_running = false;
    (void)HAL_UART_AbortReceive(&huart2);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_Delay(150U); /* CH040 reset time: at least 140 ms. */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
    HAL_Delay(3U); /* Allow the module to leave reset before accepting data. */

    driver_imu_data_t empty = {0};
    publish_data(&empty);
    return start_rx();
}

static bool wait_for_imu_frame(uint32_t timeout_ms)
{
    uint32_t frames = valid_frames;
    uint32_t started_ms = HAL_GetTick();
    while (valid_frames == frames) {
        if ((uint32_t)(HAL_GetTick() - started_ms) >= timeout_ms)
            return false;
        HAL_Delay(1U);
    }
    return true;
}

/* Configuration owns USART2 synchronously, with DMA and its hooks stopped. */
static bool imu_send_command(const char *command)
{
    return HAL_UART_Transmit(&huart2, (const uint8_t *)command,
                             (uint16_t)strlen(command), 100U) == HAL_OK;
}

static bool imu_command_ok(const char *command)
{
    __HAL_UART_CLEAR_FLAG(&huart2, UART_CLEAR_OREF | UART_CLEAR_NEF |
                          UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_IDLEF);
    __HAL_UART_SEND_REQ(&huart2, UART_RXDATA_FLUSH_REQUEST);
    if (!imu_send_command(command))
        return false;
    uint32_t tail = 0U;
    uint32_t started_ms = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - started_ms) < 1500U) {
        uint8_t byte;
        if (HAL_UART_Receive(&huart2, &byte, 1U, 10U) == HAL_OK) {
            tail = (tail << 8) | byte;
            if (tail == 0x4F4B0D0AU) /* OK\r\n, possibly after binary data */
                return true;
            if (tail == 0x52520D0AU) /* ERR\r\n */
                return false;
        }
    }
    return false;
}

bool driver_imu_configure_once(void)
{
    /* CH040 firmware 1.6.7: ASCII commands, immediate baud change,
     * explicit SAVECONFIG. */
    if (!imu.initialized || !imu.rx_running || !wait_for_imu_frame(3000U))
        return false;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    imu.initialized = false;
    imu.rx_running = false;
    __set_PRIMASK(primask);
    driver_imu_data_t empty = {0};
    publish_data(&empty);
    if (HAL_UART_AbortReceive(&huart2) != HAL_OK)
        return false;

    if (!imu_command_ok("LOG DISABLE\r\n"))
        goto failed;
    if (!imu_command_ok("LOG HI91 ONTIME 0.002\r\n"))
        goto failed;
    if (!imu_send_command("SERIALCONFIG 921600\r\n"))
        goto failed;
    /* The reply may use either baud. Query again after switching locally. */
    HAL_Delay(20U);
    huart2.Init.BaudRate = 921600U;
    if (HAL_UART_Init(&huart2) != HAL_OK)
        return false;
    if (!imu_command_ok("LOG COMCONFIG\r\n"))
        goto failed;
    if (!imu_command_ok("LOG ENABLE\r\n"))
        goto failed;
    if (!imu_command_ok("SAVECONFIG\r\n"))
        goto failed;
    HAL_Delay(100U);

    /* Reboot verifies saved settings, not merely the current session. */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_Delay(150U); /* CH040 datasheet specifies 140 ms reset time. */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
    imu.initialized = true;
    if (!start_rx() || !wait_for_imu_frame(3000U))
        return false;

    uint32_t started_ms = HAL_GetTick();
    uint32_t frames = valid_frames;
    HAL_Delay(1000U);
    uint32_t elapsed_ms = (uint32_t)(HAL_GetTick() - started_ms);
    uint32_t received = (uint32_t)(valid_frames - frames);
    return (uint64_t)received * 1000U >= (uint64_t)elapsed_ms * 475U &&
           (uint64_t)received * 1000U <= (uint64_t)elapsed_ms * 525U;

failed:
    /* Best effort: restore streaming at the MCU's current baud. Settings may
     * be partially changed; no automatic rollback or Flash rewrite. */
    (void)imu_command_ok("LOG ENABLE\r\n");
    imu.initialized = true;
    (void)start_rx();
    return false;
}

void driver_imu_rx_event(uint16_t size)
{
    /* USART2 and DMA1 Channel1 must share preemption priority (3).
     * Both callbacks advance this same DMA cursor and frame parser. */
    (void)size;
    if (!imu.initialized || !imu.rx_running || huart2.hdmarx == NULL) {
        return;
    }

    uint16_t position = (uint16_t)(IMU_DMA_SIZE -
                                   __HAL_DMA_GET_COUNTER(huart2.hdmarx));
    position = (uint16_t)(position % IMU_DMA_SIZE);
    while (imu.dma_pos != position) {
        feed_byte(imu.dma[imu.dma_pos]);
        imu.dma_pos = (uint16_t)((imu.dma_pos + 1U) % IMU_DMA_SIZE);
    }
}

void driver_imu_rx_error(void)
{
    if (imu.initialized && imu.rx_running) {
        imu.rx_running = false;
        (void)HAL_UART_AbortReceive_IT(&huart2);
    }
}

void driver_imu_rx_abort_complete(void)
{
    if (imu.initialized && !imu.rx_running) {
        (void)start_rx();
    }
}
