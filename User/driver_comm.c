#include "driver_comm.h"
#include "main.h"
#include "config.h"
#include "app_control.h"
#include "app_fault.h"
#include <string.h>

_Static_assert(COMMAND_TIMEOUT_MS == COMM_TIMEOUT_MS, "通信超时配置必须一致");
_Static_assert(COMM_SPI_CPOL == 0U || COMM_SPI_CPOL == 1U, "COMM_SPI_CPOL必须为0或1");
_Static_assert(COMM_SPI_CPHA == 0U || COMM_SPI_CPHA == 1U, "COMM_SPI_CPHA必须为0或1");
_Static_assert(COMM_SPI_MSB_FIRST == 0U || COMM_SPI_MSB_FIRST == 1U,
               "COMM_SPI_MSB_FIRST必须为0或1");
_Static_assert(COMM_SPI_CS_ACTIVE_LOW == 0U || COMM_SPI_CS_ACTIVE_LOW == 1U,
               "COMM_SPI_CS_ACTIVE_LOW必须为0或1");
_Static_assert(COMM_SPI_MODE == ((COMM_SPI_CPOL << 1U) | COMM_SPI_CPHA),
               "COMM_SPI_MODE必须与CPOL/CPHA一致");
_Static_assert(COMM_SPI_BITS_PER_WORD == 8U, "SPI1接收仅支持8位字长");
_Static_assert(COMM_SPI_CS_ACTIVE_LOW == 1U, "SPI1硬件NSS仅支持低有效CS");

/* UDR位一并保护，但普通SPI模式不依赖I2S专用欠载标志证明TX完整性。 */
#define COMM_SPI_ERRORS (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE | SPI_SR_CRCERR | SPI_SR_UDR)
#define COMM_SPI_RX_INTERRUPTS (SPI_CR2_RXNEIE | SPI_CR2_ERRIE)
#define COMM_SPI_INTERRUPTS (COMM_SPI_RX_INTERRUPTS | SPI_CR2_TXEIE)
#define COMM_SPI_FIFO_BYTES 4U
#ifndef COMM_SPI_READ_BYTE
#define COMM_SPI_READ_BYTE() (*(volatile uint8_t *)&SPI1->DR)
#endif
#define COMM_SPI_WRITE_BYTE(value) (*(volatile uint8_t *)&SPI1->DR = (value))

volatile driver_comm_command_t driver_comm_command;
volatile driver_comm_status_t driver_comm_status;
static comm_policy_t protocol;
static uint8_t rx_frame[COMM_RX_CAPACITY];
/* 仅NSS收尾、屏蔽所有SPI源后更新；同一事务内永不修改。 */
static uint8_t tx_frame[COMM_DIAG_FRAME_SIZE];
static size_t rx_count, tx_count;
static bool initialized;
static bool armed;
static bool active;
static bool transaction_error;
static bool spi_error_seen;
static uint32_t startup_low, boundary_errors, spi_errors, sentinel_events, diag_errors;

static bool nss_high(void)
{
    return (GPIOA->IDR & GPIO_PIN_4) != 0U;
}

static inline uint8_t rx_byte(void)
{
    return COMM_SPI_READ_BYTE();
}

static void stop_spi(void)
{
    SPI1->CR2 &= ~COMM_SPI_INTERRUPTS;
    SPI1->CR1 &= ~SPI_CR1_SPE;
}

static void mark_spi_error(void)
{
    if (!spi_error_seen) ++spi_errors;
    spi_error_seen = true;
    transaction_error = true;
}

/* 运行时每次写前检查TXE；每次IRQ最多4字节，不等待外部时钟。
 * FTLVL=11表示大于半满（8bit访问时可能只有3字节），并非精确4字节。
 * SPE前预装遇到该水位即停止；不能要求软件计数恰好等于4。 */
static void fill_tx_fifo(bool preload)
{
    for (uint32_t i = 0U; i < COMM_SPI_FIFO_BYTES && tx_count < sizeof(tx_frame); ++i) {
        uint32_t sr = SPI1->SR;
        if ((sr & COMM_SPI_ERRORS) != 0U) {
            mark_spi_error();
            break;
        }
        if (preload ? ((sr & SPI_SR_FTLVL) == SPI_SR_FTLVL) :
                      ((sr & SPI_SR_TXE) == 0U)) break;
        COMM_SPI_WRITE_BYTE(tx_frame[tx_count++]);
    }
    if ((SPI1->SR & COMM_SPI_ERRORS) != 0U) mark_spi_error();
    if (tx_count == sizeof(tx_frame)) SPI1->CR2 &= ~SPI_CR2_TXEIE;
    if (transaction_error) stop_spi();
}

/* FRXTH=1、DS=8bit：RXNE表示至少1字节。每次最多读硬件FIFO容量4字节。
 * 即使未处理下降沿，或NSS已高但上升沿尚未处理，也保留本事务字节。
 * DR前后均采样错误：OVR可能被DR/SR读序清除，不能仅检查最后SR。 */
static void drain_rx_fifo(void)
{
    uint32_t errors = 0U;
    for (uint32_t i = 0U; i < COMM_SPI_FIFO_BYTES; ++i) {
        uint32_t sr = SPI1->SR;
        errors |= sr & COMM_SPI_ERRORS;
        if ((sr & SPI_SR_RXNE) == 0U) break;
        uint8_t byte = rx_byte();
        if (rx_count < COMM_RX_CAPACITY) {
            rx_frame[rx_count++] = byte;
            if (rx_count == COMM_RX_CAPACITY) {
                ++sentinel_events;
                transaction_error = true;
            }
        }
    }
    errors |= SPI1->SR & COMM_SPI_ERRORS;
    /* 已收字节多于已提交TX字节，说明TX供数至少发生过一次缺口。
     * G4的普通SPI从机无可靠独立UDR标志，不能声称覆盖全部物理欠载。 */
    if (errors != 0U || (rx_count <= sizeof(tx_frame) && rx_count > tx_count))
        mark_spi_error();
    if (transaction_error) {
        /* 停RXNE/TXE/ERR和SPI，FIFO残留留待NSS高时RCC复位，无故障风暴。 */
        stop_spi();
    }
}

static void arm_when_high(void)
{
    stop_spi();
    armed = false;
    active = false;
    rx_count = tx_count = 0U;
    memset(rx_frame, 0, sizeof(rx_frame));
    transaction_error = false;
    spi_error_seen = false;
    if (!nss_high()) return;
    /* 不使用DMA：避免NSS收尾依赖在途目的写完成与CNDTR一致性。
     * RCC复位丢弃RX FIFO、OVR及未完成移位字，不等待从机BSY。 */
    __HAL_RCC_SPI1_FORCE_RESET();
    __DSB();
    __HAL_RCC_SPI1_RELEASE_RESET();
    __DSB();
    NVIC_ClearPendingIRQ(SPI1_IRQn);
    if (!nss_high()) return;
    /* 2LINES全双工硬件NSS从机；模式/位序与共享头一致。 */
    SPI1->CR1 = (COMM_SPI_CPOL ? SPI_CR1_CPOL : 0U) |
        (COMM_SPI_CPHA ? SPI_CR1_CPHA : 0U) |
        (COMM_SPI_MSB_FIRST ? 0U : SPI_CR1_LSBFIRST);
    SPI1->CR2 = (7U << SPI_CR2_DS_Pos) | SPI_CR2_FRXTH;
    fill_tx_fifo(true);
    if (transaction_error || tx_count == 0U ||
        (SPI1->SR & SPI_SR_FTLVL) != SPI_SR_FTLVL) {
        if (!transaction_error) mark_spi_error();
        stop_spi();
        return;
    }
    if (!nss_high()) {
        ++boundary_errors;
        stop_spi();
        return;
    }
    armed = true;
    SPI1->CR2 |= COMM_SPI_INTERRUPTS;
    SPI1->CR1 |= SPI_CR1_SPE;
    /* 重装期间若主机已拉低，保守丢弃本次，不在低电平重新拼包。 */
    if (!nss_high()) {
        stop_spi();
        armed = false;
        ++boundary_errors;
    }
}

/* D6只读快照：固定字段复制在短临界区内，编码/XOR在临界区外。
 * 读取的是未来固件运行时的本机寄存器，不执行UG、PWM写入或控制动作。 */
static void prepare_diag_reply(uint32_t nonce)
{
    CommunicationDiagReply reply = {0};
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    reply.nonce = nonce;
    reply.capture_now_ms = HAL_GetTick();
    reply.valid_frames = protocol.valid_frames;
    reply.raw_speed = protocol.raw.speed;
    reply.pwm = protocol.raw.pwm;
    reply.flags = protocol.raw.flag;
    reply.command_timestamp_ms = protocol.timestamp_ms;
    reply.length_errors = protocol.length_errors;
    reply.header_errors = protocol.header_errors;
    reply.checksum_errors = protocol.checksum_errors;
    reply.hardware_errors = protocol.hardware_errors;
    reply.transport_errors = startup_low + boundary_errors + spi_errors +
                             sentinel_events + diag_errors;
    reply.tim2_psc = (uint16_t)TIM2->PSC;
    reply.tim2_arr = TIM2->ARR;
    reply.tim2_ccr1 = TIM2->CCR1;
    reply.fault_flags = app_fault_flags;
    reply.app_control_mode = (uint8_t)app_control_mode;
    uint32_t cr1 = TIM2->CR1;
    uint32_t ccer = TIM2->CCER;
    bool servo_ready = driver_servo_is_initialized();
    bool received = protocol.received;
    uint32_t command_age = reply.capture_now_ms - protocol.timestamp_ms;
    __set_PRIMASK(mask);
    if ((cr1 & TIM_CR1_CEN) != 0U) reply.state_bits |= COMM_DIAG_STATE_TIM2_CEN;
    if ((ccer & TIM_CCER_CC1E) != 0U) reply.state_bits |= COMM_DIAG_STATE_TIM2_CC1E;
    if (servo_ready) reply.state_bits |= COMM_DIAG_STATE_SERVO_INITIALIZED;
    if (received) {
        reply.state_bits |= COMM_DIAG_STATE_COMMAND_RECEIVED;
        if (reply.pwm >= COMM_PWM_MIN_US && reply.pwm <= COMM_PWM_MAX_US)
            reply.state_bits |= COMM_DIAG_STATE_PWM_IN_RANGE;
        if (command_age < COMM_TIMEOUT_MS) reply.state_bits |= COMM_DIAG_STATE_COMMAND_FRESH;
    }
    (void)communication_encode_diag_reply(&reply, tx_frame, sizeof(tx_frame));
}

bool driver_comm_init(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    protocol = (comm_policy_t){0};
    driver_comm_command = (driver_comm_command_t){0};
    driver_comm_status = (driver_comm_status_t){0};
    startup_low = boundary_errors = spi_errors = sentinel_events = diag_errors = 0U;
    armed = active = transaction_error = spi_error_seen = false;
    rx_count = tx_count = 0U;
    memset(tx_frame, COMM_SPI_IDLE_TX_BYTE, sizeof(tx_frame));
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    /* 保持PA4 AF5复用，直接接通EXTI输入，不能用GPIO IT模式覆盖MODER。 */
    SYSCFG->EXTICR[1] &= ~SYSCFG_EXTICR2_EXTI4;
    EXTI->IMR1 &= ~GPIO_PIN_4;
    EXTI->RTSR1 |= GPIO_PIN_4;
    EXTI->FTSR1 |= GPIO_PIN_4;
    EXTI->PR1 = GPIO_PIN_4;
    HAL_NVIC_SetPriority(EXTI4_IRQn, 4U, 0U);
    HAL_NVIC_SetPriority(SPI1_IRQn, 4U, 0U);
    NVIC_ClearPendingIRQ(EXTI4_IRQn);
    initialized = true;
    if (nss_high()) arm_when_high();
    else {
        ++startup_low;
        stop_spi();
    }
    EXTI->IMR1 |= GPIO_PIN_4;
    HAL_NVIC_EnableIRQ(EXTI4_IRQn);
    HAL_NVIC_EnableIRQ(SPI1_IRQn);
    __set_PRIMASK(mask);
    return true;
}

void driver_comm_nss_irq(void)
{
    if ((EXTI->PR1 & GPIO_PIN_4) == 0U) return;
    EXTI->PR1 = GPIO_PIN_4; /* W1C，仅清本线。G4共享pending位不能重建丢失边沿。 */
    if (!initialized) return;
    if (!nss_high()) {
        if (armed && !active) active = true;
        else {
            transaction_error = true;
            ++boundary_errors;
            stop_spi();
        }
        return;
    }

    /* 同优先级SPI IRQ不能并发；先屏蔽源，再收取尚未进IRQ的尾字节。
     * 此处不能先关SPE，以免影响FIFO尾字节；之后复位统一清理残留。 */
    SPI1->CR2 &= ~COMM_SPI_INTERRUPTS;
    if (armed) drain_rx_fifo();
    if ((SPI1->SR & (SPI_SR_RXNE | SPI_SR_FRLVL)) != 0U) mark_spi_error();
    if (!nss_high()) {
        transaction_error = true;
        ++boundary_errors;
    }
    stop_spi();
    /* 上一响应在本事务后立即过期；不循环重放，短A5读也消耗该响应。 */
    memset(tx_frame, COMM_SPI_IDLE_TX_BYTE, sizeof(tx_frame));
    if (armed && active) {
        /* D6前缀或64字节诊断槽归诊断域；D6坏帧不污染A5计数。
         * 但A5前缀始终走正式codec：11..63甚至64字节A5均报长度错。 */
        bool is_diag = (rx_count != 0U && rx_frame[0] == COMM_DIAG_QUERY_HEAD) ||
            (rx_count >= COMM_DIAG_FRAME_SIZE && rx_frame[0] != COMM_FRAME_HEAD);
        if (is_diag) {
            CommunicationDiagQuery query;
            if (transaction_error || communication_decode_diag_query(
                    rx_frame, rx_count, &query) != COMM_DIAG_RESULT_OK) {
                ++diag_errors;
            } else {
                prepare_diag_reply(query.nonce);
            }
        } else {
            comm_policy_t next = protocol;
            comm_policy_receive(&next, rx_frame, rx_count, transaction_error, HAL_GetTick());
            uint32_t mask = __get_PRIMASK();
            __disable_irq();
            protocol = next; /* 高优先级控制IRQ不能看到半更新的raw/timestamp。 */
            __set_PRIMASK(mask);
        }
    } else {
        ++boundary_errors;
    }
    arm_when_high();
}

void driver_comm_spi_irq(void)
{
    if (!initialized || !armed || transaction_error ||
        (SPI1->CR2 & COMM_SPI_RX_INTERRUPTS) == 0U) return;
    /* RX优先；不以active或当前NSS电平丢弃FIFO，只有NSS上升负责发布。 */
    drain_rx_fifo();
    if (!transaction_error && (SPI1->CR2 & SPI_CR2_TXEIE) != 0U)
        fill_tx_fifo(false);
}

static comm_policy_t protocol_copy(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    comm_policy_t copy = protocol;
    __set_PRIMASK(mask);
    return copy;
}

void driver_comm_get_command(uint32_t now_ms, driver_comm_command_t *command)
{
    comm_policy_t copy = protocol_copy();
    comm_policy_command(&copy, now_ms, command);
}

void driver_comm_get_diagnostics(uint32_t now_ms, driver_comm_diagnostics_t *diagnostics)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    diagnostics->protocol = protocol;
    diagnostics->startup_low = startup_low;
    diagnostics->boundary_errors = boundary_errors;
    diagnostics->spi_errors = spi_errors;
    diagnostics->sentinel_events = sentinel_events;
    diagnostics->diag_errors = diag_errors;
    __set_PRIMASK(mask);
    /* 浮点转换/蜂鸣器请求均在快照端；蜂鸣器stub，绝不猜GPIO电平。 */
    comm_policy_snapshot(&diagnostics->protocol, now_ms, &diagnostics->request);
}

void driver_comm_process(void)
{
    driver_comm_command_t command;
    driver_comm_get_command(HAL_GetTick(), &command);
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    driver_comm_command = command;
    __set_PRIMASK(mask);
}
