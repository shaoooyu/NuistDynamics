#include "rear_serial.h"
#include "rear_wire.h"
#include "usart.h"

#define DEVICE USART3
#define HANDLE huart3

/* CubeMX assigns USART3_RX to DMA2 channel 2 in circular byte mode.
 * The USART IDLE and DMA half/full interrupts have the same preemption priority. */
enum { RX_SIZE = 512 };
static volatile uint8_t rx_buffer[RX_SIZE];
static unsigned rx_read;
static volatile RearSerialErrors errors;

/* Single IRQ consumer. Packet bytes are copied before publishing head.
 * The short publication lock never covers checksumming or register polling. */
static uint8_t queue[8][REAR_WIRE_BYTES];
static volatile uint8_t head, tail;
static uint8_t offset;
static RearParser parser;

bool RearSerialStart(void)
{
    /* A 23-byte frame takes 1 ms. The dedicated harness shares the motor environment. */
    HANDLE.Init.BaudRate = 230400U;
    if (HAL_UART_Init(&HANDLE) != HAL_OK) return false;
    if (HAL_UARTEx_EnableFifoMode(&HANDLE)!=HAL_OK) return false;
    DEVICE->ICR=USART_ICR_IDLECF | USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    DEVICE->RQR=USART_RQR_RXFRQ;
    if (HAL_DMA_Start(HANDLE.hdmarx, (uint32_t)&DEVICE->RDR,
                      (uint32_t)rx_buffer, RX_SIZE) != HAL_OK) return false;
    rx_read = parser.used = 0;
    __HAL_DMA_ENABLE_IT(HANDLE.hdmarx, DMA_IT_HT | DMA_IT_TC | DMA_IT_TE);
    DEVICE->CR3 |= USART_CR3_DMAR | USART_CR3_EIE;
    DEVICE->CR1 |= USART_CR1_IDLEIE;
    return true;
}
bool RearSerialSend(unsigned id, const uint8_t *data, unsigned len)
{
    uint8_t frame[REAR_WIRE_BYTES];
    if (len>16) return false;
    rear_encode(frame,id,data,len);
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    bool room=(uint8_t)(head-tail)<8;
    if (room) {
        memcpy(queue[head%8],frame,sizeof(frame));
        ++head;
        DEVICE->CR1 |= USART_CR1_TXEIE_TXFNFIE;
    }
    __set_PRIMASK(mask);
    return room;
}
bool RearSerialBusy(void) { return head!=tail || !(DEVICE->ISR & USART_ISR_TC); }
void RearSerialGetErrors(RearSerialErrors *out)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = errors;
    __set_PRIMASK(mask);
}

void RearSerialRxIRQ(void)
{
    uint32_t uart = DEVICE->ISR & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE | USART_ISR_IDLE);
    uint32_t dma = DMA2->ISR & (DMA_ISR_HTIF2 | DMA_ISR_TCIF2 | DMA_ISR_TEIF2);
    DEVICE->ICR = uart;  /* These flags and their clear bits occupy the same positions. */
    DMA2->IFCR = dma;
    if (dma & DMA_ISR_TEIF2) {
        ++errors.dma_error;
        RearSerialBadFrame();
        DMA2_Channel2->CCR &= ~DMA_CCR_EN;
        DMA2_Channel2->CNDTR = RX_SIZE;
        rx_read = parser.used = 0;
        DMA2_Channel2->CCR |= DMA_CCR_EN;
        return;
    }
    unsigned end = (RX_SIZE - DMA2_Channel2->CNDTR) % RX_SIZE;
    __DMB();
    unsigned pending = (end + RX_SIZE - rx_read) % RX_SIZE;
    if (uart & USART_ISR_ORE) ++errors.overrun;
    if (uart & USART_ISR_FE) ++errors.framing;
    if (uart & USART_ISR_NE) ++errors.noise;
    if (uart & USART_ISR_PE) ++errors.parity;
    bool late = (dma & DMA_ISR_HTIF2) && (dma & DMA_ISR_TCIF2);
    if (late) ++errors.dma_late;
    if (late || (uart & ~USART_ISR_IDLE)) {
        rx_read = end;
        parser.used = 0;
        RearSerialBadFrame();
        return;
    }
    while (pending--) {
        uint8_t byte = rx_buffer[rx_read];
        rx_read = (rx_read + 1U) % RX_SIZE;
        int result = rear_parse(&parser, byte);
        if (result<0) {
            ++errors.bad_packet;
            RearSerialBadFrame();
        }
        if (result>0) RearSerialReceive(parser.bytes[2] | parser.bytes[3]<<8,parser.bytes+5,parser.bytes[4]);
    }
}

void RearSerialIRQ(void)
{
    if (DEVICE->ISR & (USART_ISR_IDLE | USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE))
        RearSerialRxIRQ();
    for (unsigned n=0;n<16 && tail!=head && (DEVICE->ISR & USART_ISR_TXE_TXFNF);++n) {
        DEVICE->TDR=queue[tail%8][offset++];
        if (offset==REAR_WIRE_BYTES) { offset=0; ++tail; }
    }
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    if (tail==head) DEVICE->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
    __set_PRIMASK(mask);
}
