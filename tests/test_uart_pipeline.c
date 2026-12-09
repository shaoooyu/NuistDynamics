/* Real UART driver, fake HAL retaining the DMA pointer until completion. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "usart.h"
#include "driver_uart.h"
#include "../User/driver_uart.c"
static DMA_HandleTypeDef rx;
UART_HandleTypeDef huart1={.hdmarx=&rx},huart3={.hdmarx=&rx};
static uint32_t mask;
static uint8_t *dma_data;
static uint16_t dma_size;
static int reject_starts;
static unsigned starts;
uint32_t __get_PRIMASK(void){return mask;}
void __disable_irq(void){mask=1;}
void __set_PRIMASK(uint32_t v){mask=v;}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *u,uint8_t *p,uint16_t n){
    (void)u; if(reject_starts){--reject_starts;return HAL_BUSY;}
    assert(!dma_data);dma_data=p;dma_size=n;++starts;return HAL_OK;
}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u,uint8_t *p,uint16_t n){(void)u;(void)p;rx.remaining=n;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *u){dma_data=NULL;driver_uart_abort_transmit_complete(u);return HAL_OK;}
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *u){driver_uart_abort_receive_complete(u);return HAL_OK;}
static void complete(const char *want){
    assert(dma_data && dma_size==strlen(want) && !memcmp(dma_data,want,dma_size));
    dma_data=NULL;driver_uart_tx_complete(debug.uart);
}
int main(void){
    assert(driver_uart_init());driver_uart_stats_t s;
    char a[]="first",b[]="second";
    assert(driver_uart_write((uint8_t*)a,5));assert(driver_uart_can_write());
    assert(driver_uart_write((uint8_t*)b,6));assert(!driver_uart_can_write());
    assert(!driver_uart_write((uint8_t*)"third",5));
    memset(a,'x',5);memset(b,'x',6); /* Both packets owned by driver. */
    complete("first");assert(starts==2 && dma_data); /* IRQ chains without main loop. */
    assert(driver_uart_write((uint8_t*)"third",5));complete("second");complete("third");
    driver_uart_get_stats(&s);assert(!s.tx_busy && driver_uart_can_write());
    reject_starts=2;
    assert(driver_uart_write((uint8_t*)"retry",5));driver_uart_get_stats(&s);assert(s.tx_busy && !dma_data);
    driver_uart_process();assert(!dma_data);driver_uart_process();complete("retry");
    assert(driver_uart_write((uint8_t*)"partial",7));assert(driver_uart_write((uint8_t*)"next",4));
    debug.uart->ErrorCode=HAL_UART_ERROR_DMA;driver_uart_error(debug.uart);
    complete("next");driver_uart_get_stats(&s);assert(s.tx_aborts==1 && s.uart_errors==1 && !s.tx_busy);
    driver_uart_tx_complete(debug.uart);assert(debug.tx_tail==debug.tx_head); /* Spurious completion. */
    assert(driver_uart_write(NULL,0));assert(!driver_uart_write((uint8_t*)"x",DRIVER_UART_TX_CAPACITY+1));
    debug.tx_head=debug.tx_tail=UINT32_MAX;
    assert(driver_uart_write((uint8_t*)"wrap",4));assert(driver_uart_write((uint8_t*)"end",3));
    complete("wrap");complete("end");assert(debug.tx_tail==1 && debug.tx_head==1);
    /* A 1.4 ms preparation cost plus 1.78 ms wire time cannot sustain 500 Hz
     * if serialized (~314 Hz); preparation overlapped with DMA can. Queue
     * ownership/chaining above is tested, real throughput still needs a board. */
    puts("UART ownership, backpressure, IRQ chaining, retry, abort and wrap passed");
    return 0;
}
