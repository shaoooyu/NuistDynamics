#ifndef UART_TEST_STUB_H
#define UART_TEST_STUB_H
#include <stdint.h>
typedef struct { uint32_t remaining; } DMA_HandleTypeDef;
typedef struct __UART_HandleTypeDef { DMA_HandleTypeDef *hdmarx; uint32_t ErrorCode; } UART_HandleTypeDef;
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
extern UART_HandleTypeDef huart1, huart3;
#define UART_CLEAR_OREF 1U
#define UART_CLEAR_NEF 2U
#define UART_CLEAR_PEF 4U
#define UART_CLEAR_FEF 8U
#define UART_CLEAR_IDLEF 16U
#define UART_RXDATA_FLUSH_REQUEST 32U
#define HAL_UART_ERROR_DMA 1U
#define __HAL_UART_CLEAR_FLAG(u,f) ((void)(u),(void)(f))
#define __HAL_UART_SEND_REQ(u,f) ((void)(u),(void)(f))
#define __HAL_DMA_GET_COUNTER(d) ((d)->remaining)
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t state);
static inline void __DMB(void) {}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *,uint8_t *,uint16_t);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *,uint8_t *,uint16_t);
HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *);
#endif
