#ifndef FOC_TEST_FDCAN_H
#define FOC_TEST_FDCAN_H
#include <stdint.h>
#include <stddef.h>
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef struct { uint32_t TXBTO, PSR, ECR, TXBRP, CCCR, TXFQS, TXEFS, TSCV; } FDCAN_GlobalTypeDef;
#define FDCAN_TXFQS_TFQPI (3U << 16)
#define FDCAN_TXFQS_TFQPI_Pos 16U
typedef struct { uint32_t AutoRetransmission, FrameFormat, StdFiltersNbr, ExtFiltersNbr; } FDCAN_InitTypeDef;
typedef struct { FDCAN_GlobalTypeDef *Instance; FDCAN_InitTypeDef Init; uint32_t ErrorCode; } FDCAN_HandleTypeDef;
typedef struct {
    uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator;
    uint32_t BitRateSwitch, FDFormat, TxEventFifoControl, MessageMarker;
} FDCAN_TxHeaderTypeDef;
typedef struct {
    uint32_t Identifier, IdType, RxFrameType, DataLength, BitRateSwitch, FDFormat;
} FDCAN_RxHeaderTypeDef;
typedef struct { uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2; } FDCAN_FilterTypeDef;
extern FDCAN_HandleTypeDef hfdcan1;
#define DISABLE 0U
#define FDCAN_STANDARD_ID 0U
#define FDCAN_EXTENDED_ID 1U
#define FDCAN_FRAME_CLASSIC 0U
#define FDCAN_CLASSIC_CAN 0U
#define FDCAN_BRS_OFF 0U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_DLC_BYTES_0 0U
#define FDCAN_DLC_BYTES_8 8U
#define FDCAN_DLC_BYTES_20 20U
#define FDCAN_ESI_ACTIVE 0U
#define FDCAN_BRS_ON 1U
#define FDCAN_FD_CAN 1U
#if APP_BALANCE_LATENCY
#define FDCAN_TXEFS_EFFL 3U
#define FDCAN_TX_EVENT 1U
#define FDCAN_STORE_TX_EVENTS 1U
#define FDCAN_TIMESTAMP_PRESC_1 0U
#define FDCAN_TIMESTAMP_INTERNAL 1U
typedef struct { uint32_t MessageMarker, Identifier, TxTimestamp, EventType; } FDCAN_TxEventFifoTypeDef;
HAL_StatusTypeDef HAL_FDCAN_GetTxEvent(FDCAN_HandleTypeDef *, FDCAN_TxEventFifoTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_ConfigTimestampCounter(FDCAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_EnableTimestampCounter(FDCAN_HandleTypeDef *, uint32_t);
#endif
#define FDCAN_NO_TX_EVENTS 0U
#define FDCAN_FILTER_DUAL 1U
#define FDCAN_FILTER_RANGE 0U
#define FDCAN_FILTER_TO_RXFIFO0 0U
#define FDCAN_RX_FIFO0 0U
#define FDCAN_REJECT 2U
#define FDCAN_ACCEPT_IN_RX_FIFO0 0U
#define FDCAN_REJECT_REMOTE 1U
#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE 1U
#define FDCAN_IT_RX_FIFO0_MESSAGE_LOST 2U
#define FDCAN_IT_BUS_OFF 4U
#define FDCAN_IT_ERROR_PASSIVE 8U
#define FDCAN_IT_ARB_PROTOCOL_ERROR 16U
#define FDCAN_IT_DATA_PROTOCOL_ERROR 32U
#define FDCAN_IT_RAM_ACCESS_FAILURE 64U
#define HAL_FDCAN_ERROR_PROTOCOL_ARBT 0x00200000U
#define HAL_FDCAN_ERROR_PROTOCOL_DATA 0x00400000U
#define FDCAN_PSR_EP 0x20U
#define FDCAN_PSR_BO 0x80U
#define FDCAN_CCCR_INIT 0x1U
#define FDCAN_CCCR_CSA 0x8U
#define FDCAN_CCCR_CSR 0x10U
uint32_t HAL_GetTick(void);
#ifdef TEST_TRACK_PRIMASK
extern uint32_t test_irq_mask;
static inline uint32_t __get_PRIMASK(void) { return test_irq_mask; }
static inline void __disable_irq(void) { test_irq_mask = 1U; }
static inline void __set_PRIMASK(uint32_t p) { test_irq_mask = p; }
#else
static inline uint32_t __get_PRIMASK(void) { return 0U; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t p) { (void)p; }
#endif
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, const FDCAN_FilterTypeDef *f);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b, uint32_t c, uint32_t d);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, const FDCAN_TxHeaderTypeDef *f, const uint8_t *p);
uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *h);
uint32_t HAL_FDCAN_IsTxBufferMessagePending(const FDCAN_HandleTypeDef *h, uint32_t mask);
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h, uint32_t mask);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h, uint32_t fifo);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo, FDCAN_RxHeaderTypeDef *f, uint8_t *p);
#endif
