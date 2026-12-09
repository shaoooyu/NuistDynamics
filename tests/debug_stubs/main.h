#ifndef DEBUG_TEST_MAIN_H
#define DEBUG_TEST_MAIN_H
#include <stdint.h>
typedef struct { uint32_t CTRL, CYCCNT; } test_dwt_t;
typedef struct { uint32_t DEMCR; } test_core_debug_t;
extern test_dwt_t test_dwt;
extern test_core_debug_t test_core_debug;
extern uint32_t SystemCoreClock;
#define DWT (&test_dwt)
#define CoreDebug (&test_core_debug)
#define CoreDebug_DEMCR_TRCENA_Msk 1U
#define DWT_CTRL_CYCCNTENA_Msk 1U
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t state);
static inline void __DMB(void) {}
#endif
