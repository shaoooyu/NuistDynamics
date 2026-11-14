#ifndef DRIVER_COMM_H
#define DRIVER_COMM_H

#include "comm_policy.h"

typedef struct {
    bool run;
    float roll_rad;
    float reaction_wheel_speed_rpm;
    float rear_motor_speed_rpm;
    float reaction_wheel_torque_nm;
    uint32_t fault_flags;
    uint8_t mode;
} driver_comm_status_t;

typedef struct {
    comm_policy_t protocol;
    comm_policy_snapshot_t request;
    uint32_t startup_low;
    uint32_t boundary_errors;
    uint32_t spi_errors;
    uint32_t sentinel_events;
    uint32_t diag_errors;
} driver_comm_diagnostics_t;

/* 兼容现有状态/UI；控制必须用快照API，不直接逐字段读 volatile。 */
extern volatile driver_comm_command_t driver_comm_command;
extern volatile driver_comm_status_t driver_comm_status;

/* MX_SPI1_Init 后一次调用，接管 SPI1/EXTI4，不使用DMA或修改DMAMUX。
 * 避免DMA停止时在途目的写与CNDTR一致性问题，使用RXNE+TXE字节IRQ。
 * PA4/5/6/7 AF5，模式/位序来自共享头；仅支持8bit、硬件低有效NSS。
 * 默认100kHz时每字节80us；每次IRQ最多读4字节再写4字节，需及时服务避免丢帧。
 * SPE前按FTLVL水位预装TX FIFO（默认可预装3字节），不以精确4字节判定就绪。
 * D6查询N的D7回复仅在紧接事务N+1发送，事务内稳定。
 * 只有64字节完整D7且nonce匹配才有效；启动/未查询/消费后填零，A5的MISO应丢弃。
 * 查询不执行舵机、不更新A5命令/时间戳；TIM2 CCR1仅为请求/预装值，不是机械位置。
 * NSS高间隔建议>=1ms（当前主机20ms），不能在屏蔽IRQ期间连续发帧。
 * SPI字节计数无法可靠识别完整帧后额外1~7个时钟；禁止此类事务。
 * 不得再对hspi1调用HAL收发/abort/IRQ；SPI3仍由HAL和屏幕驱动所有。 */
bool driver_comm_init(void);
void driver_comm_process(void);
/* 自行检查200ms freshness；不依赖主循环。内部仅短PRIMASK固定大小复制。 */
void driver_comm_get_command(uint32_t now_ms, driver_comm_command_t *command);
/* 仅主循环/调试上下文使用：含PWM浮点诊断换算，不调用蜂鸣器GPIO。 */
void driver_comm_get_diagnostics(uint32_t now_ms, driver_comm_diagnostics_t *diagnostics);
/* 同一抢占优先级4，不可从其他上下文直接调用。 */
void driver_comm_nss_irq(void);
void driver_comm_spi_irq(void);

#endif
