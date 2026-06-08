#ifndef _LAUNCHER_H_
#define _LAUNCHER_H_

#include "cmsis_os.h"
#include "protocol_sentry.h"
#include "bsp_can.h"
#include "optimized_pid.h"

/* ================================= 宏定义 ================================ */

/* 拨盘堵转判断宏 */
#define TRI_CURRENT_SPEED abs(launcher.motor_launcher[TRIGGER].motor_info.speed_rpm)
#define TRI_TARGET_SPEED  abs(launcher.motor_launcher[TRIGGER].rpm_set)

/* 摩擦轮参数 */
#define FIRE_SPEED_AIM              (6300)      // 摩擦轮目标转速
#define TRIGGER_CONTINUES_SPEED     (-4800)     // 拨盘连发速度
#define TRIGGER_REVERSE_SPEED       (5555)      // 拨盘反转速度
#define HEAT_MAX                    (260)       // 默认热量上限，仅在裁判热量上限无效时使用
#define HEAT_BURST_RESERVE          (50)        // 连发停火阈值，保留约 2 发 17mm 弹丸热量余量
#define HEAT_FULL_RECOVER           (10)        // 冷却锁存解除阈值，热量降到约 1 发以内再允许下一轮
#define REFEREE_LIMIT_DATA_TIMEOUT_MS (500)     // 限射依赖的裁判数据超时时间
#define BULLET_ALLOWANCE_RESERVE    (5)         // 弹丸数量保留余量，避免打空最后几发

/* 左摩擦轮PID参数 */
#define SHOOT_FIRE_L_PID_KP         40.f
#define SHOOT_FIRE_L_PID_KI         0.1f
#define SHOOT_FIRE_L_PID_KD         100.f
#define SHOOT_FIRE_L_PID_MAX_OUT    16000
#define SHOOT_FIRE_L_PID_MAX_IOUT   0

/* 右摩擦轮PID参数 */
#define SHOOT_FIRE_R_PID_KP         40.f
#define SHOOT_FIRE_R_PID_KI         0.1f
#define SHOOT_FIRE_R_PID_KD         100.f
#define SHOOT_FIRE_R_PID_MAX_OUT    16000
#define SHOOT_FIRE_R_PID_MAX_IOUT   0

/* 拨盘电机速度环PID */
#define SHOOT_TRI_SPEED_PID_KP          40.0f
#define SHOOT_TRI_SPEED_PID_KI          0.6f
#define SHOOT_TRI_SPEED_PID_KD          100.0f
#define SHOOT_TRI_SPEED_PID_MAX_OUT     15000
#define SHOOT_TRI_SPEED_PID_MAX_IOUT    6000

/* ================================= 枚举定义 ============================== */

/* 发射机构电机索引 */
typedef enum {
    TRIGGER   = 0,                          // 拨盘电机
    FIRE_LEFT    ,                          // 左摩擦轮电机
    FIRE_RIGHT   ,                          // 右摩擦轮电机
} Launcher_Motor_e;

/* 摩擦轮状态 */
typedef enum {
    Fire_OFF = 0,                           // 摩擦轮关闭
    Fire_ON  = 1,                           // 摩擦轮开启
} Fire_Mode_e;

/* 拨盘堵转状态机 */
typedef enum {
    TRIGGER_STATE_NORMAL    = 0,            // 正常状态
    TRIGGER_STATE_TIMING    = 1,            // 疑似堵转，计时中
    TRIGGER_STATE_REVERSING = 2,            // 确认堵弹，反转中
} Trigger_State_e;

/* 发射机构命令 */
typedef enum {
    SHOOT_CLOSE = 0,                        // 关闭发射
    SHOOT_CONTINUES,                        // 连发模式
} Trigger_Cmd_e;

/* ================================= 结构体定义 ============================ */

/* 堵转处理结构体 */
typedef struct {
    Trigger_State_e state;                  // 当前状态
    uint32_t    block_start_time;           // 堵转开始时间
    uint32_t    reverse_start_time;         // 反转开始时间
} Trigger_Block_Handler_t;

/* 发射机构结构体 */
typedef struct {
    Fire_Mode_e             fire_mode;              // 摩擦轮状态
    Trigger_Cmd_e           trigger_cmd;            // 拨盘命令
    Launcher_Motor_t        motor_launcher[4];      // 发射机构电机
    Trigger_Block_Handler_t trigger_block_handler;  // 堵转处理
} launcher_t;

/* ================================ 函数声明 =============================== */

/** @brief 发射机构初始化 */
extern void Launcher_Init(void);

/** @brief 模式设置 */
extern void Launcher_Mode_Set(void);

/** @brief 发射控制 */
extern void Launcher_Control(void);

/** @brief 失能处理 */
extern void Launcher_Relax_Handle(void);

#endif
