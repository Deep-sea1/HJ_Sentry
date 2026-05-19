/*******************************************************************************
 *  @note    发射机构由左拨杆控制：
 *           - 开启云台后(右拨杆中位)，左拨杆向上打一次开启摩擦轮，回中后再向上打关闭
 *           - 摩擦轮开启时，左拨杆向下开启拨轮，回中关闭拨轮
 ******************************************************************************/

/* ============================ 调试开关 ============================ */
#define FIRE_DEBUG_MODE   // 取消注释以绕过比赛进行中检查，用于在非比赛状态下调火控

#include "launcher.h"
#include "MiniGimbal_Task.h"
#include "Detect_Task.h"

/* ================================= 变量定义 ============================== */

uint8_t                     rc_last_sw_L;               // 左拨杆上次状态
uint8_t                     rc_last_sw_R;               // 右拨杆上次状态

fp32                        Shoot_Left_Params[PARAMS];  // 左摩擦轮PID参数
fp32                        Shoot_Right_Params[PARAMS]; // 右摩擦轮PID参数
VSP_PID_t                   Shoot_Left;                 // 左摩擦轮PID控制器
VSP_PID_t                   Shoot_Right;                // 右摩擦轮PID控制器
launcher_t                  launcher;                   // 发射机构实例

extern shoot_heat_data_t    shoot_heat_data;
extern uint32_t             robot_status_update_time;        // 0x0201 机器人状态数据更新时间
extern uint32_t             shoot_heat_update_time;          // 0x0202 热量数据更新时间
extern uint32_t             projectile_allowance_update_time;// 0x0208 允许发弹量数据更新时间
extern RC_ctrl_t            rc_ctrl;
extern gimbal_ctrl_info_t   gimbal_ctrl;

/* ================================ 函数声明 =============================== */

void Trigger_Block_Handle(void);
void Launcher_Shooting_Limit(void);
void Launcher_Trigger_Stop_Handle(void);

/* ================================ 函数定义 =============================== */

/** @brief 发射机构初始化 */
void Launcher_Init() {
    /* 初始化状态 */
    launcher.fire_mode = Fire_OFF;
    launcher.trigger_cmd = SHOOT_CLOSE;
    launcher.trigger_block_handler.state = TRIGGER_STATE_NORMAL;

    /* 初始化电机数据 */
    for (int i = 0; i < 3; i++) {
        launcher.motor_launcher[i].rpm_set = 0;
        launcher.motor_launcher[i].give_current = 0;
    }

    /* 初始化摩擦轮滤波器 */
    first_order_filter_init(&launcher.motor_launcher[FIRE_LEFT].shoot_speed_filter, 0.05f, 0.5f);
    first_order_filter_init(&launcher.motor_launcher[FIRE_RIGHT].shoot_speed_filter, 0.05f, 0.5f);

    /* 摩擦轮PID参数 */
    Shoot_Left_Params[KP] = 8.0f;
    Shoot_Left_Params[KI] = 0.9f;
    Shoot_Left_Params[KD] = 280.0f;
    Shoot_Left_Params[MAX_INTEGRAL] = 600;
    Shoot_Left_Params[MAX_OUTPUT] = SHOOT_FIRE_L_PID_MAX_OUT;

    /* 设置右摩擦轮PID参数 */
    Shoot_Right_Params[KP] = 8.0f;
    Shoot_Right_Params[KI] = 0.9f;
    Shoot_Right_Params[KD] = 280.0f;
    Shoot_Right_Params[MAX_INTEGRAL] = 600;
    Shoot_Right_Params[MAX_OUTPUT] = SHOOT_FIRE_R_PID_MAX_OUT;

    VSP_PID_Init(&Shoot_Left, Shoot_Left_Params, 3.0f, 0.8f, 12.0f, 5.0f);
    VSP_PID_Init(&Shoot_Right, Shoot_Right_Params, 3.0f, 0.8f, 12.0f, 5.0f);

    /* 拨轮PID参数 */
    launcher.motor_launcher[TRIGGER].speed_p.p = SHOOT_TRI_SPEED_PID_KP;
    launcher.motor_launcher[TRIGGER].speed_p.i = SHOOT_TRI_SPEED_PID_KI;
    launcher.motor_launcher[TRIGGER].speed_p.d = SHOOT_TRI_SPEED_PID_KD;
    launcher.motor_launcher[TRIGGER].speed_p.max_output = SHOOT_TRI_SPEED_PID_MAX_OUT;
    launcher.motor_launcher[TRIGGER].speed_p.integral_limit = SHOOT_TRI_SPEED_PID_MAX_IOUT;
}

void Launcher_Status_Detect_Handle()
{
    if (Get_Detect_Status(DETECT_LAUNCHER_2006_TRIGGER)  == OFFLINE ||
        Get_Detect_Status(DETECT_LAUNCHER_3508_FIRE_L)   == OFFLINE ||
        Get_Detect_Status(DETECT_LAUNCHER_3508_FIRE_R)   == OFFLINE) {
            Launcher_Relax_Handle();
        }
}

/** @brief 发射机构模式设置 */
void Launcher_Mode_Set() {
    if(minigimbal.mode == MINI_GIMBAL_RC)
    {
        if (gimbal_ctrl.target_lock == 0x31) {
            launcher.fire_mode = Fire_ON;
        }
        else {
            launcher.fire_mode = Fire_OFF;
        }
        if(launcher.fire_mode == Fire_ON && gimbal_ctrl.fire_command == 1 ) {
            launcher.trigger_cmd = SHOOT_CONTINUES;
        } else {
            launcher.trigger_cmd = SHOOT_CLOSE;
        }
    } else if (minigimbal.mode == MINI_GIMBAL_FULL)     // 云台激活时
    {
        /* 左拨杆向上切换摩擦轮 */
        if ((!switch_is_up(rc_last_sw_L)) && switch_is_up(rc_ctrl.rc.s[RC_s_L])) {
            launcher.fire_mode = (launcher.fire_mode == Fire_OFF) ? Fire_ON : Fire_OFF;
        }
        if (gimbal_ctrl.target_lock == 0x31)        // 锁定到目标时
        {
            /* 自瞄模式 */
            // 摩擦轮开启、上位机决策发弹、左拨杆向下时 连发
            if (launcher.fire_mode == Fire_ON && gimbal_ctrl.fire_command == 1 && switch_is_down(rc_ctrl.rc.s[RC_s_L])) {
                launcher.trigger_cmd = SHOOT_CONTINUES;
            } else {
                launcher.trigger_cmd = SHOOT_CLOSE;
            }
        } else {                                    // 没锁定到目标时
            /* 非自瞄模式 */
            // 摩擦轮开启、左拨杆向下时 连发
            if (launcher.fire_mode == Fire_ON && switch_is_down(rc_ctrl.rc.s[RC_s_L])) {
                launcher.trigger_cmd = SHOOT_CONTINUES;
            } else {
                launcher.trigger_cmd = SHOOT_CLOSE;
            }
        }
    } else {
        launcher.fire_mode = Fire_OFF;
        launcher.trigger_cmd = SHOOT_CLOSE;
    }
    rc_last_sw_L = rc_ctrl.rc.s[RC_s_L];
    rc_last_sw_R = rc_ctrl.rc.s[RC_s_R];
}

/** @brief 发射机构控制 */
  void Launcher_Control() {
    // Launcher_Status_Detect_Handle();

    /* 根据裁判热量、弹量和数据新鲜度限制拨盘命令 */
    Launcher_Shooting_Limit();
    
    if (launcher.fire_mode == Fire_ON) {
        launcher.motor_launcher[FIRE_LEFT].rpm_set  = -FIRE_SPEED_AIM;      // 摩擦轮目标转速
        launcher.motor_launcher[FIRE_RIGHT].rpm_set =  FIRE_SPEED_AIM;

        /* 处理堵转 */
        if (launcher.trigger_cmd == SHOOT_CONTINUES){Trigger_Block_Handle();}

        /* 如果不在堵转处理中，设置拨轮速度 */
        if (launcher.trigger_block_handler.state != TRIGGER_STATE_REVERSING) {
            if (launcher.trigger_cmd == SHOOT_CONTINUES) {
                launcher.motor_launcher[TRIGGER].rpm_set = TRIGGER_CONTINUES_SPEED;
            } else {
                launcher.motor_launcher[TRIGGER].rpm_set = 0;
            }
        }

        /* 计算拨轮PID输出 */
        launcher.motor_launcher[TRIGGER].give_current = (int16_t)pid_calc(
            &launcher.motor_launcher[TRIGGER].speed_p,
            launcher.motor_launcher[TRIGGER].motor_info.speed_rpm,
            launcher.motor_launcher[TRIGGER].rpm_set);

        /* 摩擦轮滤波和PID */
        first_order_filter_cali(&launcher.motor_launcher[FIRE_LEFT].shoot_speed_filter,
                                launcher.motor_launcher[FIRE_LEFT].motor_info.speed_rpm);
        first_order_filter_cali(&launcher.motor_launcher[FIRE_RIGHT].shoot_speed_filter,
                                launcher.motor_launcher[FIRE_RIGHT].motor_info.speed_rpm);

        launcher.motor_launcher[FIRE_LEFT].give_current = (int16_t)VSP_PID_Calc(
            &Shoot_Left,
            launcher.motor_launcher[FIRE_LEFT].shoot_speed_filter.out,
            launcher.motor_launcher[FIRE_LEFT].rpm_set, 1);

        launcher.motor_launcher[FIRE_RIGHT].give_current = (int16_t)VSP_PID_Calc(
            &Shoot_Right,
            launcher.motor_launcher[FIRE_RIGHT].shoot_speed_filter.out,
            launcher.motor_launcher[FIRE_RIGHT].rpm_set, 1);

    } else if (launcher.fire_mode == Fire_OFF){
        launcher.trigger_block_handler.state = TRIGGER_STATE_NORMAL;
        
        launcher.motor_launcher[FIRE_LEFT].rpm_set  = 0; // 摩擦轮目标转速为 0
        launcher.motor_launcher[FIRE_RIGHT].rpm_set = 0;

        if (abs(launcher.motor_launcher[FIRE_RIGHT].motor_info.speed_rpm) > 50){  // 当摩擦轮转速大于50rpm时，使用PID减速
            /* 摩擦轮滤波和PID */
            first_order_filter_cali(&launcher.motor_launcher[FIRE_LEFT].shoot_speed_filter,
                                    launcher.motor_launcher[FIRE_LEFT].motor_info.speed_rpm);
            first_order_filter_cali(&launcher.motor_launcher[FIRE_RIGHT].shoot_speed_filter,
                                    launcher.motor_launcher[FIRE_RIGHT].motor_info.speed_rpm);

            launcher.motor_launcher[FIRE_LEFT].give_current = (int16_t)VSP_PID_Calc(
                &Shoot_Left,
                launcher.motor_launcher[FIRE_LEFT].shoot_speed_filter.out,
                launcher.motor_launcher[FIRE_LEFT].rpm_set, 1);

            launcher.motor_launcher[FIRE_RIGHT].give_current = (int16_t)VSP_PID_Calc(
                &Shoot_Right,
                launcher.motor_launcher[FIRE_RIGHT].shoot_speed_filter.out,
                launcher.motor_launcher[FIRE_RIGHT].rpm_set, 1);
        } else {                                                            // 转速够低时，直接关闭电流
            launcher.motor_launcher[FIRE_LEFT].give_current = 0;
            launcher.motor_launcher[FIRE_RIGHT].give_current = 0;
        }
        launcher.motor_launcher[TRIGGER].rpm_set = 0;
        launcher.motor_launcher[TRIGGER].give_current = 0;
    }
}

/** @brief 发射机构失能处理 */
void Launcher_Relax_Handle() {
    launcher.motor_launcher[TRIGGER].give_current = 0;
    launcher.motor_launcher[FIRE_LEFT].give_current = 0;
    launcher.motor_launcher[FIRE_RIGHT].give_current = 0;
    launcher.motor_launcher[TRIGGER].rpm_set = 0;
    launcher.motor_launcher[FIRE_LEFT].rpm_set = 0;
    launcher.motor_launcher[FIRE_RIGHT].rpm_set = 0;
    launcher.fire_mode = Fire_OFF;
    launcher.trigger_cmd = SHOOT_CLOSE;
    launcher.trigger_block_handler.state = TRIGGER_STATE_NORMAL;
}

/** @brief 拨盘堵转检测处理 */
void Trigger_Block_Handle() {
    /* 如果不在连续射击状态，且不处于反转保护中，立即复位并退出 */
    if (launcher.trigger_cmd != SHOOT_CONTINUES && launcher.trigger_block_handler.state != TRIGGER_STATE_REVERSING) {
        launcher.trigger_block_handler.state = TRIGGER_STATE_NORMAL;
        return;
    }

    bool is_blocked = (TRI_TARGET_SPEED > 1000) && (TRI_CURRENT_SPEED < 300);

    switch (launcher.trigger_block_handler.state) {
        case TRIGGER_STATE_NORMAL:
            if (is_blocked) {
                launcher.trigger_block_handler.state = TRIGGER_STATE_TIMING;
                launcher.trigger_block_handler.block_start_time = HAL_GetTick();
            }
            break;

        case TRIGGER_STATE_TIMING:
            if (!is_blocked) {
                /* 速度恢复，误判，取消 */
                launcher.trigger_block_handler.state = TRIGGER_STATE_NORMAL;
            } else if (HAL_GetTick() - launcher.trigger_block_handler.block_start_time > 500) {
                /* 持续超过 500ms，确认堵弹，进入反转 */
                launcher.trigger_block_handler.state = TRIGGER_STATE_REVERSING;
                launcher.trigger_block_handler.reverse_start_time = HAL_GetTick();
            }
            break;

        case TRIGGER_STATE_REVERSING:
            launcher.motor_launcher[TRIGGER].rpm_set = TRIGGER_REVERSE_SPEED;
            if (HAL_GetTick() - launcher.trigger_block_handler.reverse_start_time > 600) {
                /* 反转 600ms */
                launcher.trigger_block_handler.state = TRIGGER_STATE_NORMAL;
            }
            break;

        default:
            launcher.trigger_block_handler.state = TRIGGER_STATE_NORMAL;
            break;
    }
}

/** @brief 强制关闭拨盘并清除堵转状态 */
void Launcher_Trigger_Stop_Handle() {
    launcher.trigger_cmd = SHOOT_CLOSE;
    launcher.trigger_block_handler.state = TRIGGER_STATE_NORMAL;
    launcher.motor_launcher[TRIGGER].rpm_set = 0;
    launcher.motor_launcher[TRIGGER].give_current = 0;
}

/** @brief 发射机构热量限制 */
void Launcher_Shooting_Limit() {
    /* 只在比赛进行时进行热量和弹药限制 */
    if (Referee.GameState.game_progress != 4) {
        return;
    }

    /* 调试模式：非比赛时弹量为0会被拦截 */
    // Referee.BulletRemaining.projectile_allowance_17mm = 500;

    /* 弹丸数量限制：自身允许发弹量与堡垒储备合计保留 2 发余量 */
    uint32_t bullet_remaining = Referee.BulletRemaining.projectile_allowance_17mm +
                                Referee.BulletRemaining.projectile_allowance_fortress;
    if (bullet_remaining <= BULLET_ALLOWANCE_RESERVE) {
        Launcher_Trigger_Stop_Handle();
        return;
    }

    /* 优先使用裁判下发的动态热量上限，异常时退回默认上限 */
    uint16_t heat_limit = Referee.GameRobotStat.shooter_barrel_heat_limit;
    if (heat_limit == 0) {
        heat_limit = HEAT_MAX;
    }

    uint16_t heat_remaining = 0;
    if (shoot_heat_data.current_heat < heat_limit) {
        heat_remaining = heat_limit - shoot_heat_data.current_heat;
    }

    if (heat_remaining <= HEAT_BURST_RESERVE) {
        Launcher_Trigger_Stop_Handle();
    }
}
