/* ================================ 头文件包含 ================================ */
#include "yaw_task.h"
#include "remote.h"
#include "bsp_can.h"
#include "can.h"
#include "chassis_task.h"
#include "dm_motor.h"

/* ================================ 变量定义 ================================ */
extern RC_ctrl_t rc_ctrl;

Yaw_t yaw = {
    .mode = YAW_INIT,
    .last_mode = YAW_INIT
};

first_order_filter_type_t yaw_ctrl_filter;   // 自动模式目标偏航角一阶滤波器
first_order_filter_type_t yaw_pos_filter;

/** @brief 初始化大偏航控制器与滤波状态 */
static void Yaw_Init()
{
    /* 初始化角度环 PID 参数 */
    pid_init(&(yaw.angle_p), YAW_ANGLE_MAX_OUT, YAW_ANGLE_MAX_IOUT,
             YAW_ANGLE_PID_KP, YAW_ANGLE_PID_KI, YAW_ANGLE_PID_KD);

    /* 初始化自动模式目标角滤波器 */
    first_order_filter_init(&yaw_ctrl_filter, 0.01, 9.0);
    first_order_filter_init(&yaw_pos_filter, 0.01, 0.15);

    /* 清空任务启动时的控制状态 */
    yaw_ctrl_filter.out = 0.0f;
    yaw.absolute_angle_get = 0.0f;
    Yaw_Reset_Ctrl_State();
}

/** @brief 复位大Yaw角度环、速度补偿环与输出缓存 */
static void Yaw_Reset_Ctrl_State()
{
    pid_reset(&(yaw.angle_p), YAW_ANGLE_PID_KP, YAW_ANGLE_PID_KI, YAW_ANGLE_PID_KD);

    yaw.angle_p.err[NOW] = 0.0f;
    yaw.angle_p.err[LAST] = 0.0f;
    yaw.angle_p.set[NOW] = 0.0f;
    yaw.angle_p.set[LAST] = 0.0f;
    yaw.angle_p.get = 0.0f;

    yaw.absolute_angle_set = yaw.absolute_angle_get;
    yaw.absolute_angle_set_pre = yaw.absolute_angle_set;
    yaw.target_speed = 0.0f;
}

/**
 * @brief  根据底盘模式切换大Yaw工作模式
 * @note   自动模式切入时同步滤波器输出，避免目标角参考在进入瞬间突跳
 */
static void Yaw_Set_Mode()
{
    Yaw_Mode_e last_mode = yaw.mode;

    /* 根据底盘模式映射当前大Yaw工作模式 */
    switch(chassis.mode[NOW]) {
        case CHASSIS_INIT:
        case CHASSIS_RELAX:
        default:
            yaw.mode = YAW_RELAX;
            break;

        case CHASSIS_GIMBAL_LINK:
        case CHASSIS_RC_MOVE:
        case CHASSIS_RC_SPIN:
            yaw.mode = YAW_RC;
            break;

        case CHASSIS_AUTO:
            yaw.mode = YAW_AUTO;
            break;
    }

    /* 首次切入自动模式时，将滤波器输出对齐到当前反馈角 */
    if(yaw.mode == YAW_AUTO && last_mode != YAW_AUTO) {
        yaw_ctrl_filter.out = yaw.absolute_angle_get;
    }
}

/**
 * @brief  依据当前模式输出大Yaw控制指令
 * @note   绝对角闭环负责慢速纠偏，小陀螺前馈和本地速度反馈负责运动过程抗扰
 */
static void Yaw_Mode_Control()
{
    switch(yaw.mode) {
        case YAW_AUTO:
        case YAW_RC:
            /* 从失能切回控制模式时，先把角度环参考对齐到当前反馈 */
            if((yaw.mode == YAW_AUTO && yaw.last_mode != YAW_AUTO) ||
               (yaw.mode == YAW_RC && yaw.last_mode == YAW_RELAX)) {
                Yaw_Reset_Ctrl_State();
            }

            /* 绝对角外环 */
            yaw.target_speed = pid_loop_calc(&(yaw.angle_p),
                                             yaw.absolute_angle_get,
                                             yaw.absolute_angle_set,
                                             YAW_ANGLE_MAX_OUT,
                                             -YAW_ANGLE_MAX_OUT);

            /* 下发控制量 */
            DM_MIT_Ctrl_Motor(&hcan2, DM_YAW_MOTOR_CAN_ID, 0,
                              -yaw.target_speed,
                              YAW_MIT_KP,
                              YAW_MIT_KD,
                              0);
            break;

        case YAW_RELAX:
        default:
            /* 进入失能模式时重置角度环内部状态 */
            if(yaw.last_mode != YAW_RELAX) {
                Yaw_Reset_Ctrl_State();
            }

            /* 失能模式下直接下发零输出 */
            DM_MIT_Ctrl_Motor(&hcan2, DM_YAW_MOTOR_CAN_ID, 0, 0, 0, 0, 0);
            break;
    }

    /* 记录当前模式，供下个周期判断是否发生切换 */
    yaw.last_mode = yaw.mode;
}

/** @brief 获取当前大Yaw位置反馈 */
fp32 Get_Yaw_Ecd()
{
    return ecd_normalization(yaw_pos_filter.out);
}

/** @brief 获取当前大Yaw的原始编码反馈，优先用于高精度闭环 */
fp32 Get_Yaw_Ecd_Raw()
{
    if(isfinite(yaw.position)) {
        return ecd_normalization(yaw.position);
    }

    return Get_Yaw_Ecd();
}

/** @brief 大Yaw离线时强制回退到失能模式 */
void Yaw_Offline_Handle()
{
    if(yaw.mode != YAW_RELAX) {
        /* 仅在控制模式下检查链路离线，异常时立即回退失能 */
        if(detect_list[DETECT_UART].status == OFFLINE ||
           detect_list[DETECT_YAW].status == OFFLINE) {
            yaw.mode = YAW_RELAX;
        }
    }
}

/**
 * @brief  大Yaw任务入口
 * @note   负责目标角生成、模式切换、异常值回退和电机控制输出
 */
_Noreturn void Yaw_Task(void const *pvParameters)
{
    /* 等待系统稳定后再启动大Yaw控制任务 */
    vTaskDelay(GIMBAL_TASK_INIT_TIME);
    Yaw_Init();

    while(1) {
        /* 先检查反馈有效性，避免异常值进入控制环后污染整条链路 */
        if(!isfinite(yaw.absolute_angle_get) || !isfinite(chassis.cmd_data.yaw_feedback)) {
            yaw.mode = YAW_RELAX;
            DM_MIT_Ctrl_Motor(&hcan2, DM_YAW_MOTOR_CAN_ID, 0, 0, 0, 0, 0);
            vTaskDelay(1);
            continue;
        }

        /* 同步来自底盘板间通信的大Yaw反馈角 */
        yaw.absolute_angle_get = -chassis.cmd_data.yaw_feedback;   // 底盘侧沿用 yaw_feedback 字段名，这里承载的是 mini 侧上报的大Yaw绝对反馈

        /* 根据底盘状态机更新当前大Yaw模式 */
        Yaw_Set_Mode();

        /* 按模式生成本周期的目标角 */
        switch(yaw.mode) {
            case YAW_RELAX:
            default:
                break;

            case YAW_AUTO:
                if(chassis.mode[NOW] != CHASSIS_RELAX) {
                    yaw.absolute_angle_set = yaw_ctrl_filter.out;                     // 自动模式直接跟随上位机目标角
                }
                /* 保证目标角始终落在统一角度范围内 */
                yaw.absolute_angle_set = angle_normalization(yaw.absolute_angle_set);
                break;

            case YAW_RC:
                if(chassis.mode[NOW] != CHASSIS_RELAX) {
                    yaw.absolute_angle_set += (fp32)chassis.cmd_data.vw * 0.003;     // 遥控模式按角速度输入累加目标角
                }
                /* 保证目标角始终落在统一角度范围内 */
                yaw.absolute_angle_set = angle_normalization(yaw.absolute_angle_set);
                break;
        }

        /* 根据目标角和当前模式输出电机控制量 */
        Yaw_Mode_Control();

        /* 任务按 1 ms 周期循环 */
        vTaskDelay(1);
    }
}
