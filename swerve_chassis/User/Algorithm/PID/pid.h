#ifndef __pid_H__
#define __pid_H__

#include "struct_typedef.h"
#include "user_lib.h"
#include "bsp_dwt.h"
#include "ols.h"

enum
{
    LAST  = 0,
    NOW   = 1,
};

/**
  * @brief     PID 结构体
  */
typedef struct
{
    /* p、i、d参数 */
    float p;
    float i;
    float d;

    // 当前NOW和上次LAST的目标值，其中LAST用于前馈计算
    float set[2];
    float get;
    float err[2];

    /* p、i、d各项计算出的输出 */
    float pout;
    float iout;
    float dout;

    /* pid公式计算出的总输出 */
    float out;

    /* pid最大输出限制  */
    uint32_t max_output;

    /* pid积分输出项限幅 */
    uint32_t integral_limit;

} Pid_t;


/**
  * @brief     带前馈增益的 PID 结构体，包含基础 PID 与一个低通滤波器
  */
typedef struct {

    Pid_t pid;
    LOW_PASS_FILTER filter;

}Pid_With_Forward_Gain_t;

#define ForGainPID Pid_With_Forward_Gain_t


/**
  * @brief     前馈增益函数指针类型，由调用方按需重写
  */
typedef fp32 (*Forward_Gain_Func)(Pid_t*);

/**
  * @brief     PID 初始化函数
  * @param[in] pid: PID 结构体
  * @param[in] max_out: 最大输出
  * @param[in] integral_limit: 积分限幅
  * @param[in] kp/ki/kd: 具体 PID 参数
  */
extern void pid_init(Pid_t *pid, uint32_t max_out, uint32_t integral_limit, float kp, float ki, float kd);

/**
  * @brief     带前馈增益的 PID 初始化
  * @param[in] pid: 前馈 PID 结构体
  * @param[in] max_out: 最大输出
  * @param[in] integral_limit: 积分限幅
  * @param[in] kp: 比例系数
  * @param[in] ki: 积分系数
  * @param[in] kd: 微分系数
  * @param[in] filter: 前馈增益低通滤波器
  */
extern void pid_forward_gain_init(ForGainPID *pid, uint32_t max_out, uint32_t integral_limit, float kp, float ki, float kd,
                                  first_order_filter_type_t *filter);
/**
  * @brief     PID 参数复位函数
  * @param[in] pid: PID 结构体
  * @param[in] kp/ki/kd: 具体 PID 参数
  */
extern void pid_reset(Pid_t *pid, float kp, float ki, float kd);

/**
  * @brief     PID 计算函数，使用位置式 PID 计算
  * @param[in] pid: PID 结构体
  * @param[in] get: 反馈数据
  * @param[in] set: 目标数据
  * @retval    PID 计算输出
  */
extern float pid_calc(Pid_t *pid, float get, float set);

/**
  * @brief     平衡 PID 计算，微分项直接使用陀螺角速度替代误差差分
  * @param[in] pid: PID 结构体
  * @param[in] get: 反馈数据
  * @param[in] set: 目标数据
  * @param[in] gyro_y: 陀螺仪角速度，直接作为 D 项输入
  * @retval    PID 计算输出
  */
extern float pid_calc_balance(Pid_t *pid, float get, float set, float gyro_y);

/**
  * @brief     带积分分离的 PID 计算，误差较大时关闭积分项
  * @param[in] pid: PID 结构体
  * @param[in] feedback: 反馈数据
  * @param[in] reference: 目标数据
  * @param[in] err_threshold: 积分分离误差阈值
  * @retval    PID 计算输出
  */
extern float pid_calc_KI_Separation(Pid_t* pid, float feedback, float reference, float err_threshold);

/**
  * @brief     角度环 PID 计算，自动选择最短旋转路径
  * @param[in] pid: PID 结构体
  * @param[in] get: 当前角度反馈
  * @param[in] set: 目标角度
  * @param[in] max_value: 角度范围上限
  * @param[in] min_value: 角度范围下限
  * @retval    PID 计算输出（速度指令）
  */
extern float pid_loop_calc(Pid_t *pid, float get, float set, float max_value, float min_value);

/**
  * @brief     串级 PID 计算，外环输出作为内环目标
  * @param[in] outer: 外环 PID 结构体
  * @param[in] inner: 内环 PID 结构体
  * @param[in] o_feedback: 外环反馈数据
  * @param[in] o_reference: 外环目标数据
  * @param[in] i_feedback: 内环反馈数据
  * @retval    内环 PID 计算输出
  */
extern fp32 pid_Cascade_Calc(Pid_t *outer, Pid_t *inner, fp32 o_feedback, fp32 o_reference, fp32 i_feedback);

/**
  * @brief     带前馈增益的 PID 计算，前馈量经低通滤波后叠加到 PID 输出
  * @param[in] pid: 前馈 PID 结构体
  * @param[in] feedback: 反馈数据
  * @param[in] reference: 目标数据
  * @param[in] FGFunc: 前馈增益计算函数指针
  * @retval    叠加前馈后的 PID 输出
  */
fp32 pid_Calc_With_Forward_Gain(ForGainPID *pid, fp32 feedback, fp32 reference, Forward_Gain_Func FGFunc);

/**
  * @brief     前馈增益函数（备选），基于相邻周期目标值差分估算前馈量
  * @param[in] pid: PID 结构体（读取 set 的历史值）
  * @retval    前馈增益值
  * @note      提供 4 个弱定义副本，允许不同调用方独立重写
  */
__weak fp32 Forward_Gain1(Pid_t *pid);
__weak fp32 Forward_Gain2(Pid_t *pid);
__weak fp32 Forward_Gain3(Pid_t *pid);
__weak fp32 Forward_Gain4(Pid_t *pid);

#endif
