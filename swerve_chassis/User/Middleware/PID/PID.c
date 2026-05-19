/****************************************************************************
 *  Copyright (C) 2018 RoboMaster.
 *
 *  This program is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of?
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.? See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program. If not, see <http://www.gnu.org/licenses/>.
 ***************************************************************************/

/**
  *********************** (C) COPYRIGHT 2018 DJI **********************
  * @update
  * @history
  * Version     Date              Author           Modification
  * V1.0.0      January-15-2018   ric.luo
  * @verbatim
  *********************** (C) COPYRIGHT 2018 DJI **********************
  */




#include <math.h>
#include "PID.h"


/**
  * @brief     绝对值限幅
  * @param[in/out] a: 待限幅的变量指针
  * @param[in] ABS_MAX: 限幅绝对值上限
  */
static void abs_limit(float *a, float ABS_MAX)
{
    if (*a > ABS_MAX)
        *a = ABS_MAX;
    if (*a < -ABS_MAX)
        *a = -ABS_MAX;
}


/**
  * @brief     PID 初始化函数
  * @param[in] pid: PID 结构体
  * @param[in] max_out: 最大输出
  * @param[in] interral_limit: 积分限幅
  * @param[in] kp/ki/kd: 具体 PID 参数
  */
void pid_init(Pid_t *pid, uint32_t max_out, uint32_t integral_limit, \
              float kp, float ki, float kd)
{
    pid->integral_limit = integral_limit;
    pid->max_output     = max_out;
    pid->p = kp;
    pid->i = ki;
    pid->d = kd;
}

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
void pid_forward_gain_init(ForGainPID *pid, uint32_t max_out, uint32_t integral_limit, float kp, float ki, float kd,
                           first_order_filter_type_t *filter) {
    pid_init(&pid->pid, max_out, integral_limit, kp, ki, kd);
    pid->filter = *filter;
}



/**
  * @brief     PID 计算函数，使用位置式 PID 计算
  * @param[in] pid: PID 结构体
  * @param[in] get: 反馈数据
  * @param[in] set: 目标数据
  * @retval    PID 计算输出
  */
float pid_calc(Pid_t *pid, float get, float set)
{
    pid->get = get;
    pid->set[NOW] = set;
    pid->err[NOW] = set - get;

    pid->pout = pid->p * pid->err[NOW];
    pid->iout += pid->i * pid->err[NOW];
    pid->dout = pid->d * (pid->err[NOW] - pid->err[LAST]);

    abs_limit(&(pid->iout), pid->integral_limit);
    pid->out = pid->pout + pid->iout + pid->dout;
    abs_limit(&(pid->out), pid->max_output);

    pid->err[LAST]  = pid->err[NOW];
    pid->set[LAST]  = pid->set[NOW];

    return pid->out;
}

/**
  * @brief     角度环 PID 计算，自动选择最短旋转路径
  * @param[in] pid: PID 结构体
  * @param[in] get: 当前角度反馈
  * @param[in] set: 目标角度
  * @param[in] max_value: 角度范围上限
  * @param[in] min_value: 角度范围下限
  * @retval    PID 计算输出（速度指令）
  */
float pid_loop_calc(Pid_t *pid,float get,float set,float max_value,float min_value){
    float gap,mid;
    mid=(max_value-min_value)/2;
    gap=set-get;
    if(gap>=mid)
    {
        while(gap < min_value || gap > max_value)
            gap -= max_value - min_value;
        return pid_calc(pid,-gap,0);
    }
    else if(gap<=-mid)
    {
        while(gap < min_value || gap > max_value)
            gap += max_value - min_value;
        return pid_calc(pid,-gap,0);
    }
    else{
        return pid_calc(pid,get,set);
    }

}
/**
  * @brief     PID 参数复位，清零所有内部状态
  * @param[in] pid: PID 结构体
  * @param[in] kp: 新的比例系数
  * @param[in] ki: 新的积分系数
  * @param[in] kd: 新的微分系数
  */
void pid_reset(Pid_t *pid, float kp, float ki, float kd)
{
    pid->p = kp;
    pid->i = ki;
    pid->d = kd;

    pid->pout = 0;
    pid->iout = 0;
    pid->dout = 0;
    pid->out  = 0;
}

/**
  * @brief     带积分分离的 PID 计算，误差较大时关闭积分项
  * @param[in] pid: PID 结构体
  * @param[in] feedback: 反馈数据
  * @param[in] reference: 目标数据
  * @param[in] err_threshold: 积分分离误差阈值
  * @retval    PID 计算输出
  */
float pid_calc_KI_Separation(Pid_t* pid, float feedback, float reference, float err_threshold)
{
    pid->get = feedback;
    pid->set[NOW] = reference;
    pid->err[NOW] = reference - feedback;

    pid->pout = pid->p * pid->err[NOW];

    if(fabs(pid->err[NOW]) > err_threshold)
    {
        pid->iout=0;
    }
    else{
        pid->iout += pid->i * pid->err[NOW];
    }

    pid->dout = pid->d * (pid->err[NOW] - pid->err[LAST]);
    abs_limit(&(pid->iout), pid->integral_limit);
    pid->out = pid->pout + pid->iout + pid->dout;
    abs_limit(&(pid->out), pid->max_output);

    pid->err[LAST]  = pid->err[NOW];

    return pid->out;
}

/**
  * @brief     平衡 PID 计算，微分项直接使用陀螺角速度替代误差差分
  * @param[in] pid: PID 结构体
  * @param[in] get: 反馈数据
  * @param[in] set: 目标数据
  * @param[in] gyro_y: 陀螺仪角速度，直接作为 D 项输入
  * @retval    PID 计算输出
  */
float pid_calc_balance(Pid_t *pid, float get, float set, float gyro_y)
{
    pid->get = get;
    pid->set[NOW] = set;
    pid->err[NOW] = set - get;

    pid->pout = pid->p * pid->err[NOW];
    pid->iout += pid->i * pid->err[NOW];
    pid->dout = pid->d * gyro_y;

    abs_limit(&(pid->iout), pid->integral_limit);
    pid->out = pid->pout + pid->iout + pid->dout;
    abs_limit(&(pid->out), pid->max_output);

    pid->err[LAST]  = pid->err[NOW];

    return pid->out;
}

/**
  * @brief     串级 PID 计算，外环输出作为内环目标
  * @param[in] outer: 外环 PID 结构体
  * @param[in] inner: 内环 PID 结构体
  * @param[in] o_feedback: 外环反馈数据
  * @param[in] o_reference: 外环目标数据
  * @param[in] i_feedback: 内环反馈数据
  * @retval    内环 PID 计算输出
  */
fp32 pid_Cascade_Calc(Pid_t *outer, Pid_t *inner, fp32 o_feedback, fp32 o_reference, fp32 i_feedback) {
    fp32 o_output = pid_calc(outer, o_feedback, o_reference);
    fp32 i_output = pid_calc(inner, i_feedback, o_output);
    return i_output;
}

/**
  * @brief     带前馈增益的 PID 计算，前馈量经低通滤波后叠加到 PID 输出
  * @param[in] pid: 前馈 PID 结构体
  * @param[in] feedback: 反馈数据
  * @param[in] reference: 目标数据
  * @param[in] FGFunc: 前馈增益计算函数指针
  * @retval    叠加前馈后的 PID 输出
  */
fp32 pid_Calc_With_Forward_Gain(ForGainPID *pid, fp32 feedback, fp32 reference, Forward_Gain_Func FGFunc) {
    fp32 forward_gain = FGFunc(&pid->pid);
    first_order_filter_cali(&(pid->filter), forward_gain);
    fp32 output = pid_calc(&pid->pid, feedback, reference) + pid->filter.out;
    abs_limit(&output, pid->pid.max_output);
    return output;
}

/**
  * @brief     前馈增益函数（备选），基于相邻周期目标值差分估算前馈量
  * @param[in] pid: PID 结构体（读取 set 的历史值）
  * @retval    前馈增益值
  * @note      提供 4 个弱定义副本，允许不同调用方独立重写
  */
__weak fp32 Forward_Gain1(Pid_t *pid) {
    return (pid->set[NOW] - pid->set[LAST]) * 0.01;
}

__weak fp32 Forward_Gain2(Pid_t *pid) {
    return (pid->set[NOW] - pid->set[LAST]) * 0.01;
}

__weak fp32 Forward_Gain3(Pid_t *pid) {
    return (pid->set[NOW] - pid->set[LAST]) * 0.01;
}

__weak fp32 Forward_Gain4(Pid_t *pid) {
    return (pid->set[NOW] - pid->set[LAST]) * 0.01;
}
