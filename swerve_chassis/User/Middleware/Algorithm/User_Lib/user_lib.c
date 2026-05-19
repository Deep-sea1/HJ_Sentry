#include "user_lib.h"
#include "arm_math.h"

/**
 * @brief Carmack开根，效率超高
 * @param[in] number 待开根数
 * @return           开根后的数
 */
float Carmack_Sqrt(float number)
{
    long i;
    float xx, yy;
    const float f = 1.5F;
    xx = number * 0.5F;
    yy = number;
    i = * ( long * ) &yy;
    i = 0x5f375a86 - ( i >> 1 );

    yy = * ( float * ) &i;
    yy = yy * ( f - ( xx * yy * yy ) );
    yy = yy * ( f - ( xx * yy * yy ) );
    return number * yy;
}

/**
 * @brief 计算浮点数的平方
 * @param[in] a
 * @return 平方数
 */
float my_pow(float a)
{
    return a*a;
}

/**
  * @brief          一节低通滤波初始化
  * @author         RM
  * @param[in]      一阶低通滤波结构体
  * @param[in]      间隔的时间，单位 s
  * @param[in]      滤波参数
  * @retval         void
  */
void first_order_filter_init(first_order_filter_type_t *first_order_filter_type, fp32 frame_period, const fp32 num)
{
    first_order_filter_type->frame_period = frame_period;
    first_order_filter_type->num = num;
    first_order_filter_type->input = 0.0f;
    first_order_filter_type->out = 0.0f;
}

/**
  * @brief          一阶低通滤波计算
  * @author         RM
  * @param[in]      一阶低通滤波结构体
  * @param[in]      间隔时间，单位 s
  * @retval         void
  */
void first_order_filter_cali(first_order_filter_type_t *first_order_filter_type, fp32 input)
{
    first_order_filter_type->input = input;
    first_order_filter_type->out =
        first_order_filter_type->num / (first_order_filter_type->num + first_order_filter_type->frame_period) * first_order_filter_type->out +
        first_order_filter_type->frame_period / (first_order_filter_type->num + first_order_filter_type->frame_period) * first_order_filter_type->input;
}

/**
 * @brief 浮点数绝对值限幅
 * @param[in] num       未限幅浮点数
 * @param[in] Limit     限幅值
 * @reval               限幅后的浮点数
 */
void abs_limit(fp32 *num, fp32 Limit)
{
    if (*num > Limit)
    {
        *num = Limit;
    }
    else if (*num < -Limit)
    {
        *num = -Limit;
    }
}

/**
 * @brief 浮点死区
 * @param Value         输入
 * @param minValue      死区下限
 * @param maxValue      死区上限
 * @reval               输出
 */
fp32 fp32_deadline(fp32 Value, fp32 minValue, fp32 maxValue)
{
    if (Value < maxValue && Value > minValue)
    {
        Value = 0.0f;
    }
    return Value;
}

/**
 * @brief 整型死区
 * @param Value          输入
 * @param minValue       死区下限
 * @param maxValue       死区上限
 * @reval                输出
 */
int16_t int16_deadline(int16_t Value, int16_t minValue, int16_t maxValue)
{
    if (Value < maxValue && Value > minValue)
    {
        Value = 0;
    }
    return Value;
}

/**
 * @brief 浮点限幅
 * @param Value
 * @param minValue
 * @param maxValue
 * @return
 */
fp32 fp32_constrain(fp32 Value, fp32 minValue, fp32 maxValue)
{
    if (Value < minValue)
        return minValue;
    else if (Value > maxValue)
        return maxValue;
    else
        return Value;
}

/**
 * @brief 整型限幅
 * @param Value
 * @param minValue
 * @param maxValue
 * @return
 */
int16_t int16_constrain(int16_t Value, int16_t minValue, int16_t maxValue)
{
    if (Value < minValue)
        return minValue;
    else if (Value > maxValue)
        return maxValue;
    else
        return Value;
}

/**
 * @brief 循环浮点限幅
 * @param Input
 * @param minValue
 * @param maxValue
 * @return
 */
fp32 loop_fp32_constrain(fp32 Input, fp32 minValue, fp32 maxValue)
{
    if (maxValue < minValue)
    {
        return Input;
    }

    if (Input > maxValue)
    {
        fp32 len = maxValue - minValue;
        while (Input > maxValue)
        {
            Input -= len;
        }
    }
    else if (Input < minValue)
    {
        fp32 len = maxValue - minValue;
        while (Input < minValue)
        {
            Input += len;
        }
    }
    return Input;
}


fp32 theta_format(fp32 Ang)
{
    return loop_fp32_constrain(Ang, -180.0f, 180.0f);
}

/**
 * @brief 计算融合后的XY矢量速度
 * @param[in] vx        x方向速度
 * @param[in] vy        y方向速度
 * @return              XY矢量融合速度
 */
fp32 get_fusion_XY_speed(fp32 vx, fp32 vy) {
    fp32 vxy = Carmack_Sqrt(vx * vx + vy * vy);
    return vxy;
}

/**
 * @brief 计算融合后的XY方向
 * @param[in] vx        x方向速度
 * @param[in] vy        y方向速度
 * @param[in] vxy       XY矢量融合速度
 * @param[in] deadzone  死区值
 * @return              XY方向
 */
fp32 get_fusion_XY_direction(fp32 vx, fp32 vy, fp32 vxy, fp32 deadzone) {
    fp32 ret = 0.0f;
    static fp32 previous_ret;

    if(vxy >= deadzone) {
        if(vy > 0) {
            if(vx == 0) {
                ret = 90;
            } else if(vx > 0){
                ret = (fp32)atan2(vy, vx) * RAD2DEG;
            } else {
                ret = (fp32)atan2(-vx, vy) * RAD2DEG + 90;
            }
        } else if(vy < 0) {
            if(vx == 0) {
                ret = -90;
            } else if(vx > 0) {
                ret = (fp32)atan2(vy, vx) * RAD2DEG;
            } else {
                ret = -(fp32)atan2(-vx, -vy) * RAD2DEG - 90;
            }
        } else {
            if(vx > 0) {
                ret = 0;
            } else if(vx < 0) {
                ret = -180;
            }
        }
        previous_ret = ret;
    } else {
        ret = previous_ret;
    }
    // 将角度转换为编码值
    fp32 XY_direction = ret * DEG2ECD;
    return XY_direction;
}


/**
 * @brief 计算融合后的XYZ矢量，需要在调用该函数之前先获得XY融合矢量
 * @param[in] vec            矢量结构体，xyz
 * @param[in] dh             水平分量，实际上是相对角的cos
 * @param[in] dv             垂直分量，实际上是相对角的sin
 * @param[in] vz             自旋速度
 * @param[in] just_spin_flag 仅旋转标志位
 * @param[in] direction      方向值，仅在陀螺时生效，值为1或者-1
 */
void get_fusion_XYZ(Fusion_Vector_t *vec, fp32 dh, fp32 dv, fp32 vz, bool_t just_spin_flag, int16_t direction) {
    fp32 result = 0.0f;

    if(!just_spin_flag) {
        result = sqrtf(dh * dh + dv * dv);
    } else {
        result = vz * direction;
    }

    vec->value = result;
}

/**
 * @brief 计算XY平面上矢量与Z轴矢量的夹角
 * @param[in] xy_direction               矢量结构体
 * @param[in] z_direction                整圈编码值
 * @return                               XY矢量和Z轴矢量的夹角
 */
fp32 get_error_angle_XYZ(fp32 xy_direction, fp32 z_direction) {
    fp32 err = z_direction - xy_direction;
    if(err <= -ECD180) {
        err += ECD360;
    }
    if(err > ECD180) {
        err -= ECD360;
    }
    return err;
}

/**
 * @brief 平滑化单变量的变化
 * @param[in] recieve    反馈值
 * @param[in] source     目标值
 * @param[in] increase   增量
 * @param[in] k          增量的增益
 */
void ramp_up(fp32 *receive, fp32 source, fp32 increase, fp32 k) {
    if(abs(*receive) - abs(source) > 0) {
        increase *= k;
    }
    if(abs(*receive - source) < increase) {
        (*receive) = source;
    } else {
        if((*receive) > source) {
            (*receive) -= increase;
        }
        if((*receive) < source) {
            (*receive) += increase;
        }
    }
}

/**
 * @brief 平滑化单变量的变化，在不同的情况下由不同的增益
 * @param[in] recieve    反馈值
 * @param[in] source     目标值
 * @param[in] increase   增量
 * @attention 这个斜坡函数是个魔改的版本，非双哨最好别用
 */
void ramp_up_with_two_gain(fp32 *receive, fp32 source, fp32 increase) {
    if(abs(*receive) - abs(source) < 0) {
        if(abs(*receive) > 10) {
            increase *= 5;
        }
    }
    if(abs(*receive) - abs(source) > 0) {
        increase *= 15;
    }
    if(abs(*receive - source) < increase) {
        *receive = source;
    } else {
        if((*receive) > source) {
            (*receive) -= increase;
        }
        if((*receive) < source) {
            (*receive) += increase;
        }
    }
}
/**
 * @brief 平滑化单变量的变化，带有限幅限制
 * @param[in] receive    反馈值
 * @param[in] source     目标值
 * @param[in] increase   增量
 * @param[in] limit      限幅值
 * @param[in] k          增量的增益
 */
void ramp_up_with_limitation(fp32 *receive, fp32 source, fp32 increase, fp32 limit, fp32 k) {
    fp32 increase_add = 0;
    increase_add = abs(*receive - source) / limit;
    increase_add *= increase * k;
    increase += increase_add;

    if(abs(*receive - source) < increase) {
        (*receive) = source;
    } else {
        if((*receive) > source) {
            (*receive) -= increase;
        }
        if((*receive) < source) {
            (*receive) += increase;
        }
    }
}

void fabs_limit(fp32 *x, fp32 limit) {
    if(*x > limit) {
        *x = limit;
    } else if(*x < -limit) {
        *x = -limit;
    }
}

// 角度归一化函数，将角度限制在-180°到+180°范围内
fp32 angle_normalization(fp32 angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

// 编码值归一化函数，将编码值限制在0到8192范围内
fp32 ecd_normalization(fp32 ecd)
{
    while (ecd > 8192.0f) ecd -= 8192.0f;
    while (ecd < 0.0f)    ecd += 8192.0f;
    return ecd;
}