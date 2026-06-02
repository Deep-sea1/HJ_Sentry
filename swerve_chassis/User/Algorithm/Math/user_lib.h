#ifndef USER_LIB_H
#define USER_LIB_H
#include "struct_typedef.h"
#include "motor_related_param.h"

enum {
    XY = 0,
    XYZ = 1,
    FUSION_VECTOR_SIZE
};

typedef struct {
    // 方向，以编码值作为单位
    fp32 direction;
    // 速度的大小
    fp32 value;
}Fusion_Vector_t;

// 速度矢量
typedef struct {
    fp32 vx;
    fp32 vy;
    fp32 vz;
    // 需要由x,y,z方向速度计算出来的数据
    Fusion_Vector_t fusion_vector[FUSION_VECTOR_SIZE];
}user_vector_type_t;

/**
 * @brief 速度矢量
 * @arg vx                      x方向速度
 * @arg vy                      y方向速度
 * @arg vz                      z方向速度
 * @arg fusion_vector[0]: XY    XY融合矢量
 * @arg fusion_vector[1]: XYZ   XYZ融合矢量
 */
#define VECTOR user_vector_type_t

typedef  struct
{
    fp32 input;         //输入数据
    fp32 out;           //滤波输出的数据
    fp32 num;           //滤波参数
    fp32 frame_period;  //滤波的时间间隔 单位 s
}__packed first_order_filter_type_t;

#define LOW_PASS_FILTER first_order_filter_type_t

extern float Carmack_Sqrt(float number);

extern float my_pow(float number);

extern void first_order_filter_init(first_order_filter_type_t *first_order_filter_type, fp32 frame_period, const fp32 num);

extern void first_order_filter_cali(first_order_filter_type_t *first_order_filter_type, fp32 input);

extern fp32 fp32_deadline(fp32 Value, fp32 minValue, fp32 maxValue);

extern int16_t int16_deadline(int16_t Value, int16_t minValue, int16_t maxValue);

extern fp32 fp32_constrain(fp32 Value, fp32 minValue, fp32 maxValue);

extern int16_t int16_constrain(int16_t Value, int16_t minValue, int16_t maxValue);

extern fp32 loop_fp32_constrain(fp32 Input, fp32 minValue, fp32 maxValue);

extern fp32 theta_format(fp32 Ang);

extern fp32 Tyler_Sin(fp32 x);

extern fp32 get_fusion_XY_speed(fp32 vx, fp32 vy);

extern fp32 get_fusion_XY_direction(fp32 vx, fp32 vy, fp32 vxy, fp32 deadzone);

extern void get_fusion_XYZ(Fusion_Vector_t *vec, fp32 dh, fp32 dv, fp32 vz, bool_t just_spin_flag, int16_t direction);

extern fp32 get_error_angle_XYZ(fp32 xy_direction, fp32 z_direction);

extern void ramp_up(fp32 *receive, fp32 source, fp32 increase, fp32 k);

extern void ramp_up_with_two_gain(fp32 *receive, fp32 source, fp32 increase);

extern void ramp_up_with_limitation(fp32 *receive, fp32 source, fp32 increase, fp32 limit, fp32 k);

void fabs_limit(fp32 *x, fp32 Limit);

// 角度归一化函数，将角度限制在-180°到+180°范围内
fp32 angle_normalization(fp32 angle);
// 编码值归一化函数，将编码值限制在0到8192范围内
fp32 ecd_normalization(fp32 ecd);

#ifndef PI
#define PI  3.14159265358979f
#endif

#ifndef ABS
#define ABS(x) ( (x)>0?(x):-(x) )
#endif

#ifndef abs
#define abs(x) ( (x)>0?(x):-(x) )
#endif

#endif
