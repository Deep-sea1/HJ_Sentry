//
// Created by Pazfic on 2024/11/22.
//

/**
 * @brief 低通滤波器及支持算法
 * @author Pazfic
 * @note 命名规则: 低通滤波器LowPassFilter简写为LPFilter(LPF)，简写后的数字代表阶数，如LPFilter1_t表示一阶低通滤波器
 *                简写前的大写字母_为滤波器类型的缩写，如T_LPFilter1_t表示经典一阶低通滤波器，实现所依据的函数不同，调参也不同
 * @attention 低通滤波的使用必然会导致输出信号的衰减和延迟，当数据使用需要高度实时性或者当数据高频噪声实在会影响到数据可靠性时
 *            才需要考虑使用滤波平滑数据
 */

#ifndef LOWPASSFILTER_H
#define LOWPASSFILTER_H

#include "Struct_Typedef.h"
#include "Algorithm_Support.h"
#include "user_lib.h"
#include "math.h"

// 一阶低通滤波器
typedef struct __packed One_Order_LowPassFilter{

    fp32 input;             // 滤波输入
    fp32 output;            // 滤波输出
    fp32 alpha;             // 滤波器参数
    fp32 frame_period;      // 采样周期

}LPFilter1_t;

/**
 * @brief 初始化一阶低通滤波器，这个低通滤波算法是初始框架中的，仿真效果一般吧，用的久蛮可靠就是了
 * @param[in] filter            一阶低通滤波器结构体指针
 * @param[in] frame_period      采样周期
 * @param[in] alpha             滤波器参数
 * @retval None
 *
 * @note alpha的取值越大，滤波强度越大，采样周期时间越小，输出响应越平滑，但不能过小，会导致输出波形完全饱和失真
 */
void LPFilter1_Init(LPFilter1_t *filter, fp32 frame_period, fp32 alpha);

/**
 * @brief 更新一阶低通滤波器输出
 * @param[in] filter            一阶低通滤波器结构体指针
 * @param[in] input             输入信号
 * @retval None
 */
void LPFilter1_Update(LPFilter1_t *filter, fp32 input);

/**
 * @brief 重置一阶低通滤波器
 * @param[in] filter            一阶低通滤波器结构体指针
 */
void LPFilter1_Reset(LPFilter1_t *filter);

#ifdef Classic_One_Order_LowPass_Filter

    /**
     * @brief 经典一阶低通滤波实现，好用就好用在可以不需要知道准确的采样频率和截止频率，
     *        一个参数进行迭代就可以达到滤波效果，但相对的滤波后数据衰减会比较明显
     */
    typedef struct __packed One_Order_LowPassFilter_Classic{

        fp32 input;
        fp32 output;
        fp32 alpha;

    }C_LPFilter1_t;

    /**
     * @brief 初始化经典一阶低通滤波器
     * @param[in] filter            经典一阶低通滤波器结构体指针
     * @param[in] alpha             滤波器参数，范围[0,1]，可以黑盒也可以用以下公式计算:
     *                              alpha = 2*PI*fc*Ts/(2*PI*fc*Ts+1)
     *                              其中fc为截止频率，Ts为采样周期，注意是周期不是频率
     */
    void C_LPFilter1_Init(C_LPFilter1_t *filter, fp32 alpha);

    /**
     * @brief 精确初始化经典一阶低通滤波器
     * @param[in] filter            经典一阶低通滤波器结构体指针
     * @param[in] fc                截止频率
     * @param[in] Ts                采样周期
     */
     void C_LPFilter1_Accurate_Init(C_LPFilter1_t *filter, fp32 fc, fp32 Ts);

    /**
     * @brief 更新经典一阶低通滤波器输出
     * @param[in] filter            经典一阶低通滤波器结构体指针
     * @param[in] input             输入信号
     */
    void C_LPFilter1_Update(C_LPFilter1_t *filter, fp32 input);

    /**
     * @brief 重置经典一阶低通滤波器
     * @param[in] filter            经典一阶低通滤波器结构体指针
     */
    void C_LPFilter1_Reset(C_LPFilter1_t *filter);

#endif

#ifdef Direct_Form_II_IIR_Filter

    /**
     * @brief 基于直接II形式的IIR(无限脉冲响应)滤波器实现的二阶低通滤波器
     * @attention 启用二阶低通滤波需要对待滤波数据做傅里叶分析得到合理的截止频率
     */
    typedef struct __packed Two_Order_LowPassFilter{

        // 以下的两个频率其实不是必须的，为了方便调试追踪还是加上了
        fp32 sample_frequency;   // 采样频率
        fp32 cutoff_frequency;   // 截止频率

        fp32 alpha[2];           // 滤波器参数，预分母系数
        fp32 beta[3];            // 滤波器参数，预分子系数

        fp32 delay_element[2];   // 延迟元素，存储的是之前的滤波输出

        fp32 input;
        fp32 output;

    }IIR_LPFilter2_t;

    /**
     * @brief 初始化基于IIR滤波器的二阶低通滤波器
     * @param[in] filter            二阶低通滤波器结构体指针
     * @param[in] sfreq             采样频率
     * @param[in] cfreq             截止频率
     *
     * @note 截止频率的设置需要分析待处理信号的基波频率和可判定为高频扰动的频率，用matlab快速傅里叶分析即可
     *       对于同一待处理信号，采样频率越大滤波效果越好，但是采样频率得看情况设置，不修改任务时钟节拍发生
     *       频率的话采样频率一般不宜超过1000Hz，总的来说，二阶低通滤波器的滤波效果和跟踪效果都会强过一阶
     * @attention 采样频率不是想设多少就是多少，要看函数执行的频率，要看函数执行的频率，要看函数执行的频率！！！
     */
    void IIR_LPFilter2_Init(IIR_LPFilter2_t *filter, fp32 sfreq, fp32 cfreq);

    /**
     * @brief 更新基于IIR滤波器的二阶低通滤波器输出
     * @param[in] filter            二阶低通滤波器结构体指针
     * @param[in] input             输入信号
     */
    void IIR_LPFilter2_Update(IIR_LPFilter2_t *filter, fp32 input);

    /**
     * @brief 重置IIR二阶低通滤波器
     * @param[in] filter            二阶低通滤波器结构体指针
     */
    void IIR_LPFilter2_Reset(IIR_LPFilter2_t *filter);

#endif

#ifdef FIR_One_Order_LowPass_Filter



#endif


#endif //LOWPASSFILTER_H
