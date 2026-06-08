/**
 * @file  Optimized_PID.c/.h
 * @brief Optimized PID algorithm based on the PID library of HanJiang's original framework.
 *        The main purpose is to optimize the response during the process of PID control and
 *        to increase the effect of the PID algorithm.
 *        基于Hanjiang战队初始框架PID库的优化PID算法。创建这个库的目的是为了优化PID控制过程中的响应，提升PID算法的效果。
 *
 * @note
 * @history
 *   Version    Date         Author            Notes
 *   0.1.0      2024.11.20   HanJiang-Pazfic   1. alpha test
 */

#ifndef OPTIMIZED_PID_H
#define OPTIMIZED_PID_H

#include "Struct_Typedef.h"
#include "arm_math.h"
#include "user_lib.h"

#define Variable_Speed_Proportion_PID

// 因为是跟随时域分离的所以命名为TIME
enum{
    PREV = 0,
    CURR = 1,
    TIME
};

enum {
    KP = 0,
    KI = 1,
    KD = 2,
    MAX_INTEGRAL = 3,
    MAX_OUTPUT = 4,
    PARAMS
};

typedef struct PID_Controller {

    fp32 parameters[PARAMS];        // 控制器参数
    fp32 error[TIME];               // 误差
    fp32 reference;                 // 目标值
    fp32 particle_p;                // 比例输出
    fp32 particle_i;                // 积分输出
    fp32 particle_d;                // 微分输出
    fp32 output;                    // 输出值

}Controller_t;

/**
 * @brief PID初始化
 * @param[in] PID         PID结构体指针
 * @param[in] parameters  PID参数数组头指针
 */
void PID_Init(Controller_t *PID, const fp32 parameters[PARAMS]);

/**
 * @brief PID计算
 * @param[in] PID         PID结构体指针
 * @param[in] feedback    反馈值
 * @param[in] reference   目标值
 * @param[in] delta_t     时间间隔
 * @retval                输出值
 */
fp32 PID_Calc(Controller_t *PID, fp32 feedback, fp32 reference, fp32 delta_t);

/**
 * @brief 参考PID串级计算，双环之间串联量未做处理
 * @param[in] Inner_PID         内环PID结构体指针
 * @param[in] Outer_PID         外环PID结构体指针
 * @param[in] o_reference       外环目标值
 * @param[in] o_feedback        外环反馈值
 * @param[in] i_feedback        内环反馈值
 * @param[in] delta_t           时间间隔
 * @retval                      输出值
 */
fp32 PID_Cascade_Calc(Controller_t *Inner_PID, Controller_t *Outer_PID, fp32 o_feedback, fp32 o_reference, fp32 i_feedback, fp32 delta_t);

/**
 * @brief 定上下限的PID计算
 * @param[in] PID         PID结构体指针
 * @param[in] feedback    反馈值
 * @param[in] reference   目标值
 * @param[in] delta_t     时间间隔
 * @param[in] minval      阈值下限
 * @param[in] maxval      阈值上限
 * @retval                输出值
 */
fp32 PID_Loop_Calc(Controller_t *PID, fp32 feedback, fp32 reference, fp32 delta_t, fp32 minval, fp32 maxval);

#ifdef Forward_Gain

    typedef struct PID_Controller_Forward_Gain {

        PID_t   controller;
        fp32    prev_reference[2];
        fp32    alpha;
        fp32    beta;

    }FFC_PID_t;

    /**
     * @brief 简易前馈增益初始化
     * @param[in] PID         PID结构体指针
     * @param[in] params      PID参数数组
     * @param[in] alpha       前馈增益α
     * @param[in] beta        前馈增益β
     */
    void PID_Init_FFC_Params(FFC_PID_t *PID, const fp32 params[PARAMS], fp32 alpha, fp32 beta);

    /**
     * @brief PID计算，带有简单的前馈增益，可以提高系统响应
     * @param[in] PID         PID结构体指针
     * @param[in] reference   目标值
     * @param[in] feedback    反馈值
     * @param[in] delta_t     时间间隔
     * @retval                输出值
     *
     * @note 实际上就是在PID计算的基础上，加上一个简单的前馈计算增益，这个增益的计算公式是:
     *       α*(r(t)-r(t-1))+β*(r(t-1)-r(t-2))
     */
    fp32 PID_Calc_FFC(FFC_PID_t *PID, fp32 reference, fp32 feedback, fp32 delta_t);
#endif

#ifdef Variable_Speed_Proportion_PID
    // 变速比例因子PID的结构体定义
    typedef struct Variable_Speed_Proportion_PID_Controller {

        Controller_t controller;
        // 变速比例因子增益，计算公式为: kp = k0*lg(k1*abs(error))+k2
        fp32 k[3];
        // 最小比例因子增益，避免误差过小导致的比例因子增益为0造成的震荡
        fp32 minimum_kp;

    }VSP_PID_t;

    /**
     * @brief 变速比例因子PID初始化
     * @param[in] VSP         变速比例因子PID结构体指针
     * @param[in] parameters  PID参数数组
     * @param[in] k0          比例因子增益1
     * @param[in] k1          比例因子增益2
     * @param[in] k2          比例因子增益3
     * @param[in] min_kp      最小比例因子增益
     */
    void VSP_PID_Init(VSP_PID_t *VSP, const fp32 parameters[PARAMS], fp32 k0, fp32 k1, fp32 k2, fp32 min_kp);

    /**
     * @brief 变速比例因子PID计算
     * @param[in] VSP         变速比例因子PID结构体指针
     * @param[in] feedback    反馈值
     * @param[in] reference   目标值
     * @param[in] delta_t     时间间隔
     * @retval                输出值
     */
    fp32 VSP_PID_Calc(VSP_PID_t *VSP, fp32 feedback, fp32 reference, fp32 delta_t);
#endif

#ifdef Variable_Speed_Integral_PID
    typedef struct Variable_Speed_Integral_PID_Controller {

        PID_t pid;
        fp32 (*func) (fp32, fp32);

    }VSI_PID_t;

    /**
     * @brief 默认的变速积分增益函数
     * @param[in] error       误差值
     * @param[in] alpha       变速积分增益
     * @retval                积分增益
     * @note 变速积分的计算，公式为: particle_i += Ki * error * func(error, alpha)，其中func默认的定义为1/(1+alpha*error)。
     *       这是个__weak函数，可以在文件内其他地方重定义，不过也可以自己重新写一个fp32 func(fp32, fp32)这样的函数赋给VSI中的函数指针
     */
    __weak fp32 VSI_Calc(fp32 error, fp32 alpha) {
        return 1.0f / (1.0f + alpha * error);
    }

    /**
     * @brief 变速积分的初始化
     * @param[in] VSI         变速积分PID结构体指针
     * @param[in] parameters  PID参数数组
     * @param[in] func        积分计算函数指针，默认的定义为1/(1+alpha*error)
     */
    void VSI_PID_Init(VSI_PID_t *VSI, const fp32 parameters[PARAMS], fp32 (*func)(fp32, fp32));

    /**
     * @brief 变速积分PID计算
     * @param[in] PID         变速积分PID结构体指针
     * @param[in] feedback    反馈值
     * @param[in] reference   目标值
     * @param[in] delta_t     时间间隔
     * @param[in] alpha       变速积分增益
     * @retval                输出值
     */
    fp32 VSI_PID_Calc(VSI_PID_t *PID, fp32 feedback, fp32 reference, fp32 delta_t, fp32 alpha);
#endif

#ifdef Previous_Derivative_PID
#endif

#ifdef Integral_Separation_PID
#endif

#ifdef Feedforward_With_OLS_PID

    #include "OLS.h"
    typedef struct FeedForward_With_OLS_PID_Controller {

        // 最小二乘法拟合器
        OLS_t ols;
        // 正常的PID结构体
        PID_t pid;

    }Feedforward_PID_t;

#endif

#endif //OPTIMIZED_PID_H
