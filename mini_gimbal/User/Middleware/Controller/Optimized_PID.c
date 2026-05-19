/**
 * @file  Optimized_PID.c/.h
 * @brief Optimized PID algorithm based on the PID library of HanJiang's original framework.
 *        The main purpose is to optimize the response during the process of PID control and
 *        to increase the effect of the PID algorithm.
 *        基于Hanjiang战队初始框架PID库的优化PID算法。
 *        创建这个库的目的主要目的是为了优化PID控制过程中的响应，提升PID算法的效果。
 *
 * @note
 * @history
 *   Version    Date         Author            Notes
 *   0.1.0      2024.11.20   HanJiang-Pazfic   1. alpha test
 */

#include "Optimized_PID.h"
#include "arm_math.h"

void fabs_limit(fp32 *x, fp32 limit);

/* ******************* Private Function ********************** */
#ifdef Forward_Gain
    static fp32 FFC_Gain_Calc(FFC_PID_t *PID);
#endif
/* ****************** Public Function *********************** */

void PID_Init(Controller_t *PID, const fp32 parameters[PARAMS]) {
    PID->parameters[KP] = parameters[KP];
    PID->parameters[KI] = parameters[KI];
    PID->parameters[KD] = parameters[KD];
    PID->parameters[MAX_INTEGRAL] = parameters[MAX_INTEGRAL];
    PID->parameters[MAX_OUTPUT] = parameters[MAX_OUTPUT];

    PID->error[CURR] = 0.0f;
    PID->error[PREV] = 0.0f;

    PID->reference = 0.0f;

    PID->particle_p = 0.0f;
    PID->particle_i = 0.0f;
    PID->particle_d = 0.0f;

    PID->output = 0.0f;
}

fp32 PID_Calc(Controller_t *PID, fp32 feedback, fp32 reference, fp32 delta_t) {

    // 更新当前时刻的误差
    PID->reference = reference;
    PID->error[PREV] = PID->error[CURR];
    PID->error[CURR] = reference - feedback;

    PID->particle_p = PID->parameters[KP] * PID->error[CURR];
    // 梯形积分，更加精确的积分积累
    PID->particle_i += PID->parameters[KI] * (PID->error[PREV] + PID->error[CURR]) * delta_t / 2.0f;
    PID->particle_d = PID->parameters[KD] * (PID->error[CURR] - PID->error[PREV]) / delta_t;

    fabs_limit(&PID->particle_i, PID->parameters[MAX_INTEGRAL]);

    PID->output = PID->particle_p + PID->particle_i + PID->particle_d;
    fabs_limit(&PID->output, PID->parameters[MAX_OUTPUT]);

    return PID->output;
}

fp32 PID_Cascade_Calc(Controller_t *Inner_PID, Controller_t *Outer_PID, fp32 o_feedback, fp32 o_reference, fp32 i_feedback, fp32 delta_t) {

    fp32 outer_output = PID_Calc(Outer_PID, o_feedback, o_reference, delta_t);
    fp32 inner_output = PID_Calc(Inner_PID, i_feedback, outer_output, delta_t);

    return inner_output;
}

fp32 PID_Loop_Calc(Controller_t *PID, fp32 feedback, fp32 reference, fp32 delta_t, fp32 minval, fp32 maxval) {
    fp32 mid = (minval + maxval) / 2.0f;
    fp32 gap = reference - feedback;

    if(gap >= mid) {
        while(gap < minval || gap > maxval)
            gap -= maxval - minval;
        return PID_Calc(PID, -gap, 0, delta_t);
    } else if(gap <= -mid) {
        while(gap < minval || gap > maxval)
            gap += maxval - minval;
        return PID_Calc(PID, -gap, 0, delta_t);
    } else {
        return PID_Calc(PID, feedback, reference, delta_t);
    }
}

#ifdef Forward_Gain

    fp32 FFC_Gain_Calc(FFC_PID_t *PID) {
        // 计算前馈的增益
        fp32 result = PID->alpha * (PID->controller.reference - PID->prev_reference[0]) +
                    PID->beta * (PID->prev_reference[0] - PID->prev_reference[1]);
        // 更新前馈采样
        PID->prev_reference[1] = PID->prev_reference[0];
        PID->prev_reference[0] = PID->controller.reference;
        return result;
    }

    void PID_Init_FFC_Params(FFC_PID_t *PID, const fp32 params[PARAMS], fp32 alpha, fp32 beta) {
        PID_Init(&PID->controller, params);
        PID->alpha = alpha;
        PID->beta = beta;
    }

    fp32 PID_Calc_FFC(FFC_PID_t *PID, fp32 feedback, fp32 reference, fp32 delta_t) {
        // 计算控制器输出
        fp32 output = PID_Calc(&PID->controller, feedback, reference, delta_t);
        // 计算本次的前馈增益
        output += FFC_Gain_Calc(PID);
        // 输出限幅
        fabs_limit(&output, PID->controller.parameters[MAX_OUTPUT]);

        return output;
    }
#endif

#ifdef Variable_Speed_Proportion_PID

    void VSP_PID_Init(VSP_PID_t *VSP, const fp32 parameters[PARAMS], fp32 k0, fp32 k1, fp32 k2, fp32 min_kp) {
        PID_Init(&VSP->controller, parameters);
        VSP->k[0] = k0;
        VSP->k[1] = k1;
        VSP->k[2] = k2;
        VSP->minimum_kp = min_kp;
    }

    fp32 VSP_PID_Calc(VSP_PID_t *VSP, fp32 feedback, fp32 reference, fp32 delta_t) {
        VSP->controller.reference = reference;
        VSP->controller.error[PREV] = VSP->controller.error[CURR];
        VSP->controller.error[CURR] = reference - feedback;

        // 计算当前的比例因子
        VSP->controller.parameters[KP] = VSP->k[0] * log10f(VSP->k[1] * abs(VSP->controller.error[CURR])) + VSP->k[2];
        // 对比例因子限幅
        if(VSP->controller.parameters[KP] < VSP->minimum_kp) {
            VSP->controller.parameters[KP] = VSP->minimum_kp;
        }

        VSP->controller.particle_p = VSP->controller.parameters[KP] * VSP->controller.error[CURR];
        VSP->controller.particle_i += VSP->controller.parameters[KI] * (VSP->controller.error[PREV] + VSP->controller.error[CURR]) * delta_t / 2.0f;
        VSP->controller.particle_d = VSP->controller.parameters[KD] * (VSP->controller.error[CURR] - VSP->controller.error[PREV]) / delta_t;

        fabs_limit(&VSP->controller.particle_i, VSP->controller.parameters[MAX_INTEGRAL]);
        VSP->controller.output = VSP->controller.particle_p + VSP->controller.particle_i + VSP->controller.particle_d;
        fabs_limit(&VSP->controller.output, VSP->controller.parameters[MAX_OUTPUT]);

        return VSP->controller.output;
    }

#endif

#ifdef Variable_Speed_Integral_PID

    void VSI_PID_Init(VSI_PID_t *VSI, const fp32 parameters[PARAMS], fp32 (*func)(fp32, fp32)) {
        PID_Init(&VSI->pid, parameters);
        VSI->func = func;
    }

    fp32 VSI_PID_Calc(VSI_PID_t *VSI, fp32 feedback, fp32 reference, fp32 delta_t, fp32 alpha) {
        VSI->pid.reference = reference;
        VSI->pid.error[PREV] = VSI->pid.error[CURR];
        VSI->pid.error[CURR] = reference - feedback;

        VSI->pid.particle_p = VSI->pid.parameters[KP] * VSI->pid.error[CURR];
        // 计算变速积分
        fp32 integral = VSI->pid.parameters[KI] * (VSI->pid.error[PREV] + VSI->pid.error[CURR]) * delta_t / 2.0f;
        VSI->pid.particle_i += VSI->func(VSI->pid.error[CURR], alpha) * integral;

        VSI->pid.particle_d = VSI->pid.parameters[KD] * (VSI->pid.error[CURR] - VSI->pid.error[PREV]) / delta_t;

        fabs_limit(&VSI->pid.particle_i, VSI->pid.parameters[MAX_INTEGRAL]);
        VSI->pid.output = VSI->pid.particle_p + VSI->pid.particle_i + VSI->pid.particle_d;
        fabs_limit(&VSI->pid.output, VSI->pid.parameters[MAX_OUTPUT]);

        return VSI->pid.output;
    }


#endif

void fabs_limit(fp32 *x, fp32 limit) {
    if(*x > limit) {
        *x = limit;
    } else if(*x < -limit) {
        *x = -limit;
    }
}

