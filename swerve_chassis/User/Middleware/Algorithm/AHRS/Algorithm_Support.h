//
// Created by Pazfic on 2024/11/22.
//

/**
 * @brief 算法支持(条件编译)头文件
 * @How_to_use: 所有的算法相关头文件都包含了该文件，如果不想启用某个算法直接将下方的对应宏注释掉即可
 */


#ifndef ALGORITHM_SUPPORT_H
#define ALGORITHM_SUPPORT_H

// 是否启用简易前馈增益
#define Forward_Gain
// 是否启用变速比例因子PID
#define Variable_Speed_Proportion_PID
// 是否启用变速积分因子PID
#define Variable_Speed_Integral_PID
// 是否启用微分先行PID
#define Previous_Derivative_PID
// 是否启用积分分离PID
#define Integral_Separation_PID
// 是否启用结合OLS预测的PID前馈，真正意义上的前馈，使用最小二乘法OLS对补偿项拟合
#define Feedforward_With_OLS_PID



// 启用基于直接II形式的IIR二阶低通滤波器
#define Direct_Form_II_IIR_Filter
// 启用经典的一阶低通滤波器
#define Classic_One_Order_LowPass_Filter
// 启用FIR一阶低通滤波器
#define FIR_One_Order_LowPass_Filter







#endif //ALGORITHM_SUPPORT_H
