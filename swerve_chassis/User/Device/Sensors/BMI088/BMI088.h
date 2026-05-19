//
// Created by Pazfic on 2024/11/26.
//

#ifndef BMI088_H
#define BMI088_H

// 数据读取，通过SPI接口
#include "bsp_spi.h"
// 读取出的原始数据的处理
#include "Moving_Average_Filter.h"
#include "LowPassFilter.h"
// BMI088必须，下面分别是寄存器宏，中间组件和驱动
#include "BMI088reg.h"
#include "BMI088Middleware.h"
#include "BMI088driver.h"
// IMU温度补偿
#include "Optimized_PID.h"
#include "bsp_imu_pwm.h"


enum {
    ACCEL = 0,  // 加速度计数据
    GYRO,       // 陀螺仪数据
    VRU
};

enum {
    X = 0,     // X轴数据，加速度计上为X轴的加速度，陀螺仪对应的是ROLL轴数据
    Y,         // Y轴数据，加速度计上为Y轴的加速度，陀螺仪对应的是PITCH轴数据
    Z,         // Z轴数据，加速度计上为Z轴的加速度，陀螺仪对应的是YAW轴数据
    AXIS
};


/**
 * @brief BMI088数据结构
 * @note 包括从bmi088读取的数据、对原始数据处理的滤波器，温控PID、解算后的数据等
 */
typedef struct BMI088_Data {

    bmi088_real_data_t real_data;                      // 从bmi088读取的数据
    PID_t temp_compensation;                           // 温度补偿PID
    fp32 INS_Data[VRU][AXIS];                          // 处理过后的数据
    fp32 INS_Quaternion[4];                            // 姿态解算得到的四元数数据
    fp32 INS_Angle[AXIS];                              // 姿态解算得到的角度数据

}BMI088_t;

// BMI088的数据
extern BMI088_t BMI088;

/**
 * @brief 初始化BMI088
 */
void BMI088_Init(void);

/**
 * @brief     计算并输出BMI088的补偿温度
 * @param[in] temperature   当前IMU温度
 * @retval    1: success  0: fail
 * @note      BMI088的工作温度至少需要40°才不会产生很大的热噪声
 * @attention 初始化时需要写在一个死循环里，补偿达标之后再进行后续初始化，在任务中调用
 */
bool_t BMI088_Temperature_Compensation(fp32 temperature);





// BMI088温度补偿PID参数
extern fp32 BMI088_Temperature_Compensation_Params[PARAMS];

#endif //BMI088_H
