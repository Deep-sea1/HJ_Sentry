//
// Created by Pazfic on 2024/11/26.
//

#include "BMI088.h"


BMI088_t BMI088 = {
        // 初始化存储数据的数组
        .INS_Data[ACCEL] = {0.0f, 0.0f, 0.0f},
        .INS_Data[GYRO] = {0.0f, 0.0f, 0.0f},
        .INS_Quaternion = {0.0f, 0.0f, 0.0f, 0.0f},
        .INS_Angle = {0.0f, 0.0f, 0.0f},
};

// BMI088温度补偿参数数组
fp32 BMI088_Temperature_Compensation_Params[PARAMS] = {BMI088_TEMPARATURE_COMPENSATION_PID_KP,
                                                        BMI088_TEMPARATURE_COMPENSATION_PID_KI,
                                                        BMI088_TEMPARATURE_COMPENSATION_PID_KD,
                                                        BMI088_TEMPARATURE_COMPENSATION_MAX_INTEGRAL,
                                                        BMI088_TEMPARATURE_COMPENSATION_MAX_OUTPUT};


void BMI088_Init(void) {
    // 初始化温度补偿计算PID
    PID_Init(&BMI088.temp_compensation, BMI088_Temperature_Compensation_Params);
    // 阻塞式初始化BMI088
    while(BMI088_init());
    // 读取BMI088的初始数据
    BMI088_read(BMI088.real_data.gyro, BMI088.real_data.accel, &BMI088.real_data.temp);
    // 阻塞式恒温，只有当工作温度达标了才可以继续初始化相关内容，期间一直读取数据直到温度达标
    while(BMI088_Temperature_Compensation(BMI088.real_data.temp))
        BMI088_read(BMI088.real_data.gyro, BMI088.real_data.accel, &BMI088.real_data.temp);
}

bool_t BMI088_Temperature_Compensation(fp32 temperature) {
    // 默认采样时间为1ms，恒温目标为45度
    fp32 output = PID_Calc(&BMI088.temp_compensation, temperature,45.0f, 0.001f);
    // 输出为负值则直接输出0
    if(output < 0.0f) output = 0.0f;

    uint16_t compensation = (uint16_t)output;
    // 持续输出温度补偿
    imu_pwm_set(compensation);

    // 当前温度是否达到了工作温度
    if(40.0f > temperature) return 0;
    return 1;
}


