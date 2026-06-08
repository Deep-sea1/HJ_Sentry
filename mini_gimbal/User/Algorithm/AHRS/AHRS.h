//
// Created by xhuanc on 2021/11/14.
//

#ifndef DEMO1_AHRS_H
#define DEMO1_AHRS_H


#include "ahrs_middleware.h"



#define sampleFreq	1000.0f			// sample frequency in Hz
#define twoKpDef	(2.0f * 0.5f)	// 2 * proportional gain
#define twoKiDef	(2.0f * 0.0f)	// 2 * integral gain

 /**
  * @brief          ݼٶȵݣƵݽԪʼ
  * @param[in]      ҪʼԪ
  * @param[in]      ڳʼļٶȼ,(x,y,z)Ϊ λ m/s2
  * @param[in]      ڳʼĴƼ,(x,y,z)Ϊ λ uT
  * @retval         ؿ
  */
extern void AHRS_init(fp32 quat[4], const fp32 accel[3], const fp32 mag[3]);

/**
  * @brief          ǵݣٶȵݣƵݽԪ
  * @param[in]      ҪµԪ
  * @param[in]      ¶ʱʱ䣬̶ʱã1000HzΪ0.001f,
  * @param[in]      ڸµ,˳(x,y,z) λ rad
  * @param[in]      ڳʼļٶ,˳(x,y,z) λ m/s2
  * @param[in]      ڳʼĴ,˳(x,y,z) λ uT
  * @retval         1:³ɹ, 0:ʧ
  */
extern bool_t AHRS_update(fp32 quat[4],  fp32 timing_time,  fp32 gyro[3],  fp32 accel[3],  fp32 mag[3]);

/**
  * @brief          ԪСӦŷƫyaw
  * @param[in]      Ԫ飬ΪNULL
  * @retval         صƫyaw λ rad
  */
extern fp32 get_yaw(const fp32 quat[4]);

/**
  * @brief          ԪСӦŷǸ pitch
  * @param[in]      Ԫ飬ΪNULL
  * @retval         صĸ pitch λ rad
  */
extern fp32 get_pitch(const fp32 quat[4]);
/**
  * @brief          ԪСӦŷǺ roll
  * @param[in]      Ԫ飬ΪNULL
  * @retval         صĺ roll λ rad
  */
extern fp32 get_roll(const fp32 quat[4]);

/**
  * @brief          ԪСӦŷyawpitchroll
  * @param[in]      Ԫ飬ΪNULL
  * @param[in]      صƫyaw λ rad
  * @param[in]      صĸpitch  λ rad
  * @param[in]      صĺroll λ rad
  */
extern void get_angle(const fp32 quat[4], fp32 *yaw, fp32 *pitch, fp32 *roll);
/**
  * @brief          صǰٶ
  * @param[in]
  * @retval         ٶ λ m/s2
  */
extern fp32 get_carrier_gravity(void);


extern void MahonyAHRSupdate(float q[4], float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz) ;
extern void MahonyAHRSupdateIMU(float q[4], float gx, float gy, float gz, float ax, float ay, float az) ;
#endif

