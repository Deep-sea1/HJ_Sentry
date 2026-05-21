//
// Created by xhuanc on 2021/11/14.
//

#ifndef DEMO1_AHRS_MIDDLEWARE_H
#define DEMO1_AHRS_MIDDLEWARE_H
#include "struct_typedef.h"
//���� NULL
#ifndef NULL
#define NULL 0
#endif

//����PI ֵ
#ifndef PI
#define PI 3.14159265358979f
#endif

//���� �Ƕ�(��)ת���� ���ȵı���
//#ifndef MOTOR_ANGLE_TO_RAD
//#define MOTOR_ANGLE_TO_RAD 0.01745329251994329576923690768489f
//#endif

//���� ���� ת���� �Ƕȵı���
#ifndef RAD_TO_ANGLE
#define RAD_TO_ANGLE 57.295779513082320876798154814105f
#endif

extern void ahrs_get_height(fp32 *high);
extern void ahrs_get_latitude(fp32 *latitude);
extern fp32 ahrs_inv_sqrt(fp32 num);
extern fp32 ahrs_sinf(fp32 angle);
extern fp32 ahrs_cosf(fp32 angle);
extern fp32 ahrs_tanf(fp32 angle);
extern fp32 ahrs_asinf(fp32 sin);
extern fp32 ahrs_acosf(fp32 cos);
extern fp32 ahrs_atan2f(fp32 y, fp32 x);
#endif //DEMO1_AHRS_MIDDLEWARE_H
