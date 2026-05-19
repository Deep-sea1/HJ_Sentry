//
// Created by Pazfic on 2025/4/30.
//

#ifndef MODELCONFIG_H
#define MODELCONFIG_H
// Based On Model: P_predict = m_0*torq*rpm + m_1*abs(rpm) + m_2*torq*torq + m_3

#define m_0_3508  0.00471456407415f
#define m_1_3508  0.00175976552524f
#define m_2_3508  1.66438173751f
#define m_3_3508  -0.232700839696f

#define m_0_6020 0.0950f    // (-0.076f)
#define m_1_6020 0.0003f    // 1.1848f
#define m_2_6020 8.3473f    // 0.0267f
#define m_3_6020 0.1410f  // 1.1336f

#endif
