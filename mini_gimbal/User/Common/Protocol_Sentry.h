#ifndef ROBOMASTER_PROTOCOL_H
#define ROBOMASTER_PROTOCOL_H

#include "struct_typedef.h"
#include "referee_task.h"

#define HEADER_SOF 0xA5
#define REF_PROTOCOL_FRAME_MAX_SIZE         256
#define END1_SOF 0x0D
#define END2_SOF 0x0A

#define REF_PROTOCOL_HEADER_SIZE            sizeof(frame_header_struct_t)
#define REF_PROTOCOL_CMD_SIZE               2
#define REF_PROTOCOL_CRC16_SIZE             2
#define REF_HEADER_CRC_LEN                  (REF_PROTOCOL_HEADER_SIZE + REF_PROTOCOL_CRC16_SIZE)
#define REF_HEADER_CRC_CMDID_LEN            (REF_PROTOCOL_HEADER_SIZE + REF_PROTOCOL_CRC16_SIZE + sizeof(uint16_t))
#define REF_HEADER_CMDID_LEN                (REF_PROTOCOL_HEADER_SIZE + sizeof(uint16_t))
#define GIMBAL_CTRL_BASE_DATA_LEN           23U
#define GIMBAL_CTRL_MPC_DATA_LEN            31U

#pragma pack(push, 1)

typedef enum
{
    CHASSIS_CTRL_CMD_ID             = 0x0101,
    VISION_CTRL_CMD_ID              = 0x0102,
    RECEIVE_COMPETITION_INFO_CMD_ID = 0x0103,
    VISION_ID                       = 0x0104,
    REFEREE_CMD_ID                  = 0x0105,
    MAIN_YAW_CTRL_CMD_ID            = 0x0106,
    // BASE_ATTACK_CMD_ID              = 0x0107,
    // ROBOT_NAV_INFO_ID               = 0x0108,
    // ROBOT_POSE_ID                   = 0x0109,
    // ROBOT_MODE_ID                   = 0x010A,
    SENTRY_POSTURE_CMD_ID           = 0x010B,
    TARGET_INFO_CMD_ID              = 0x010C,   // 目标信息（跟踪/全向感知）
} data_cmd_id;

typedef enum
{
    CAN_NAV_CHASSIS_CTRL = 0x310,   // auto_chassis_ctrl_t (8B)
    // CAN_NAV_MAIN_YAW     = 0x311,   // main_yaw_ctrl_t (4B)
    // CAN_NAV_ATTACK_BASE  = 0x312,   // attack_base_t (5B)
    // CAN_NAV_INFO         = 0x313,   // navigation_info (~103B)
    // CAN_NAV_ROBOT_POSE   = 0x314,   // robot_pose_t (8B)
    CAN_NAV_MODE_CTRL    = 0x311,   // ModeControl_t (4B)
    CAN_NAV_POSTURE_CMD  = 0x312,   // sentry_posture_cmd_t (1B)
    CAN_NAV_TARGET_INFO  = 0x313,   // target_info_t (6B)
    CAN_NAV_COMPETITION_INFO = 0x314,   // receive_competition_info
} can_nav_forward_id_e;

typedef enum {
    CHASSIS_CTRL = 0,
    YAW_DATA = 1,
    REFEREE = 2,
    YAW_CTRL = 3,
    CHASSIS_DEBUG = 4,
}usart_send_id_e;

typedef struct
{
    float robot_pos_x;
    float robot_pos_y;
} robot_pose_t;

typedef struct
{
    float yaw;
    int8_t flag;
}attack_base_t;

typedef enum
{
    STEP_HEADER_SOF  = 0,
    STEP_LENGTH_LOW  = 1,
    STEP_LENGTH_HIGH = 2,
    STEP_FRAME_SEQ   = 3,
    STEP_HEADER_CRC8 = 4,
    STEP_DATA_CRC16  = 5,
} unpack_step_e;

//解包结构体
typedef struct
{
    frame_header_struct_t *p_header;
    uint16_t       data_len;
    uint8_t        protocol_packet[REF_PROTOCOL_FRAME_MAX_SIZE];
    unpack_step_e  unpack_step;
    uint16_t       index;
}     unpack_data_t;

typedef struct
{
    uint8_t end1;
    uint8_t end2;
} msg_end_info ;

typedef struct
{
    float vx;
    float vy;
    float vw;
}  chassis_odom_info_t;


//给视觉上发送的数据
typedef struct
{
    fp32 yaw;
    fp32 yaw_vel;
    fp32 main_yaw;
    fp32 pitch;
    fp32 pitch_vel;
    fp32 roll;
    fp32 quaternion[4];
    fp32 shoot_speed;

    uint16_t id;
    uint16_t bullet_count;
} vision_t;

//机器人控制数据
typedef struct
{
    float yaw;
    float yaw_vel;      // deg/s，目标 Yaw 角速度
    float yaw_acc;  // deg/s^2，目标 Yaw 角加速度
    float pitch;
    float pitch_vel;      // deg/s，目标 Pitch 角速度
    float pitch_acc;  // deg/s^2，目标 Pitch 角加速度
    float main_yaw;
    int8_t fire_command;
    int8_t fire_mode;
    int8_t target_lock;
}gimbal_ctrl_info_t;

_Static_assert(sizeof(gimbal_ctrl_info_t) == GIMBAL_CTRL_MPC_DATA_LEN,
               "gimbal_ctrl_info_t size must remain 31 bytes");

_Static_assert(sizeof(gimbal_ctrl_info_t) - sizeof(float) * 2U == GIMBAL_CTRL_BASE_DATA_LEN,
               "gimbal_ctrl_info_t base layout must remain 23 bytes");

typedef struct
{
    float main_yaw;
}main_yaw_ctrl_t;

typedef struct
{
    uint8_t game_state;       //比赛阶段信息
    uint16_t stage_remain_time;
    uint32_t event_data;
    uint16_t our_outpost_hp;  // 我方前哨站血量
    uint16_t enemy_outpost_hp;// 敌方前哨站血量
    uint16_t remain_bullet;   // 剩余发弹量
    uint16_t our_sentry_hp;
    uint16_t our_base_hp;
    float target_position_x;
    float target_position_y;
    int8_t target_exist;
    uint16_t enemy_base_hp;
    uint8_t sentry_is_out_of_combat;// 哨兵是否脱战
    uint8_t sentry_posture; // 哨兵当前姿态
    uint8_t sentry_can_activate_rune;// 哨兵是否可以激活符文
    uint8_t sentry_is_enhanced_posture;
}receive_competition_info;

_Static_assert(sizeof(receive_competition_info) == 32U,
               "competition info payload size mismatch");

typedef struct
{
    float   vx;
    float   vy;

}auto_chassis_ctrl_t;

typedef struct
{
    uint8_t intention;
    uint16_t start_position_x;
    uint16_t start_position_y;
    int8_t delta_x[49];
    int8_t delta_y[49];
}navigation_info;

typedef enum {
    PATROL_NORMAL       = 0x02,   // 正常巡逻范围
    PATROL_ZONE_A       = 0x03,   // 巡逻范围更小
    PATROL_ZONE_B       = 0x04,   // 待定
    PATROL_ZONE_C       = 0x05,   // 待定
    PATROL_ZONE_D       = 0x06,   // 待定
    PATROL_ANTI_OUTPOST = 0x0B,   // 反前哨的巡逻范围
    PATROL_RELAX        = 0xFF,   // 停止巡逻
}PatrolMode;

typedef struct RobotModeControl {
    uint16_t chassis_Gyro;   // 0: 不陀螺、1：陀螺、2：加速小陀螺
    uint8_t patrol_Mode;
    uint8_t power_Mode;   // 废除，还没配合
}ModeControl_t;

typedef struct
{
    uint8_t posture_cmd; // 1-3=普通进攻/防御/移动姿态，4-6=强化进攻/防御/移动姿态
} sentry_posture_cmd_t;

typedef struct
{
    uint8_t state;        // 0=无目标, 1=主摄跟踪中, 2=全向感知发现目标
    uint8_t armor_name;   // 0=one, 1=two, 2=three, 3=four, 4=five, 5=sentry, 6=outpost, 7=base
    float   distance;     // 距离（米）
} target_info_t;

typedef struct mode_data_for_Sentry {
    uint8_t fire_On;
    uint8_t gimbal_Mode;
    uint8_t patrol_Mode;
}Mode_Data_t;

#pragma pack(pop)

#endif //ROBOMASTER_PROTOCOL_H
