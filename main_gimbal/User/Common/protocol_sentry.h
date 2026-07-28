#ifndef MAIN_GIMBAL_PROTOCOL_SENTRY_H
#define MAIN_GIMBAL_PROTOCOL_SENTRY_H

#include "struct_typedef.h"

/* ================================ 帧格式宏 ================================ */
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

/* ================================ 帧头结构体 ================================ */
#pragma pack(push, 1)

typedef struct
{
    uint8_t SOF;
    uint16_t data_length;
    uint8_t seq;
    uint8_t CRC8;
} frame_header_struct_t;

/* ================================ USB 命令 ID ================================ */
typedef enum
{
    CHASSIS_CTRL_CMD_ID             = 0x0101,
    VISION_CTRL_CMD_ID              = 0x0102,
    RECEIVE_COMPETITION_INFO_CMD_ID = 0x0103,
    MAIN_YAW_CTRL_CMD_ID            = 0x0106,
    BASE_ATTACK_CMD_ID              = 0x0107,
    ROBOT_NAV_INFO_ID               = 0x0108,
    ROBOT_POSE_ID                   = 0x0109,
    ROBOT_MODE_ID                   = 0x010A,
    SENTRY_POSTURE_CMD_ID           = 0x010B,
    TARGET_INFO_CMD_ID              = 0x010C,
} data_cmd_id_e;

/* ================================ CAN 导航转发 ID ================================ */
typedef enum
{
    CAN_NAV_CHASSIS_CTRL     = 0x310,
    CAN_NAV_MODE_CTRL        = 0x311,
    CAN_NAV_POSTURE_CMD      = 0x312,
    CAN_NAV_TARGET_INFO      = 0x313,
    CAN_NAV_COMPETITION_INFO = 0x314,
} can_nav_forward_id_e;

/* ================================ 解包状态机 ================================ */
typedef enum
{
    STEP_HEADER_SOF  = 0,
    STEP_LENGTH_LOW  = 1,
    STEP_LENGTH_HIGH = 2,
    STEP_FRAME_SEQ   = 3,
    STEP_HEADER_CRC8 = 4,
    STEP_DATA_CRC16  = 5,
} unpack_step_e;

typedef struct
{
    uint16_t       data_len;
    uint8_t        protocol_packet[REF_PROTOCOL_FRAME_MAX_SIZE];
    unpack_step_e  unpack_step;
    uint16_t       index;
} unpack_data_t;

typedef struct
{
    uint8_t end1;
    uint8_t end2;
} msg_end_info_t;

/* ================================ 导航数据结构体 ================================ */
typedef struct
{
    float vx;
    float vy;
} auto_chassis_ctrl_t;

typedef struct
{
    float main_yaw;
} main_yaw_ctrl_t;

typedef struct
{
    float yaw;
    int8_t flag;
} attack_base_t;

typedef struct
{
    uint8_t intention;
    uint16_t start_position_x;
    uint16_t start_position_y;
    int8_t delta_x[49];
    int8_t delta_y[49];
} navigation_info;

typedef struct
{
    float robot_pos_x;
    float robot_pos_y;
} robot_pose_t;

typedef enum
{
    PATROL_NORMAL       = 0x02,
    PATROL_ZONE_A       = 0x03,
    PATROL_ZONE_B       = 0x04,
    PATROL_ZONE_C       = 0x05,
    PATROL_ZONE_D       = 0x06,
    PATROL_ANTI_OUTPOST = 0x0B,
    PATROL_RELAX        = 0xFF,
} patrol_mode_t;

typedef struct RobotModeControl
{
    uint16_t chassis_Gyro;
    uint8_t patrol_Mode;
    uint8_t power_Mode;
} mode_control_t;

typedef struct
{
    uint8_t posture_cmd;
} sentry_posture_cmd_t;

typedef struct
{
    uint8_t state;
    uint8_t armor_name;
    float distance;
} target_info_t;

typedef struct
{
    uint8_t game_state;
    uint16_t stage_remain_time;
    uint32_t event_data;
    uint16_t our_outpost_hp;
    uint16_t enemy_outpost_hp;
    uint16_t remain_bullet;
    uint16_t our_sentry_hp;
    uint16_t our_base_hp;
    float target_position_x;
    float target_position_y;
    int8_t target_exist;
    uint16_t enemy_base_hp;
    uint8_t sentry_is_out_of_combat;
    uint8_t sentry_posture;
    uint8_t sentry_can_activate_rune;
    uint8_t sentry_is_enhanced_posture;
} receive_competition_info;

_Static_assert(sizeof(receive_competition_info) == 32U,
               "competition info payload size mismatch");

#pragma pack(pop)

#endif // MAIN_GIMBAL_PROTOCOL_SENTRY_H
