// Created by xhuanc on 2021/10/23.
//

#ifndef _REFEREE_H_
#define _REFEREE_H_
#include "Struct_Typedef.h"
#include "stdbool.h"

#define REFREE_HEADER_SOF 0xA5

#define REF_PROTOCOL_HEADER_SIZE            sizeof(frame_header_struct_t)
#define REF_PROTOCOL_CMD_SIZE               2
#define REF_PROTOCOL_CRC16_SIZE             2
#define REF_HEADER_CRC_LEN                  (REF_PROTOCOL_HEADER_SIZE + REF_PROTOCOL_CRC16_SIZE)
#define REF_HEADER_CRC_CMDID_LEN            (REF_PROTOCOL_HEADER_SIZE + REF_PROTOCOL_CRC16_SIZE + sizeof(uint16_t))
#define REF_HEADER_CMDID_LEN                (REF_PROTOCOL_HEADER_SIZE + sizeof(uint16_t))
#define REFEREE_BUFFER_SIZE     512

#define LEN_HEADER 5

//通信协议格式 位移量
typedef enum
{
    FRAME_HEADER= 0,
    CMD_ID               = 5,
    DATA                 = 7,
}RefereeFrameOffset;

// frame_header 格式
typedef enum
{
    SOF          = 0,//起始位
    DATA_LENGTH  = 1,//帧内数据长度,根据这个来获取数据长度
    SEQ          = 3,//包序号
    CRC8         = 4 //CRC8
}FrameHeaderOffset;

//裁判系统命令ID
/***************命令码ID********************
    /服务器→全体机器人  常规链路
	ID: 0x0001  Byte:  11   比赛状态数据       		发送频率 1Hz
	ID: 0x0002  Byte:  1    比赛结果数据         		比赛结束后发送
	ID: 0x0003  Byte:  20   比赛机器人血量数据   		3Hz发送       **

    /服务器→己方全体机器人  常规链路
	ID: 0x0101  Byte:  4    场地事件数据   		    1Hz事件改变后发送
	ID: 0x0105  Byte:  3    飞镖发射相关数据           1Hz

    /服务器→被判罚方全体机器人  常规链路
    ID: 0X0104  Byte:  3    裁判警告数据              1Hz

    /主控模块→对应机器人     常规链路
	ID: 0X0201  Byte: 17    机器人性能体系数据        	10Hz
	ID: 0X0202  Byte: 14    实时功率热量数据   		10Hz
	ID: 0x0203  Byte: 16    机器人位置数据           	1Hz

    /服务器→对应机器人     常规链路
	ID: 0x0204  Byte:  8    机器人增益数据           	3Hz增益状态改变后发送

	/主控模块→对应机器人     常规链路
	ID: 0x0206  Byte:  1    伤害状态数据           	伤害发生后发送
	ID: 0x0207  Byte:  7    实时射击数据           	子弹发射后发送


	ID: 0x0208  Byte:  8    弹丸剩余数量  仅英雄 空中机器人 哨兵 步兵 10Hz
	ID: 0x0209  Byte:  5    机器人RFID状态               3Hz
    ID: 0x020B  Byte:  40   地面机器人位置数据   仅哨兵     1Hz
    ID: 0x020D  Byte: 14    自主决策信息同步    仅哨兵     1Hz

    ID: 0x0301  Byte:  118  机器人间交互数据               发送方触发发送,上限为30Hz
    ID: 0x0302  Byte:  30   自定义控制器与机器人交互数据（图传）    30Hz发送端触发发送
    ID: 0x0303  Byte:  15   选手端小地图交互数据          选手端触发发送
    ID: 0x0305  Byte:  48   选手端小地图接收雷达数据       5Hz
    ID: 0x0306  Byte:  8    自定义控制器与选手端交互数据（常规）  30Hz
    ID: 0x0307  Byte:  103  选手端小地图接收哨兵数据        1Hz
    ID: 0x0308  Byte:  34   选手端小地图接收机器人数据       3Hz

    /图传链路
    ID: 0x0309  Byte:  30   自定义控制器接收机器人数据       10Hz
    ID：0x0310  Byte:  300   机器人发送给自定义客户端的数据   50Hz
    ID：0x0311  Byte:  30   自定义客户端发送给机器人的自定义指令 75Hz
    ID: 0X0F01  Byte:1      设置图传出图信道               1Hz
    ID：0x0F02  Byte：1      查询当前出图信道               2Hz
    /雷达无线链路
    ID：0x0A01  Byte：24     对方机器人的位置坐标             10Hz
    ID：0x0A02  Byte：12     对方机器人的血量信息             10Hz
    ID：0x0A03  Byte：10     对方机器人的剩余发弹量信息        10Hz
    ID：0x0A04  Byte：8      对方队伍的宏观状态信息           10Hz
    ID：0x0A05  Byte：41     对方各机器人当前增益效果         10Hz
    ID：0x0A06  Byte：6      对方干扰波密钥                 10Hz
*/

typedef enum
{
    Referee_ID_game_status                  = 0x0001,//比赛状态数据
    Referee_ID_game_result                  = 0x0002,//比赛结果数据
    Referee_ID_game_robot_hp               	= 0x0003,//比赛机器人存活数据
    Referee_ID_event_data  					= 0x0101,//场地事件数据
    Referee_ID_referee_warning 	            = 0x0104,//裁判系统警告数据
    Referee_ID_dart_info                    = 0x0105, //飞镖发射相关数据


    Referee_ID_robot_status    	                  = 0x0201,//机器人状态数据
    Referee_ID_power_heat_data    			      = 0x0202,//实时功率热量数据
    Referee_ID_robot_pos        		          = 0x0203,//机器人位置数据
    Referee_ID_buff					              = 0x0204,//机器人增益数据
    Referee_ID_hurt_data					      = 0x0206,//伤害状态数据
    Referee_ID_shoot_data					      = 0x0207,//实时射击数据
    Referee_ID_projectile_allowance               = 0x0208,//剩余发射数
    Referee_ID_rfid_status					      = 0x0209,//机器人RFID状态，3Hz
    Referee_ID_dart_client_cmd                    = 0x020A,//飞镖机器人客户端指令, 10Hz
    Referee_ID_ground_robot_position              = 0x020B,//机器人位置数据
    Referee_ID_radar_mark_data                    = 0x020C,//雷达标记进度数据
    Referee_ID_sentry_info                        = 0x020D,//哨兵自主决策信息同步
    Referee_ID_radar_info                         = 0x020E,//雷达自主决策信息同步


    Referee_ID_robot_interactive_data	          = 0x0301,//机器人交互数据，——发送方触发——发送 10Hz
    Referee_ID_custom_robt_data                   = 0x0302,//自定义控制器交互数据接口，通过——客户端触发——发送 图传 30Hz
    Referee_ID_map_command 				          = 0x0303,//客户端小地图交互数据，——触发发送——
    // Referee_ID_remote_control                     = 0x0304,//键盘、鼠标信息，通过——图传串口——发送
    Referee_ID_map_robot_data                     = 0x0305,//选手端小地图接收雷达数据
    Referee_ID_custom_client_data                 = 0x0306,//自定义控制器与选手端交互数据
    Referee_ID_map_data                           = 0x0307,//选手端小地图接收哨兵数据
    Referee_ID_custom_info                        = 0x0308,//选手端小地图接收机器人数据
    Referee_ID_robot_custom_data                  = 0x0309, // 自定义控制器接收机器人数据
    Referee_ID_robot_custom_data_2                = 0x0310, // 机器人发送给自定义客户端的数据
    Referee_ID_robot_custom_cmd                   = 0x0311, // 自定义客户端发送给机器人的自定义指令

    // -------- V1.1.0 新增雷达无线链路 --------
    Referee_ID_radar_enemy_pos                    = 0x0A01,// 对方机器人位置坐标
    Referee_ID_radar_enemy_hp                     = 0x0A02,// 对方机器人血量
    Referee_ID_radar_enemy_ammo                   = 0x0A03,// 对方机器人弹量
    Referee_ID_radar_enemy_global_state           = 0x0A04,// 对方宏观状态
    Referee_ID_radar_enemy_buff                   = 0x0A05,// 对方增益效果
    Referee_ID_radar_enemy_key                    = 0x0A06,// 对方干扰波密钥
    // ----------------------------------------
    Referee_ID_vtm_set_channel                    = 0x0F01, // 设置图传信道
    Referee_ID_vtm_get_channel                    = 0x0F02, // 查询图传信道
//    IDCustomData,
}referee_cmd_id_t;

//裁判系统各命令的数据长度
typedef enum
{
    /* Std */
    Referee_LEN_FRAME_HEAD 	                 = 5,	// 帧头长度
    Referee_LEN_CMD_ID 		                 = 2,	// 命令码长度
    Referee_LEN_FRAME_TAIL 	                 = 2,	// 帧尾CRC16
    /* Ext */

    Referee_LEN_game_status       				= 11,	//0x0001
    Referee_LEN_game_result       				= 1,	//0x0002
    Referee_LEN_game_robot_hp       		    = 20,	//0x0003  比赛机器人血量数据

    Referee_LEN_event_data  					= 4,	//0x0101  场地事件数据
    Referee_LEN_referee_warning                 = 3,                 //裁判系统警告 0x0104
    Referee_LEN_dart_info                       = 3,                 //飞镖发射口倒计时 0x0105

    Referee_LEN_robot_status    			    = 17,	//0x0201    机器人性能体系数据
    Referee_LEN_power_heat_data   				= 14,	//0x0202    实时功率热量数据
    Referee_LEN_game_robot_pos        			= 16,	//0x0203    机器人位置数据
    Referee_LEN_buff        				    =  8,	//0x0204    机器人增益数据
    Referee_LEN_hurt_data        				=  1,	//0x0206    伤害状态数据
    Referee_LEN_shoot_data       				=  7,	//0x0207	实时射击数据
    Referee_LEN_projectile_allowance            =  8,    //0x0208    剩余发射数
    Referee_LEN_rfid_status					    =  5,    //0x0209    RFID模块状态
    Referee_LEN_dart_client_cmd                 =  6,    //0x020A    飞镖选手端指令数据
    Referee_LEN_ground_robot_position           = 40,   //0x020B    地面机器人数据
    Referee_LEN_radar_mark_data                 =  2,    //0x020C    雷达标记进度数据
    Referee_LEN_sentry_info                     = 14,    //0x020D    哨兵自主决策信息同步
    Referee_LEN_radar_info                      =  1,    //0x020E    雷达自主决策信息同步

    Referee_LEN_custom_robt_data                = 30,
    Referee_LEN_robot_interactive_data          = 118,
    Referee_LEN_map_command                     = 15,
    Referee_LEN_map_robot_data                  = 48,
    Referee_LEN_custom_client_data              = 8,
    Referee_LEN_map_data                        = 103,
    Referee_LEN_custom_info                     = 34,
    Referee_LEN_robot_custom_data               = 30,
    Referee_LEN_robot_custom_data_2             = 300,
    Referee_LEN_robot_custom_cmd                = 30,


    Referee_LEN_vtm_set_channel                 = 1,    //0x0F01    设置图传信道
    Referee_LEN_vtm_get_channel                 = 1,    //0x0F02    查询图传信道

    // -------- V1.1.0 新增长度 --------
    Referee_LEN_radar_enemy_pos                 = 24,   // 0x0A01
    Referee_LEN_radar_enemy_hp                  = 12,   // 0x0A02
    Referee_LEN_radar_enemy_ammo                = 10,   // 0x0A03
    Referee_LEN_radar_enemy_global_state        = 8,    // 0x0A04
    Referee_LEN_radar_enemy_buff                = 41,   // 0x0A05
    Referee_LEN_radar_enemy_key                 = 6,    // 0x0A06
    // --------------------------------

}RefereeDataLength;


typedef enum{
    Referee_hero_red       = 1,
    Referee_engineer_red   = 2,
    Referee_infantry3_red  = 3,
    Referee_infantry4_red  = 4,
    Referee_infantry5_red  = 5,
    Referee_plane_red      = 6,
    Referee_sentry_red     = 7,

    Referee_hero_blue      = 101,
    Referee_engineer_blue  = 102,
    Referee_infantry3_blue = 103,
    Referee_infantry4_blue = 104,
    Referee_infantry5_blue = 105,
    Referee_plane_blue     = 106,
    Referee_sentry_blue    = 107,
}Referee_robot_ID;

typedef enum {
    SENTRY_POSTURE_NONE    = 0,
    SENTRY_POSTURE_ATTACK  = 1, // 进攻姿态
    SENTRY_POSTURE_DEFENSE = 2, // 防御姿态
    SENTRY_POSTURE_MOBILE  = 3, // 移动姿态
    SENTRY_POSTURE_ENHANCED_ATTACK  = 4, // 强化进攻姿态
    SENTRY_POSTURE_ENHANCED_DEFENSE = 5, // 强化防御姿态
    SENTRY_POSTURE_ENHANCED_MOBILE  = 6, // 强化移动姿态
} Sentry_Posture_e;



typedef struct {

    bool static_update;//静态元素是否要刷新
    uint8_t gimbal_mode;//云台模式 是人控 还是自控（自控是打符还是自瞄)
    uint8_t steering_wheel_control_mode_e;//
    uint8_t block_warning;//堵弹警告
    uint8_t shoot_heat_limit;//当前热量限制
    fp32 super_cap_value;//超级电容值

}ui_robot_status_t;//机器人状态结构体 如果陀螺是否打开,弹舱是否打开，自瞄是否打开等信息
//裁判系统帧头结构体
typedef  struct
{
    uint8_t SOF;
    uint16_t data_length;
    uint8_t seq;
    uint8_t CRC8;
}__packed frame_header_struct_t;


/* ID: 0x0001  Byte:  11    比赛状态数据 */
typedef  struct
{
    uint8_t game_type : 4;
    uint8_t game_progress : 4;
    uint16_t stage_remain_time;
    uint64_t SyncTimeStamp;
} __packed game_state_t;


/* ID: 0x0002  Byte:  1    比赛结果数据 */
typedef  struct
{
    uint8_t winner;
}__packed  game_result_t;


/* ID: 0x0003  Byte: 20    比赛机器人血量数据 */
typedef  struct
{
    uint16_t ally_1_robot_HP;
    uint16_t ally_2_robot_HP;
    uint16_t ally_3_robot_HP;
    uint16_t ally_4_robot_HP;
    int16_t damage_difference;
    uint16_t ally_7_robot_HP;
    uint16_t ally_outpost_HP;
    uint16_t ally_base_HP;
    uint16_t enemy_outpost_HP;
    uint16_t enemy_base_HP;
} __packed game_robot_HP_t;




/* ID: 0x0101  Byte:  4    场地事件数据 */
typedef  struct
{
    uint32_t event_data;
} __packed event_data_t;


// /* ID: 0x0102  Byte:  4    场地补给站动作标识数据 */
// typedef  struct
// {
//     uint8_t supply_projectile_id;//reserved
//     uint8_t supply_robot_id;
//     uint8_t supply_projectile_step;
//     uint8_t supply_projectile_num;
// } __packed ext_supply_projectile_action_t;


/* ID: 0x0104  Byte: 3   裁判系统警告信息 */
typedef struct
{
    uint8_t level;
    uint8_t offending_robot_id;
    uint8_t count;
} __packed  referee_warning_t;


/* ID: 0x0105  Byte:  3    飞镖发射状态 */
typedef  struct
{
    uint8_t dart_remaining_time;
    uint16_t dart_info;
} __packed dart_status_t;


typedef struct
{
    uint32_t confirm_resurrection : 1;     // Bit 0: 确认复活
    uint32_t exchange_resurrection : 1;    // Bit 1: 确认兑换立即复活
    uint32_t exchange_ammo_num : 11;       // Bit 2-12: 将要兑换的允许发弹量
    uint32_t remote_ammo_times : 4;        // Bit 13-16: 远程兑换允许发弹量请求次数
    uint32_t remote_hp_times : 4;          // Bit 17-20: 远程兑换血量请求次数
    uint32_t posture_cmd : 3;              // Bit 21-23: 姿态指令，1-6
    uint32_t activate_rune : 1;            // Bit 24: 确认激活能量机关
    uint32_t reserved : 7;                 // Bit 25-31: 保留位
} __packed sentry_decision_t;

/* ID: 0X0201  Byte: 17    机器人状态数据 */
typedef struct
{
    uint8_t robot_id;
    uint8_t robot_level;
    uint16_t current_HP;
    uint16_t maximum_HP;
    uint16_t shooter_barrel_cooling_value;
    uint16_t shooter_barrel_heat_limit;
    uint16_t chassis_power_limit;
    float bullet_speed_limit;

    uint8_t power_management_gimbal_output : 1;
    uint8_t power_management_chassis_output : 1;
    uint8_t power_management_shooter_output : 1;
} __packed robot_status_t;


/* ID: 0X0202  Byte: 14    实时功率热量数据 */
typedef  struct
{
    uint16_t reserved1;
    uint16_t reserved2;
    float    reserved3;
    uint16_t buffer_energy;
    uint16_t shooter_17mm_1_barrel_heat;
    uint16_t shooter_42mm_barrel_heat;
} __packed power_heat_data_t;


/*  Byte: 6   下发实时功率数据 */
typedef  struct
{
    float chassis_power;
    uint16_t buffer_energy;
} __packed chassis_power_t;

/* ID: 0x0203  Byte: 16    机器人位置数据 */
typedef  struct
{
    float x;
    float y;
    float angle;
    uint8_t reserved[4]; // 协议总览规定的 4 字节保留位
} __packed robot_pos_t;


/* ID: 0x0204  Byte: 8     机器人增益数据 */
typedef  struct
{
    uint8_t  recovery_buff;
    uint16_t  cooling_buff;
    uint8_t  defence_buff;
    uint8_t  vulnerability_buff;
    uint16_t attack_buff;
    uint8_t  remaining_energy;
} __packed buff_t;





/* ID: 0x0206  Byte:  1    伤害状态数据 */
typedef struct Hurt_Origin
{
    uint8_t armor_id : 4;
    uint8_t HP_deduction_reason : 4;
} __packed hurt_data_t;


/* ID: 0x0207  Byte:  7    实时射击数据 */
typedef struct
{
    uint8_t bullet_type;
    uint8_t shooter_number;  //发射机构是17还是42
    uint8_t launching_frequency;
    float initial_speed;
}__packed  ext_shoot_data_t;

typedef struct
{
    float bullet_speed_left;
    uint16_t mini_bullet;
    uint8_t game_progress;
    uint8_t robot_id;
}shoot_data_t;

typedef struct{
    uint16_t current_heat;
}shoot_heat_data_t;

/* ID: 0x0208  Byte:  8    子弹剩余数量 */
typedef  struct
{
    uint16_t projectile_allowance_17mm;
    uint16_t projectile_allowance_42mm;
    uint16_t remaining_gold_coin;//金币剩余
    uint16_t projectile_allowance_fortress; //堡垒增益点提供的储备 17mm 弹丸允许发弹量
} __packed projectile_allowance_t;

/* ID: 0x0209  Byte:  5 	机器人RFID状态 */
typedef  struct
{
    uint32_t rfid_status;
    uint8_t  rfid_status_2; //新增
} __packed rfid_status_t;

/* ID: 0x020A  Byte:  6     飞镖选手端指令数据 */
typedef  struct{
    uint8_t dart_launch_opening_status;
    uint8_t reserved;
    uint16_t target_change_time;
    uint16_t latest_launch_cmd_time;
}__packed dart_client_cmd_t; //LEN_DART_CLIENT_DIRECTIVE  表3-19


/* ID: 0x020B   Byte: 40    地面机器人位置数据 */
typedef struct
{
    float hero_x;
    float hero_y;
    float engineer_x;
    float engineer_y;
    float standard_3_x;
    float standard_3_y;
    float standard_4_x;
    float standard_4_y;
    float reserved1;
    float reserved2;
}__packed ground_robot_position_t;


/* ID: 0x020C   Byte: 2     雷达标记进度数据 */
typedef struct
{
    uint16_t mark_progress;
}__packed radar_mark_data_t;

typedef enum
{
    RADAR_MARK_ENEMY_HERO_VULNERABLE       = (1U << 0),
    RADAR_MARK_ENEMY_ENGINEER_VULNERABLE   = (1U << 1),
    RADAR_MARK_ENEMY_INFANTRY3_VULNERABLE  = (1U << 2),
    RADAR_MARK_ENEMY_INFANTRY4_VULNERABLE  = (1U << 3),
    RADAR_MARK_ENEMY_AERIAL_SPECIAL        = (1U << 4),
    RADAR_MARK_ENEMY_SENTRY_VULNERABLE     = (1U << 5),
    RADAR_MARK_ALLY_HERO_SPECIAL           = (1U << 6),
    RADAR_MARK_ALLY_ENGINEER_SPECIAL       = (1U << 7),
    RADAR_MARK_ALLY_INFANTRY3_SPECIAL      = (1U << 8),
    RADAR_MARK_ALLY_INFANTRY4_SPECIAL      = (1U << 9),
    RADAR_MARK_ALLY_AERIAL_SPECIAL         = (1U << 10),
    RADAR_MARK_ALLY_SENTRY_SPECIAL         = (1U << 11),
    RADAR_MARK_ENEMY_AERIAL_AIMED          = (1U << 12),
    RADAR_MARK_ENEMY_AERIAL_COUNTERED      = (1U << 13),
    RADAR_MARK_ALLY_AERIAL_AIMED           = (1U << 14),
    RADAR_MARK_ALLY_AERIAL_COUNTERED       = (1U << 15),
} radar_mark_mask_e;

/* ID: 0x020D   Byte: 14    哨兵自主决策信息同步 (V2.0.0) */
typedef struct
{
    uint32_t exchange_ammo_num : 11;         // Bit 0-10: 成功兑换的发弹量
    uint32_t remote_ammo_times : 4;          // Bit 11-14: 成功远程兑换发弹量的次数
    uint32_t remote_hp_times : 4;            // Bit 15-18: 成功远程兑换血量的次数
    uint32_t can_free_resurrect : 1;         // Bit 19: 是否可以确认免费复活
    uint32_t can_pay_resurrect : 1;          // Bit 20: 是否可以兑换立即复活
    uint32_t buy_resurrect_gold : 10;        // Bit 21-30: 兑换立即复活需要花费的金币数
    uint32_t reserved_1 : 1;                 // Bit 31: 保留
} __packed sentry_info_1_t;

typedef struct
{
    uint16_t is_out_of_combat : 1;           // Bit 0: 脱战状态
    uint16_t team_ammo_exchange_left : 11;   // Bit 1-11: 队伍 17mm 允许发弹量剩余可兑换数
    uint16_t posture : 2;                    // Bit 12-13: 哨兵当前姿态
    uint16_t can_activate_rune : 1;          // Bit 14: 能量机关是否能够进入正在激活状态
    uint16_t is_enhanced_posture : 1;        // Bit 15: 当前是否为强化姿态
} __packed sentry_info_2_t;

typedef struct
{
    uint8_t attack_duration;                  // 普通进攻姿态弱化前剩余时长，秒
    uint8_t defense_duration;                 // 普通防御姿态弱化前剩余时长，秒
    uint8_t mobile_duration;                  // 普通移动姿态弱化前剩余时长，秒
    uint8_t reserved_1;
    uint8_t enhanced_attack_duration;         // 强化进攻姿态剩余时长，秒
    uint8_t enhanced_defense_duration;        // 强化防御姿态剩余时长，秒
    uint8_t enhanced_mobile_duration;         // 强化移动姿态剩余时长，秒
    uint8_t reserved_2;
} __packed sentry_info_3_t;

typedef struct
{
    sentry_info_1_t info1; // 对应 4 字节的 sentry_info
    sentry_info_2_t info2; // 对应 2 字节的 sentry_info_2
    sentry_info_3_t info3; // 对应 8 字节的 sentry_info_3
} __packed sentry_info_t;

/* ID: 0x020E   Byte: 1     雷达自主决策信息同步 */
typedef  struct
{
    uint8_t radar_info;
}__packed radar_info_t;

// ================= V1.1.0 新增雷达无线链路结构体 =================

/* ID: 0x0A01  Byte: 24   对方机器人的位置坐标  */
typedef struct
{
    uint16_t hero_x;            // 对方英雄x
    uint16_t hero_y;            // 对方英雄y
    uint16_t engineer_x;        // 对方工程x
    uint16_t engineer_y;        // 对方工程y
    uint16_t infantry_3_x;      // 对方3号步兵x
    uint16_t infantry_3_y;      // 对方3号步兵y
    uint16_t infantry_4_x;      // 对方4号步兵x
    uint16_t infantry_4_y;      // 对方4号步兵y
    uint16_t plane_x;           // 对方空中机器人x (原文16-18字节)
    uint16_t plane_y;           // 对方空中机器人y
    uint16_t sentry_x;          // 对方哨兵x
    uint16_t sentry_y;          // 对方哨兵y
} __packed radar_enemy_pos_t;

/* ID: 0x0A02  Byte: 12   对方机器人的血量信息  */
typedef struct
{
    uint16_t enemy_1_robot_HP;  // 对方英雄
    uint16_t enemy_2_robot_HP;  // 对方工程
    uint16_t enemy_3_robot_HP;  // 对方3号
    uint16_t enemy_4_robot_HP;  // 对方4号
    uint16_t reserved;          // 保留位
    uint16_t enemy_7_robot_HP;  // 对方哨兵
} __packed radar_enemy_hp_t;

/* ID: 0x0A03  Byte: 10   对方机器人的剩余发弹量信息  */
typedef struct
{
    uint16_t enemy_hero_bullet; // 对方1号允许发弹量
    uint16_t enemy_inf3_bullet; // 对方3号允许发弹量
    uint16_t enemy_inf4_bullet; // 对方4号允许发弹量
    uint16_t enemy_plane_bullet;// 对方6号允许发弹量
    uint16_t enemy_sentry_bullet;//对方7号允许发弹量
} __packed radar_enemy_ammo_t;

/* ID: 0x0A04  Byte: 8    对方队伍的宏观状态信息  */
typedef struct
{
    uint16_t enemy_gold;        // 对方剩余金币
    uint16_t enemy_total_gold;  // 对方累计金币
    uint32_t enemy_status_mask; // 占领状态位掩码 (补给区/高地/堡垒/前哨站/基地/交互模块)
} __packed radar_enemy_global_state_t;

/* ID: 0x0A05  Byte: 41   对方各机器人当前增益效果及主要状态  */
typedef struct
{
    // 对方英雄 (1+2+1+1+2 = 7)
    uint8_t  hero_recovery_buff;
    uint16_t hero_cooling_buff;
    uint8_t  hero_defense_buff;
    uint8_t  hero_vulnerability_buff;
    uint16_t hero_attack_buff;
    // 对方工程 (1+2+1+1+2 = 7)
    uint8_t  eng_recovery_buff;
    uint16_t eng_cooling_buff;
    uint8_t  eng_defense_buff;
    uint8_t  eng_vulnerability_buff;
    uint16_t eng_attack_buff;
    // 对方3号 (1+2+1+1+2 = 7)
    uint8_t  inf3_recovery_buff;
    uint16_t inf3_cooling_buff;
    uint8_t  inf3_defense_buff;
    uint8_t  inf3_vulnerability_buff;
    uint16_t inf3_attack_buff;
    // 对方4号 (1+2+1+1+2 = 7)
    uint8_t  inf4_recovery_buff;
    uint16_t inf4_cooling_buff;
    uint8_t  inf4_defense_buff;
    uint8_t  inf4_vulnerability_buff;
    uint16_t inf4_attack_buff;
    // 对方哨兵 (1+2+1+1+2+1 = 8)
    uint8_t  sentry_recovery_buff;
    uint16_t sentry_cooling_buff;
    uint8_t  sentry_defense_buff;
    uint8_t  sentry_vulnerability_buff;
    uint16_t sentry_attack_buff;
    uint8_t  sentry_posture; // 对方哨兵姿态
    uint8_t  hero_status;    // 0存活，1战亡，2无敌未虚弱，3无敌且虚弱
    uint8_t  engineer_status;
    uint8_t  infantry_3_status;
    uint8_t  infantry_4_status;
    uint8_t  sentry_status;
} __packed radar_enemy_buff_t;

/* ID: 0x0A06  Byte: 6    对方干扰波密钥  */
typedef struct
{
    uint8_t key_code[6]; // ASCII编码
} __packed radar_enemy_key_t;

_Static_assert(sizeof(frame_header_struct_t) == 5U, "frame header size mismatch");
_Static_assert(sizeof(game_robot_HP_t) == Referee_LEN_game_robot_hp, "0x0003 size mismatch");
_Static_assert(sizeof(robot_status_t) == Referee_LEN_robot_status, "0x0201 size mismatch");
_Static_assert(sizeof(robot_pos_t) == Referee_LEN_game_robot_pos, "0x0203 size mismatch");
_Static_assert(sizeof(sentry_info_t) == Referee_LEN_sentry_info, "0x020D size mismatch");
_Static_assert(sizeof(radar_enemy_buff_t) == Referee_LEN_radar_enemy_buff, "0x0A05 size mismatch");

// =============================================================

/*
	交互数据，包括一个统一的数据段头结构，
	包含了内容 ID，发送者以及接受者的 ID 和内容数据段，
	整个交互数据的包总共长最大为 128 个字节，
	减去 frame_header,cmd_id,frame_tail 以及数据段头结构的 6 个字节，
	故而发送的内容数据段最大为 113。
	整个交互数据 0x0301 的包上行频率为 10Hz。

	机器人 ID：
	1，英雄(红)；
	2，工程(红)；
	3/4/5，步兵(红)；
	6，空中(红)；
	7，哨兵(红)；
	11，英雄(蓝)；
	12，工程(蓝)；
	13/14/15，步兵(蓝)；
	16，空中(蓝)；
	17，哨兵(蓝)。
	客户端 ID：
	0x0101 为英雄操作手客户端( 红) ；
	0x0102 ，工程操作手客户端 ((红 )；
	0x0103/0x0104/0x0105，步兵操作手客户端(红)；
	0x0106，空中操作手客户端((红)；
	0x0111，英雄操作手客户端(蓝)；
	0x0112，工程操作手客户端(蓝)；
	0x0113/0x0114/0x0115，操作手客户端步兵(蓝)；
	0x0116，空中操作手客户端(蓝)。
*/


/* 交互数据接收信息：0x0301  */
// @TODO: 交互数据
typedef  struct interactive
{
    uint16_t data_cmd_id;
    uint16_t sender_id;
    uint16_t receiver_id;
    uint8_t user_data[112];
}__packed ext_robot_interaction_data_t;


typedef struct{
    uint16_t teammate_hero;
    uint16_t teammate_engineer;
    uint16_t teammate_infantry3;
    uint16_t teammate_infantry4;
    uint16_t teammate_infantry5;
    uint16_t teammate_plane;
    uint16_t teammate_sentry;

    uint16_t client_hero;
    uint16_t client_engineer;
    uint16_t client_infantry3;
    uint16_t client_infantry4;
    uint16_t client_infantry5;
    uint16_t client_plane;
} ext_interact_id_t;


/*  子内容 */
/*  0x0100  */
typedef struct
{
    uint8_t delete_type;
    uint8_t layer;
}__packed interaction_layer_delete_t;

/*  0x0101  */
typedef struct
{
    uint8_t figure_name[3];
    uint32_t operate_tpye:3;
    uint32_t figure_tpye:3;
    uint32_t layer:4;
    uint32_t color:4;
    uint32_t details_a:9;
    uint32_t details_b:9;
    uint32_t width:10;
    uint32_t start_x:11;
    uint32_t start_y:11;
    uint32_t details_c:10;
    uint32_t details_d:11;
    uint32_t details_e:11;
}__packed interaction_figure_t;

/*  0x0102  */
typedef struct
{
    interaction_figure_t interaction_figure[2];
}__packed interaction_figure_2_t;

/*  0x0103  */
typedef struct
{
    interaction_figure_t interaction_figure[5];
}__packed interaction_figure_3_t;

/*  0x0104  */
typedef struct
{
    interaction_figure_t interaction_figure[7];
}__packed interaction_figure_4_t;

/*  0x0110  */
typedef struct
{
    //raphic_data_struct_t  grapic_data_struct;
    uint8_t data[30];
}__packed ext_client_custom_character_t;



/*  0x0121  */
typedef struct
{
    uint8_t radar_cmd;
    uint8_t  password_cmd;
    uint8_t  password_1;
    uint8_t  password_2;
    uint8_t  password_3;
    uint8_t  password_4;
    uint8_t  password_5;
    uint8_t  password_6;
}__packed ext_radar_cmd_t;

/* 0x0302 自定义控制器通过图传链路向机器人发数据 */
typedef struct
{
    uint8_t data[30];
}__packed ext_custom_robot_data_t;

//云台手下发命令：0x0303。发送频率：触发时发送。
typedef struct
{
    float target_position_x;
    float target_position_y;
    uint8_t cmd_keyboard;
    uint8_t target_robot_id;
    uint16_t cmd_source;
}__packed map_command_t;


typedef struct
{
    uint32_t resurrection : 1;         // Bit 0: 确认复活
    uint32_t resurrection_now : 1;     // Bit 1: 确认兑换立即复活
    uint32_t bullet_num : 11;          // Bit 2-12: 将要兑换的发弹量值
    uint32_t bullet_remote_time : 4;   // Bit 13-16: 远程兑换发弹量请求次数
    uint32_t blood_remote_time : 4;    // Bit 17-20: 远程兑换血量请求次数
    uint32_t posture : 3;              // Bit 21-23: 修改当前姿态指令，1-6
    uint32_t rune_activate : 1;        // Bit 24: 确认激活能量机关
    uint32_t reserved : 7;             // Bit 25-31: 保留
} __packed sentry_cmd_t;


/* 0x0304               键鼠遥控数据*/
// typedef struct
// {
//     int16_t mouse_x;
//     int16_t mouse_y;
//     int16_t mouse_z;
//     int8_t left_button_down;
//     int8_t right_button_down;
//     uint16_t keyboard_value;
//     uint16_t reserved;
// }__packed remote_control_t;

/* 0x0305               选手端小地图接收雷达数据*/
typedef struct
{
    uint16_t opponent_hero_position_x;
    uint16_t opponent_hero_position_y;
    uint16_t opponent_engineer_position_x;
    uint16_t opponent_engineer_position_y;
    uint16_t opponent_infantry_3_position_x;
    uint16_t opponent_infantry_3_position_y;
    uint16_t opponent_infantry_4_position_x;
    uint16_t opponent_infantry_4_position_y;
    uint16_t opponent_aerial_position_x;
    uint16_t opponent_aerial_position_y;
    uint16_t opponent_sentry_position_x;
    uint16_t opponent_sentry_position_y;
    uint16_t ally_hero_position_x;
    uint16_t ally_hero_position_y;
    uint16_t ally_engineer_position_x;
    uint16_t ally_engineer_position_y;
    uint16_t ally_infantry_3_position_x;
    uint16_t ally_infantry_3_position_y;
    uint16_t ally_infantry_4_position_x;
    uint16_t ally_infantry_4_position_y;
    uint16_t ally_aerial_position_x;
    uint16_t ally_aerial_position_y;
    uint16_t ally_sentry_position_x;
    uint16_t ally_sentry_position_y;

}__packed map_robot_data_t;

/* 0x0306               自定义控制器模拟键鼠信息 */
typedef struct
{
    uint16_t key_value;
    uint16_t x_position:12;
    uint16_t mouse_left:4;
    uint16_t y_position:12;
    uint16_t mouse_right:4;
    uint16_t reserved;
}__packed custom_client_data_t;

/* 0x0308 */
typedef struct
{
    uint16_t sender_id;
    uint16_t receiver_id;
    uint8_t user_data[30];
}__packed custom_info_t;

typedef struct
{
    uint8_t data[30];
}__packed robot_custom_cmd_t;


/* 0x0307 */
typedef struct
{
    uint8_t intention;
    uint16_t start_position_x;
    uint16_t start_position_y;
    int8_t delta_x[49];
    int8_t delta_y[49];
    uint16_t sender_id;
}__packed map_sentry_data_t;

typedef struct
{
    frame_header_struct_t txFrameHeader;			//帧头
    uint16_t  CmdID;										//命令码
//    ext_student_interactive_header_data_t   dataFrameHeader;//数据段头结构
    map_sentry_data_t clientData;		//数据段
    uint16_t	FrameTail;								//帧尾
}__packed ext_map_sentry_data_t;

typedef  struct
{
    uint16_t data_cmd_id;   // 0x0301 的子内容 ID，这里固定为 0x0120（哨兵自主决策指令）
    uint16_t sender_id;     // 发送者机器人 ID，必须与当前机器人在裁判系统中的 robot_id 一致
    uint16_t receiver_id;   // 接收者 ID，0x0120 指令固定发给裁判系统服务器 0x8080
    sentry_cmd_t sentry_cmd;// 4 字节哨兵自主决策数据段；当前使用 bit0 和 bit21~23
}__packed robot_interaction_data_t;
typedef struct
{
    frame_header_struct_t txFrameHeader;			//帧头
    uint16_t  CmdID;										//命令码
//    ext_student_interactive_header_data_t   dataFrameHeader;//数据段头结构
    robot_interaction_data_t clientData;		//数据段
    uint16_t	FrameTail;								//帧尾
}__packed ext_sentry_cmd_t;

_Static_assert(sizeof(sentry_cmd_t) == 4U, "0x0120 payload size mismatch");
_Static_assert(sizeof(robot_interaction_data_t) == 10U, "0x0120 interaction size mismatch");
/*
	学生机器人间通信 cmd_id 0x0301，内容 ID:0x0200~0x02FF
	交互数据 机器人间通信：0x0301。
	发送频率：上限 10Hz

	字节偏移量 	大小 	说明 			备注
	0 			2 		数据的内容 ID 	0x0200~0x02FF
										可以在以上 ID 段选取，具体 ID 含义由参赛队自定义

	2 			2 		发送者的 ID 	需要校验发送者的 ID 正确性，

	4 			2 		接收者的 ID 	需要校验接收者的 ID 正确性，
										例如不能发送到敌对机器人的ID

    6        n     数据段          n 不大于 112

*/
//typedef  struct
//{
//    uint8_t data[112]; //数据段,n不大于112
//} __packed robot_interactive_data_t;

typedef struct
{
    ext_robot_interaction_data_t header;
//    robot_interactive_data_t data;
}radar_message;

typedef struct judge_info_struct {
    frame_header_struct_t 							FrameHeader;				// 帧头信息
    game_state_t 							    GameState;				// 0x0001           比赛状态数据
    game_result_t 							    GameResult;				// 0x0002         比赛结果数据
    game_robot_HP_t 						    GameRobotHP;			// 0x0003         机器人血量数据
    event_data_t								EventData;					// 0x0101         场地事件数据
    referee_warning_t						    RefereeWarning;		// 0x0104         裁判警告信息
    dart_status_t			        	        DartRemainingTime;// 0x0105         飞镖发射数据

    robot_status_t					        GameRobotStat;	// 0x0201         比赛机器人状态
    power_heat_data_t						    PowerHeatData;		// 0x0202         实时功率热量数据
    robot_pos_t						    GameRobotPos;			// 0x0203         机器人位置
    buff_t									Buff;								// 0x0204     机器人增益
    hurt_data_t								RobotHurt;					// 0x0206         伤害状态
    ext_shoot_data_t								ShootData;					// 0x0207         实时射击信息(射频  射速  子弹信息)
    projectile_allowance_t					        BulletRemaining;		// 0x0208	        子弹剩余发射数
    rfid_status_t								RfidStatus;				// 0x0209	        RFID信息
    dart_client_cmd_t                           DartClient;        // 0x020A         飞镖客户端
    ground_robot_position_t                     GroundRobotPos;     //0x020B        地面机器人位置
    radar_mark_data_t                           RadarMark;          //0x020C        雷达标定进度
    sentry_info_t                               SentryMoveInfo;         //0x020D        哨兵自主决策信息
    radar_info_t                                RadarMoveInfo;          //0x020E        雷达自主决策信息
    // V1.1.0 新增雷达无线链路数据
    radar_enemy_pos_t                     RadarEnemyPos;      // 0x0A01
    radar_enemy_hp_t                      RadarEnemyHp;       // 0x0A02
    radar_enemy_ammo_t                    RadarEnemyAmmo;     // 0x0A03
    radar_enemy_global_state_t            RadarEnemyState;    // 0x0A04
    radar_enemy_buff_t                    RadarEnemyBuff;     // 0x0A05
    radar_enemy_key_t                     RadarEnemyKey;      // 0x0A06
    map_robot_data_t                                map_robot_data_t;               //0x0305        小地图接收雷达数据
    custom_client_data_t                            ClientControl;          //0x0306        自定义控制器模拟键鼠信息
    custom_info_t                                   RobotCommunication;     //0x0308        和其他机器人交互信息
    map_sentry_data_t                               SentryMovePath;         //0x0307        哨兵移动路径
    ext_interact_id_t								ids;								//与本机交互的机器人id
    map_command_t                                   map_command;           //0x0303        小地图命令
    uint16_t                                        SelfClient;        //本机客户端
    radar_message                                   radar_message;     //雷达向哨兵发送的消息
} Referee_info_t;


/*
	学生机器人间通信 cmd_id 0x0301，内容 data_ID:0x0200~0x02FF
	交互数据 机器人间通信：0x0301。
	发送频率：数据上下行合计带宽不超过 5000 Byte。 上下行发送频率分别不超过30Hz。
 * +------+------+-------------+------------------------------------+
 * | byte | size |    breif    |            note                    |
 * |offset|      |             |                                    |
 * +------+------+-------------+------------------------------------+
 * |  0   |  2   | 	 data_ID   | 0x0200~0x02FF,可以在这些 ID 段选取 |
 * |      |      |             | 具体ID含义由参赛队自定义           |
 * +------|------|-------------|------------------------------------|
 * |  2   |  2   | 	sender_ID  | 需要校验发送者的 ID 正确性					|
 * +------|------|-------------|------------------------------------|
 * |  4   |  2   | receiver_ID | 需要校验接收者的 ID 正确性					|
 * |      |      |             | 例如不能发送到敌对机器人的ID				|
 * +------|------|-------------|------------------------------------|
 * |  6   |  n   |     Data     | n 不大于 112                              |
 * +------+------+-------------+------------------------------------+
*/

typedef enum
{
    //0x200-0x02ff 	队伍自定义命令 格式  INTERACT_ID_XXXX
    UI_INTERACT_ID_delete_graphic 			= 0x0100,	/*客户端删除图形*/
    UI_INTERACT_ID_draw_one_graphic 		= 0x0101,	/*客户端绘制一个图形*/
    UI_INTERACT_ID_draw_two_graphic 		= 0x0102,	/*客户端绘制2个图形*/
    UI_INTERACT_ID_draw_five_graphic 	= 0x0103,	/*客户端绘制5个图形*/
    UI_INTERACT_ID_draw_seven_graphic 	= 0x0104,	/*客户端绘制7个图形*/
    UI_INTERACT_ID_draw_char_graphic 	= 0x0110,	/*客户端绘制字符图形*/
    UI_INTERACT_ID_bigbome_num					= 0x02ff
}Interact_ID;

typedef enum
{
    UI_LEN_INTERACT_delete_graphic     = 8,  //删除图层 2(数据内容ID)+2(发送者ID)+2（接收者ID）+2（数据内容）
    UI_LEN_INTERACT_draw_one_graphic   = 21, // 以上2+2+2+15
    UI_LEN_INTERACT_draw_two_graphic   = 36, //6+15*2
    UI_LEN_INTERACT_draw_five_graphic  = 81, //6+15*5
    UI_LEN_INTERACT_draw_seven_graphic = 111,//6+15*7
    UI_LEN_INTERACT_draw_char_graphic  = 51, //6+15+30（字符串内容）
}Interact_ID_len;

typedef  struct//图形
{
    uint8_t graphic_name[3];
    uint32_t operate_tpye:3;
    uint32_t graphic_tpye:3;          //直线  矩形  正圆  椭圆  圆弧  浮点  整型  字符
    uint32_t layer:4;
    uint32_t color:4;
    uint32_t start_angle:9;           //空    空    空    空    角度  大小  大小  大小
    uint32_t end_angle:9;             //空    空    空    空          位数  空    长度
    uint32_t width:10;
    uint32_t start_x:11;              //起点  起点  圆心  圆心  圆心  起点  起点  起点
    uint32_t start_y:11;              //
    union {
        struct {
            uint32_t radius:10;      //空    空    半径  空    空    、    、    空
            uint32_t end_x:11;       //终点  对顶  空    半轴  半轴  、    、    空
            uint32_t end_y:11;       //                              数    数    空                  数    数    空
        };
        int32_t number;
    };

} __packed ui_graphic_data_struct_t;//ui开头 将整形和浮点型也视为图形 所以用graphic命名

typedef  struct
{
    frame_header_struct_t txFrameHeader;			//帧头
    uint16_t  CmdID;										//命令码
    ext_robot_interaction_data_t   dataFrameHeader;//数据段头结构
    ui_graphic_data_struct_t clientData;		//数据段
    uint16_t	FrameTail;								//帧尾
}__packed ext_graphic_one_data_t;

typedef  struct
{
    frame_header_struct_t txFrameHeader;			//帧头
    uint16_t  CmdID;										//命令码
    ext_robot_interaction_data_t   dataFrameHeader;//数据段头结构
    ui_graphic_data_struct_t clientData[2];		//数据段
    uint16_t	FrameTail;								//帧尾
}__packed ext_graphic_two_data_t;

typedef  struct
{
    frame_header_struct_t txFrameHeader;			//帧头
    uint16_t  CmdID;										//命令码
    ext_robot_interaction_data_t   dataFrameHeader;//数据段头结构
    ui_graphic_data_struct_t clientData[5];		//数据段
    uint16_t	FrameTail;								//帧尾
}__packed ext_graphic_five_data_t;

typedef  struct
{
    frame_header_struct_t txFrameHeader;			//帧头
    uint16_t  CmdID;										//命令码
    ext_robot_interaction_data_t   dataFrameHeader;//数据段头结构
    ui_graphic_data_struct_t clientData[7];		//数据段
    uint16_t	FrameTail;								//帧尾
}__packed ext_graphic_seven_data_t;

//绘字符串
//字符串除了ui_graphic_data_struct_t这个结构体变量外
// 还有30个字节的字符数据存储字符串
typedef  struct
{
    ui_graphic_data_struct_t graphic_data_struct;
    uint8_t data[30];
}__packed ui_string_t;

//固定数据段长度数据包
typedef  struct
{
    frame_header_struct_t txFrameHeader;			//帧头
    uint16_t  CmdID;										//命令码
    ext_robot_interaction_data_t   dataFrameHeader;//数据段头结构
    ui_string_t clientData;//数据段
    uint16_t	FrameTail;								//帧尾
}__packed ext_string_data_t;


/* data_ID: 0X0100  Byte:  2	    客户端删除图形*/
typedef  struct
{
    uint8_t operate_type;
    uint8_t layer;//图层数：0~9
}__packed ext_client_custom_graphic_delete_t;

/* 图层删除操作的枚举 */
typedef enum
{
    UI_NONE_delete    = 0,
    UI_GRAPHIC_delete = 1,
    UI_ALL_delete     = 2
}Delete_Graphic_Operate;//ext_client_custom_graphic_delete_t：uint8_t operate_type

//bit 0-2
typedef enum
{
    UI_NONE   = 0,/*空操作*/
    UI_ADD    = 1,/*增加图层*/
    UI_MODIFY = 2,/*修改图层*/
    UI_DELETE = 3,/*删除图层*/
}Graphic_Operate;//graphic_data_struct_t：uint32_t operate_tpye
/*图层操作*/

//bit3-5
typedef enum
{
    UI_LINE      = 0,//直线
    UI_RECTANGLE = 1,//矩形
    UI_CIRCLE    = 2,//正圆
    UI_OVAL      = 3,//椭圆
    UI_ARC       = 4,//圆弧
    UI_FLOAT     = 5,//浮点数
    UI_INT       = 6,//整型数
    UI_CHAR      = 7 //字符
}Graphic_Type;
/*图层类型*/

//bit 6-9图层数 最大为9，最小0


//bit 10-13颜色
typedef enum
{
    UI_RED_BLUE  = 0,//红蓝主色
    UI_YELLOW    = 1,
    UI_GREEN     = 2,
    UI_ORANGE    = 3,
    UI_FUCHSIA   = 4,	/*紫红色*/
    UI_PINK      = 5,
    UI_CYAN_BLUE = 6,	/*青色*/
    UI_BLACK     = 7,
    UI_WHITE     = 8
}Graphic_Color;

typedef enum {

    UI_ZERO_LAYER=0,
    UI_ONE_LAYER,
    UI_TWO_LAYER,
    UI_THREE_LAYER,
    UI_FOUR_LAYER,
    UI_FIVE_LAYER,
    UI_SIX_LAYER,
    UI_SEVEN_LAYER,
    UI_EIGHT_LAYER,

}Graphic_layer;
/*图层颜色类型*/
//bit 14-31 角度 [0,360]

/*
 * 数据结构体
 */

//删除图层
typedef  struct
{
    frame_header_struct_t txFrameHeader;
    uint16_t  CmdID;
    robot_interaction_data_t   dataFrameHeader;
    ext_client_custom_graphic_delete_t clientData;
    uint16_t	FrameTail;
} __packed ext_deleteLayer_data_t;


extern ui_robot_status_t ui_robot_status;
extern Referee_info_t Referee;
extern void Referee_Task(void const*argument);
extern uint8_t usart6_buf[REFEREE_BUFFER_SIZE];
extern void update_competition_info();
extern void send_referee_info();
extern void sentry_send_cmd_data();
#endif //_REFEREE_H_
