#include "referee_task.h"
#include "string.h"
#include "crc8_crc16.h"
#include "bsp_usart.h"
#include "cmsis_os.h"
#include <stdlib.h>
#include "detect.h"
#include "packet.h"
#include "protocol_sentry.h"
#include "can_common.h"

extern UART_HandleTypeDef huart6;
extern navigation_info nav_info;
extern sentry_posture_cmd_t sentry_posture_cmd;

Graphic_Operate static_update_flag=UI_ADD;
Graphic_Operate one_layer_update_flag=UI_ADD;
Graphic_Operate two_layer_update_flag=UI_ADD;
Graphic_Operate three_layer_update_flag=UI_ADD;
receive_competition_info competition;
uint8_t usart6_buf[REFEREE_BUFFER_SIZE]={0};
uint32_t test_time;
Referee_info_t Referee;
chassis_power_t chassis_power_r;
extern CANCommInstance * shoot_data_send;
extern DMA_HandleTypeDef hdma_usart6_tx;
extern CANCommInstance * shoot_heat_data_send;
bool first_start_game = false;
/*
 * UI更新状态
 */
ui_robot_status_t ui_robot_status={

        .static_update=true,
        .block_warning=false,
        .super_cap_value=0.f,
        .shoot_heat_limit=0,

};
shoot_data_t shoot_data;
shoot_heat_data_t shoot_heat_data;
uint32_t robot_status_update_time;              // 0x0201 机器人状态数据更新时间
uint32_t shoot_heat_update_time;                // 0x0202 实时功率热量数据更新时间
uint32_t projectile_allowance_update_time;      // 0x0208 允许发弹量数据更新时间

/*函数和声明*/
static bool_t Referee_read_data(uint8_t *ReadFromUsart);
static uint8_t referee_need_confirm_free_resurrect(void);
/*裁判系统主任务*/

extern fp32 INS_angle[3];

//串口中断函数
void USART6_IRQHandler(void)
{
    static volatile uint8_t res;
    if(USART6->SR & UART_FLAG_IDLE)
    {
        __HAL_UART_CLEAR_PEFLAG(&huart6);//读取UART6-SR 和UART6-DR; 清除中断标志位

        __HAL_DMA_DISABLE(huart6.hdmarx); //使能dma_rx

        Referee_read_data(&usart6_buf[0]);

        __HAL_DMA_CLEAR_FLAG(huart6.hdmarx,DMA_LISR_TCIF1); //清除传输完成标志位

        __HAL_DMA_SET_COUNTER(huart6.hdmarx, REFEREE_BUFFER_SIZE);//设置DMA 搬运数据大小 单位为字节

        __HAL_DMA_ENABLE(huart6.hdmarx); //使能DMARx

    }

    HAL_UART_IRQHandler(&huart6);
}

//根据裁判系统信息判断机器人的ID和对应客户端的ID
void judge_team_client(){
    //本机器人为红方
    if(Referee.GameRobotStat.robot_id<10)
    {
        Referee.ids.teammate_hero 	   = 1;
        Referee.ids.teammate_engineer  = 2;
        Referee.ids.teammate_infantry3 = 3;
        Referee.ids.teammate_infantry4 = 4;
        Referee.ids.teammate_infantry5 = 5;
        Referee.ids.teammate_plane		 	= 6;
        Referee.ids.teammate_sentry		= 7;

        Referee.ids.client_hero 		 	= 0x0101;
        Referee.ids.client_engineer  = 0x0102;
        Referee.ids.client_infantry3 = 0x0103;
        Referee.ids.client_infantry4 = 0x0104;
        Referee.ids.client_infantry5 = 0x0105;
        Referee.ids.client_plane			= 0x0106;

        switch (Referee.GameRobotStat.robot_id) {
            case Referee_hero_red:{
                Referee.SelfClient=Referee.ids.client_hero;
            }break;

            case Referee_engineer_red:{
                Referee.SelfClient=Referee.ids.client_engineer;
            }break;

            case Referee_infantry3_red:{
                Referee.SelfClient=Referee.ids.client_infantry3;
            }break;

            case Referee_infantry4_red:{
                Referee.SelfClient=Referee.ids.client_infantry4;
            }break;

            case Referee_infantry5_red:{
                Referee.SelfClient=Referee.ids.client_infantry5;
            }break;

            case Referee_plane_red:{
                Referee.SelfClient=Referee.ids.client_plane;
            }break;

            default:{

            }break;
        }

    }//本机器人为蓝方
    else{
        Referee.ids.teammate_hero 	   = 101;
        Referee.ids.teammate_engineer  = 102;
        Referee.ids.teammate_infantry3 = 103;
        Referee.ids.teammate_infantry4 = 104;
        Referee.ids.teammate_infantry5 = 105;
        Referee.ids.teammate_plane		 	= 106;
        Referee.ids.teammate_sentry		= 107;

        Referee.ids.client_hero 		 	= 0x0165;
        Referee.ids.client_engineer  = 0x0166;
        Referee.ids.client_infantry3 = 0x0167;
        Referee.ids.client_infantry4 = 0x0168;
        Referee.ids.client_infantry5 = 0x0169;
        Referee.ids.client_plane			= 0x016A;

        switch (Referee.GameRobotStat.robot_id) {
            case Referee_hero_blue:{
                Referee.SelfClient=Referee.ids.client_hero;
            }break;

            case Referee_engineer_blue:{
                Referee.SelfClient=Referee.ids.client_engineer;
            }break;

            case Referee_infantry3_blue:{
                Referee.SelfClient=Referee.ids.client_infantry3;
            }break;

            case Referee_infantry4_blue:{
                Referee.SelfClient=Referee.ids.client_infantry4;
            }break;

            case Referee_infantry5_blue:{
                Referee.SelfClient=Referee.ids.client_infantry5;
            }break;

            case Referee_plane_blue:{
                Referee.SelfClient=Referee.ids.client_plane;
            }break;

            default:{

            }break;
        }

    }
}

bool_t Referee_read_data(uint8_t *ReadFromUsart)
{
    int CmdID=0;//数据命令码解析

    uint16_t judge_length;
    if(ReadFromUsart==NULL)
        return 0 ;

    memcpy(&Referee.FrameHeader,ReadFromUsart,Referee_LEN_FRAME_HEAD);

    if(ReadFromUsart[SOF]==REFREE_HEADER_SOF) //判断帧头是否为0xA5
    {
        if(verify_CRC8_check_sum(ReadFromUsart,LEN_HEADER)) //CRC
        {
            judge_length=Referee.FrameHeader.data_length
                         + LEN_HEADER
                         + Referee_LEN_CMD_ID
                         + Referee_LEN_FRAME_TAIL;
            if(verify_CRC16_check_sum(ReadFromUsart,judge_length))
            {
//                retval_tf=1;//表示数据可用
                CmdID = (ReadFromUsart[6] << 8 | ReadFromUsart[5]);//解析数据命令码,将数据拷贝到相应结构体中(注意拷贝数据的长度)

                switch (CmdID)
                {
                    //memcpy这个函数的作用是“把收到的信件拆开读出来”。因此在面对不同的命令码ID，只有当机器人作为接收方时才需要写case和memcpy
                    case Referee_ID_game_status://0x0001 比赛状态 1HZ
                        memcpy(&Referee.GameState,ReadFromUsart+DATA,Referee_LEN_game_status);
                        shoot_data.game_progress=Referee.GameState.game_progress;
                        if(Referee.GameState.game_progress==0)
                        {
                            first_start_game=false;
                        }
                        break;

                    case Referee_ID_game_result://0x0002 比赛结果   比赛结束后发送

                        memcpy(&Referee.GameResult,ReadFromUsart+DATA,Referee_LEN_game_result);
                        break;

                    case Referee_ID_game_robot_hp://0x0003 机器人状态HP   1HZ
                        memcpy(&Referee.GameRobotHP,ReadFromUsart+DATA,Referee_LEN_game_robot_hp);
                        break;


                    case Referee_ID_event_data://0x0101 场地事件数据      1HZ
                        memcpy(&Referee.EventData,ReadFromUsart+DATA,Referee_LEN_event_data);
                        break;


                    case Referee_ID_referee_warning://0x0104    裁判系统警告数据    己方警告之后发送
                        memcpy(&Referee.RefereeWarning,ReadFromUsart+DATA,Referee_LEN_referee_warning);
                        break;

                    case Referee_ID_dart_info://0x0105    飞镖发射口倒计时    1HZ
                        memcpy(&Referee.DartRemainingTime,ReadFromUsart+DATA,Referee_LEN_dart_info);
                        break;

                    case Referee_ID_robot_status://0x0201   机器人状态数据     10HZ
                        memcpy(&Referee.GameRobotStat,ReadFromUsart+DATA,Referee_LEN_robot_status);
                        robot_status_update_time = HAL_GetTick();
                        shoot_data.robot_id=Referee.GameRobotStat.robot_id;
                        CANCommSend(shoot_data_send,(uint8_t*)&shoot_data);
                        judge_team_client();//判断一下机器人所属的队伍和类型 以及对应的机器人id和客户端id
                        break;

                    case Referee_ID_power_heat_data://0x0202    实时功率热量数据    10HZ
                        memcpy(&Referee.PowerHeatData,ReadFromUsart+DATA,Referee_LEN_power_heat_data);
                        chassis_power_r.buffer_energy = Referee.PowerHeatData.buffer_energy;
                        shoot_heat_data.current_heat=Referee.PowerHeatData.shooter_17mm_1_barrel_heat;
                        shoot_heat_update_time = HAL_GetTick();
                        CANCommSend(shoot_heat_data_send,(uint8_t *)&shoot_heat_data);
                        break;

                    case Referee_ID_robot_pos://0x0203     机器人位置数据     10HZ
                        memcpy(&Referee.GameRobotPos,ReadFromUsart+DATA,Referee_LEN_game_robot_pos);
                        break;

                    case Referee_ID_buff://0x0204  机器人增益数据     1HZ
                        memcpy(&Referee.Buff,ReadFromUsart+DATA,Referee_LEN_buff);
                        break;


                    case Referee_ID_hurt_data://0x0206     伤害状态数据  伤害发生后发送
                        memcpy(&Referee.RobotHurt,ReadFromUsart+DATA,Referee_LEN_hurt_data);
                        break;

                    case Referee_ID_shoot_data://0x0207     实时射击数据  射击后发送
                        memcpy(&Referee.ShootData,ReadFromUsart+DATA,Referee_LEN_shoot_data);
                        if(Referee.ShootData.shooter_number==2)
                        {
                            shoot_data.bullet_speed_left=Referee.ShootData.initial_speed;
                        }
                        // else if(Referee.ShootData.shooter_number==1)
                        // {
                        //     shoot_data.bullet_speed_right=Referee.ShootData.bullet_speed;
                        // } //双头取消右云台
                        CANCommSend(shoot_data_send,(uint8_t *)&shoot_data);
                        break;

                    case Referee_ID_projectile_allowance://0x0208   允许发弹量   10HZ周期发送
                        memcpy(&Referee.BulletRemaining,ReadFromUsart+DATA,Referee_LEN_projectile_allowance);
                        projectile_allowance_update_time = HAL_GetTick();
                        shoot_data.mini_bullet=Referee.BulletRemaining.projectile_allowance_17mm;
                        break;

                    case Referee_ID_rfid_status://0x0209    机器人RFID状态，1Hz
                        memcpy(&Referee.RfidStatus,ReadFromUsart+DATA,Referee_LEN_rfid_status);
                        break;

                    case Referee_ID_dart_client_cmd://0x020A  飞镖机器人客户端指令书, 10Hz
                        memcpy(&Referee.DartClient,ReadFromUsart+DATA,Referee_LEN_dart_client_cmd);
                        break;

                    case Referee_ID_ground_robot_position://0x020B  机器人位置数据
                        memcpy(&Referee.GroundRobotPos, ReadFromUsart+DATA, Referee_LEN_ground_robot_position);
                        break;

                    case Referee_ID_radar_mark_data://0x020C    雷达标记进度数据
                        memcpy(&Referee.RadarMark, ReadFromUsart+DATA, Referee_LEN_radar_mark_data);
                        break;

                    case Referee_ID_sentry_info://0x020D   哨兵自主决策信息同步
                        memcpy(&Referee.SentryMoveInfo, ReadFromUsart+DATA, Referee_LEN_sentry_info);
                        break;

                    case Referee_ID_radar_info://0x020E     雷达自主决策信息同步
                        memcpy(&Referee.RadarMoveInfo, ReadFromUsart+DATA, Referee_LEN_radar_info);
                        break;

                    // -------- V1.1.0 新增雷达无线链路解析 --------
                    case Referee_ID_radar_enemy_pos: // 0x0A01 对方机器人位置坐标
                        memcpy(&Referee.RadarEnemyPos, ReadFromUsart+DATA, Referee_LEN_radar_enemy_pos);
                    break;

                    case Referee_ID_radar_enemy_hp: // 0x0A02 对方机器人血量
                        memcpy(&Referee.RadarEnemyHp, ReadFromUsart+DATA, Referee_LEN_radar_enemy_hp);
                    break;

                    case Referee_ID_radar_enemy_ammo: // 0x0A03 对方机器人弹量
                        memcpy(&Referee.RadarEnemyAmmo, ReadFromUsart+DATA, Referee_LEN_radar_enemy_ammo);
                    break;

                    case Referee_ID_radar_enemy_global_state: // 0x0A04 对方宏观状态
                        memcpy(&Referee.RadarEnemyState, ReadFromUsart+DATA, Referee_LEN_radar_enemy_global_state);
                    break;

                    case Referee_ID_radar_enemy_buff: // 0x0A05 对方增益效果
                        memcpy(&Referee.RadarEnemyBuff, ReadFromUsart+DATA, Referee_LEN_radar_enemy_buff);
                    break;

                    case Referee_ID_radar_enemy_key: // 0x0A06 对方干扰波密钥
                        memcpy(&Referee.RadarEnemyKey, ReadFromUsart+DATA, Referee_LEN_radar_enemy_key);
                    break;
                    // -------------------------------------------



                    case Referee_ID_map_command://0x0303   客户端小地图交互数据

                        memcpy(&Referee.map_command,ReadFromUsart+DATA,Referee_LEN_map_command);
                        competition.target_exist=1;
                        break;

                    case Referee_ID_map_robot_data://0x0305             选手端小地图接收雷达数据
                        memcpy(&Referee.map_robot_data_t, ReadFromUsart+DATA, Referee_LEN_map_robot_data);
                        break;

                    case Referee_ID_custom_client_data://0x0306    自定义控制器与选手端交互数据
                        memcpy(&Referee.ClientControl, ReadFromUsart+DATA, Referee_LEN_custom_client_data);
                        break;

                    case Referee_ID_robot_interactive_data: //0x0301 测试机器人交互
//                        if(Referee.radar_message.header.receiver_ID == 7||Referee.radar_message.header.receiver_ID==107)
//                            memcpy(&Referee.radar_message,ReadFromUsart+DATA, sizeof(radar_message));
                        break;

                    default:
                        break;
                }
                update_competition_info();
                detect_handle(DETECT_REFEREE);
            }
        }
        if(*(ReadFromUsart + sizeof(frame_header_struct_t) + Referee_LEN_CMD_ID + Referee.FrameHeader.data_length +Referee_LEN_FRAME_TAIL) == 0xA5)
        {
            //如果一个数据包出现了多帧数据,则再次读取
            Referee_read_data(ReadFromUsart + sizeof(frame_header_struct_t) + Referee_LEN_CMD_ID + Referee.FrameHeader.data_length+ Referee_LEN_FRAME_TAIL);
        }
    }
}


uint8_t ClientTxBuffer[200];//发送给客户端的数据缓冲区
static ext_map_sentry_data_t sentryDate;//发送变量
static ext_sentry_cmd_t sentry_cmd_data={0};//发送变量

static uint8_t referee_need_confirm_free_resurrect(void)
{
    if ((Referee.GameRobotStat.robot_id != Referee_sentry_red) &&
        (Referee.GameRobotStat.robot_id != Referee_sentry_blue))
    {
        return 0;
    }

    return (uint8_t)((Referee.GameRobotStat.current_HP == 0U) &&
                     (Referee.SentryMoveInfo.info1.can_free_resurrect != 0U));
}

void send_nav_info()
{
    //裁判通信帧头处理
    sentryDate.txFrameHeader.SOF=REFREE_HEADER_SOF;
    sentryDate.txFrameHeader.data_length = sizeof(map_sentry_data_t);
    sentryDate.txFrameHeader.seq=0;
    memcpy(ClientTxBuffer,&sentryDate.txFrameHeader,sizeof(frame_header_struct_t));
    //CRC8
    append_CRC8_check_sum(ClientTxBuffer,sizeof(frame_header_struct_t));

    sentryDate.CmdID= Referee_ID_map_data;

    sentryDate.clientData.intention = nav_info.intention;
    sentryDate.clientData.start_position_x = nav_info.start_position_x;
    sentryDate.clientData.start_position_y = nav_info.start_position_y;
    memcpy(sentryDate.clientData.delta_x,nav_info.delta_x,sizeof(int8_t)*49);
    memcpy(sentryDate.clientData.delta_y,nav_info.delta_y,sizeof(int8_t)*49);
    sentryDate.clientData.sender_id = Referee.GameRobotStat.robot_id;
    memcpy(ClientTxBuffer+Referee_LEN_FRAME_HEAD,(uint8_t*)&sentryDate.CmdID,Referee_LEN_CMD_ID + sentryDate.txFrameHeader.data_length);
    append_CRC16_check_sum(ClientTxBuffer,sizeof(sentryDate));
    usart6_tx_dma_enable(ClientTxBuffer,sizeof(sentryDate));
}
uint8_t cmd_TxBuffer[100];

void sentry_send_cmd_data()
{
    static uint8_t referee_seq = 0;
    robot_interaction_data_t tx_data = {0};
    uint32_t sentry_cmd_raw = 0;
    uint8_t posture_cmd;
    if (Referee.GameRobotStat.shooter_barrel_heat_limit > 100) {
        posture_cmd = 1;
    }
    else {
        posture_cmd = sentry_posture_cmd.posture_cmd;
    }
    uint8_t need_confirm_free_resurrect = referee_need_confirm_free_resurrect();
    uint8_t posture_cmd_valid = (uint8_t)((posture_cmd >= SENTRY_POSTURE_ATTACK) &&
                                          (posture_cmd <= SENTRY_POSTURE_ENHANCED_MOBILE));

    if (Referee.GameRobotStat.robot_id == 0)
    {
        return;
    }

    if (!posture_cmd_valid && !need_confirm_free_resurrect)
    {
        return;
    }

    sentry_cmd_data.txFrameHeader.SOF=REFREE_HEADER_SOF;
    sentry_cmd_data.txFrameHeader.data_length = sizeof(tx_data);
    sentry_cmd_data.txFrameHeader.seq=referee_seq++;

    memcpy(cmd_TxBuffer,&sentry_cmd_data.txFrameHeader,sizeof(frame_header_struct_t));
    //帧头CRC8
    append_CRC8_check_sum(cmd_TxBuffer,sizeof(frame_header_struct_t));

    sentry_cmd_data.CmdID=0x0301;
    memcpy(cmd_TxBuffer+Referee_LEN_FRAME_HEAD,(uint8_t*)&sentry_cmd_data.CmdID, 2);

    tx_data.data_cmd_id = 0x0120;
    tx_data.receiver_id = 0x8080;
    tx_data.sender_id = Referee.GameRobotStat.robot_id;

    if (need_confirm_free_resurrect)
    {
        sentry_cmd_raw |= 0x00000001U;
    }

    if (posture_cmd_valid)
    {
        sentry_cmd_raw |= ((uint32_t)(posture_cmd & 0x07U) << 21);
    }

    memcpy(&tx_data.sentry_cmd, &sentry_cmd_raw, sizeof(sentry_cmd_raw));
    sentry_cmd_data.clientData = tx_data;
    memcpy(cmd_TxBuffer+Referee_LEN_FRAME_HEAD+Referee_LEN_CMD_ID,(uint8_t*)&sentry_cmd_data.clientData, sizeof(tx_data));
    append_CRC16_check_sum(cmd_TxBuffer,sizeof(ext_sentry_cmd_t));

    if (huart6.gState == HAL_UART_STATE_BUSY_TX ||
        huart6.gState == HAL_UART_STATE_BUSY_TX_RX)
    {
        return;
    }

    HAL_UART_Transmit_DMA(&huart6, cmd_TxBuffer, sizeof(ext_sentry_cmd_t));
}

int8_t online_enemy_index[3]={-1,-1,-1};
uint8_t target_send_time=0;
uint32_t bullet_buy_start_time=0;
uint8_t bullet_buy_flag=0;

void update_competition_info()//send to nuc
{
    competition.game_state = Referee.GameState.game_progress;//0 is not start game , 4 is start game
    competition.stage_remain_time = Referee.GameState.stage_remain_time;//比赛剩余时间
    competition.event_data = Referee.EventData.event_data;// 场地事件数据
    competition.our_outpost_hp = Referee.GameRobotHP.ally_outpost_HP;
    competition.enemy_outpost_hp = Referee.GameRobotHP.enemy_outpost_HP;
    competition.remain_bullet = Referee.BulletRemaining.projectile_allowance_17mm;
    competition.our_sentry_hp = Referee.GameRobotHP.ally_7_robot_HP;
    competition.our_base_hp = Referee.GameRobotHP.ally_base_HP;
    competition.enemy_base_hp = Referee.GameRobotHP.enemy_base_HP;
    competition.target_position_x=Referee.map_command.target_position_x;
    competition.target_position_y=Referee.map_command.target_position_y;
    competition.target_exist =
        (uint8_t)((competition.target_position_x != 0.0f) ||
                  (competition.target_position_y != 0.0f));
    competition.sentry_is_out_of_combat = Referee.SentryMoveInfo.info2.is_out_of_combat;// 哨兵是否脱战
    competition.sentry_posture = Referee.SentryMoveInfo.info2.posture;// 哨兵当前姿态
    competition.sentry_can_activate_rune = Referee.SentryMoveInfo.info2.can_activate_rune;// 哨兵是否可以激活符文
    competition.sentry_is_enhanced_posture =
        Referee.SentryMoveInfo.info2.is_enhanced_posture;
}

void Referee_Task(void const*argument){
    // 任务初始化延时20ms，确保其他任务或硬件初始化完成
    vTaskDelay(2000);
    // 记录当前系统时间（用于测试或计时）
    test_time = HAL_GetTick();
    while (1)
    {
        // 发送哨兵相关数据到裁判系统
        sentry_send_cmd_data();
        // 0x0301 机器人交互链路对姿态切换更适合持续以 10Hz 重发，避免 1Hz 指令过稀导致裁判系统侧状态长时间不更新
        vTaskDelay(100);
    }
}
