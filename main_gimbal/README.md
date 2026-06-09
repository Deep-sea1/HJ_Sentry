# 哨兵三板工程 User 框架规范

本文档定义 `main_gimbal`、`mini_gimbal`、`swerve_chassis` 三个子工程统一采用的目标代码框架。三块板的业务职责不同，但 `User/` 目录的分层、命名、依赖方向和模块拆分原则应保持一致。


## 总体原则

三板工程均基于 CubeMX + FreeRTOS。CubeMX 生成目录只在必要时修改，并尽量限制在 `USER CODE` 区域：

```text
Core/
Drivers/
Middlewares/
USB_DEVICE/
```

用户代码统一放在 `User/`：

```text
User/
├── App/          # FreeRTOS 任务入口
├── Module/       # 机器人业务功能模块
├── Service/      # 通信、协议、监控、通用支撑服务
├── Device/       # 具体器件驱动与器件适配
├── Algorithm/    # 硬件无关算法
├── BSP/          # 板级外设封装
└── Common/       # 公共类型、协议结构体、全局常量
```

核心目标：

- 任务文件保持薄，只做调度。
- 业务能力沉到 `Module`。
- 通信、协议、监控和工具沉到 `Service`。
- 器件细节沉到 `Device`。
- HAL 和板级差异沉到 `BSP`。
- 纯算法保持硬件无关，放在 `Algorithm`。

## 分层定义

### App

`App` 是 FreeRTOS 任务入口层，只负责表达任务调度流程。

任务文件应只包含：

```text
任务入口函数
初始化调用
等待事件或周期延时
调用 Module / Service 的公开接口
```

任务文件不应直接包含：

```text
复杂业务状态机
协议解包状态机
大量 HAL 操作
具体器件读写细节
跨模块全局变量堆叠
```

推荐形态：

```c
void XXX_Task(void const *argument)
{
    xxx_init();

    while (1)
    {
        xxx_update();
        osDelay(1);
    }
}
```

### Module

`Module` 是机器人业务功能层，负责描述“这块板要完成什么功能”。

适合放入 `Module` 的内容：

```text
INS 姿态系统
云台控制
发射机构控制
底盘控制
导航桥接
校准流程
功率控制业务
超级电容业务
裁判系统业务处理
```

判断标准：

```text
如果一个文件理解机器人业务语义，例如模式、目标、状态机、控制意图、校准流程、发射逻辑、底盘行为，它应优先放在 Module。
```

`Module` 可以组合调用：

```text
Device
Service
Algorithm
BSP
Common
```

但 `Module` 不应反过来成为底层工具库，也不应把可复用的通信、协议、算法细节写死在自己内部。

### Service

`Service` 是通用服务层，负责提供可复用机制，不直接表达机器人业务目标。

适合放入 `Service` 的内容：

```text
CAN 通信实例管理
CAN 分包收发
USB / UART 协议封包与解包
FIFO
CRC
在线检测 / 故障监控
事件分发
通用内存或链表工具
```

判断标准：

```text
如果一个文件只关心数据如何收发、协议如何校验、设备是否超时、数据结构如何缓存，而不关心这条数据代表哪个机器人动作，它应优先放在 Service。
```

`Service` 可以被多个 `Module` 调用。`Service` 不应依赖具体业务模块。

### Device

`Device` 是具体器件层，负责把板级外设和器件协议封装成稳定接口。

适合放入 `Device` 的内容：

```text
BMI088
遥控器
DJI 电机
达妙电机
裁判系统串口设备
功率计
超级电容通信设备
激光 / 舵机 / 传感器
```

判断标准：

```text
如果换掉某个硬件器件后，这部分代码大概率需要替换，它应优先放在 Device。
```

`Device` 可以依赖 `BSP`，但不应决定机器人业务行为。例如 BMI088 驱动只负责读出 IMU 数据，不负责决定姿态数据发给谁。

### Algorithm

`Algorithm` 是硬件无关算法层。

适合放入 `Algorithm` 的内容：

```text
AHRS
PID
滤波器
斜坡函数
数学工具
运动学解算中的纯数学部分
功率模型中的纯计算部分
```

原则：

```text
Algorithm 不直接依赖 HAL
Algorithm 不直接依赖 FreeRTOS
Algorithm 不直接收发 CAN / USB / UART
Algorithm 不理解具体板卡任务调度
```

如果算法需要平台适配，应将适配部分拆到 `BSP`、`Device` 或模块内部。

### BSP

`BSP` 是板级支持层，负责封装 HAL、寄存器和板上外设差异。

适合放入 `BSP` 的内容：

```text
bsp_can
bsp_spi
bsp_usart
bsp_flash
bsp_dwt
bsp_pwm
bsp_led
bsp_buzzer
bsp_gpio
```

判断标准：

```text
如果换开发板后，这部分代码大概率需要改，它应优先放在 BSP。
```

`BSP` 不应包含机器人业务状态机。

### Common

`Common` 放跨层、跨模块、跨板可能共享的基础定义。

适合放入 `Common` 的内容：

```text
基础 typedef
协议结构体
跨板 cmd_id
公共枚举
全局常量
```

注意：三块板的协议结构体必须以实际通信双方为准。不能默认某一个工程里的协议头文件就是全车唯一真相。

## 推荐依赖方向

建议保持如下依赖方向：

```text
App
  -> Module
  -> Service

Module
  -> Device
  -> Service
  -> Algorithm
  -> BSP
  -> Common

Service
  -> BSP
  -> Common

Device
  -> BSP
  -> Common

Algorithm
  -> Common
```

禁止反向依赖：

```text
BSP 不依赖 Device / Service / Module / App
Algorithm 不依赖 Device / Service / Module / App
Device 不依赖 Module / App
Service 不依赖 Module / App
Module 不依赖 App
```

典型错误：

```text
Service/CAN 调用 Module/INS
Service/Protocol 理解云台模式或底盘模式
Device/BMI088 直接发送姿态 CAN
BSP/SPI 内部处理 IMU 业务状态机
Algorithm/PID 内部调用 osDelay
```

## 文件和命名约定

目录命名沿用统一层级名：

```text
App
Module
Service
Device
Algorithm
BSP
Common
```

源文件和头文件使用小写加下划线：

```text
ins_task.c
decode_task.c
navigation_bridge.c
fault_monitor.c
can_common.c
```

FreeRTOS 任务入口保留现有任务名风格：

```text
INS_Task
Decode_Task
Detect_Task
Chassis_Task
MiniGimbal_Task
```

模块公开接口使用模块前缀：

```text
ins_init
ins_update
ins_publish
navigation_bridge_init
navigation_bridge_poll
calibration_init
calibration_poll
```

历史接口如果跨文件依赖较多，可以先保留，待调用方迁移完成后再统一改名。

## 拆分规则

拆分大文件时，按职责拆，不按“函数数量”拆。

推荐顺序：

```text
1. 先让 App 变薄
2. 再把业务流程搬到 Module
3. 再把通用通信和协议搬到 Service
4. 再把器件细节下沉到 Device
5. 最后清理命名和接口
```

每次重构应尽量保持行为不变。先搬位置，再改接口；先能编译，再优化结构。

## 通信与安全约束

修改通信协议时必须同步检查：

```text
发送端和接收端
cmd_id / CAN ID
结构体大小
结构体对齐
CRC
DMA 长度
单位，例如 rad / deg、rpm / m/s
```

修改控制或执行机构相关逻辑时必须同步检查：

```text
离线检测
失能路径
限幅
滤波
异常回退
上电默认状态
```

## 移植目标

该框架的移植目标是：

```text
换开发板时，优先改 BSP
换传感器或电机时，优先改 Device
换通信协议时，优先改 Service/Protocol
换业务策略时，优先改 Module
换算法实现时，优先改 Algorithm
任务调度变化时，优先改 App
```

只要依赖方向不反转，三板工程就可以在不同硬件和不同赛季需求下逐步复用同一套代码组织方式。


---- 创建日期：2026/5/26
---- 创建/重构者：Wheat
