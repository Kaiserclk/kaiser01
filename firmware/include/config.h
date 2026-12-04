/**
 * @file config.h
 * @brief RRC V1.1 控制板 —— 全局配置(引脚 / 参数 / 速率)
 *
 * 所有需要按实车调整的东西都集中在这个文件, 改这里即可, 不要散落到源码中。
 *
 * 板卡: 幻尔 RRC V1.1 (STM32F407VET6, HSE 8 MHz, 168 MHz)
 * 注意: 仓库 docs/ 下的引脚表是 V1.2 的, 本文件按 V1.1 实物 + 旧工程实测核对。
 */
#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

/* ============================ 版本 ============================ */
#define FW_VERSION_MAJOR 1
#define FW_VERSION_MINOR 0
#define FW_VERSION_PATCH 0
#define FW_VERSION_WORD  ((FW_VERSION_MAJOR << 8) | FW_VERSION_MINOR)
#define HW_VERSION       0x11   /* V1.1 */

/* ============================ 时钟 ============================ */
#define BOARD_HSE_HZ      8000000UL    /* V1.1 板晶振 8 MHz (V1.2 才是 16 MHz!) */
#define BOARD_SYSCLK_HZ   168000000UL
#define BOARD_APB1_HZ     42000000UL
#define BOARD_APB2_HZ     84000000UL

/* ============================ 任务周期(ms) ============================ */
#define PERIOD_IMU_MS        5      /* MPU6050 采样 200 Hz */
#define PERIOD_CTRL_MS       5      /* 运动学解算/下发 200 Hz (PID 在 1 kHz 中断里) */
#define PERIOD_SERVO_MS      1      /* 总线舵机状态机 */
#define PERIOD_BATTERY_MS    100    /* 电压采集 10 Hz */
#define PERIOD_UI_MS         200    /* 屏幕重绘 5 Hz(I2C 带宽有限, 分页刷) */
#define PERIOD_SAFETY_MS     20     /* 安全监控 50 Hz */

/* ============================ 电机 ============================ */
/* 型号 JGB520: 11 线编码器 ×4 倍频 ×减速比 90 = 3960 */
#define MOTOR_TICKS_PER_REV      3960.0f
/* 输出轴最大转/秒: 实测(12.5V, 架空)占空比-转速斜率约 7.7 mm/s 每 1%,
 * 外推到 100% 约 780 mm/s = 2.57 rps, 取 2.5。仅用于目标限幅。 */
#define MOTOR_MAX_RPS            2.5f
#define MOTOR_PWM_FREQ_HZ        20000U    /* 20 kHz, 无啸叫 */
#define MOTOR_PWM_ARR            ((BOARD_SYSCLK_HZ / MOTOR_PWM_FREQ_HZ) - 1U)
/* 速度环: 1 kHz 执行, 测速用最近 5 ms 的滑动窗口。
 * 每 1 ms 把新的编码器增量推进窗口并更新一次 PID, 窗口仍保持 5 ms 的分辨率,
 * 但控制延迟从 5 ms 降到 1 ms —— 这是压超调的关键(见 docs/15)。 */
#define MOTOR_CTRL_HZ            1000U
#define MOTOR_SPEED_WIN_MS       5U
#define MOTOR_ID_MIN            0
#define MOTOR_ID_MAX            3

/* 前馈表: 目标轮速(mm/s) -> 占空比。按 12.2 V 实测占空比-转速曲线拟合,
 * 低速段明显非线性(起动死区/粘滑), 所以用折线而不是一条直线。
 * 换电机/换电池组后重跑 `python3 tools/pid_tune.py curve` 更新这张表。 */
#define MOTOR_FF_SPEED_MM_S  { 0.0f, 100.0f, 200.0f, 300.0f, 400.0f, 500.0f, 650.0f }
#define MOTOR_FF_DUTY        { 0.0f, 0.19f, 0.40f, 0.55f, 0.70f, 0.86f, 1.00f }

/* 速度环 PID 默认值(位置式, 输出为占空比 -1.0~1.0)
 * 1 kHz 执行; ki 的单位是"每毫秒积分一次", 和旧版 200 Hz 的等效增益一致。
 * 可通过协议 0x23 在线修改, 不写 Flash。
 * 注意: 前馈已经承担主要输出, kp/ki 只负责修残差; 不要把 kp 调得过大,
 * 否则 15 mm/s 的测速量化会被放大成抖动。详见 docs/15。 */
#define MOTOR_PID_KP             0.350f
#define MOTOR_PID_KI             0.0035f
#define MOTOR_PID_KD             0.0000f
#define MOTOR_PID_I_LIMIT        0.50f     /* 积分限幅(占空比量纲) */
#define MOTOR_PID_DEADBAND_RPS   0.02f     /* 速度死区(5ms 窗口下 1 LSB = 0.05 rps) */
/* 积分分离: |误差| 大于该值时先不积分, 避免起步阶段把积分顶到饱和。
 * 0.12 rps ≈ 36 mm/s; 进入这个带以后再靠积分吃掉稳态残差。 */
#define MOTOR_PID_I_BAND_RPS     0.12f
/* 电机输出限幅(占空比) */
#define MOTOR_DUTY_LIMIT         1.0f
/* 电机方向是否需要取反(装配差异), 1 = 取反
 * 含义: 0 时 duty>0 -> IN1 出 PWM; 1 时 duty>0 -> IN2 出 PWM (轮子反向)
 * 目标: duty > 0 时轮子朝"车头方向"转 */
#define MOTOR_DIR_INVERT_0       0     /* M1 左前: 本来就朝车头 */
#define MOTOR_DIR_INVERT_1       0     /* M2 左后: 同左侧, 不取反 */
#define MOTOR_DIR_INVERT_2       1     /* M3 右前: 镜像安装, 取反后才朝车头 */
#define MOTOR_DIR_INVERT_3       1     /* M4 右后: 同上 */

/* 编码器计数极性, 1 = 取反
 * 铁律: "正占空比 = 轮子朝车头 = rps > 0"。不满足就是正反馈, 轮子会飞车。
 * 改动 MOTOR_DIR_INVERT_x 之后, 这一位必须跟着一起翻!
 * (固件里另有飞车保护兜底: 占空比饱和且实测反向超过 300 ms 就急停锁存) */
#define MOTOR_ENCODER_INVERT_0   0
#define MOTOR_ENCODER_INVERT_1   0
#define MOTOR_ENCODER_INVERT_2   1     /* 与 DIR_INVERT_2 成对 */
#define MOTOR_ENCODER_INVERT_3   1     /* 与 DIR_INVERT_3 成对 */

/* ============================ 底盘(麦轮) ============================ */
#define CHASSIS_WHEEL_DIAMETER_MM   96.5f
#define CHASSIS_WHEELBASE_MM        195.0f   /* 前后轮距(轴距) */
#define CHASSIS_TRACK_MM            218.0f   /* 左右轮距(轮距) */
#define CHASSIS_MAX_VX_MM_S         800.0f
#define CHASSIS_MAX_VY_MM_S         800.0f
#define CHASSIS_MAX_WZ_MRAD_S       4000.0f
/* 轮子转向修正: 让"底盘前进"指令下四个轮子都朝车头转。
 *
 * 板上 4 个电机接口的编号是**按左右两列**排的, 不是顺时针:
 *     M1 = 左前(FL)   M2 = 左后(RL)   M3 = 右前(FR)   M4 = 右后(RR)
 *
 * 2026-11-02 实车两轮确认(正占空比、DIR_INVERT 全 0 时轮顶的走向):
 *   M1 左前 -> 车头      M2 左后 -> 车头
 *   M3 右前 -> 车尾 <-反  M4 右后 -> 车尾 <-反
 * 即**右侧两台是镜像安装的**, 同一极性下转向与左侧相反。
 * 已在电机层取反(MOTOR_DIR_INVERT_2/3, 编码器极性成对翻转), 所以
 * "正占空比 = 朝车头 = 编码器读数为正" 对所有轮子都成立, 底盘层不用再补偿。
 *
 * 注意: 物理排布与运动学角色不一致(见 app_chassis.c 的 k_role_motor), 
 * 这个宏只是转向补偿, 不负责位置映射。 */
#define CHASSIS_WHEEL_INVERT_0      0
#define CHASSIS_WHEEL_INVERT_1      0
#define CHASSIS_WHEEL_INVERT_2      0
#define CHASSIS_WHEEL_INVERT_3      0

/* 里程计 */
#define ODOM_LINEAR_SCALE           1.0f     /* 实测修正系数(走 1 m 看里程计差多少) */

/* ============================ MPU6050 ============================ */
#define MPU6050_I2C_ADDR            0x68     /* AD0 = 0 */
#define MPU6050_GYRO_FS_SEL         0x18     /* ±2000 dps, 16.4 LSB/(deg/s) */
#define MPU6050_ACCEL_FS_SEL        0x08     /* ±4 g, 8192 LSB/g */
#define MPU6050_GYRO_LSB_PER_DPS    16.4f    /* 输出数据 ±2000 dps: 16.4 LSB/dps */
/* 0x13~0x18 零偏寄存器的刻度与输出不同: 32.8 LSB/dps(±1000 dps), 且是加到
 * 陀螺原始值上(实测三轴验证)。写错刻度/符号会把零偏放大而不是抵消。 */
#define MPU6050_GYRO_OFFSET_LSB_PER_DPS 32.8f
#define MPU6050_ACCEL_LSB_PER_G     8192.0f
#define MPU6050_DLPF_CFG            0x03     /* 44 Hz */
#define MPU6050_SMPLRT_DIV          0x04     /* 1kHz/(1+4) = 200 Hz */
#define IMU_COMP_FILTER_ALPHA       0.980f   /* 互补滤波: 陀螺权重 */

/* MPU6050 安装方向(实测: 板子正面朝上平放时 az = -1g, 说明芯片贴在背面/朝下)。
 * 这里用一个"轴符号"矩阵把传感器坐标系换算成板子坐标系:
 *   diag(1, -1, -1) 等价于绕 X 轴转 180 度, 是合法旋转(行列式 +1)。
 * 若换板子/换装配, 只要板子正面朝上平放时 roll/pitch 接近 0 即可。
 * 可选: (1,1,1) 正装 / (1,-1,-1) 绕X翻180 / (-1,1,-1) 绕Y翻180 / (-1,-1,1) 绕Z翻180 */
#define IMU_SIGN_X                  (1.0f)
#define IMU_SIGN_Y                  (-1.0f)
#define IMU_SIGN_Z                  (-1.0f)
#define IMU_CALIB_SAMPLES           1000

/* ============================ 总线舵机(USART6) ============================ */
#define SERVO_UART_BAUD             115200U
#define SERVO_ID_MAX                253
#define SERVO_ID_BROADCAST          254
#define SERVO_MAX_JOINTS            16       /* 最多缓存多少个舵机的位置 */
#define SERVO_RESP_TIMEOUT_MS       30       /* 等应答超时 */
#define SERVO_DEFAULT_STEPS_PER_DEG 0.0f     /* 0 = 用协议原始 0-1000 */

/* ============================ 电池采样 ============================ */
#define BATT_ADC_CHANNEL            ADC_CHANNEL_8   /* PB0 = ADC1_IN8 */
#define BATT_DIVIDER_RATIO          11.0f           /* (100k + 10k) / 10k */
#define BATT_FILTER_ALPHA           0.2f            /* 一阶低通 */
/* 低压停车 / 低压告警已取消(2026-11-22): 电池电压只做显示和上报,
 * 不再触发 FLAG_BATT_LOW / FLAG_BATT_CRITICAL, 也不会因为电压低断开电机输出。 */
#define BATT_FULL_MV                12600            /* 满电(12.6V), 仅用于电量百分比 */

/* ============================ 安全 ============================ */
/* 2026-12-03: 应用户要求去掉通信看门狗。0=禁用(上位机断链/掉线不再自动停车, 上位机设置的超时
 * 也会被忽略); 1=恢复原行为(SAFETY_MOTOR_TIMEOUT_MS 内无有效主机帧 -> 停车锁存)。
 * 注意: 禁用后若 SBC/串口在行驶中断链, 电机将保持最后指令, 需依赖 cmd_vel 超时或人工接管。 */
#define SAFETY_COMM_WATCHDOG_ENABLED 0
#if SAFETY_COMM_WATCHDOG_ENABLED
#define SAFETY_MOTOR_TIMEOUT_MS     1000    /* 上位机超过 1s 无指令则停车 */
#endif
#define SAFETY_MOTOR_ENABLE_DEFAULT 0       /* 上电默认不使能电机(未引用, 实际由 app_safety_init 使能) */
#define SAFETY_OWD_PERIOD_MS        1000    /* 看门狗超时 */

/* ============================ 通信(USART3) ============================ */
#define COMM_UART_BAUD              1000000U   /* 1 Mbps */
#define COMM_RX_RING_SIZE           2048
#define COMM_TX_RING_SIZE           8192   /* 100Hz IMU + 50Hz 里程计约 6.3 KB/s, 留 1.3 s 余量 */
#define COMM_FRAME_MAX_PAYLOAD      128
#define COMM_SEQ_INVALID            0xFF

/* 流式上报默认频率(Hz), 0 = 关闭; 可用协议 0x03 在线修改 */
#define STREAM_IMU_DEFAULT_HZ       100
#define STREAM_ODOM_DEFAULT_HZ      50
#define STREAM_STATUS_DEFAULT_HZ    10
#define STREAM_WHEEL_DEFAULT_HZ     100    /* 0x84 轮速+累计 tick */
#define STREAM_ARM_DEFAULT_HZ       50     /* 0x83 关节角(缓存推送) */

/* 机械臂后台扫描: 每隔 1000/hz 毫秒把 6 个关节轮流读一遍(轮询, 一次一个),
 * 保证 0x83 推的是新鲜数据, 又不会长时间占用总线。 */
#define ARM_SCAN_DEFAULT_HZ         10

/* 多关节同步启动:
 *   1 = cmd 7 逐个预设 + 广播 cmd 11 启动(启动偏斜 µs 级)
 *   0 = 旧的逐条 cmd 1(每条帧到达就开始, 6 关节约 5~12 ms 偏斜)
 *
 * 2026-11-22 实测结论: cmd 7 预设/广播 cmd 11 启动本身可用, 但这台机械臂
 * 的关节机械响应(负载/静摩擦)比总线偏斜大一个数量级, 两种方式的实测
 * "首变时间差"都在 100~200 ms, 看不出同步启动的收益; 加上 cmd 7 没有 ACK,
 * 丢一条预设会让某个关节不动, 所以默认关闭, 保留代码和 0x4F 调试入口。 */
#define ARM_SYNC_START_ENABLE       0

/* 机械臂关节标定保存在 Flash 最后一个扇区(sector 11, 0x080E0000, 128 KB),
 * 程序只用到前 56 KB, 不会冲突。注意: 全片擦除(mass erase)会清掉标定。 */
#define ARM_CFG_FLASH_ADDR          0x080E0000U
#define ARM_CFG_FLASH_SECTOR        FLASH_SECTOR_11

/* ============================ 引脚(按 V1.1 实物) ============================ */
/* --- 系统 LED: PE10, 低电平点亮 --- */
#define LED_GPIO_PORT               GPIOE
#define LED_GPIO_PIN                GPIO_PIN_10
#define LED_ACTIVE_LOW              1

/* --- 蜂鸣器: PA8, 高电平响(S8050 驱动, 无源) --- */
#define BUZZER_GPIO_PORT            GPIOA
#define BUZZER_GPIO_PIN             GPIO_PIN_8

/* --- 按键: KEY1=PE1, KEY2=PE0, 上拉, 按下为低 --- */
#define KEY1_GPIO_PORT              GPIOE
#define KEY1_GPIO_PIN               GPIO_PIN_1
#define KEY2_GPIO_PORT              GPIOE
#define KEY2_GPIO_PIN               GPIO_PIN_0

/* --- 电机使能开关: PD3, 上拉, 开关闭合 = 低电平 = 允许输出 --- */
#define MOTOR_EN_SW_GPIO_PORT       GPIOD
#define MOTOR_EN_SW_GPIO_PIN        GPIO_PIN_3

/* --- 4 路编码电机: 每路 2 个 PWM 通道(IN1/IN2), 正转 = IN1 出 PWM --- */
#define M1_IN1_TIM                  htim1
#define M1_IN1_CH                   TIM_CHANNEL_4   /* PE14 */
#define M1_IN2_TIM                  htim1
#define M1_IN2_CH                   TIM_CHANNEL_3   /* PE13 */
#define M2_IN1_TIM                  htim1
#define M2_IN1_CH                   TIM_CHANNEL_2   /* PE11 */
#define M2_IN2_TIM                  htim1
#define M2_IN2_CH                   TIM_CHANNEL_1   /* PE9  */
#define M3_IN1_TIM                  htim9
#define M3_IN1_CH                   TIM_CHANNEL_1   /* PE5  */
#define M3_IN2_TIM                  htim9
#define M3_IN2_CH                   TIM_CHANNEL_2   /* PE6  */
#define M4_IN1_TIM                  htim11         /* 原理图: M4 IN1 = PB9 */
#define M4_IN1_CH                   TIM_CHANNEL_1   /* PB9  */
#define M4_IN2_TIM                  htim10
#define M4_IN2_CH                   TIM_CHANNEL_1   /* PB8  */

/* 转向反转: M3/M4 是右侧镜像安装, 取反后才朝车头。
 * 每一路的符号翻转都放在这里, 驱动层(app_motor / bsp_motor)不再有魔法数字。 */
#define M1_DIR_INVERT               MOTOR_DIR_INVERT_0
#define M1_ENC_INVERT               MOTOR_ENCODER_INVERT_0
#define M2_DIR_INVERT               MOTOR_DIR_INVERT_1
#define M2_ENC_INVERT               MOTOR_ENCODER_INVERT_1
#define M3_DIR_INVERT               MOTOR_DIR_INVERT_2
#define M3_ENC_INVERT               MOTOR_ENCODER_INVERT_2
#define M4_DIR_INVERT               MOTOR_DIR_INVERT_3
#define M4_ENC_INVERT               MOTOR_ENCODER_INVERT_3

/* --- 编码器(硬件正交解码) --- */
#define M1_ENC_TIM                  htim5        /* PA0 / PA1   */
#define M2_ENC_TIM                  htim2        /* PA15 / PB3  */
#define M3_ENC_TIM                  htim4        /* PB6 / PB7   */
#define M4_ENC_TIM                  htim3        /* PB4 / PB5   */

/* --- 总线舵机: USART6 (PC6 TX / PC7 RX), 方向控制 PE7(1OE) / PE8(2OE), 低有效 --- */
#define SERVO_TX_EN_GPIO_PORT       GPIOE
#define SERVO_TX_EN_GPIO_PIN        GPIO_PIN_7
#define SERVO_RX_EN_GPIO_PORT       GPIOE
#define SERVO_RX_EN_GPIO_PIN        GPIO_PIN_8

/* --- OLED: SSD1306 128x32 / 128x64, I2C2(与 MPU6050 共用总线) --- */
#define LCD_W                       128
#define OLED_HEIGHT                 32      /* 实测: 0.91 寸蓝光模块, 128x32 */
/* 实测该 0.91" 屏的物理可视区比 RAM 少最上面一行(内容整体偏上 1 像素),
 * 这里把绘制整体下移 1 行补偿。换屏若发现底部被切, 改成 0 即可。 */
#define OLED_Y_SHIFT                0   /* 面板 32 行完整; 之前字形被截是字库问题, 已换 Terminus */
#define OLED_I2C_ADDR               0x3C    /* 常见地址; 部分模块是 0x3D */
#define OLED_I2C_ADDR_ALT           0x3D

/* --- 串口 --- */
#define DBG_UART                    huart1      /* PA9/PA10,  115200, 调试日志 */
#define COMM_UART                   huart3      /* PD8/PD9,   1 Mbps,  上位机协议 */
#define SERVO_UART                  huart6      /* PC6/PC7,   115200, 总线舵机 */

/* ============================ 调试 ============================ */
#define LOG_LEVEL                   3     /* 0=off 1=err 2=warn 3=info 4=debug */
#define LOG_ENABLE                  1

#endif /* CONFIG_H */