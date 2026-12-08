//
// Created by KoiAppler on 2026/11/14.
// 全车可调参数集中处（application 层），调参只改这个文件
//
// 单位约定（全工程统一）：
//   长度 m、速度 m/s、角速度 rad/s、加速度 m/s²、角加速度 rad/s²、转速 rpm
//

#ifndef APPLICATION_APP_CONFIG_H
#define APPLICATION_APP_CONFIG_H

/* ==================== 1. 控制循环 ==================== */
#define CFG_CTRL_HZ              100      /* 电机速度环每秒跑多少次 */
#define CFG_CTRL_DT              (1.0f / (float)CFG_CTRL_HZ)
#define CFG_CTRL_MS              (1000U / (uint32_t)CFG_CTRL_HZ)   /* 一拍多少毫秒 */

/* ==================== 2. 底盘几何 ==================== */
/* 注：这三项是给底盘运动学模块用的，队友参数面板若也有这三项，以他的为准 */
#define CFG_WHEEL_RADIUS         0.026f   /* 车轮半径 m，决定转速换算成车速 */
#define CFG_HALF_WHEELBASE       0.115f   /* 前后轮中心距的一半 m */
#define CFG_HALF_TRACK           0.170f   /* 左右轮中心距的一半 m（麦轮装成 O 型填负值） */

/* ==================== 3. 限速 ==================== */
#define CFG_MAX_LINEAR_MPS       0.5f    /* 整车最大平移速度 m/s */
#define CFG_MAX_ANGULAR_RPS      3.00f    /* 整车最大自转角速度 rad/s */
#define CFG_WHEEL_MAX_RPM        350.0f   /* 单个电机最大转速 rpm */
/* 车身角速度符号：+1 = 麦轮约定（正值左转），-1 = 整车装反时取反 */
#define CFG_WZ_SIGN              (-1.0f)
/* 由轮径和转速上限自动换算成线速度，不要手改 */
#define CFG_WHEEL_MAX_MPS        (CFG_WHEEL_MAX_RPM * 2.0f * 3.14159265f * CFG_WHEEL_RADIUS / 60.0f)

/* ==================== 4. 目标斜坡 ==================== */
#define CFG_ACC_LINEAR           1.50f    /* 整车加速能多快 m/s²（太大打滑，太小肉） */
#define CFG_ACC_ANGULAR          6.00f    /* 整车转向能多快 rad/s² */

/* ==================== 5. 速度环 PID（左/右轮分开）==================== */
/* 输出是占空比，反馈是转速；右侧电机同占空比转速更快，所以单独一组参数 */
#define CFG_PID_KP_LEFT          0.0040f  /* 左侧电机速度环 P */
#define CFG_PID_KI_LEFT          0.0250f  /* 左侧电机速度环 I */
#define CFG_PID_KP_RIGHT         0.0040f  /* 右侧电机速度环 P */
#define CFG_PID_KI_RIGHT         0.0250f  /* 右侧电机速度环 I */
#define CFG_PID_KD               0.0000f  /* 速度环 D */
#define CFG_PID_INTEGRAL_MAX     0.8000f  /* 积分上限，防止积分饱和 */
#define CFG_PID_OUTPUT_MAX       0.9500f  /* 速度环输出（占空比）上限 */

/* ==================== 6. 反馈滤波 ==================== */
#define CFG_SPEED_LPF_HZ         25.0f    /* 转速反馈低通滤波截止频率 Hz，滤掉测速毛刺 */

/* ==================== 7. 接线校准 ==================== */
/* 轮位 -> bsp 电机编号。按 PCB 丝印（俯视，USB-C 在左，灰度条在车头）：
 *
 *        CN5 = M4（左上）      CN2 = M2（右上）
 *        CN4 = M3（左下）      CN3 = M1（右下）
 *
 * 即右边是 M1/M2，左边是 M3/M4，和 mecanum 的 FL/FR/RL/RR 下标不是同一个顺序，
 * 必须经过这层映射，否则转向会反（闭环变正反馈，车原地打转）。
 * 前后方向按 bsp_motor.h 的连接器编号核对（实测：点 M3 转的是左后轮），
 * 横移 vy 启用后也要靠这张表，别再随手填。 */
#define CFG_MAP_FL               3        /* 左前 = M4（PA15/PB3，TIM2_CH1/2，CN5） */
#define CFG_MAP_FR               1        /* 右前 = M2（PC6/PC7， TIM8_CH1/2，CN2） */
#define CFG_MAP_RL               2        /* 左后 = M3（PB10/PB11，TIM2_CH3/4，CN4） */
#define CFG_MAP_RR               0        /* 右后 = M1（PC8/PC9，  TIM8_CH3/4，CN3） */

/* 方向/编码器取反掩码：bit0=M1 bit1=M2 bit2=M3 bit3=M4，某一路装反了就置 1。
 * 两个掩码必须成对改：只改驱动会变成正反馈，轮子狂转。 */
#define CFG_DRIVE_INVERT_MASK    0x0C
#define CFG_ENC_INVERT_MASK      0x0C

/* ==================== 8. 行为状态机参数 ==================== */
#define CFG_LINE_VX              0.12f    /* 循迹时小车往前跑的速度 m/s，先按这个调通，稳了再提 */
#define CFG_TURN_WZ              1.70f    /* 转弯时原地自转的快慢 rad/s（左转正/右转负） */
#define CFG_TURN_TIME_S          1.10f    /* 名义转角时间（1.45×1.10≈91°），弧形转弯时作"最短转多久" */
#define CFG_TURN_TIMEOUT_S       3.30f    /* 转这么久还没重新压上线就停车保护 */
#define CFG_TURN_CREEP_VX        0.00f    /* 转弯时叠加的前进速度 m/s：边走边转才扫得到新线；0=纯原地转（旧行为） */
#define CFG_TURN_ON_N            3        /* 中间探头连续压黑 3 拍（30ms）才算转到新线上 */

//循迹PID参数（灰度偏离黑线时往回修的力度）
#define CFG_Tracking_PID_KP      0.135f
#define CFG_Tracking_PID_KI      0.008f

/* 灰度偏移 -> 角速度 的换算系数。原来 6.3，等于最外侧探头一压线就给 3 rad/s
 * （0.17 m/s 下转弯半径只有 5.7cm），车必然甩出线；先按 2.2 试，满舵约 1.0 rad/s。 */
#define CFG_TRACK_WZ_GAIN        2.2f

/* 判"线拐到一侧"要连续几拍才认。
 * 取 10 拍（100ms）：直角弯会一直保持"四路黑"，数得够；
 * 横线扫过只是短暂经过四路黑，数不到 10 拍就已经变 ALL 并被清零。
 * 这 100ms 顺便就是转弯前的"往前直行一段"（0.12m/s ≈ 12mm）。 */
#define CFG_TURN_CONFIRM_N       10
/* 见过 ALL 之后多久内禁止起转（ms）。
 * 横线扫过有"进入"和"离开"两次四路黑，这一条挡住离开那一次。 */
#define CFG_TURN_ALL_BLOCK_MS    300

/* ==================== 9. 圆（闭合环）识别 ==================== */
/* 场地上是一个闭合圆，底部与直通道汇合。判据不再用"切点"，改用：
 *   进圈 = 通道上连续看到 5 路全黑（汇合点）
 *   出圈 = 绕行中再次看到 5 路全黑（绕满一圈），或超过 max_loop 兜底 */
#define CFG_CIRCLE_JUNCTION_N    4       /* 汇合点全黑确认拍数（10ms/拍） */
#define CFG_CIRCLE_MIN_LOOP_MS   500    /* 绕圈至少这么久才认"回到汇合点"，防刚进圈就误判 */
#define CFG_CIRCLE_MAX_LOOP_MS   12000   /* 兜底：绕这么久还没出圈就强制出圈 */
#define CFG_CIRCLE_ORBIT_TURN    0       /* 1 = 进圈先原地转 90° 再跟线；0 = 直接跟线（圆底径向接入用 0） */
#define CFG_CIRCLE_ORBIT_DIR     0       /* 进圈转向：1 = 左转进入，0 = 右转进入（蓝方自动镜像） */
#define CFG_CIRCLE_EXIT_DIR      1       /* 出圈转向：1 = 左转，0 = 右转（蓝方自动镜像） */
#define CFG_CIRCLE_DEBUG_STOP_MS 0       /* 调试用：进圈后原地停多久确认入口，调成 0 正常跑 */

/* ==================== 10. 路线选择（任务阶段机）==================== */
/* 路线号 1=左边通道 2=中间直行 3=右边通道（红方；蓝方整体镜像） */
#define CFG_ROUTE_CONFIRM_N  3    /* 路口标记要连续看到几拍才认（防压线抖动误判） */
#define CFG_ROUTE_DEFAULT    2    /* 号码牌没识别出来时的回退路线（1左 2直 3右）；选 2 是因为直行最安全 */
/* 强制路线：非 0 时忽略号码牌和视觉，直接用这条路线跑。
 * 视觉没出数据的时候（Vis_Bytes_Val 不涨）必须靠它才能单独验证循迹，测完改回 0。 */
#define CFG_FORCE_ROUTE      0
#define CFG_ROUTE_WAIT_MS    3000 /* 发车后最多等号码牌多久，超时按回退路线走 */
#define CFG_FINISH_VX        0.4f /* 出圈再转完直角弯后巡航的速度 m/s，0=不提速 */
#define CFG_CORNER_GUARD_MS  900  /* 分岔转完后多久才允许判端点直角，避开拐角图案残留 */
#define CFG_TURN_DELAY_N     50    /* 转弯前保持直行的拍数（10ms/拍）：太大就会切角冲过路口 */
#define CFG_LOST_STOP_MS     10000 /* 连续这么久看不到黑线才停车保护；0 = 关掉。
                                   * 原来是 500ms，但 2 号路的第二个直角弯处会短暂丢线，
                                   * 500ms 就直接刹停了，改 10s 当纯安全网用。
                                   * 注意 0.12m/s 下 10s 会跑出约 1.2m，别指望它救命。 */
#define CFG_CHANNEL_MIN_MS   2000 /* 进通道后至少走这么久才允许判汇合点 */
#define CFG_CHANNEL_ENTER_N  8   /* 汇合点确认拍数：中间三路压黑 + 两端白，连续几拍才认 */
#define CFG_CHANNEL_TURN_MODE 0   /* 折线段：0 = 纯 PID 跟折线；1 = 按直角原地转（旧行为） */

/* ==================== 11. 遥控（LoRa，bsp_rc_link）==================== */
#define CFG_RC_STICK_MAX         1000     /* 摇杆满杆的原始读数 */
#define CFG_RC_VX_MAX            1.00f    /* 手动模式满杆前进/后退速度 m/s */
#define CFG_RC_VY_MAX            0.00f    /* 手动模式满杆左右横移速度 m/s */
#define CFG_RC_WZ_MAX            2.00f    /* 手动模式满杆自转角速度 rad/s */
#define CFG_RC_TAKEOVER_TH       80       /* 摇杆推过这个幅度就切成手动模式 */
#define CFG_RC_TAKEBACK_MS       10000     /* 摇杆回中保持这么久自动交回循迹 */
#define CFG_RC_LOST_STOP_MS       200      /* 失联后停车多久转回自动循迹（0 = 立即回自动） */

/* ==================== 12.0 串口分工（视觉 / LoRa）==================== */
/* 板上两组全双工串口（见硬件 pinmap）：
 *   串口 1 = U10（7P 排针）：PC12 = UART5_TX，PD2 = UART5_RX
 *   串口 2 = H3 （4P 排针）：PC10 = UART4_TX，PC11 = UART4_RX
 *
 * 当前接法：视觉占串口 1（U10 / UART5），LoRa 接串口 2（H3 / UART4）。
 * 要换回原接法（视觉 UART4、LoRa UART5），把下面这个宏改成 0 重新编译即可。 */
#define CFG_VISION_ON_UART5       1

/* ==================== 12. 视觉（红绿灯 + 号码牌）==================== */
/* 视觉每帧 3 字节：0xAA 数据 0x55；颜色 1红 2绿 3黄 0灭，数字 1~9 */
#define CFG_VISION_ROUTE_ENABLE   1       /* 1 = 用号码牌数字自动选路；0 = 只用 CFG_ROUTE_DEFAULT */
#define CFG_VISION_DIGIT_STABLE_MS 200    /* 数字保持不变多久才认 */
#define CFG_VISION_COLOR_STABLE_MS 250    /* 颜色保持不变多久才认（防单帧误判） */
#define CFG_VISION_ALIVE_MS       1500    /* 多久没收到帧就认为视觉掉线（仅观测） */
#define CFG_VISION_LIGHT_ENABLE   1       /* 1 = 红绿灯闸门生效；0 = 完全忽略颜色 */
#define CFG_VISION_DEBUG          0       /* 1 = 台架联调：强制待机，绿灯慢速走、红/黄停；比赛必须改 0 */
#define CFG_VISION_DEBUG_VX       0.12f   /* 台架绿灯前进速度 m/s */

/* ==================== 13. 舵机（bsp_servo）==================== */
#define CFG_SERVO_SWEEP_TEST      1       /* 1 = 1 号舵机 30°/150° 来回摆，自检用；接入机构后改 0 */

/* ==================== 14. 场地方位（红蓝方）==================== */
/* 红方：建筑区在左、中轴线在右；蓝方完全镜像。比赛抽签后现场设定。
 * 只在遥控器待机（STANDBY）时长按 K8 切换，自动阶段中按键无效。 */
#define CFG_TEAM_SIDE_DEFAULT     0       /* 上电默认：0 = 红方，1 = 蓝方 */
#define CFG_SIDE_KEY              0x10    /* 遥控器 K8（PA6，bit4） */
#define CFG_SIDE_HOLD_MS          1500    /* 按住多久算一次换边 */
#define CFG_SIDE_STICK_TH         200     /* 摇杆回中判定阈值（满杆1000）；太小会被中位漂移挡住按键 */
/* 换边反馈：按"点几下"区分，不依赖看哪个轮子转。
 * 红方 = 抖 1 下，蓝方 = 抖 2 下（中间隔 CFG_SIDE_FB_GAP_MS）。0 = 关闭反馈。 */
#define CFG_SIDE_FB_MS            250     /* 每一下点动的时长 ms */
#define CFG_SIDE_FB_GAP_MS        250     /* 蓝方两下之间的停顿 ms */
#define CFG_SIDE_FB_DUTY          0.45f   /* 点动占空比，太小会有轮子转不动看不出区别 */

/* ==================== 15. 离线黑匣子（components_blackbox）==================== */
/* 车跑起来接不了 ST-Link，所以把每拍的灰度位、偏移、vx/wz、阶段、状态存进 RAM。
 * 车停稳 CFG_BB_STILL_MS 之后，自动从视觉口（串口1 / PC12）按 CSV 打印整段历史，
 * 跑完接 USB-TTL 到 PC12+GND 就能在串口助手里存下来。
 * 打印是阻塞的，约 5 秒，只在车停稳时触发。 */
#define CFG_BB_STILL_MS           3000    /* 指令为零持续多久算"停稳" */
#define CFG_BB_MIN_FRAMES         100     /* 少于这么多帧不打印，避免刚上电就打印空表 */

#endif //APPLICATION_APP_CONFIG_H
