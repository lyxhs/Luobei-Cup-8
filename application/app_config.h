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
/* 实车实测值（2026-12 新底板），Must 与 Motion.c 的 Mecanum_Init() 保持一致。
 * 以前这两项写的是旧底板的 0.115 / 0.170，而且从未被引用过（Mecanum_Init 里写死），
 * 现在已改为引用本宏，改这里就是改运动学。 */
#define CFG_WHEEL_RADIUS         0.026f   /* 车轮半径 m，决定转速换算成车速 */
#define CFG_HALF_WHEELBASE       0.105f  /* 前后轮中心距的一半 m */
#define CFG_HALF_TRACK           0.12f   /* 左右轮中心距的一半 m */

/* ==================== 3. 限速 ==================== */
#define CFG_MAX_LINEAR_MPS       0.10f    /* 整车最大平移速度 m/s */
#define CFG_MAX_ANGULAR_RPS      3.00f    /* 整车最大自转角速度 rad/s */
#define CFG_WHEEL_MAX_RPM        350.0f   /* 单个电机最大转速 rpm */
/* 车身角速度符号：+1 = 麦轮约定（正值左转），-1 = 整车装反时取反 */
#define CFG_WZ_SIGN              (-1.0f)
/* 由轮径和转速上限自动换算成线速度，不要手改 */
#define CFG_WHEEL_MAX_MPS        (CFG_WHEEL_MAX_RPM * 2.0f * 3.14159265f * CFG_WHEEL_RADIUS / 60.0f)

/* ==================== 4. 目标斜坡 ==================== */
#define CFG_ACC_LINEAR           1.50f    /* 整车加速能多快 m/s²（太大打滑，太小肉） */
#define CFG_ACC_ANGULAR          5.00f    /* 整车转向能多快 rad/s² */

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
/* 以下为 V2.2 基线：转弯靠定时结束，不靠探头判上线 */
#define CFG_LINE_VX              0.18f    /* 循迹时小车往前跑的速度 m/s */
#define CFG_TURN_WZ              1.20f    /* 原地转弯角速度 rad/s（左转正/右转负） */
#define CFG_TURN_TIME_S          1.20f    /* 正常转弯时长：约90°，到时自动回循迹 */
#define CFG_TURN_TIMEOUT_S       1.60f    /* 转弯超时：超过则停车保护 */

//循迹PID参数（灰度偏离黑线时往回修的力度）
#define CFG_Tracking_PID_KP      0.15f
#define CFG_Tracking_PID_KI      0.005f

/* ==================== 9. 圆（相切环）识别 ====================
 * 直线和圆之间隔了一段过渡弧，所以进圈要经过两次"分开"：
 *     直线 --(第1次分开)--> 过渡弧 --(第2次分开)--> 圆
 * 判据是数"分开"图案（右侧 + 中间同时压黑）出现的次数，
 * 中间和圆上只有一条线，不会出现这个图案。
 */
#define CFG_CIRCLE_ENTER_SPLITS   2      /* 进圈要连续检测到几次"分开" */
#define CFG_CIRCLE_EXIT_SPLITS    2      /* 旧出圈判据（已由 EXIT_TANGENT_N 取代） */
/* 出圈 = 进圈完成之后再数几个切线（默认 1）。
 * 进圈用掉 2 次"分开"，所以 1 相当于全程第 3 次。
 * 不直接比"全程第 3 次"是因为绕圆时 S1 常常一直黑、图案不再产生上升沿，
 * 第 3 个边沿可能永远不来；按"进圈后的增量"数才稳。 */
/* 出圈要"进圈后再数 2 个切线"（全程第 3、4 次）。 */
#define CFG_CIRCLE_EXIT_TANGENT_N 5
/* 同一对切线之间的最小间隔 ms：第 1↔2 次（进圈）和第 3↔4 次（出圈）都要满足，
 * 但第 2→3 次（进圈结束→出圈起点）不限制。 */
#define CFG_CIRCLE_TAN_MIN_GAP_MS 500
/* 出圈后多久内禁止通用直角判据。CIRCLE_DONE 同拍阶段就切到 FINISH，
 * 出口的切线/拐角图案会被立刻当成 90° 转掉；封锁 1s 让车先离开出圈切线。
 * 1s @0.17m/s ≈ 17cm，注意别把出圈后真正常里的直角弯也一起挡掉。 */
#define CFG_CIRCLE_EXIT_GUARD_MS  1000
#define CFG_CIRCLE_MIN_LOOP_MS    800    /* 出口两次"分开"之间至少隔多久 ms */
#define CFG_CIRCLE_MAX_LOOP_MS    16000  /* 一直没出圈时的兜底，避免卡在绕圈 */
/* 第1次"分开"后多久没等到第2次，判假分开并恢复。
 * 注意：这个窗口必须能覆盖"交汇点误判的那一次"到"真正第二个切点"之间的时间，
 * 否第二次切点到来时 splits 已经被清零，永远凑不满 enter_splits=2。
 * 所以先保留 4000；要缩短得先解决交汇点误判切点（见 BSP_Gray_CirclePattern）。 */
#define CFG_CIRCLE_ENTER_TIMEOUT_MS 4000
#define CFG_CIRCLE_DEBUG_STOP_MS  300    /* 调试：进圈后原地停车多少 ms，0 = 正常跑 */
#define CFG_CIRCLE_TAN3_DEBUG_STOP_MS 300 /* 调试：第 3 条切线成立后原地暂停多少 ms，0 = 关闭 */

/* ==================== 10. 路线选择（任务阶段机）==================== */
/* 路线号 1=左边通道 2=中间直行 3=右边通道（红方；蓝方整体镜像） */
#define CFG_ROUTE_CONFIRM_N  2    /* 标记确认拍数（10ms/拍），防压线抖动误判 */
#define CFG_ROUTE_DEFAULT    3    /* 当前固定走 2 号路（1左 2直 3右，红方视角） */
/* 发车后最多等号码牌多久，超时按 CFG_ROUTE_DEFAULT 走。
 * 计时从进入 AUTO 开始，是固定时间窗，**心跳不会重置它**：
 * 就算视觉一直在发心跳、但 8s 内没有 0x23 路线帧，也照常发车走默认路线。 */
#define CFG_ROUTE_WAIT_MS    8000
/* 车正式开始移动（脱离 hold）后多久内不检测选路 ALL。
 * 发车初期探头可能还压在起跑横线/启动区图案上，很容易把起步图案当成选路横线。
 * 1500ms @0.17m/s ≈ 25.5cm；0 = 不封锁。 */
#define CFG_ROUTE_START_GUARD_MS 1500
/* 3 号路过了交汇点（拐进圆的那次转弯结束）后，这么久内没检测到第 1 个切点，
 * 就自动认为第 1 个切点已经检测到（把进圈切点计数直接加 1），让下一个切点
 * 能凑满 enter_splits 进圈。避免第 1 个切点漏检导致一直不进圆。0 = 关闭。 */
#define CFG_ROUTE3_FIRST_TAN_MS 1000
#define CFG_ROUTE_RUN_GUARD_MS 5000 /* 选路（拐上横线）之后多久内禁止判交汇点，0=不封锁 */
/* 选路 ALL 之后，通用直角判据先封锁这么久（2 号路）。
 * ALL 是横线，车离开时如果有一点偏航，会先出现单侧三黑（S3/S4/S5 或 S1/S2/S3），
 * 正好命中 TurnLeft/TurnRight 模板，4 拍确认就会误起转。
 * 500ms @0.17m/s ≈ 8.5cm，够整排探头离开横线；0 = 不封锁。 */
#define CFG_ROUTE_ALL_GUARD_MS 500
#define CFG_FINISH_VX        0.2f /* 出圈再转完直角弯后巡航的速度 m/s，0=不提速
                                     * 原 0.4，按"减小 1/3"改为 0.4×2/3 = 0.267 */

/* ==================== 11. 遥控（LoRa，bsp_rc_link）==================== */
#define CFG_RC_STICK_MAX         1000     /* 摇杆满杆的原始读数 */
#define CFG_RC_VX_MAX            1.00f    /* 手动模式满杆前进/后退速度 m/s */
#define CFG_RC_WZ_MAX            1.50f    /* 手动模式满杆自转角速度 rad/s */
#define CFG_RC_TRANSLATE_MAX     0.80f    /* 平移模式的车体速度上限 m/s */
#define CFG_RC_TRANSLATE_YAW_KP  2.0f     /* 航向误差反馈系数，1/s */
#define CFG_RC_TRANSLATE_YAW_KD  0.25f    /* 角速度阻尼 */
#define CFG_RC_TRANSLATE_YAW_MAX 0.30f    /* 航向修正上限，rad/s */
#define CFG_RC_TRANSLATE_HOLD_MS  500u
#define CFG_K8_DOUBLE_MS         350u
#define CFG_RC_TRANSLATE_FB_MS   100u    /* 平移提示每个方向的短转时间 */
/* 遥控失联后先停车多久再回 AUTO。设 0 = 立即回自动。
 * 200ms 的作用：刚上电/短暂丢帧时先别动，确认真的没有遥控再切自动。 */
#define CFG_RC_LOST_STOP_MS      200

/* ==================== 12.0 串口分工（视觉 / LoRa）==================== */
/* 板上两组全双工串口（见硬件 pinmap）：
 *   串口 1 = U10（7P 排针）：PC12 = UART5_TX，PD2 = UART5_RX
 *   串口 2 = H3 （4P 排针）：PC10 = UART4_TX，PC11 = UART4_RX
 *
 * 当前接法：视觉占串口 1（U10 / UART5），LoRa 接串口 2（H3 / UART4）。
 * 要换回原接法（视觉 UART4、LoRa UART5），把下面这个宏改成 0 重新编译即可。 */
#define CFG_VISION_ON_UART5       1

/* ==================== 12. 视觉（红绿灯 + 号码牌）==================== */
/* 双向同一套帧：AA 55 LEN CMD DATA CRC8（poly 0x07，只算 LEN+CMD+DATA）。
 *   板子发 start ： AA 55 01 21 01 D7
 *   视觉发灯色  ： CMD 0x22，00无 01红 02绿 03黄
 *   视觉发路线  ： CMD 0x23，01/02/03，未识别 00 */
/* 视觉已能开机自启，不需要板子发 start 去拉程序，所以这里关闭。
 * 板子不发 start，也就不会有 TX 回显到 RX，串口上只剩相机真正发来的帧。
 * 以后如果改用 listen_start.py 那套"收到 start 才切程序"，再改回 1。 */
#define CFG_VISION_START_ENABLE     0     /* 1 = 持续向视觉发 start 帧；0 = 不发 */
#define CFG_VISION_START_PERIOD_MS  200   /* start 帧周期 ms（视觉回帧是 500ms 一帧） */
/* 诊断：把最近 64 个收到的原始字节存进 Vis_Raw_Buf，供 ST-Link 读出来看线上到底是什么。
 * 几十 B/s 的数据量，开销可忽略；不需要时改 0。 */
#define CFG_VISION_RAW_DEBUG        1
/* 1 = 用号码牌数字自动选路（等不到就按 CFG_ROUTE_DEFAULT 走），0 = 只用默认路线 */
#define CFG_VISION_ROUTE_ENABLE   1
#define CFG_VISION_DIGIT_STABLE_MS 200    /* 数字保持不变多久才认 */
#define CFG_VISION_COLOR_STABLE_MS 250    /* 颜色保持不变多久才认（防单帧误判） */
#define CFG_VISION_ALIVE_MS       1500    /* 多久没收到帧就认为视觉掉线（仅观测） */
#define CFG_VISION_LIGHT_ENABLE   1       /* 1 = 红绿灯闸门生效；0 = 完全忽略颜色 */
/* 1 = 全局识别红灯（任何阶段都停）；0 = 仅在 LightArmed=1（出圆之后）才认红。 */
#define CFG_VISION_LIGHT_GLOBAL   1
#define CFG_VISION_DEBUG          0       /* 1 = 台架联调：强制待机，绿灯慢速走、红/黄停；比赛必须改 0 */
#define CFG_VISION_DEBUG_VX       0.12f   /* 台架绿灯前进速度 m/s */

/* ==================== 13. 舵机（bsp_servo）==================== */
/* 右摇杆左右控制 1 号连续旋转，回中停止。 */
#define CFG_SERVO_CTRL_ID         1u      /* 摇杆控制的舵机 ID */
#define CFG_SERVO1_STOP_DEAD      140    /* 进入中位即停 */
#define CFG_SERVO1_START_DEAD     200    /* 离开中位后连续两帧才启动 */
#define CFG_SERVO1_SPIN_MIN       180u
#define CFG_SERVO1_SPIN_MAX       320u
#define CFG_SERVO1_SPIN_TURNS       1u   /* 有效输入持续续发，每条指令仅允许一圈 */
#define CFG_SERVO1_SPIN_RESEND_MS  80u

/* 右摇杆上下(rc.arm)控 2 号舵机，按实车方向反转输入。 */
#define CFG_SERVO2_ID             2u      /* 2 号舵机 ID */
#define CFG_SERVO2_ANGLE_MIN      30.0f
#define CFG_SERVO2_ANGLE_MAX      150.0f
#define CFG_SERVO2_STICK_DEAD     60      /* 回中死区，|arm|小于此值保持上次角度不重复发 */
#define CFG_SERVO2_JOG_STEP_DEG   12.0f  /* 满杆单步，从实测角度起算 */
#define CFG_SERVO2_JOG_MOVE_MS    100u
#define CFG_SERVO2_JOG_SETTLE_MS  25u
#define CFG_SERVO2_LIFT_DELTA_DEG 20.0f  /* 双击 K8，目标角增大对应逆时针 */
#define CFG_SERVO2_MOVE_MS        200     /* 舵机转到目标角度的用时 ms */

/* 2 号舵机上电确认位置模式后，使用实车标定的复位角。 */
#define CFG_SERVO2_BOOT_ANGLE     115.0f  /* 2 号 */

/* 两颗舵机共用启动时限，含初始等待。每轮只查询还没回复的 ID。 */
#define CFG_SERVO_BOOT_DELAY_MS   500u
#define CFG_SERVO_BOOT_POLL_MS    100u
#define CFG_SERVO_BOOT_TIMEOUT_MS 3000u
/* 3 号舵机：长按 K6 顺时针 / 长按 K5 逆时针连续转，松手停。
 * K5/K6 与 KEY_PROBE 的 ID003/004 点动互斥，探针启用时会屏蔽这两个键。 */
#define CFG_SERVO3_KEY_POSITION   1      /* K5/K6 控制小臂位置 */
#define CFG_SERVO3_ID             3u     /* 3 号舵机 ID */
#define CFG_SERVO3_KEY_CW         0x08u  /* K6（SW6，bit3）：长按顺时针 */
#define CFG_SERVO3_KEY_CCW        0x04u  /* K5（SW5，bit2）：长按逆时针 */
#define CFG_SERVO3_STEP_P         119    /* 每步约 16° 舵机指令角 */
#define CFG_SERVO3_MOVE_MS        180u

/* 4 号舵机：K3 张开 / K4 收紧，随新按键帧按位置步进。
 * 与 3 号的 K5/K6 合起来占满 K3~K6，KEY_PROBE 已无可用键，故默认关闭。 */
#define CFG_SERVO4_KEY_POSITION   1      /* K3/K4 控制夹爪位置 */
#define CFG_SERVO4_ID             4u     /* 4 号舵机 ID */
#define CFG_SERVO4_KEY_CW         0x01u  /* K3（SW3，bit0）：长按顺时针 */
#define CFG_SERVO4_KEY_CCW        0x02u  /* K4（SW4，bit1）：长按逆时针 */
#define CFG_SERVO4_STEP_P          178   /* 每步约 24° 舵机指令角 */
#define CFG_SERVO4_MOVE_MS        180u

/* 改 ID 验证：按对应键，对应 ID 的舵机点动一次（90°↔150° 来回切）。
 * 当前 K3~K6 被 3/4 号舵机长按旋转占满，此探针默认关闭。
 * 要改 ID 逐个核对时：把 CFG_SERVO3_KEY_POSITION、CFG_SERVO4_KEY_POSITION 都改 0，此项改 1。 */
#define CFG_SERVO_KEY_PROBE       0
#define CFG_SERVO_KEY_ID1         0x01u   /* K3（SW3，bit0）→ ID 001 */
#define CFG_SERVO_KEY_ID2         0x02u   /* K4（SW4，bit1）→ ID 002 */
#define CFG_SERVO_KEY_ID3         0x04u   /* K5（SW5，bit2）→ ID 003 */
#define CFG_SERVO_KEY_ID4         0x08u   /* K6（SW6，bit3）→ ID 004 */
#define CFG_SERVO_KEY_PROBE_A     90.0f
#define CFG_SERVO_KEY_PROBE_B     150.0f
#define CFG_SERVO_KEY_PROBE_MS    300     /* 点动用时 ms */

/* ==================== 14. 场地方位（红蓝方）==================== */
/* 红方：建筑区在左、中轴线在右；蓝方完全镜像。比赛抽签后现场设定。
 * 只在遥控器待机（STANDBY）时长按 K8 切换，自动阶段中按键无效。 */
#define CFG_TEAM_SIDE_DEFAULT     1     /* 上电默认：0 = 红方，1 = 蓝方（当前=蓝方） */
#define CFG_SIDE_KEY              0x10    /* 遥控器 K8（PA6，bit4） */
#define CFG_SIDE_HOLD_MS          1500    /* 按住多久算一次换边 */
#define CFG_SIDE_STICK_TH         200     /* 摇杆回中判定阈值（满杆1000）；太小会被中位漂移挡住按键 */
/* 换边反馈：按"点几下"区分，不依赖看哪个轮子转。
 * 红方 = 抖 1 下，蓝方 = 抖 2 下（中间隔 CFG_SIDE_FB_GAP_MS）。0 = 关闭反馈。 */
#define CFG_SIDE_FB_MS            250     /* 每一下点动的时长 ms */
#define CFG_SIDE_FB_GAP_MS        250     /* 蓝方两下之间的停顿 ms */
#define CFG_SIDE_FB_DUTY          0.45f   /* 点动占空比，太小会有轮子转不动看不出区别 */

#endif //APPLICATION_APP_CONFIG_H
