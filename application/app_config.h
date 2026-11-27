//
// Created by KoiAppler on 2026/11/14.
// 全车可调参数集中处（application 层）
//
// 为什么要有这个文件：
//   components/ 里的算法模块不写死任何"这辆车"的数（它们要能复用到别的车），
//   所有具体数值由 application 层在 Init 时注入。参数集中在这里的好处：
//     1. 调参只改一个文件，不用翻算法源码
//     2. 换车/换轮径只改这里的宏
//     3. 答辩时可以直接指着这张表讲"每个数从哪来"
//
// 单位约定（全工程统一）：
//   长度 m、速度 m/s、角速度 rad/s、加速度 m/s²、角加速度 rad/s²、转速 rpm
//

#ifndef APPLICATION_APP_CONFIG_H
#define APPLICATION_APP_CONFIG_H

/* ==================== 1. 控制循环 ==================== */
#define CFG_CTRL_HZ              100      /* 速度环频率 Hz（建议100，主循环里软定时） */
#define CFG_CTRL_DT              (1.0f / (float)CFG_CTRL_HZ)

/* ==================== 2. 底盘几何（2026-11-16 实车 SolidWorks 实测）====================
 * 注：底盘运动学模块由队友实现，本段数值仅作"实测记录 + 对表核对"用，
 *     若队友的参数面板里也有这三项，以他的为准，不要两边各改一份。 */
#define CFG_WHEEL_RADIUS         0.026f   /* 轮半径 m：麦轮直径约50mm -> 0.025（若装车压地后直径有变，按实测改） */
#define CFG_HALF_WHEELBASE       0.115f  /* 半轴距 m：前后轮中心距 132.28mm /2 */
#define CFG_HALF_TRACK           0.170f  /* 半轮距 m：左右轮中心距 222.5mm /2
                                             若麦轮辊子装成 O 型，这里填负值 */

/* ==================== 3. 限速（"转速上限"就在这里调）==================== */
/* 整车限速：上层指令超过它会被裁剪（保护机械、方便新手操作）
 * 上限受单轮能力约束：350rpm x 2*pi*0.025/60 ≈ 0.92m/s，平移时每轮至少承担 |vx|
 * （斜移 vx+vy 会更大），故整车限速取 0.80 留余量 */
#define CFG_MAX_LINEAR_MPS       0.10f    /* 最大平移速度 m/s */
#define CFG_MAX_ANGULAR_RPS      3.00f    /* 最大自转角速度 rad/s
                                             自转轮速 = (lx+ly)*wz = 0.177*4 ≈ 0.71m/s < 0.92，安全 */

/* 单轮转速上限：逆解出来的轮速超过它时按比例整体缩放（不会跑偏） */
#define CFG_WHEEL_MAX_RPM        350.0f   /* MG310 标称 310rpm 左右，留余量取 350 */
/* 由轮径和转速上限自动换算成线速度，不要手改 */
#define CFG_WHEEL_MAX_MPS        (CFG_WHEEL_MAX_RPM * 2.0f * 3.14159265f * CFG_WHEEL_RADIUS / 60.0f)

/* ==================== 4. 目标斜坡（限加速度）==================== */
#define CFG_ACC_LINEAR           1.50f    /* 线加速度上限 m/s²：太大麦轮打滑，太小手感肉 */
#define CFG_ACC_ANGULAR          6.00f    /* 角加速度上限 rad/s² */

/* ==================== 5. 速度环 PID（左/右轮分开）==================== */
/* 输出是 duty(-1~1)，反馈是 rpm，所以 Kp 的量纲是 duty/rpm。
 * 右侧电机同样占空比下转速约为左侧 2.4 倍，环路增益更高，单独降增益。 */
#define CFG_PID_KP_LEFT          0.0040f
#define CFG_PID_KI_LEFT          0.0250f
#define CFG_PID_KP_RIGHT         0.0040f
#define CFG_PID_KI_RIGHT         0.0250f
#define CFG_PID_KD               0.0000f
#define CFG_PID_INTEGRAL_MAX     0.8000f
#define CFG_PID_OUTPUT_MAX       0.9500f

/* ==================== 6. 反馈滤波 ==================== */
#define CFG_SPEED_LPF_HZ         25.0f    /* 测速低通截止频率 Hz（1kHz环时≈TASK6的alpha0.15） */

/* ==================== 7. 接线校准 ==================== */
/* 轮子编号 FL/FR/RL/RR=0..3 -> bsp电机编号，装车后按实物填 */
#define CFG_MAP_FL               0
#define CFG_MAP_FR               1
#define CFG_MAP_RL               2
#define CFG_MAP_RR               3

/* 方向/编码器取反：bit0=M1(FL) bit1=M2(RL) bit2=M3(FR) bit3=M4(RR) */
#define CFG_DRIVE_INVERT_MASK    0x03
#define CFG_ENC_INVERT_MASK      0x08

/* ==================== 8. 行为状态机参数 ==================== */
#define CFG_LINE_VX              0.17f    /* 循迹前进速度 m/s */
#define CFG_TURN_WZ              1.4f    /* 原地转弯角速度 rad/s（左转正/右转负） */
#define CFG_TURN_TIME_S          1.10f    /* 正常转弯时长：约90°，到时自动回循迹 */
#define CFG_TURN_TIMEOUT_S       1.60f    /* 转弯超时：超过则停车保护 */

//循迹PID参数
#define CFG_Tracking_PID_KP      0.135f
#define CFG_Tracking_PID_KI      0.008f

/* ==================== 9. 圆（相切环）识别 ====================
 * 直线和圆之间隔了一段过渡弧，所以进入圆要经过两次"分开"：
 *     直线 --(第1次分开)--> 过渡弧 --(第2次分开)--> 圆
 * "分开"的图案是"最右 + 中间同时压黑"（两条线之间是白的）。
 * 判据就是数这个图案出现几次，中间和圆上只有一条线，不会出现。
 */
#define CFG_CIRCLE_ENTER_SPLITS  2      /* 进圈要连续检测到几次"分开" */
#define CFG_CIRCLE_EXIT_SPLITS   2      /* 出圈要连续检测到几次"分开" */

#define CFG_CIRCLE_MIN_LOOP_MS   800   /* 出口两次"分开"之间至少隔多久 ms */
#define CFG_CIRCLE_MAX_LOOP_MS   10000  /* 一直没出圈时的兜底，避免一直压着转弯判断 */
#define CFG_CIRCLE_ENTER_TIMEOUT_MS 5000 /* 第1次分开后多久没等到第2次，判假分开并恢复正常 */

/* 调试开关：识别到进圈后原地停车多少 ms，用来确认进圈点是不是真的在圆入口。
 * 确认完改成 0 就是正常跑。 */
#define CFG_CIRCLE_DEBUG_STOP_MS 1000

/* ==================== 10. 路线选择（任务阶段机）====================
 * 流程：
 *   上电 -> 选路区(Gray_All，5路全黑) -> 按 CFG_ROUTE 执行第一条路
 *        -> 沿路走 -> 见到下一次标记再执行一段 -> 进圆检测
 *        -> 圆跑完 -> 通用直角转弯判断接管
 *
 *   路线号      选路区动作        沿路后遇到下一次标记
 *     1          右转 90°         直角边 -> 右转 90°
 *     2          直行            中间3路压黑 -> 直行
 *     3          左转 90°         （实车确定后自己改，见 components_Task.c 的 TODO）
 */
#define CFG_ROUTE            3    /* 本次跑哪条路：1 / 2 / 3 */
#define CFG_ROUTE_CONFIRM_N  5    /* 标记确认拍数（10ms/拍），防止压线抖动误判 */

/* ==================== 11. 遥控（LoRa，bsp_rc_link）==================== */
/* 遥控板 + LoRa 已由硬件组交付实测；车上只管收帧，协议固定 ±1000 满杆 */
#define CFG_RC_STICK_MAX         1000     /* 摇杆满杆原始值 */
#define CFG_RC_VX_MAX            0.50f    /* 手动模式满杆前进/后退速度 m/s */
#define CFG_RC_VY_MAX            0.40f    /* 手动模式满杆左右横移速度 m/s */
#define CFG_RC_WZ_MAX            1.50f    /* 手动模式满杆自转角速度 rad/s */
/* 遥控端按键绑定还没做、发不出模式帧，所以用"推杆即接管"：
 * 摇杆幅度超过阈值就切手动，回中保持一段时间自动回循迹。
 * 以后遥控端绑定按键发了模式帧，模式帧自动优先生效。 */
#define CFG_RC_TAKEOVER_TH       80       /* 推杆接管阈值（三轴合成幅度，量程±1000） */
#define CFG_RC_TAKEBACK_MS       1000     /* 摇杆回中保持多久后自动回循迹 ms */

#endif //APPLICATION_APP_CONFIG_H
