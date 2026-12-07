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

/* ==================== 2. 底盘几何 ==================== */
/* 注：这三项是给底盘运动学模块用的，队友参数面板若也有这三项，以他的为准 */
#define CFG_WHEEL_RADIUS         0.026f   /* 车轮半径 m，决定转速换算成车速 */
#define CFG_HALF_WHEELBASE       0.115f   /* 前后轮中心距的一半 m */
#define CFG_HALF_TRACK           0.170f   /* 左右轮中心距的一半 m（麦轮装成 O 型填负值） */

/* ==================== 3. 限速 ==================== */
#define CFG_MAX_LINEAR_MPS       0.10f    /* 整车最大平移速度 m/s */
#define CFG_MAX_ANGULAR_RPS      3.00f    /* 整车最大自转角速度 rad/s */
#define CFG_WHEEL_MAX_RPM        350.0f   /* 单个电机最大转速 rpm */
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
 * 注：目前横移 vy 恒为 0（CFG_RC_VY_MAX=0），前/后怎么分不影响结果；
 *     以后启用横移时需要再核对前后。 */
#define CFG_MAP_FL               2        /* 左前 = M3 */
#define CFG_MAP_FR               0        /* 右前 = M1 */
#define CFG_MAP_RL               3        /* 左后 = M4 */
#define CFG_MAP_RR               1        /* 右后 = M2 */

/* 方向/编码器取反掩码：bit0=M1 bit1=M2 bit2=M3 bit3=M4，装反了改这里。
 *
 * PCB 上右侧电机（M1=右后 CN3、M2=右前 CN2）是镜像安装的，
 * 电机线和编码器 A/B 相对左侧都反了，所以这两路要**驱动和编码同时取反**：
 *   M1/M2：驱动 0、编码 0 → 轮子稳稳地倒转（PID 以为到位了，不会狂转）
 *   M1/M2：驱动 1、编码 0 → 正反馈，狂转
 *   M1/M2：驱动 1、编码 1 → 正常正转、闭环稳定
 *
 * **这两个掩码一定要成对改**：只改一个就变成正反馈，表现是轮子不受控地狂转。
 * 标定方法：先只改驱动位，看轮子是不是正转；如果转了但速度失控，再把编码位一起置上。 */
#define CFG_DRIVE_INVERT_MASK    0x03
#define CFG_ENC_INVERT_MASK      0x03

/* ==================== 8. 行为状态机参数 ==================== */
#define CFG_LINE_VX              0.17f    /* 循迹时小车往前跑的速度 m/s */
#define CFG_TURN_WZ              1.45f    /* 转弯时原地自转的快慢 rad/s（左转正/右转负） */
#define CFG_TURN_TIME_S          1.10f    /* 转弯转多久算完成（当前按时间转约90°） */
#define CFG_TURN_TIMEOUT_S       1.60f    /* 转弯超过这个时间没转完就停车保护 */

//循迹PID参数（灰度偏离黑线时往回修的力度）
#define CFG_Tracking_PID_KP      0.135f
#define CFG_Tracking_PID_KI      0.008f

/* ==================== 9. 圆（相切环）识别 ==================== */
#define CFG_CIRCLE_ENTER_SPLITS  2        /* 数到几次"两条线分开"判定进圈 */
#define CFG_CIRCLE_EXIT_SPLITS   2        /* 数到几次"两条线分开"判定出圈 */
#define CFG_CIRCLE_MIN_LOOP_MS   800      /* 两次分开之间最短间隔 ms，防止太快误判 */
#define CFG_CIRCLE_MAX_LOOP_MS   12000    /* 进圈后超过这么久还没出圈，强制退出兜底 */
#define CFG_CIRCLE_ENTER_TIMEOUT_MS 4000  /* 第1次分开后多久没等到第2次，判假分开恢复直行 */
#define CFG_CIRCLE_DEBUG_STOP_MS 0      /* 调试用：进圈后原地停多久确认入口，调成 0 正常跑 */

/* ==================== 10. 路线选择（任务阶段机）==================== */
/* 路线号 1=右转 2=直行 3=左转（进选路区后按它走） */
#define CFG_ROUTE_CONFIRM_N  3    /* 路口标记要连续看到几拍才认（防压线抖动误判） */
#define CFG_ROUTE_DEFAULT    3    /* 号码牌没识别出来时的回退路线（1右 2直 3左） */
#define CFG_ROUTE_WAIT_MS    3000 /* 发车后最多等号码牌多久，超时按回退路线走 */
#define CFG_FINISH_VX        0.4f /* 出圈再转完直角弯后巡航的速度 m/s，0=不提速 */

/* ==================== 11. 遥控（LoRa，bsp_rc_link）==================== */
#define CFG_RC_STICK_MAX         1000     /* 摇杆满杆的原始读数 */
#define CFG_RC_VX_MAX            1.00f    /* 手动模式满杆前进/后退速度 m/s */
#define CFG_RC_VY_MAX            0.00f    /* 手动模式满杆左右横移速度 m/s */
#define CFG_RC_WZ_MAX            2.00f    /* 手动模式满杆自转角速度 rad/s */
#define CFG_RC_TAKEOVER_TH       80       /* 摇杆推过这个幅度就切成手动模式 */
#define CFG_RC_TAKEBACK_MS       10000     /* 摇杆回中保持这么久自动交回循迹 */
#define CFG_RC_LOST_STOP_MS       800      /* 失联后停车多久转回自动循迹（0 = 立即回自动） */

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

#endif //APPLICATION_APP_CONFIG_H
