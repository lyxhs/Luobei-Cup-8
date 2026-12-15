/* 独立位置标定固件，只初始化遥控和舵机总线。 */
#include "main.h"
#include "Motion.h"
#include "app_config.h"
#include "bsp_rc_link.h"
#include "bsp_servo.h"

#ifdef SERVO3_CALIBRATION
#define JOG_ID CFG_SERVO3_ID
#define JOG_CW CFG_SERVO3_KEY_CW
#define JOG_CCW CFG_SERVO3_KEY_CCW
#define JOG_STEP_P CFG_SERVO3_STEP_P
#define Servo4_Mode_Val Servo3_Mode_Val
#define Servo4_Pos_Val Servo3_Pos_Val
#define Servo4_Angle_Val Servo3_Angle_Val
volatile uint32_t Cal_Arm_Key_Frames;
#else
#define JOG_ID CFG_SERVO4_ID
#define JOG_CW CFG_SERVO4_KEY_CW
#define JOG_CCW CFG_SERVO4_KEY_CCW
#define JOG_STEP_P 90  /* 约 12° 舵机指令角 */
#endif

#define MOVE_MS         180u
#define SETTLE_MS       50u
#define POLL_MS         400u
#define MODE_HOLD_MS    2000u
#define JOG_KEYS       (JOG_CW | JOG_CCW)
#define MODE_CHORD      (CFG_SIDE_KEY | JOG_CW)

volatile int Servo4_Mode_Val, Servo4_Pos_Val;
volatile float Servo4_Angle_Val = -1.0f;
volatile int Rc_Alive_Val, Rc_Keys_Val;
volatile int Cal_Last_Result, Cal_Target_P, Cal_Before_P, Cal_After_P;
volatile uint32_t Cal_Attempts;
volatile uint32_t Cal_Key_Frames;
volatile uint32_t Cal_Rc_Frames, Cal_Gripper_Key_Frames;
volatile int Cal_Armed, Cal_Feedback_Val;

static uint32_t last_poll;
static uint32_t last_key_frame;
static uint8_t last_keys;
static uint32_t move_start;
static uint8_t armed;
static uint8_t moving;
static uint8_t blocked_keys;
static uint8_t pending_keys;
static uint8_t mode_stage; /* 0 待命，1 已单独按 K8，2 正在按组合键 */
static uint32_t chord_start;

static void drain_bus(void)
{
    while (!Servo_IsIdle()) Servo_Task();
}

static int sample_position(void)
{
    int mode = Servo_ReadBootMode(JOG_ID);
    int pos = 0;
    if (mode == 1 && Servo_ReadPos(JOG_ID) == 0) {
        drain_bus();
        ServoState_t state = Servo_Get();
        if (state.pos_valid & (1u << (JOG_ID - 1u))) {
            pos = state.pos[JOG_ID - 1u];
        }
    }
    Servo4_Mode_Val = mode;
    Servo4_Pos_Val = pos;
    Servo4_Angle_Val = pos ? (pos - 500) * 0.135f : -1.0f;
    if (!mode) Cal_Feedback_Val = -1;           /* 未收到有效模式 */
    else if (mode != 1) Cal_Feedback_Val = -2; /* 有回复，模式不符 */
    else if (!pos) Cal_Feedback_Val = -3;      /* 模式 1 已确认，位置回读失败 */
    else Cal_Feedback_Val = 1;
    return pos;
}

static void jog(int direction)
{
    ++Cal_Attempts;
    Cal_Target_P = Cal_After_P = 0;
    int pos = sample_position();
    Cal_Before_P = pos;
    if (!pos) {
        Cal_Last_Result = -1;
        blocked_keys = last_keys;
        return;
    }
    int target = pos + direction * JOG_STEP_P;
    if (target < 500) target = 500;
    if (target > 2500) target = 2500;
    if (target == pos) {
        Cal_Last_Result = -2;
        blocked_keys = last_keys;
        return;
    }
    if (Servo_SetPos(JOG_ID, (uint16_t)target, MOVE_MS) != 0) {
        Cal_Last_Result = -3;
        blocked_keys = last_keys;
        return;
    }
    Cal_Target_P = target;
    drain_bus();
    if (Servo_Get().last_err == 3u) {
        Cal_Last_Result = -3;
        blocked_keys = last_keys;
        return;
    }
    move_start = HAL_GetTick();
    moving = 1u;
    Cal_Last_Result = 3;
}

static void verify_move(void)
{
    int actual = sample_position();
    moving = 0u;
    Cal_After_P = actual;
    if (!actual) Cal_Last_Result = -5;
    else if (actual == Cal_Before_P) Cal_Last_Result = -6;
    else if (actual < Cal_Target_P - 15 || actual > Cal_Target_P + 15) Cal_Last_Result = -4;
    else Cal_Last_Result = 1;
    if (Cal_Last_Result != 1) {
        blocked_keys = last_keys;
        pending_keys = 0u;
    }
}

static void select_position_mode(void)
{
    armed = 0u; /* 切换后要先松开，再接收普通点动命令。 */
    mode_stage = 0u;
    sample_position();
    if (!Servo4_Mode_Val) {
        Cal_Last_Result = -1;
        return;
    }
    if (Servo4_Mode_Val != 1) {
        if (Servo_SetMode(JOG_ID, 1u) != 0) {
            Cal_Last_Result = -3;
            return;
        }
        drain_bus(); /* 等 PMOD 生效，之后重新读取真实模式和位置。 */
        sample_position();
    }
    Cal_Last_Result = Cal_Feedback_Val == 1 ? 2 : -1;
}

static void handle_keys(uint8_t keys)
{
    if (keys != last_keys) blocked_keys = 0u;
    last_keys = keys;
    pending_keys = 0u;
    if (!keys) {
        armed = 1u;
        mode_stage = 0u;
    } else if (!armed) {
        return;
    } else if (keys == CFG_SIDE_KEY && mode_stage < 2u && !moving) {
        mode_stage = 1u;
    } else if (keys == MODE_CHORD && mode_stage && !moving) {
        if (mode_stage == 1u) {
            mode_stage = 2u;
            chord_start = HAL_GetTick();
        } else if (HAL_GetTick() - chord_start >= MODE_HOLD_MS) {
            select_position_mode();
        }
    } else if (!mode_stage && (keys == JOG_CW || keys == JOG_CCW) &&
               keys != blocked_keys) {
        pending_keys = keys;
    } else if (mode_stage || (keys != JOG_CW && keys != JOG_CCW)) {
        armed = 0u;
        mode_stage = 0u;
    }
}

void Motor_Init(void)
{
    BSP_Rc_Init();
    Servo_Init();
    HAL_Delay(CFG_SERVO_BOOT_DELAY_MS);
    last_poll = HAL_GetTick() - POLL_MS;
}

void Motor_Running(void)
{
    BSP_Rc_Task();
    RcLinkData_t rc = BSP_Rc_Get();
    Rc_Alive_Val = rc.alive;
    Rc_Keys_Val = rc.keys;
    Cal_Key_Frames = rc.key_frames;
    Cal_Rc_Frames = rc.frames;
    Cal_Gripper_Key_Frames = rc.gripper_key_frames;
    uint8_t new_keys = rc.key_frames != last_key_frame;
    last_key_frame = rc.key_frames;
    uint8_t keys = rc.keys & (JOG_KEYS | CFG_SIDE_KEY);
#ifdef SERVO3_CALIBRATION
    Cal_Arm_Key_Frames = rc.arm_key_frames;
    /* 已验证的 K3/K4 可交叉测试 3 号，两路均只指向 ID003。 */
    if (rc.keys & CFG_SERVO4_KEY_CW) keys |= JOG_CW;
    if (rc.keys & CFG_SERVO4_KEY_CCW) keys |= JOG_CCW;
#endif

    /* 长按只跟随遥控器的新按键帧。旧键值超时后必须重新松键。 */
    if (!rc.alive || (!keys && !new_keys && last_keys)) {
        armed = 0u;
        pending_keys = 0u;
        mode_stage = 0u;
    } else if (new_keys) {
        handle_keys(keys);
    }

    if (moving && HAL_GetTick() - move_start >= MOVE_MS + SETTLE_MS) verify_move();
    if (!moving && pending_keys && pending_keys == keys) {
        pending_keys = 0u;
        jog(keys == JOG_CW ? 1 : -1);
    }

    if (!moving && HAL_GetTick() - last_poll >= POLL_MS) {
        last_poll = HAL_GetTick();
        sample_position();
    }
    Cal_Armed = armed;
}
