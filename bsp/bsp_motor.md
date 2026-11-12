# 驱动层
# MG310 + TB6612FNG 接线与标定说明

> 对应代码：`bsp/bsp_motor.c`、`bsp/bsp_motor.h`
> 对应工程引脚配置：`Luobei-Cup-8.ioc`

---

## 1. 为什么每个电机只用 2 根控制线

CubeMX 里 4 路电机的 PWM、4 路编码器已经占用完毕，剩余普通 GPIO 只有
**PB12 / PB13 / PB14 / PB15 / PC0 / PC1** 共 6 个。

TB6612FNG 每个 H 桥通道标准接法需要 `IN1 + IN2 + PWM` 三根线（4 路共 12 根），
本设计改为：

- `IN1` = 方向（GPIO）
- `IN2` = PWM（定时器）
- `STBY` 按驱动片分组使能

这样每路只需 2 根线，4 路共 8 根 + 2 个 STBY = 10 根，正好匹配现有引脚。
代价是反转方向时占空比取互补值，**这部分已由 BSP 自动处理，应用层无需关心**。

由于 PWM 改由 `IN2` 输入，TB6612 自身的 `PWMA / PWMB` 必须**固定接 3.3 V**
（芯片内部把它与方向逻辑相与），否则该通道始终不输出，电机完全不转。

| IN1 | IN2  | H 桥输出                     | BSP 中的含义       |
|-----|------|------------------------------|--------------------|
| 0   | PWM  | 正转，平均电压 `d × Vbat`     | 正占空比           |
| 1   | PWM  | 反转，平均电压 `-(1-d) × Vbat`| 负占空比（自动互补）|
| 0   | 0    | 惰行（上下管全关）            | `BSP_Motor_Coast`  |
| 1   | 1    | 短路制动（下管导通）          | `BSP_Motor_Brake`  |

---

## 2. MCU 侧引脚分配

| 电机 | PWM（定时器） | 方向 GPIO | 编码器 A | 编码器 B | 编码器定时器 | STBY |
|------|---------------|-----------|----------|----------|--------------|------|
| M1   | PB3  / TIM2_CH2 | PB12 | PA8  (A1) | PA9  (B1) | TIM1 | PC0（片 1） |
| M2   | PA15 / TIM2_CH1 | PB13 | PA1  (A2) | PA0  (B2) | TIM5 | PC0（片 1） |
| M3   | PB10 / TIM2_CH3 | PB14 | PB5  (A3) | PB4  (B3) | TIM3 | PC1（片 2） |
| M4   | PB11 / TIM2_CH4 | PB15 | PC6  (A4) | PC7  (B4) | TIM8 | PC1（片 2） |

> M1~M4 与 CubeMX 中的网络标签一致；它们分别对应哪个轮子（左前/右后等）
> 由应用层自行定义，BSP 不关心安装位置。

---

## 3. TB6612FNG 接线

### 3.1 公共电源

| TB6612 引脚 | 接到 | 说明 |
|-------------|------|------|
| VM  | 电池正极（2S 7.4 V） | 电机功率电源，**不要接 5 V/3.3 V** |
| VCC | 3.3 V | 逻辑电源，必须与 MCU 同电平 |
| GND | 电池负极 + STM32 GND | **必须共地**，否则 PWM/方向电平无效 |
| STBY| 片 1 → PC0，片 2 → PC1 | 高电平工作，低电平待机 |

电源入口建议加 **100 µF 电解 + 0.1 µF 陶瓷** 去耦；每个电机两端并 0.1 µF
（有刷电机换向噪声较大）。

### 3.2 驱动片 1（M1 / M2）

| TB6612 引脚 | 接到 | 说明 |
|-------------|------|------|
| PWMA | 3.3 V | 固定高电平，通道 A 始终使能 |
| AIN1 | PB12 | M1 方向 |
| AIN2 | PB3  | M1 PWM（TIM2_CH2） |
| AO1  | M1 棕线 | 电机 + |
| AO2  | M1 黄线 | 电机 − |
| PWMB | 3.3 V | 固定高电平，通道 B 始终使能 |
| BIN1 | PB13 | M2 方向 |
| BIN2 | PA15 | M2 PWM（TIM2_CH1） |
| BO1  | M2 棕线 | 电机 + |
| BO2  | M2 黄线 | 电机 − |
| STBY | PC0  | 片 1 使能 |

### 3.3 驱动片 2（M3 / M4）

| TB6612 引脚 | 接到 | 说明 |
|-------------|------|------|
| PWMA | 3.3 V | 固定高电平，通道 A 始终使能 |
| AIN1 | PB14 | M3 方向 |
| AIN2 | PB10 | M3 PWM（TIM2_CH3） |
| AO1  | M3 棕线 | 电机 + |
| AO2  | M3 黄线 | 电机 − |
| PWMB | 3.3 V | 固定高电平，通道 B 始终使能 |
| BIN1 | PB15 | M4 方向 |
| BIN2 | PB11 | M4 PWM（TIM2_CH4） |
| BO1  | M4 棕线 | 电机 + |
| BO2  | M4 黄线 | 电机 − |
| STBY | PC1  | 片 2 使能 |

> 电机正反转与“正占空比”的对应关系取决于电机线序。接反了不用改线，
> 调用 `BSP_Motor_SetDriveInvert()` 即可，或直接对调 AO1/AO2。

---

## 4. MG310 编码器接线

MG310 尾部 6 芯排线（以实物丝印/颜色为准）：

| 线色 | 功能 | 接到 |
|------|------|------|
| 红   | 编码器电源 | **3.3 V** |
| 黑   | 编码器地   | GND（与 MCU 共地） |
| 绿   | A 相       | 见下表 |
| 白   | B 相       | 见下表 |
| 棕   | 电机 +     | TB6612 AO1 / BO1 |
| 黄   | 电机 −     | TB6612 AO2 / BO2 |

编码器 A/B 相：

| 电机 | 绿线（A） | 白线（B） |
|------|-----------|-----------|
| M1   | PA8       | PA9       |
| M2   | PA1       | PA0       |
| M3   | PB5       | PB4       |
| M4   | PC6       | PC7       |

说明：

- 编码器电源统一用 **3.3 V**，输出高电平与 MCU 匹配，最稳妥。
  若你的编码器明确要求 5 V，本设计所用引脚在 STM32F103 上均为 5 V 容忍（FT），
  但需自行确认模块规格。
- M2 在 .ioc 中的标签是 `PA0 = B2`、`PA1 = A2`，与其它三路 A/B 顺序相反。
  这只影响计数方向，不影响正确性；方向不对时用
  `BSP_Motor_SetEncoderInvert()` 修正。
- 编码器与电机本体电气隔离，编码器线只用于测速。

---

## 5. 上电前检查

1. **共地**：电池负极、两片 TB6612 的 GND、STM32 的 GND、编码器黑线必须连通。
2. **VM 电压**：万用表确认 VM 在 6.0 ~ 8.4 V，严禁反接。
3. **STBY**：不运行时 `BSP_Motor_SetEnable(false)`，避免误动作。
4. **电流**：TB6612 单通道连续 1.2 A、峰值 3.2 A；MG310P20 堵转电流可能超过
   1.2 A，四轮同时堵转时注意电源和驱动温升，必要时降低占空比或加限流。
5. **首测**：把车轮悬空，先给 10% 占空比确认转向和测速，再落地。

---

## 6. 标定

### 6.1 编码器每圈计数（CPR）

`BSP_MOTOR_COUNTS_PER_REV` 默认按 `13 线 × 4 倍频 × 20 减速比 = 1040` 估算。
标定方法：

1. 电机断电，用手把输出轴**同一方向**缓慢转 10 圈；
2. 读取 `BSP_Motor_GetTotalCounts(BSP_MOTOR_1)`（可通过串口打印）；
3. `CPR = 计数 / 10`，把结果填回 `bsp_motor.h` 的宏。

### 6.2 电池分压比

默认 `BSP_MOTOR_BATTERY_DIVIDER = 11.0`（1/11 分压）。校准：

1. 万用表测电池实际电压 `Vreal`；
2. 读 `BSP_Motor_GetBatteryVoltage()` 得到 `Vread`；
3. 新分压比 = `11.0 × Vreal / Vread`；
4. 可改宏，或运行时调用 `BSP_Motor_SetBatteryDivider(新值)`。

若 PC2 没有接分压电路，驱动会自动回退到 `BSP_MOTOR_NOMINAL_BATTERY`（7.4 V）。

### 6.3 方向

| 现象 | 处理 |
|------|------|
| 给正电压，车往后走 | 对调该电机两根电源线，或 `BSP_Motor_SetDriveInvert(id, true)` |
| 车往前走，转速读数为负 | `BSP_Motor_SetEncoderInvert(id, true)` |

### 6.4 轮径

实测车轮直径（常见 65 mm / 80 mm），修改 `BSP_MOTOR_WHEEL_DIAMETER_MM`，
线速度与里程才准确。

---

## 7. 应用层调用方式（示例，不在 BSP 内调用）

```c
#include "bsp_motor.h"

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_TIM1_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_TIM5_Init();
    MX_TIM8_Init();
    MX_ADC1_Init();

    BSP_Motor_Init();                 /* 只调用一次 */

    uint32_t tick = HAL_GetTick();

    while (1)
    {
        if ((HAL_GetTick() - tick) >= 10U)   /* 10 ms 周期 */
        {
            tick += 10U;

            BSP_Motor_Update();              /* 更新转速、电压 */

            BSP_Motor_SetVoltage(BSP_MOTOR_1, 2.0f);   /* 2 V 开环 */
            float rpm = BSP_Motor_GetSpeedRpm(BSP_MOTOR_1);
            (void)rpm;
        }
    }
}
```

注意事项：

- `BSP_Motor_Update()` 建议固定 10 ms 调用，间隔 1 ms ~ 100 ms 之间；
- `BSP_Motor_Update()` 与 `Set*` 系列不要在中断和主循环中同时调用（非线程安全）；
- 急停用 `BSP_Motor_SetEnable(false)` 或 `BSP_Motor_StopAll()`。

---

## 8. 常见问题

| 现象 | 可能原因 |
|------|----------|
| 电机完全不转 | STBY 未使能、PWMA/PWMB 未接高、VM 无电、AIN2/BIN2 没接 PWM、未共地 |
| 只有一个方向能转 | IN1/IN2 接反或方向脚接错 |
| 能转但转速恒为 0 | 编码器电源/地未接、A/B 接错、未调用 `BSP_Motor_Update()` |
| 转速抖动大 | Update 周期不稳定；可增大 `BSP_MOTOR_SPEED_FILTER_TAU` |
| 电压读数一直 7.4 V | PC2 未接分压电路，使用的是标称值 |
| 上电电机自己转 | 检查方向脚是否被其它代码占用、占空比初值是否为 0 |