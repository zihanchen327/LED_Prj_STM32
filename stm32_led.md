# STM32 双滑块冷暖 LED 调光算法实现指导（供编码 Agent 使用）

> **使用说明**：现有 STM32 工程框架已就绪，请严格按照本规范在现有框架中实现独立的调光算法模块（建议拆分为 `led_dimming.h` / `led_dimming.c`），并对接现有 PWM 定时器输出接口。

---

## 1. 核心设计目标与架构原则

1. **双滑块乘法解耦**：
   - **亮度轴 ($Z$) 严格线性**：任意固定色温下，总光通量随亮度滑块 $Z$ 等比线性缩放，且在计算冷暖比值时 $Z$ 被完全约去，**调节亮度绝不偏色**。
   - **色温轴 ($X$) 独立映射**：默认采用**满载梯形模式**（中点 $X=128$ 时冷暖双满载 $200\%$ 输出），同时通过宏开关兼容**恒功率交叉模式**与 **X-Y 面 CIE 1931 视觉曲线**，方便实机调试一键切换。
2. **纯整数零浮点运算**：热路径（滑块更新、定时器中断/渐变任务）严禁调用 `powf()` 等浮点库函数，全程使用 `uint32_t` 定点整数与 Flash 查找表（LUT）。
3. **高分辨率防跳阶**：输入滑块为 8-bit ($0 \sim 255$)，底层 PWM 输出直接适配定时器 `ARR`（推荐 $\ge$ 12-bit，如 $0 \sim 4095$）。

---

## 2. 配置宏与接口规范

请在 `led_dimming.h` 中提供以下可配置宏（允许在工程配置头文件中覆盖）：

```c
/* 1. 定时器 PWM 满量程 (对应 TIMx->ARR，推荐 4095 即 12-bit) */
#ifndef DIMMING_PWM_MAX
#define DIMMING_PWM_MAX         4095U
#endif

/* 2. 功率分配模式: 0 = 满载梯形(中点双满200%), 1 = 恒功率交叉(恒定100%) */
#define DIMMING_MODE_TRAPEZOID  0
#define DIMMING_MODE_CROSS      1
#ifndef DIMMING_POWER_MODE
#define DIMMING_POWER_MODE      DIMMING_MODE_TRAPEZOID
#endif

/* 3. X-Y 色温过渡曲线: 0 = 纯线性(默认), 1 = CIE 1931 查表曲线 */
#define DIMMING_CURVE_LINEAR    0
#define DIMMING_CURVE_CIE1931   1
#ifndef DIMMING_XY_CURVE
#define DIMMING_XY_CURVE        DIMMING_CURVE_LINEAR
#endif

/* 4. 冷暖灯珠光效校准系数 (Q10 定点: 1024 = 1.00x，冷白偏亮时可改为 850~950) */
#ifndef DIMMING_WARM_GAIN_Q10
#define DIMMING_WARM_GAIN_Q10   1024U
#endif
#ifndef DIMMING_COLD_GAIN_Q10
#define DIMMING_COLD_GAIN_Q10   1024U
#endif
```

### 建议数据结构与函数原型

```c
typedef struct {
    uint16_t warm_ccr;  /* 暖光通道 PWM 比较值: 0 ~ DIMMING_PWM_MAX */
    uint16_t cold_ccr;  /* 冷光通道 PWM 比较值: 0 ~ DIMMING_PWM_MAX */
} led_pwm_t;

/* 核心计算：根据色温滑块 X (0=纯暖, 128=中点, 255=纯冷) 与亮度滑块 Z (0~255) 计算目标 CCR */
void led_dimming_calc(uint8_t cct_x, uint8_t bright_z, led_pwm_t *out);

/* 可选：1ms 周期调用的软渐变任务，将当前 CCR 平滑逼近目标 CCR，消除滑块拖动顿挫 */
void led_dimming_set_target(uint8_t cct_x, uint8_t bright_z);
void led_dimming_tick_1ms(led_pwm_t *current_out);
```

---

## 3. 核心算法与纯整数实现细则

统一数学形式：

$$
\text{CCR}_{\text{warm}} = \text{round}\!\left(\frac{Z}{255} \cdot R_{\text{warm}}(X) \cdot \text{PWM}_{\max}\right), \qquad \text{CCR}_{\text{cold}} = \text{round}\!\left(\frac{Z}{255} \cdot R_{\text{cold}}(X) \cdot \text{PWM}_{\max}\right)
$$

### 步骤 A：计算色温基础比例（归一化到 $0 \sim 255$ 整数索引 `w_idx`, `c_idx`）

- **当 `DIMMING_POWER_MODE == DIMMING_MODE_TRAPEZOID`（默认满载梯形）**：
  - 若 `cct_x <= 128`：
    - `w_idx = 255`
    - `c_idx = ((uint32_t)cct_x * 255U + 64U) / 128U`（四舍五入，确保 `128 -> 255`）
  - 若 `cct_x > 128`：
    - `w_idx = ((uint32_t)(255U - cct_x) * 255U + 63U) / 127U`（四舍五入，确保 `129 -> 253`, `255 -> 0`）
    - `c_idx = 255`
- **当 `DIMMING_POWER_MODE == DIMMING_MODE_CROSS`（恒功率交叉）**：
  - `w_idx = 255U - cct_x`
  - `c_idx = cct_x`

### 步骤 B：应用 X-Y 曲线映射（输出范围归一化到 Q12: $0 \sim 4095$）

- **若 `DIMMING_XY_CURVE == DIMMING_CURVE_LINEAR`（纯线性默认）**：
  - `w_q12 = ((uint32_t)w_idx * 4095U + 127U) / 255U`
  - `c_q12 = ((uint32_t)c_idx * 4095U + 127U) / 255U`
- **若 `DIMMING_XY_CURVE == DIMMING_CURVE_CIE1931`（预留视觉线性查表）**：
  - 在 `led_dimming.c` 中定义一个 `static const uint16_t s_cie1931_lut[256]` 存于 Flash（值域 `0 ~ 4095`），直接查表：`w_q12 = s_cie1931_lut[w_idx]`，`c_q12 = s_cie1931_lut[c_idx]`。
  - **LUT 精确生成规则**（请由脚本或代码生成器直接算出 256 项静态数组，对 $i \in [0, 255]$，令 $L^* = 100 \cdot \frac{i}{255}$）：
    $$
    \text{LUT}[i] = \text{round}\!\left(4095 \cdot f(L^*)\right), \quad f(L^*) = \begin{cases} \dfrac{L^*}{903.3}, & L^* \le 8 \\ \left(\dfrac{L^* + 16}{116}\right)^3, & L^* > 8 \end{cases}
    $$
    *(注意强制保证 `LUT[0] = 0`，`LUT[255] = 4095`，且 `i >= 1` 时若算出 `0` 建议钳位为 `1` 以防起亮死区)*。

### 步骤 C：乘以线性亮度 $Z$、光效校准并缩放到 `DIMMING_PWM_MAX`

1. **特判关灯**：若 `bright_z == 0`，直接返回 `warm_ccr = 0, cold_ccr = 0`。
2. **亮度线性缩放（无溢出 `uint32_t` 计算）**：
   - 先计算亮度系数与通道值乘积，再除以 `255 * 4095`（注意：`255 * 4095 * 4095 = 4,276,093,875`，接近 `UINT32_MAX`，若 `DIMMING_PWM_MAX > 4095` 请改用 `uint64_t` 或分步缩放）：
   ```c
   /* 推荐分步无溢出写法，兼容 12-bit ~ 16-bit PWM */
   uint32_t w_scaled = ((uint32_t)w_q12 * (uint32_t)bright_z + 127U) / 255U; /* 0 ~ 4095 */
   uint32_t c_scaled = ((uint32_t)c_q12 * (uint32_t)bright_z + 127U) / 255U; /* 0 ~ 4095 */

   /* 应用光效校准 (Q10) */
   w_scaled = (w_scaled * DIMMING_WARM_GAIN_Q10 + 512U) >> 10;
   c_scaled = (c_scaled * DIMMING_COLD_GAIN_Q10 + 512U) >> 10;

   /* 映射到硬件 PWM ARR 量程并钳位 */
   uint32_t w_ccr = (w_scaled * DIMMING_PWM_MAX + 2047U) / 4095U;
   uint32_t c_ccr = (c_scaled * DIMMING_PWM_MAX + 2047U) / 4095U;

   out->warm_ccr = (w_ccr > DIMMING_PWM_MAX) ? DIMMING_PWM_MAX : (uint16_t)w_ccr;
   out->cold_ccr = (c_ccr > DIMMING_PWM_MAX) ? DIMMING_PWM_MAX : (uint16_t)c_ccr;
   ```

---

## 4. STM32 硬件驱动与防闪烁接入要点

1. **定时器参数建议**：
   - PWM 频率建议 **$4\text{ kHz} \sim 20\text{ kHz}$**（避开人耳听觉啸叫与手机拍摄频闪条纹）。
   - 示例：若定时器时钟 $72\text{ MHz}$，设 `PSC = 0`, `ARR = 4095`（12-bit），PWM 频率为 $17.58\text{ kHz}$。
2. **双通道同步防毛刺**：
   - 务必确认现有框架中暖/冷两路定时器通道均已开启 **输出比较预装载 (`OCPreload_Enable` / `TIM_OCMODE_PWM1`)**，使新的 `CCR` 值在下一个计数器更新事件（UEV）同时生效，防止快速滑动时冷暖不同步闪烁。
3. **平滑渐变（Ramp/Fade）建议**：
   - 在 `led_dimming_tick_1ms()` 中，采用一阶整数逼近或固定步长（例如每 1ms 最大步进 $\Delta = \max(1, |\text{target} - \text{curr}| / 16)$），可在约 $100 \sim 150\text{ ms}$ 内无级过渡到目标亮度，同时彻底消除 8-bit 滑块跳变感。
   - **低电平有效/反向驱动适配**：若硬件 MOSFET/恒流驱动芯片为低电平有效，请在最外层写寄存器时取反 `DIMMING_PWM_MAX - ccr`，不要污染算法层。

---

## 5. 验收测试用例（`DIMMING_PWM_MAX = 4095`, `GAIN = 1024`）

实现完成后，请按以下关键点核对 `led_dimming_calc(X, Z)` 输出值（允许 $\pm 1$ 舍入误差）：

| 测试场景 | 输入 `(X, Z)` | 梯形 + 纯线性 `(warm, cold)` | 梯形 + CIE1931 `(warm, cold)` | 验证目标 |
| :--- | :---: | :---: | :---: | :--- |
| **全关** | `(128, 0)` | `(0, 0)` | `(0, 0)` | 彻底关断无微亮 |
| **纯暖满亮** | `(0, 255)` | `(4095, 0)` | `(4095, 0)` | 单路满载 |
| **中点双满** | `(128, 255)` | `(4095, 4095)` | `(4095, 4095)` | 梯形满载 $200\%$ |
| **纯冷满亮** | `(255, 255)` | `(0, 4095)` | `(0, 4095)` | 单路满载 |
| **50% 线性亮度** | `(128, 128)` | `(2056, 2056)` | `(2056, 2056)` | $Z$ 轴严格线性 |
| **25% 线性亮度** | `(128, 64)` | `(1028, 1028)` | `(1028, 1028)` | 不会在 $25\%$ 发黑 |
| **1/4 色温点** | `(64, 255)` | `(4095, 2048)` | `(4095, 754)` | 线性 vs CIE 起步柔和度 |
| **调暗不偏色** | `(64, 64)` | `(1028, 514)` | `(1028, 189)` | `cold/warm` 比值与满亮一致 |