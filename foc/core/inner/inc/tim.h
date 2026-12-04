#ifndef __TIM_H__
#define __TIM_H__

#include "hpm_pwmv2_drv.h"
#include "hpm_trgm_drv.h"
#include "hpm_clock_drv.h"
#include "hpm_iomux.h"
#include <stdio.h>

#define PWM HPM_PWM0
/* 载波频率: 回到 20kHz (roadmap §9.6 验证方案).
 * 40kHz 下 ADC 串行队列(Ia->Ib->Ic)最后一路的 S/H 窗口会撞上开关沿,
 * 导致带载 3rps 时相电流出现连续 5~23 拍的 ±2.9A 采样坏点(坏点率~20%),
 * 污染电流环与 NFO 的 αβ 电流输入 → NFO 磁链估计偏高、角差大。
 * 20kHz 把坏点重合带移开(ΔI 稍增大但仍在 8A 保护内, 仿真已确认),
 * 换来干净的电流采样。CURRENT_MEASURE_PERIOD / 死区补偿 / 电流环积分 /
 * 角度外推 / VOFA 分频都由这个宏派生, 改一处即全同步。 */
#define PWM_FREQ_HZ (20000U) /* 载波频率 */
#define CURRENT_MEASURE_PERIOD (float)(1.0f / (float)PWM_FREQ_HZ)
/* 软件死区保持 0: FD6288 自带 100ns 互锁, MOSFET td(off)+tf ≈ 27ns,
 * 100ns 足够防直通 (再加只会增大死区误差). 死区电压误差由
 * foc_deadtime_comp() 按有效死区 100ns 补偿, 频率变更时自动缩放. */
#define PWM_DEAD_TIME_NS (20U) /* 死区(ns): 0=完全依靠 FD6288 自带的 100ns */
#define PWM_MIN_ON_NS (1000U) /* 最小导通脉宽(ns) */

void pwm_init(void);
void pwm_set_duty(float du, float dv, float dw);

#endif /* __TIM_H__ */
