#ifndef __VOFA_H__
#define __VOFA_H__

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include "foc.h"
#include "encoder.h"

#define byte0(dw_temp) (*(char *)(&dw_temp))
#define byte1(dw_temp) (*((char *)(&dw_temp) + 1))
#define byte2(dw_temp) (*((char *)(&dw_temp) + 2))
#define byte3(dw_temp) (*((char *)(&dw_temp) + 3))

#define MAX_BUFFER_SIZE 1024

/* 波形采样率固定 5kHz, 分频由载波频率自动派生 (40k/8, 20k/4).
 * 手写 decim 时改 PWM 频率很容易忘记同步, 会变成 10kHz 把 USB CDC 打爆 */
/* 遥测速率: 44 通道 x 4 B x 5 kHz = 880 kB/s, 已超过 USB FS CDC 的可持续
 * 带宽, 实测会中途断流 (2026-11-25: 42 通道 5 kHz 时帧率掉到 284 fps,
 * 台架监控中断)。降到 2 kHz 后为 352 kB/s, 留足余量。 */
/* 200Hz。注意 USB CDC 的瓶颈是帧率 (~250fps), 再提高采样率也上不去;
 * 要看 112~168Hz 的电频率波形必须降转速 (3rps=42Hz) 让信号落进 Nyquist。 */
#define VOFA_SAMPLE_RATE_HZ (200U)
#define VOFA_SAMPLE_DECIM (PWM_FREQ_HZ / VOFA_SAMPLE_RATE_HZ)

void vofa_start(void);
void vofa_push_sample(void);
void vofa_send(void);
void vofa_request_config(void);
void vofa_request_statusword(void);
/* 请求上传 20kHz 环形录波 (foc_trace_*): 先发 ASCII 头, 再分块发原始
 * float。数据量大 (~48KB), 上传期间会暂停普通波形帧。 */
void vofa_request_trace(void);
/* 按需上传: part=0 低 32 通道, part=1 高 32 通道; 置 1 才打包该通道.
 * 复位后全选 (49 通道全传, 仅供低速/调试用)。 */
void vofa_set_channel_mask(uint8_t part, uint32_t bits);
void vofa_reset_channel_mask(void);
uint32_t vofa_get_channel_mask(uint8_t part);
bool vofa_transmit(uint8_t *buf, uint16_t len);
#endif /* __VOFA_H__ */
