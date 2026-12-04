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

/* 普通波形限制帧率以匹配 USB CDC 吞吐量。分频由 PWM 频率派生，
 * 避免更改 PWM 时同时改变上位机的采样间隔。 */
#define VOFA_SAMPLE_RATE_HZ (200U)
#define VOFA_SAMPLE_DECIM (PWM_FREQ_HZ / VOFA_SAMPLE_RATE_HZ)
#define VOFA_FAST_SAMPLE_RATE_HZ (2000U)
extern volatile uint16_t vofa_sample_decim;

void vofa_start(void);
void vofa_push_sample(void);
void vofa_set_fast_sampling(bool enabled);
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
