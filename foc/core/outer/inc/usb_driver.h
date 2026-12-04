#ifndef __USB_DRIVER_H__
#define __USB_DRIVER_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define USB_CMD_RESET_ALL_CONFIG 0x3B
#define USB_CMD_SAVE_CONFIG 0x3F

#define USB_CMD_SET_OP_MODE 0x20

#define USB_CMD_CALIB_START 0x27
#define USB_CMD_ANTICOGGING_START 0x28
#define USB_CMD_HEARTBEAT 0x29
#define USB_CMD_SET_ANTICOG 0x2A // float 0/1: 齿槽补偿在线开关 (A/B 用)
#define USB_CMD_SET_FRICTION_FF 0x2B // float 0/1: 摩擦前馈在线开关
#define USB_CMD_DUMP_COGGING 0x2C // 无参: 分块打印 512 点齿槽表
#define USB_CMD_ANTICOGGING_SWEEP 0x2E // 无参: 恒速扫描法齿槽标定 (0x2D 已被 SET_HOME 占用)
#define USB_CMD_SENSORLESS_START 0x30 /* 静态预定位后由 NFO 闭环起转 */
#define USB_CMD_SENSORLESS_ABORT 0x31 // 无参: 中止无感链, 角度源回到编码器
/* 无感参数在线调整 (float, 仅在状态机 IDLE 时生效)
 * 0x32 预定位电流 A / 0x33 I-f 电流 A / 0x34 I-f 起始频率 Hz
 * 0x35 升频速率 Hz/s / 0x36 接管频率 Hz / 0x37 接管角差 rad
 * 0x38 超时拍数 / 0x39 预定位时间 s
 * 0x3C 接管窗口电流 A / 0x3D 提前降流 Hz */
#define USB_CMD_SL_ALIGN_CURRENT 0x32
#define USB_CMD_SL_IF_CURRENT 0x33
#define USB_CMD_SL_IF_START_HZ 0x34
#define USB_CMD_SL_IF_RAMP 0x35
#define USB_CMD_SL_HANDOVER_HZ 0x36
#define USB_CMD_SL_HANDOVER_ANGLE 0x37
#define USB_CMD_SL_TIMEOUT 0x38
#define USB_CMD_SL_ALIGN_TIME 0x39
#define USB_CMD_SL_HANDOVER_CURRENT 0x3C
#define USB_CMD_SL_TAPER_HZ 0x3D

#define USB_CMD_SET_TORQUE 0x23
#define USB_CMD_SET_VELOCITY 0x24
#define USB_CMD_SET_POSITION 0x25

#define USB_CMD_MOTOR_ENABLE 0x21
#define USB_CMD_MOTOR_DISABLE 0x22
#define USB_CMD_CLEAR_FAULT 0x26  /* 故障锁存后需显式清除再使能 */

#define USB_CMD_SET_HOME 0x2D

#define USB_CMD_SET_CUR_KP 0x40
#define USB_CMD_SET_CUR_KI 0x41
#define USB_CMD_SET_CUR_BW 0x58
#define USB_CMD_SET_MOTOR_PROFILE 0x5F // float 0/1/2: 切换电机配置档 (4310/5210/2312)

#define USB_CMD_SET_VEL_KP 0x42
#define USB_CMD_SET_VEL_KI 0x43

#define USB_CMD_SET_POS_KP 0x44 // float 位置环 Kp

// 保护阈值 (float, 单位 V; 改完可用 0x3F 存 Flash)
#define USB_CMD_SET_UNDER_VOLTAGE 0x56
#define USB_CMD_SET_OVER_VOLTAGE 0x57

// 读参数: 固件回一行 ASCII($FOCFG,...), 由 vofa 任务整包发出
#define USB_CMD_GET_CONFIG 0x3E
// 读状态字: 固件回一行 ASCII($FOCSW,...), 由 vofa 任务整包发出
#define USB_CMD_GET_STATUSWORD 0x62

// 波形按需上传: 0x64/0x65 分别写通道掩码的低/高 32 位 (按位选通道),
// 0x66 复位为全选。通道数多时用它可以避免 USB CDC 断流。
#define USB_CMD_VOFA_MASK_LO 0x64
#define USB_CMD_VOFA_MASK_HI 0x65
#define USB_CMD_VOFA_MASK_RESET 0x66

// 观测器电压来源: float 0=按占空比重建 1=PWM 同步实测相电压
#define USB_CMD_SET_VSRC 0x67

// 实测相电压 RC 补偿时间常数: float, 单位 ms (内部限幅 0.2~3.0)
#define USB_CMD_SET_VSRC_TAU 0x68

// 磁链 λ: float, 单位 mWb (仅失能时允许; 会复位观测器, 调好发 0x3F 保存)
#define USB_CMD_SET_FLUX_LINKAGE 0x69

// 死区补偿等效时间: float, 单位 ns (默认 140, 限幅 0~2000)
#define USB_CMD_SET_DEAD_NS 0x6A

/* 电流给定限幅 (A)，上限为相过流阈值的 90%。 */
#define USB_CMD_SET_CURRENT_LIMIT 0x6B

/* 20kHz 环形录波 (见 foc.h FOC_TRACE_*)
 *   0x6C: 手动 arm (空数据即可), 用于抓 I-f 等非接管场景
 *   0x6D: 请求上传, 固件回 "$TRACE,FS=20000,N=...,CH=32,NCH=8" + 原始 float
 * 进 SL_NFO 时固件会自动 arm, 所以接管场景只需事后发 0x6D。 */
#define USB_CMD_TRACE_ARM 0x6C
#define USB_CMD_TRACE_DUMP 0x6D

/* 接管后电流开环时长: float, 单位拍 @20kHz (0=关闭, 默认 2000=100ms).
 * 不写 Flash。用于扫"开环多久再闭速度环"这个参数。 */
#define USB_CMD_SL_OPENLOOP 0x6E

/* 开环段固定的 Iq: float, 单位 A (默认 0.6, 限幅 0~4). 不写 Flash. */
#define USB_CMD_SL_OPENLOOP_IQ 0x6F

/* 过流保护阈值 (A)，电流参数统一由 0x3F 保存到 Flash。 */
#define USB_CMD_SET_IBUS_OC 0x70
#define USB_CMD_SET_PHASE_OC 0x71
/* 静态预定位后由 I-f 升频，锁相后切换至 NFO。 */
#define USB_CMD_SENSORLESS_START_IF 0x72

/* 双模式参数接口 (仅在失能时允许, 调好可用 0x3F 保存到 Flash) */
#define USB_CMD_SET_PARAM_MODE       0x73 /* float 0=自动校准 1=手动填参无感 */
#define USB_CMD_SET_POLE_PAIRS       0x74 /* float 极对数整数 (1~20) */
#define USB_CMD_SET_PHASE_RESISTANCE 0x75 /* float 相电阻 (Ω) */
#define USB_CMD_SET_PHASE_INDUCTANCE 0x76 /* float 相电感 (H) */
#define USB_CMD_SET_VELOCITY_LIMIT   0x77 /* float 机械限速 (rps) */
#define USB_CMD_VOFA_FAST           0x78 /* float 0=默认波形, 1=USB 高速波形 */
#define USB_CMD_SET_VEL_RAMP        0x79 /* float 速度斜坡速率 (rps/s) */
#define USB_CMD_SET_CUR_RAMP        0x7A /* float 电流斜坡速率 (A/s) */

// 电流阶跃测试: 40kHz 采 Iq 后整包回传 "$STEP,..." + 浮点数据
#define USB_CMD_STEP_TEST 0x60
#define USB_CMD_STEP_BASE 0x61 // float: 阶跃偏置电流 A (小信号测试用)

#define USB_FRAME_PAYLOAD_SIZE 4U
#define USB_FRAME_SIZE (1U + USB_FRAME_PAYLOAD_SIZE)

typedef struct {
	uint8_t id;
	uint8_t data[USB_FRAME_PAYLOAD_SIZE];
} UsbFrame;

typedef struct {
	uint8_t bytes[USB_FRAME_SIZE];
	uint8_t used;
} usb_frame_reader_t;

void usb_frame_receive(usb_frame_reader_t *reader, const uint8_t *data,
		       size_t len, void (*dispatch)(const UsbFrame *));
uint32_t usb_frame_payload(const UsbFrame *frame);
bool usb_frame_float(const UsbFrame *frame, float *value);

void USB_parse_frame(const UsbFrame *frame);

#endif
