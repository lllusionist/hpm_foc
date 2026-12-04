"""波形按需上传的通道选择表 (与固件 USB_CMD_VOFA_MASK_LO/HI 对应).

全量通道数为 53 时, 200Hz x 53ch x 4B = 42.4kB/s 会把 USB CDC 撑爆: 实测台架
录波从 200fps 掉到 6~20fps, 10s 后彻底断流, 等于看不到任何故障现场。
固件支持按位掩码裁剪上传通道 (参考 dev_v1.1), 这里给出调试无感链所需
的最小集合; 解码后仍展开成完整 53 通道 (未选的填 NaN), 这样调用方
原来的 v[39]/v[41] 之类索引都不用改。

用法:
    from foc_scope_mask import SEL, MASK_LO, MASK_HI, expand, send_mask
    send_mask(link.send)            # 设置掩码
    v = expand(raw)                 # raw 为 len(SEL) 的元组
"""

# 无感调试必需: 三相电流/Iq/Id/给定、Vd/Vq、编码器角/速 (真值)、
# 故障码、NFO 角/速/误差/磁链/有效、状态机状态/I-f 频率/判据/失败原因
# 2026-11-25 补 3(Id)/9(Vbus)/12(Vd)/13(Vq): 判断接管后电压矢量是否饱和、
# 电流环在错误参考系里往哪个轴出力, 30 通道 = 24kB/s 仍在 CDC 余量内.
# 2026-11-25 二次补 31/32 (nfo_valpha/vbeta): I-f 阶段 flux 在 0.43~1.56
# 之间乱跳, 必须直接看观测器吃到的电压; 若它与"重建电压应有的值"不符,
# 问题就在 duty 反算而不是观测器本身.
SEL = [0, 1, 2, 3, 4, 5, 6, 7, 9, 12, 13, 14, 15,
       20, 25, 26, 27, 28, 29, 31, 32,
       39, 40, 41, 42, 43, 44, 45, 49]

FULL_NCH = 53

MASK_LO = 0
MASK_HI = 0
for _i in SEL:
    if _i < 32:
        MASK_LO |= 1 << _i
    else:
        MASK_HI |= 1 << (_i - 32)


def expand(raw):
    """把裁剪后的帧展开成 51 通道 (未选通道为 NaN)."""
    v = [float("nan")] * FULL_NCH
    for k, ch in enumerate(SEL):
        if k < len(raw):
            v[ch] = raw[k]
    return v


def send_mask(send):
    """下发掩码. send(cmd, value) 需能按 5 字节帧格式发送.

    掩码按 4 字节原样发送, 不能用浮点: 0xFFFFFFFF 会被解析成 NaN.
    """
    send.raw(0x64, MASK_LO)
    send.raw(0x65, MASK_HI)
