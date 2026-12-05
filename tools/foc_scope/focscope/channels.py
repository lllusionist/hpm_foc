# -*- coding: utf-8 -*-
"""通道语义定义.

启动时自动从固件 vofa.c 的 vofa_snapshot() 解析通道 (短名/显示名/单位),
固件改了波形通道, 上位机重启即同步; 解析失败则回退到内置默认表.
"""

import re

from . import theme
from .vofa_source import load_channels

# 回退默认表 (解析不到 vofa.c 时使用): (短名, 中文显示名, 单位)
_FALLBACK = [
    ("Ia",          "A相电流",     "A"),
    ("Ib",          "B相电流",     "A"),
    ("Ic",          "C相电流",     "A"),
    ("Id",          "D轴电流",     "A"),
    ("Iq",          "Q轴电流",     "A"),
    ("Iq_set",      "Q轴电流指令", "A"),
    ("vel_set",     "转速指令",    "rps"),
    ("vel",         "电机转速",    "rps"),
    ("torque",      "电机转矩",    "N·m"),
    ("Vbus",        "母线电压",    "V"),
    ("Vmag",        "电压幅值",    "V"),
    ("sat",         "饱和标志",    ""),
    ("Vd",          "D轴电压",     "V"),
    ("Vq",          "Q轴电压",     "V"),
    ("phase",       "电角度",      "rad"),
    ("phase_vel",   "电角速度",    "rad/s"),
    ("isum",        "三相电流和",  "A"),
    ("Va",          "A相电压",     "V"),
    ("Vb",          "B相电压",     "V"),
    ("Vc",          "C相电压",     "V"),
    ("fault",       "故障码",      ""),
    ("Ibus",        "母线电流",    "A"),
    ("pos_target",  "机械目标角",  "rad"),
    ("pos_actual",  "机械实际角",  "rad"),
    ("pos_error",   "跟随误差",   "rad"),
    ("nfo_phase",   "NFO+PLL估算电角度", "rad"),
    ("nfo_phase_vel", "NFO+PLL估算电角速度", "rad/s"),
    ("nfo_phase_error", "NFO角度减编码器角度", "rad"),
    ("nfo_flux",    "NFO估算磁链幅值", "Wb"),
    ("nfo_valid",   "NFO有效且与编码器角度一致", ""),
    ("nfo_flux_phase", "NLFO磁链向量原始角度", "rad"),
    ("nfo_valpha",  "NFO输入α轴电压", "V"),
    ("nfo_vbeta",   "NFO输入β轴电压", "V"),
    ("duty_a_base", "补偿前A相基准占空比", ""),
    ("duty_b_base", "补偿前B相基准占空比", ""),
    ("duty_c_base", "补偿前C相基准占空比", ""),
    ("duty_a_comp", "补偿后A相实际占空比", ""),
    ("duty_b_comp", "补偿后B相实际占空比", ""),
    ("duty_c_comp", "补偿后C相实际占空比", ""),
    ("sl_state", "无感状态:0空闲1预定位2I-f3等接管4NFO", ""),
    ("sl_angle_err", "NFO角与I-f强制角之差", "rad"),
    ("sl_if_hz", "I-f 电频率", "Hz"),
    ("sl_vel_diff", "NFO与I-f电角速度之差(平滑)", "rad/s"),
    ("sl_hold_cnt", "接管判据连续满足拍数", ""),
    ("sl_status", "无感失败原因:3超时4未锁相5失锁", ""),
    ("sl_ticks", "无感状态机累计拍数", ""),
    ("adc_pp_a", "Ia采样峰峰值", "A"),
    ("adc_pp_b", "Ib采样峰峰值", "A"),
    ("adc_pp_c", "Ic采样峰峰值", "A"),
    ("vsrc_err", "实测电压与重建电压的αβ差", "V"),
    ("vsrc_measured", "观测器电压来源 0=重建 1=实测", ""),
    ("control_phase", "电流环实际控制角", "rad"),
    ("nfo_reversal_active", "低速桥接角来源0关1编码器2NFO3模型", ""),
    ("nfo_vel", "NFO+PLL估算转速", "rps"),
]

_parsed = load_channels()
_source = _parsed or _FALLBACK
# 自动绑定固件通道: (短名, 显示名, 单位, 颜色)
CHANNELS = [(s, d, u, theme.CURVE[i % len(theme.CURVE)])
            for i, (s, d, u) in enumerate(_source)]
NCH = len(CHANNELS)
FROM_VOFA = _parsed is not None

# 波形菜单使用固件下标，录波文件仍按完整通道表存取。
_HIDDEN_WAVE_PREFIXES = ("duty_", "adc_pp", "nfo_", "sl_", "vsrc_")
_WAVE_DISPLAY_NAMES = {"control_phase": "I/f 强拖电角度"}
WAVE_CHANNELS = tuple(
    i for i, (short, _, _, _) in enumerate(CHANNELS)
    if short in ("nfo_phase", "nfo_vel") or not short.startswith(_HIDDEN_WAVE_PREFIXES)
)

# 右侧数据面板的分组: (组名, 通道短名元组).
# 顺序即默认显示顺序, 用户可在界面上拖动分组块调整, 顺序存进配置的 group_order.
DISPLAY_GROUPS = [
    ("电流", ("Ia", "Ib", "Ic", "isum", "Id", "Iq", "Iq_set", "torque")),
    ("速度", ("vel_set", "vel", "phase_vel")),
    ("无感", ("nfo_vel", "nfo_phase", "control_phase")),
    ("母线", ("Vbus", "Ibus")),
    ("位置", ("pos_target", "pos_actual", "pos_error", "phase")),
    ("电压与状态", ("Vmag", "sat", "Vd", "Vq", "Va", "Vb", "Vc", "fault", "statusword")),
]
GROUP_NAMES = tuple(name for name, _ in DISPLAY_GROUPS)
# "其他" 是兜底组: 固件新增但没归类的通道都落在这里, 同样参与拖动排序
OTHER_GROUP = "其他"
DEFAULT_GROUP_ORDER = list(GROUP_NAMES) + [OTHER_GROUP]


def normalize_group_order(order):
    """把外部读进来的组顺序规整成: 已知组按原顺序在前, 缺失组按默认序补在后面."""
    if not isinstance(order, (list, tuple)):
        return list(DEFAULT_GROUP_ORDER)
    seen = []
    for name in order:
        if isinstance(name, str) and name in DEFAULT_GROUP_ORDER and name not in seen:
            seen.append(name)
    return seen + [n for n in DEFAULT_GROUP_ORDER if n not in seen]


# 故障码/状态灯 (自动从固件 foc.h 的 FOC_FAULT_* 读取, 读不到用内置表)
from .fwconfig import load as _load_fw

_FW = _load_fw()

# 故障位掩码表: key = 掩码值 (1<<bit), value = 中文文本.
# 固件 foc.h 的 FOC_FAULT_* 现在是位掩码, 波形 fault 通道上报的是 errors_code 位掩码,
# 多故障可并发 (如 0x06 = 过压|欠压), 故这里按"掩码值 -> 文本"映射.
_DEFAULT_FAULT_TEXT = {
    0: "无",
    1 << 0: "相过流",
    1 << 1: "母线过压",
    1 << 2: "母线欠压",
    1 << 3: "ADC故障",
    1 << 4: "母线过流",
    1 << 5: "相过流（快速关断）",
    1 << 6: "编码器故障",
}

# 用固件解析结果覆盖默认值; 固件现在解析出的是 bit -> 文本, 需转成 掩码值 -> 文本
_fw_by_mask = {1 << bit: text for bit, text in _FW.faults.items()}
FAULT_TEXT = {**_DEFAULT_FAULT_TEXT, **_fw_by_mask}


def _fault_text(suffix, default_code, default_text):
    code = _FW.fault_code(suffix, default_code)
    return _fw_by_mask.get(code, default_text)


def fault_texts(mask):
    """把故障位掩码展开成中文文本列表 (多故障并发时逐个列出)."""
    if mask is None:
        return []
    if mask == 0:
        return ["无"]
    out = []
    m = int(mask)
    bit = 0
    while m:
        if m & 1:
            out.append(FAULT_TEXT.get(1 << bit, "代码 %d" % (1 << bit)))
        m >>= 1
        bit += 1
    return out


def index_of(name):
    """按短名查找通道下标; 先精确匹配, 再前缀匹配. 找不到返回 None."""
    for i, c in enumerate(CHANNELS):
        if c[0] == name:
            return i
    for i, c in enumerate(CHANNELS):
        if c[0].startswith(name):
            return i
    return None


def indices_of(*names):
    out = []
    for n in names:
        i = index_of(n)
        if i is not None:
            out.append(i)
    return out

# 驱动器状态灯: (键, 显示名, kind)  kind 为位掩码值(1<<bit), 用 code & kind 判断;
# 特殊项 "enabled"/"ok" 不参与位运算.
STATUS_ITEMS = [
    ("enabled", "已请求使能", "enabled"),
    ("ok",      "无故障", "ok"),
    ("f_oc",  _fault_text("PHASE_OC", 1 << 0, "相过流"),        _FW.fault_code("PHASE_OC", 1 << 0)),
    ("f_ov",  _fault_text("OVER_VOLTAGE", 1 << 1, "母线过压"),  _FW.fault_code("OVER_VOLTAGE", 1 << 1)),
    ("f_uv",  _fault_text("UNDER_VOLTAGE", 1 << 2, "母线欠压"), _FW.fault_code("UNDER_VOLTAGE", 1 << 2)),
    ("f_adc", _fault_text("ADC", 1 << 3, "ADC故障"),            _FW.fault_code("ADC", 1 << 3)),
    ("f_ibus", "母线过流", _FW.fault_code("IBUS_OC", 1 << 4)),
    ("f_oc_isr", "相过流（快）", _FW.fault_code("PHASE_OC_ISR", 1 << 5)),
    ("f_enc", "编码器故障", _FW.fault_code("ENCODER", 1 << 6)),
]


class ChannelModel:
    """通道的名称/颜色/增益/偏置/是否显示在"选择性波形图"."""

    # 顶部固定显示三相电流的通道 (按名字自动定位)
    TOP_CHANNELS = tuple(indices_of("Ia", "Ib", "Ic")) or (0, 1, 2)

    def __init__(self):
        self.short = [c[0] for c in CHANNELS]
        self.disp = [_WAVE_DISPLAY_NAMES.get(short, disp) for short, disp, _, _ in CHANNELS]
        self.unit = [c[2] for c in CHANNELS]
        self.color = [c[3] for c in CHANNELS]
        self.gain = [1.0] * NCH
        self.off = [0.0] * NCH
        self.shown = [False] * NCH
        # 右侧数据面板的分组显示顺序 (可拖动调整, 存配置)
        self.group_order = list(DEFAULT_GROUP_ORDER)
        # 默认: 选择性波形图显示 转速反馈/指令
        for i in indices_of("vel", "vel_set"):
            self.shown[i] = True
        if not any(self.shown):
            for i in (6, 7):
                if i < NCH:
                    self.shown[i] = True

    def name(self, i):
        u = self.unit[i]
        return "%s%s" % (self.disp[i], ("/" + u) if u else "")

    def short_name(self, i):
        return self.short[i]

    def value(self, i, raw):
        return raw * self.gain[i] + self.off[i]

    def set_shown(self, i, on):
        self.shown[i] = i in WAVE_CHANNELS and bool(on)

    def shown_channels(self):
        return [i for i in WAVE_CHANNELS if self.shown[i]]

    # ---------- 配置读写 ----------
    def to_cfg(self):
        return {
            "name": list(self.disp),
            "short": list(self.short),
            "gain": list(self.gain),
            "off": list(self.off),
            "shown": list(self.shown),
            "group_order": list(self.group_order),
        }

    # 旧配置里存过 data1/data2... 这类占位名, 会覆盖固件里的真实通道名
    _GENERIC = re.compile(r"^(data|ch|d)\d+$", re.I)

    def load_cfg(self, cfg):
        if not cfg:
            return
        for key, attr in (("name", "disp"), ("short", "short"), ("gain", "gain"),
                          ("off", "off")):
            vals = cfg.get(key)
            if isinstance(vals, list):
                cur = getattr(self, attr)
                for i in range(min(len(vals), NCH)):
                    try:
                        v = vals[i]
                        # 占位名一律丢弃, 保留固件解析出来的名字
                        if key in ("name", "short") and isinstance(v, str) \
                                and self._GENERIC.match(v):
                            continue
                        if key in ("name", "short") and not str(v).strip():
                            continue
                        # 旧配置保存了原始默认名，界面改名后仍保留自定义名。
                        if key == "name" and v == CHANNELS[i][1]:
                            continue
                        cur[i] = v
                    except Exception:
                        pass
        shown = cfg.get("shown")
        if not isinstance(shown, list):
            # 兼容旧配置: 取原图2 可见性
            vis = cfg.get("vis")
            if isinstance(vis, list) and len(vis) == 2:
                shown = vis[1]
        if isinstance(shown, list):
            for i in WAVE_CHANNELS:
                if i < len(shown):
                    self.set_shown(i, shown[i])
        if "group_order" in cfg:
            self.group_order = normalize_group_order(cfg.get("group_order"))
