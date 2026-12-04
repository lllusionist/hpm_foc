# -*- coding: utf-8 -*-
"""第 4 批：04 电压重建、05 时序、06 两路混合。"""

T_HEAD = ('<h4>逐行读法</h4>\n<div class="tablebox"><table class="steps">\n'
          '<thead><tr><th>行</th><th>这一行算出的量</th>'
          '<th>为什么这样写 / 读出来是什么</th></tr></thead>\n<tbody>\n')
T_TAIL = '</tbody></table></div>\n'


def table(rows):
    body = "".join(
        f'<tr><td>{r[0]}</td><td class="expr">{r[1]}</td><td>{r[2]}</td></tr>\n'
        for r in rows)
    return T_HEAD + body + T_TAIL


# ---------------- 04 从 PWM 重建电压 ----------------
DUTY = table([
    ("1508–1510", "CLAMP(dtc, 0, 0.96)",
     "从硬件的比较值<strong>复制</strong>一份给观测器，但夹在 <code>[0, 0.96]</code>。"
     "上限取 0.96 而不是 1：占空比接近 100% 时自举电容没时间充电、低边采样也来不及，实际根本用不了。"
     "三行完全一样，只是三相各一次——这类「同一件事写三遍」在嵌入式里很常见，因为三相之间没有数组化。"),
])

RESID = table([
    ("1547", "fade = 2×2π×10<br>≈ 125.66 rad/s",
     "低速门槛，取最小可用电频率（10 Hz）的两倍。低于它就认为反电势太小、死区占比太大，需要额外估算残差。"),
    ("1548", "|ω|",
     "取绝对值。正转反转用同一套逻辑。"),
    ("1549", "三个条件同时成立",
     "<code>g_sl.direct</code>：走的是直接启动；<code>speed &lt; fade</code>：确实低速；"
     "<code>sl_active</code>：状态机在跑。正常高速运行时这一段整个跳过。"),
    ("1552", "blend = min(2(1 − v/fade), 1)",
     "淡出权重。速度越低权重越大，到门槛处正好降为 0——这样从「补偿」切到「不补偿」是连续的，不会跳变。"),
    ("1553–1555", "sa = clamp(0.50354/0.16)<br>= 1",
     "用<strong>实测</strong>电流算方向权重，除以 0.16 A 的带宽再夹到 ±1。"
     "除以带宽就是「离零多远才算满」的标定；夹到 ±1 表示超过 0.16 A 一律按满幅。"),
    ("1557–1562", "duty += blend·dt_comp·(s − c)<br>= 0.49375 + 0.0032×0.5<br>= 0.49535",
     "<strong>关键一步：补的是差值，不是重复补。</strong><code>s</code> 是实测电流算出的方向权重，"
     "<code>c</code> 是第 03 章按给定算的权重。两者相减才是「还差多少没补」。"
     "若直接加 <code>s</code>，就把已经补过的部分又补了一遍。"),
    ("1565–1566", "−Vbus(2Da−Db−Dc)/3<br>= −24×(−0.017)/3<br>= 0.136 V",
     "三相合成 α 电压。前面手算的常数项 <code>0.5</code> 在相减时消掉了，所以式子里只剩比较值本身。"
     "开头的负号来自本板 PWM 极性与比较值反相——这行写错符号，整个观测器的输入电压就会整体取反。"),
    ("1567–1568", "−Vbus(Db−Dc)/√3<br>= 0 V",
     "β 轴同样只取 B、C 之差。和 Clarke 变换是同一个式子，只是输入换成了比较值。"),
])

# ---------------- 05 时序 ----------------
TIMING = table([
    ("1363–1364", "obs_va = applied",
     "先把「已经生效那一段」的电压取出来，存成本拍局部变量。注意是<strong>先取</strong>。"),
    ("1365–1366", "两行注释",
     "说明了整个时序的关键：ADC 是在 PWM 重载<em>之后</em>触发的，所以这次采到的电流属于<strong>刚结束</strong>的那个周期。"),
    ("1367–1368", "applied = pending",
     "再把「待生效」提升为「已生效」，留给下一拍用。<strong>这两组赋值不能换序</strong>："
     "一旦先写 applied，第 1363 行取到的就是新电压，和刚测到的电流差了整整一拍。"),
])

TIMING_NOTE = ('<div class="note"><p>为什么差了这一段就全错？因为观测器算的是 <code>ψ = ∫(u − R·i)dt</code>，'
               '<strong>u 和 i 必须是同一个时间段里的</strong>。配上错拍的电压，等于用「还没作用的电压」去解释「已经发生的电流变化」，'
               '误差不会被平均掉，而是每一拍都同向累积，几十毫秒后磁链就漂出圆外了。</p></div>\n')

# ---------------- 06 两路混合 ----------------
BLEND = table([
    ("1408", "obs += 0.25 × (0.300 − 0.136)<br>= 0.177 V",
     "一阶低通：每次只往目标挪固定比例。写开就是 <code>obs = obs×(1−k) + 目标×k</code>，"
     "所以 <code>k=0</code> 等于全用重建值，<code>k=1</code> 等于全用实测值。"),
    ("1409", "同 β<br>= 0.050 V",
     "β 轴用同一个 k，两轴严格同步过渡——否则过渡期间合成矢量的方向会被扭一下。"),
])

BLEND_NOTE = ('<div class="note"><p>为什么不直接 <code>obs = 实测值</code>？因为那是阶跃。'
              '观测器看到电压瞬间跳 0.164 V，磁链的积分就多出一个冲击，PLL 跟着抖一下。'
              '用一阶逼近，相当于给这路电压加了一个时间常数，让磁链平滑地过渡过去。</p></div>\n')

SETSRC = table([
    ("372", "参数 <code>uint8_t on</code>",
     "上位机下发的开关：1 = 用实测电压，0 = 用重建电压。"),
    ("374–375", "两行注释",
     "<strong>整个函数只写一个单字节。</strong>它运行在 USB 中断上下文，而混合系数在 20 kHz 电流环里被读写。"
     "两个上下文同时改同一个 float，就可能读到「改了一半」的值。"),
    ("376", "g_vsrc_target = on",
     "只写目标值。<strong>单字节写入在 Cortex-M 上是一条指令，天然原子</strong>，不需要关中断。"
     "真正平滑逼近的工作交给电流环每拍做一次。"),
    ("377", "回读给 FOC 结构体",
     "让上位机知道当前设置到底生效了没有。"),
])

STEP = table([
    ("1372–1375", "blend &lt; target → 加 0.0005",
     "每拍往前挪一步。从 0 到 1 需要 <code>1/0.0005 = 2000</code> 拍，即 100 ms。"),
    ("1376–1379", "blend &gt; target → 减 0.0005",
     "反向同理。所以「切到实测」和「切回重建」走的是同一条坡度。"),
    ("1374–1375", "夹到 1.0",
     "不加这个判断，最后一步会冲过 1，然后下一拍又往回走，在端点附近来回抖。"),
])

STEP_NOTE = ('<div class="note"><p><code>0.0005</code> 这个步长就是混合过程的「速度旋钮」。'
             '本例目标 0.25 需要 500 拍 = 25 ms；走完全程 100 ms。'
             '调大过渡更快但冲击更明显，调小更平滑但切换更迟钝——它本质上是用时间换平稳。</p></div>\n')

MEAS = table([
    ("1382", "if (blend &gt; 0)",
     "只有真的要用实测值时，才去算它。完全用重建值时这一段整个跳过，省掉三次 ADC 换算和两个三角函数无关的开销。"),
    ("1383", "kv = (3.3/65536) × 21<br>≈ 0.001057434 V/码",
     "每码折合多少伏。<code>3.3/65536</code> 是 ADC 的每码电压，乘 21 是因为分压器把相电压缩小了 21 倍，折回相端要乘回来。"),
    ("1384–1386", "(raw − midpoint) × kv<br>= +0.45047 V",
     "和电流采样<strong>完全一样的套路</strong>：先减零点，再乘系数。三相各一次。"
     "看懂第 02 章那三行，这里就不用再想。"),
    ("1387", "(2va − vb − vc)/3<br>≈ 0.30031 V",
     "三相合成 α 轴。和 SVPWM 里用的是同一个公式，只是方向反过来：那边是「给定电压 → 比较值」，这里是「测量电压 → 两轴电压」。"),
    ("1388", "(vb − vc)/√3<br>≈ 0.20025 V",
     "β 轴。到这里就得到了与重建电压<strong>同口径</strong>的实测值，两者才能相减混合。"),
])

PHASE = table([
    ("1398", "wt = ω × τ<br>= 0 × 0.000952 = 0",
     "采样电路是 RC 滤波，测到的电压比真实电压<strong>滞后</strong> τ。滞后在频域里等于相位差 ωτ——转速越高，滞后越明显。"),
    ("1399–1402", "夹到 ±1.5 rad（±57°）",
     "对应 12 转/秒。超出这个范围说明速度异常或 τ 标错了，限住避免校正把电压转飞。"),
    ("1403–1404", "ca = ma − wt·mb<br>cb = mb + wt·ma",
     "把测到的矢量<strong>正向转</strong> wt 弧度，抵消滤波造成的滞后。"
     "这就是小角度旋转公式：乘 <code>(1 + j·wt)</code>。本例 ω=0，所以 ca=ma、cb=mb。"),
])

PATCHES = [
    {"section": "lesson-reconstruct", "anchor": "float nfo_duty_a = CLAMP(dtc_a, 0.0f, 0.96f);", "html": DUTY},
    {"section": "lesson-reconstruct", "anchor": "float fade_speed = 2.0f * M_2PI * NFO_PLL_MIN_ELECTRICAL_HZ;", "html": RESID},
    {"section": "lesson-timing", "anchor": "float obs_va = nfo_applied_voltage_alpha;", "html": TIMING + TIMING_NOTE},
    {"section": "lesson-blend", "anchor": "obs_va += g_vsrc_blend * (FOC_VMEAS_SIGN * ca - obs_va);", "html": BLEND + BLEND_NOTE},
    {"section": "lesson-blend", "anchor": "void foc_set_vsrc_measured(uint8_t on)", "html": SETSRC},
    {"section": "lesson-blend", "anchor": "if (g_vsrc_blend &lt; (float)g_vsrc_target) {", "html": STEP + STEP_NOTE},
    {"section": "lesson-blend", "anchor": "const float kv = (3.3f / 65536.0f) * FOC_VPHASE_DIVIDER;", "html": MEAS},
    {"section": "lesson-blend", "anchor": "float wt = phase_vel * FOC.vsrc_tau;", "html": PHASE},
]
