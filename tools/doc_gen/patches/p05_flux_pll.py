# -*- coding: utf-8 -*-
"""第 5 批：07 完整算一拍、08 PLL。重复代码块用指针回引，只补本章算例的数。"""

T_HEAD = ('<h4>逐行读法</h4>\n<div class="tablebox"><table class="steps">\n'
          '<thead><tr><th>行</th><th>这一行算出的量</th>'
          '<th>为什么这样写 / 读出来是什么</th></tr></thead>\n<tbody>\n')
T_TAIL = '</tbody></table></div>\n'


def table(rows):
    body = "".join(
        f'<tr><td>{r[0]}</td><td class="expr">{r[1]}</td><td>{r[2]}</td></tr>\n'
        for r in rows)
    return T_HEAD + body + T_TAIL


def ref(where, text):
    return (f'<h4>逐行读法</h4>\n<p class="muted">这一块的源码与 <a href="#{where}">{text}</a> '
            f'完全相同，逐行解释见那一节。这里只补本章算例里不同的数。</p>\n')


# ---------------- 07 偏置 ----------------
DC = table([
    ("1417", "2π × 50 µs<br>≈ 3.14e−4",
     "偏置学习的一阶低通系数，对应约 1 Hz 的截止频率。<strong>偏置是慢变量</strong>："
     "学得快了，会把真实的低速反电势当成偏置一起学掉，等于把有用的信号当成误差抹平。"),
    ("1418–1419", "emf = v − R·i<br>= 0.177 − 0.0100708<br>= 0.1669292 V",
     "<strong>先减电阻压降再学偏置。</strong>R·i 是真实存在的压降，不是测量误差；"
     "若把它一起学进偏置，等于偷偷把模型里的 R 改小了，磁链就会系统性偏大。"),
    ("1420–1421", "interval_va/vb = 0.177 / 0.050",
     "保存<strong>减偏之前</strong>的电压。第 09 章的转动确认要用原始电压判断「磁链是否在按模型转动」，"
     "用减偏后的值会把偏置的影响一起吞掉，判据就失灵了。"),
    ("1422–1423", "acquiring = 直启 && 未确认",
     "起转阶段的信号不可信：此时反电势很小，却确实在变大。若拿它去学偏置，会把起转反电势学成偏置，"
     "越学越大，最后把磁链拉歪。"),
    ("1426–1431", "if (!acquiring) 才更新",
     "一阶逼近：<code>dc += gain × (当前 − dc)</code>。只在确认起转之后才允许学。"),
    ("1432–1433", "obs −= dc",
     "<strong>每拍都减，不管学不学。</strong>学是慢的（1 Hz），减是立刻生效的——这两件事必须分开看。"),
    ("1434–1435", "存进 FOC 结构体", "给上位机波形用，方便在实机上核对减偏前后差多少。"),
    ("1436–1437", "调用观测器",
     "传进去的是减偏后的电压与<strong>同一拍</strong>的电流。这一组的「同拍」关系由第 05 章的时序保证。"),
])

# ---------------- 07 其余块 ----------------
FLUX_100 = ref("lesson-nfo", "先看 NFO 本体") + table([
    ("134–136", "603.02124 − 3.02124<br>= 600 µWb",
     "本章的旧总磁链是 603.02124 µWb（不是开头算例的 606），所以扣掉自产 3.02124 µWb 后，"
     "估出的磁铁磁链正好还是 600 µWb。注意<strong>自产量也跟着电流变了</strong>：电流 0.50354 A × 6 µH ≈ 3.02 µWb。"),
    ("138–140", "422500 − 360000<br>= 62500 (µWb)²",
     "和开头算例的误差值完全一样，因为两个例子都把磁铁磁链估成了 600 µWb、目标都是 650 µWb。"),
])

FLUX_INIT = ref("lesson-nfo", "先看 NFO 本体") + table([
    ("105–106", "6×0.50354 + 650<br>= 653.02124 µWb",
     "和开头算例的 656 只差在电流：本章的电流是 0.50354 A，自产量 3.02124 µWb。"
     "这就是「初始化 = 电流磁链 + 标定磁链」这条式子在实际数值上的样子。"),
])

FLUX_STEP = ref("lesson-nfo", "先看 NFO 本体") + table([
    ("157–158", "0.1569292 + 0.00027884<br>= 0.15720804 V",
     "本章的电压是减偏后的 0.167 V（而不是开头的 0.020 V），所以变化率大得多。"),
    ("161–162", "603.02124 + (0.2+0.15720804)/2×50 µs<br>= 611.95144 µWb",
     "<strong>注意括号里第一个数是上一拍存下的 0.200 V，不是本拍的。</strong>"
     "本章特地把两拍的变化率设成不一样，就是为了让梯形积分的「取平均」看得见："
     "若只取本拍，结果是 +7.86 µWb；取平均才是 +8.93 µWb。"),
    ("163–164", "0 + (0.05+0.05)/2×50 µs<br>= 2.50 µWb", "β 轴两拍变化率相同，平均后照旧。"),
])

FLUX_TAIL = ref("lesson-nfo", "先看 NFO 本体") + table([
    ("176–177", "611.95144 − 3.02124<br>= 608.93020 µWb",
     "用<strong>刚积分出的新总磁链</strong>减去自产，得到送进 PLL 的磁铁磁链。第 08 章开头用的就是这个数。"),
    ("178–179", "√(608.93020² + 2.50²)<br>≈ 608.93533 µWb",
     "长度 608.9 µWb，比目标 650 还差 6%。这就是为什么后面的有效性判据允许 0.5~1.5 倍——"
     "观测器刚起转时本来就没收敛到圆的边上。"),
])

# ---------------- 08 PLL ----------------
PLL_INIT = table([
    ("91", "speed_limit",
     "速度上限，由机械最高转速乘极对数换算而来。后面所有速度都要夹在 ±这个值内，防止估算跑飞。"),
    ("92", "pll_dt = 4 × 50 µs<br>= 200 µs",
     "<strong>PLL 每 4 拍才算一次速度</strong>，所以它的积分步长是 200 µs 而不是 50 µs。"
     "下面 ki 的单位里带着这个 dt，搞错它，整组增益就全错。"),
    ("93", "ωn = 2π × 45<br>≈ 282.74 rad/s",
     "自然频率，决定 PLL「追得多紧」。太高会跟着噪声抖，太低跟不上加速——"
     "代码注释里记录过降到 20/25 Hz 会牺牲加减速跟踪，所以最终定在 45 Hz。"),
    ("94", "kp = 2ζωn<br>≈ 399.86",
     "标准二阶系统的比例增益。<code>ζ=0.707</code> 是临界阻尼，阶跃响应不振荡。"),
    ("95", "ki = ωn²<br>≈ 79,943.8",
     "积分增益，决定稳态误差消掉的速度。"),
    ("96–98", "τ = 1/(2π×200)<br>gain = dt/(τ+dt) ≈ 0.2008",
     "对速度再做一次一阶平滑，截止 200 Hz。这一路<strong>专门用来推进角度</strong>，所以要快，不能引入额外滞后。"),
    ("99–101", "τ = 1/(2π×4)<br>gain ≈ 0.005",
     "另一路慢得多的 4 Hz 平滑，存进 <code>lock_speed</code>，<strong>只给失锁判据用</strong>："
     "判据要稳，不能被单拍噪声骗；而推进角度要快，两者需求相反，所以分成两路。"),
])

PLL_STEP = table([
    ("187", "++divider ≥ 4",
     "每 4 拍（200 µs）才进来一次。角度却每拍都走，见最后两行。"),
    ("189–190", "sin/cos(当前 PLL 角)",
     "用来把磁链投影到「PLL 自己认为的」dq 轴上。"),
    ("191–192", "e = S·cosθ̂ − C·sinθ̂<br>= +0.00384615",
     "<strong>鉴相器。</strong>它等于 <code>sin(θ磁链 − θ̂)</code>：两者方向一致时为 0，磁链超前时为正。"
     "小角度下这个数约等于角度误差本身（单位 rad），所以后面可以直接乘增益。"),
    ("193–194", "integral += ki·dt·e",
     "积分项。这里的 <code>dt</code> 是 <code>pll_dt</code>=200 µs，不是 50 µs。"),
    ("195–196", "夹到 ±speed_limit",
     "防积分饱和。一旦积到几倍的限值，退出来要很久，电机就像「反应迟钝」一样。"),
    ("197", "speed = integral + kp·e<br>= 1.5994162 rad/s",
     "PI 的输出就是<strong>电角速度的估计</strong>。比例项给快速响应，积分项保无静差。"),
    ("198–199", "输出也夹一次",
     "比例项可能把和推出限值，所以输出端还要再夹一道。"),
    ("200–201", "phase_vel −= gain(speed − phase_vel)",
     "平滑到 200 Hz 那一路。角度用这个平滑后的速度推进，单拍噪声不会直接变成角度抖。"),
    ("202–203", "lock_speed += gain(...)",
     "再平滑到 4 Hz。这一路只进判据，不进角度。"),
    ("206–207", "phase += phase_vel × period",
     "<strong>角度每拍都推进</strong>（period = 50 µs）。这就是「速度 4 拍更新一次、角度每拍都走」的全部分工。"),
])

PLL_STEP_NOTE = ('<div class="note"><p>为什么速度要 4 拍才算一次？因为鉴相器输出的误差在低速时很小，'
                 '每拍都算会让积分项被噪声带着走。降频到 4 拍一次，等于在时间上做了一次平均，'
                 '代价只是响应慢了 150 µs——对机械系统来说可以忽略。</p></div>\n')

VALID = table([
    ("208–209", "0.5λ = 325 µWb<br>1.5λ = 975 µWb",
     "允许的磁链长度区间。低于一半说明磁链塌了，高于一倍半说明积分跑飞了——两头都判失锁。"),
    ("210–211", "长度是否在区间内",
     "用 178 行算出的 <code>flux_magnitude</code> 来比。注意它比的是<strong>磁铁那份</strong>的长度，不是总磁链。"),
    ("212–213", "|ω| ≥ 2π×10<br>≈ 62.8 rad/s",
     "转速判据。太慢时反电势只有几十毫伏，估出来的角度不可信，宁可不报 valid。"),
    ("214", "return true",
     "<strong>返回值和 valid 不是一回事。</strong>返回 true 只表示「本拍算完了、数值没坏」；"
     "<code>valid</code> 才表示「结果可以拿去用」。控制层看的是后者。"),
])

PATCHES = [
    {"section": "lesson-flux", "anchor": "const float dc_gain = M_2PI * CURRENT_MEASURE_PERIOD;", "html": DC},
    {"section": "lesson-flux", "anchor": "observer-&gt;radial_gain = (NFO_TWO_PI * NFO_RADIAL_BANDWIDTH_HZ) /", "html": ref("lesson-nfo", "先看 NFO 本体")},
    {"section": "lesson-flux", "anchor": "float radial_error = observer-&gt;flux_squared -", "html": FLUX_100},
    {"section": "lesson-flux", "anchor": "float cosine = cosf(seed_phase);", "html": FLUX_INIT},
    {"section": "lesson-flux", "anchor": "float derivative_alpha = voltage_alpha - observer-&gt;resistance * current_alpha +", "html": FLUX_STEP},
    {"section": "lesson-flux", "anchor": "observer-&gt;flux_magnitude = sqrtf(magnet_flux_alpha * magnet_flux_alpha +", "html": FLUX_TAIL},
    {"section": "lesson-pll", "anchor": "observer-&gt;speed_limit = max_electrical_speed;", "html": PLL_INIT},
    {"section": "lesson-pll", "anchor": "if (++observer-&gt;pll_divider &gt;= NFO_PLL_DIVIDER) {", "html": PLL_STEP + PLL_STEP_NOTE},
    {"section": "lesson-pll", "anchor": "float minimum_flux = 0.5f * observer-&gt;flux_linkage;", "html": VALID},
]
