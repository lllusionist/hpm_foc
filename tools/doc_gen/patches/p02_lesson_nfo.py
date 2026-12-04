# -*- coding: utf-8 -*-
"""第 2 批：NFO 本体（lesson-nfo）五个代码块的逐行读法。"""

T_HEAD = ('<h4>逐行读法</h4>\n<div class="tablebox"><table class="steps">\n'
          '<thead><tr><th>行</th><th>这一行算出的量</th>'
          '<th>为什么这样写 / 读出来是什么</th></tr></thead>\n<tbody>\n')
T_TAIL = '</tbody></table></div>\n'


def table(rows):
    body = "".join(
        f'<tr><td>{r[0]}</td><td class="expr">{r[1]}</td><td>{r[2]}</td></tr>\n'
        for r in rows)
    return T_HEAD + body + T_TAIL


A = table([
    ("134", "L·iα = 6 µH × 1 A<br>= 6 µWb",
     "电流自己造的那份磁链。<code>current_flux_alpha</code> 是局部变量，只在本拍用一次，"
     "不进结构体——因为它随时能由电流重算，没有保存的价值。"),
    ("135", "L·iβ = 6 µH × 0 A<br>= 0 µWb",
     "同上。β 轴没有电流，就没有自产磁链。"),
    ("136", "606 − 6<br>= 600 µWb",
     "总磁链减掉自产，剩下的才是磁铁给的。"
     "<strong>注意右边用的是 <code>observer-&gt;flux_alpha</code>，也就是上一拍存下的状态。</strong>"
     "这一拍的新总磁链还没积分出来，所以只能用旧值先算校正。"),
    ("137", "0 − 0 = 0 µWb", "β 轴同理。这两行合起来就是「剥离电流贡献」这一步。"),
    ("138", "ψf² − (zα² + zβ²)<br>= 422500 − 360000<br>= 62500 (µWb)²",
     "目标长度平方减估出长度平方。用<strong>平方</strong>比较是为了省一次开方："
     "比较两个长度和比较它们的平方，谁大谁小的结论完全一样。"),
    ("139–140", "zα² + zβ²", "拆成两行只是排版需要，合起来就是估出长度的平方。"),
])

A_NOTE = ('<div class="note"><p><strong>这七行只做了一件事：判断「我估出来的磁铁磁链，比它应有的长度短了还是长了」。</strong>'
          '结果是正数表示估短了，需要往外补；负数表示估长了，需要往里收。'
          '注意它<strong>完全没有涉及方向</strong>——方向要到第 161 行之后才更新。<br>'
          '另外要习惯 <code>observer-&gt;xxx</code> 这种写法：这是「观测器自己保存的、跨拍存在」的量；'
          '不带前缀的 <code>xxx</code> 是「本拍临时算出来的」量。前者活得久，后者出了函数就没了。</p></div>\n')

B = table([
    ("82", "resistance = R", "把三个电机参数搬进结构体。它们来自 <code>Config</code>，一次存好，之后每拍直接读，不必再去查全局配置。"),
    ("83", "inductance = L", "相电感。SPM 电机 d、q 轴电感相同，所以这里只需要一个数，不像 IPM 要存 Ld、Lq 两份。"),
    ("84", "flux_linkage = ψf", "磁链圆的半径。它由标定程序给出，是整段代码里唯一决定「圆有多大」的常数。"),
    ("85", "ψf²", "预先算好平方。径向误差每拍都要用它，存一份省一次乘法。"),
    ("86", "1 / ψf", "预先算好倒数。把「除以 650 µWb」变成「乘 1/650」——MCU 上除法比乘法慢一个数量级。"),
    ("87–88", "2π × 1 ÷ (2ψf²)<br>≈ 7,435,722",
     "径向校正的增益。这个式子的设计意图是<strong>把环路带宽固定成 1 Hz</strong>："
     "除以 ψf² 之后，误差的衰减速率变成 δ̇ = −2π·BW·δ，与 ψf 无关。"
     "换一台磁链不同的电机，只改 ψf，这个增益自动跟着缩放，不必重新调参。"),
    ("89", "0.5 × period<br>= 25 µs", "梯形积分要的 dt/2。第 161 行会用到它，注意它不是 dt，是 dt 的一半。"),
    ("90", "保存 period", "后面推进角度还要用（<code>phase_vel × period</code>）。"),
])

C = table([
    ("157", "uα − R·iα<br>= 0.020 − 0.020×1<br>= 0 V",
     "电压减掉电阻压降，剩下的才是真正改变磁链的那部分。"
     "这一项全部来自可测量（占空比重建的电压、ADC 采的电流），是整段代码里唯一「测」出来的量。"),
    ("157–158", "+ γ·zα·e<br>≈ +0.00027884 V",
     "把长度误差折算成一个<strong>虚构的微小电压</strong>，方向沿磁铁磁链本身。"
     "因为它和磁链平行，所以只改长度、不改方向，绝不会污染角度。"),
    ("159–160", "uβ − R·iβ + γ·zβ·e<br>= 0.200 − 0 + 0<br>= 0.200 V",
     "β 轴同理。本例 <code>zβ = 0</code>，所以校正项自动为 0。"),
    ("161–162", "ψα + (dt/2)(f新 + f旧)<br>= 606 µWb + 25 µs<br>× (0.00027884 + 0)<br>= 606.00697 µWb",
     "梯形积分：把本拍和上拍两个变化率取平均，再乘 50 µs。"
     "存 <code>derivative_alpha</code> 的唯一目的就是让这里能拿到「上拍那个变化率」。"),
    ("163–164", "ψβ + (dt/2)(f新 + f旧)<br>= 0 + 25 µs × (0.2 + 0.2)<br>= 10 µWb",
     "β 轴新旧变化率相同，等价于 0.200 × 50 µs。"),
])

C_NOTE = ('<div class="note"><p><strong>为什么非要取两个端点的平均，而不是直接「变化率 × 50 µs」？</strong>'
          '因为在这 50 µs 内变化率本身也在变，只取一端等于用一条直线去逼近一段曲线，误差是一阶的。'
          '本机 3000 rpm 时一个电周期只有 28 拍，这种一阶误差会直接变成磁链圆半径的系统性偏差。'
          '取两端平均后误差降到二阶，代价只是多存两个 float。</p></div>\n')

D = table([
    ("172–175", "四个 <code>observer-&gt;</code> 赋值",
     "<strong>整个观测器只有这里改写状态。</strong>前面 134–164 行全是局部变量，"
     "要到 166–170 行的 <code>isfinite</code> 检查通过之后才落盘，防止一次 NaN 把状态永久污染。"),
    ("176–177", "新总磁链 − 自产<br>= 606.00697 − 6<br>= 600.00697 µWb",
     "这次用的是<strong>刚积分出的新总磁链</strong>。和 136 行的式子一模一样，区别只在「用旧值还是新值」："
     "136 行用旧值是为了<em>算校正</em>，这里用新值是为了<em>求方向</em>。"),
    ("178–179", "√(zα² + zβ²)<br>≈ 600.0903 µWb",
     "磁铁磁链的瞬时长度。正常应该贴着 650 µWb 走；偏离太多说明观测器失准，"
     "8.3 节就是拿它当失效判据的。"),
    ("180–181", "zα × (1/ψf)<br>≈ 0.923088",
     "除以 ψf 只做一件事：把长度统一成 1，得到一对 (cos, sin)。"
     "<strong>这两个数就是角度本身</strong>，不需要 <code>atan</code>——"
     "后面 PLL 只用它们的比值，谁也不需要真的算出那个弧度值。"),
])

D_NOTE = ('<div class="note"><p>注意 180 行除的是 <code>ψf</code> 而不是 <code>flux_magnitude</code>。'
          '这样得到的不是严格的单位矢量（长度是 |z|/ψf ≈ 0.92），而是一个「相对标定长度归一化」的矢量。'
          '对 PLL 来说两种写法等价，因为 PLL 只比较方向；但用 ψf 有个好处：<strong>归一化后的长度本身就是「磁链健康度」</strong>，'
          '接近 1 说明正常，掉到 0.5 以下说明出问题了。</p></div>\n')

E = table([
    ("103–104", "cos(θseed)、sin(θseed)",
     "首次调用时角度是已知的：预定位强行把转子吸到某个方向，或者编码器直接读数。有真值就不用估，直接拿来用。"),
    ("105–106", "L·i + ψf·cosθ<br>= 6 + 650<br>= 656 µWb",
     "由 <code>ψs = L·i + ψf·(cosθ, sinθ)</code> 反推初始总磁链。"
     "这样第一拍就有合法的「上一拍状态」可以积分，不必从 0 慢慢爬上来。"),
    ("107–108", "u − R·i<br>= (0, 0.200) V",
     "变化率初值，同样是给梯形积分准备「上拍那个值」。第一拍没有历史，就用当前值代替。"),
    ("109", "wrap_phase(seed_phase)",
     "把角度折回 [−π, π)。内部角度可以一直累加（转很多圈），但对外只暴露折好的值。"),
])

PATCHES = [
    {"section": "lesson-nfo",
     "anchor": "float radial_error = observer-&gt;flux_squared -",
     "html": A + A_NOTE},
    {"section": "lesson-nfo",
     "anchor": "observer-&gt;radial_gain = (NFO_TWO_PI * NFO_RADIAL_BANDWIDTH_HZ) /",
     "html": B},
    {"section": "lesson-nfo",
     "anchor": "float derivative_alpha = voltage_alpha - observer-&gt;resistance * current_alpha +",
     "html": C + C_NOTE},
    {"section": "lesson-nfo",
     "anchor": "observer-&gt;flux_magnitude = sqrtf(magnet_flux_alpha * magnet_flux_alpha +",
     "html": D + D_NOTE},
    {"section": "lesson-nfo",
     "anchor": "float cosine = cosf(seed_phase);",
     "html": E},
]
