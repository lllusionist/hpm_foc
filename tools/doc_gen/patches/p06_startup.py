# -*- coding: utf-8 -*-
"""第 6 批：09 直启转动确认与状态机。"""

T_HEAD = ('<h4>逐行读法</h4>\n<div class="tablebox"><table class="steps">\n'
          '<thead><tr><th>行</th><th>这一行算出的量</th>'
          '<th>为什么这样写 / 读出来是什么</th></tr></thead>\n<tbody>\n')
T_TAIL = '</tbody></table></div>\n'


def table(rows):
    body = "".join(
        f'<tr><td>{r[0]}</td><td class="expr">{r[1]}</td><td>{r[2]}</td></tr>\n'
        for r in rows)
    return T_HEAD + body + T_TAIL


RESET = table([
    ("1959–1960", "sl_step(…, phase, vel)",
     "先把状态机推进一步。计时、判据、状态跳转都在它内部，外面的代码只负责喂数据。"),
    ("1961–1963", "失败或中止 → 试助启动",
     "直启失败不是终点。这三行是「换条路再试一次」的入口，条件是 <code>g_sl.direct</code>（当前走的是直启路径）。"),
    ("1965", "prev == SL_ALIGN<br>&amp;&amp; state == SL_NFO",
     "<strong>识别边沿</strong>：上一拍还在预定位、这一拍已经进 NFO。用 <code>prev</code> 比较是状态机里抓「刚刚发生」的标准写法；"
     "只判断 <code>state</code> 会每拍都执行，把已经开始的估算反复重置。"),
    ("1967", "foc_nfo_reset_estimate()",
     "预定位期间转子是静止的，那时算出的磁链不能带进 NFO。重置的是<strong>估算</strong>，不是全部——"
     "注释特地说明「保留已学习的电压偏置和 PWM 电压历史」，因为那两样和转子转不转无关，扔掉反而要重新学。"),
    ("1968–1969", "tracked_phase = 定位角<br>tracked_vel = 0",
     "此刻角度<strong>是已知的</strong>（预定位强行把转子吸到了这个方向），所以直接播种，不用估。速度确实是 0。"),
    ("1970", "速度滤波清零", "刚起步，没有任何速度历史，从 0 开始最干净。"),
    ("1971", "hold_ticks = 保持拍数",
     "给速度一个「保持期」。否则刚进 NFO 的那几拍磁链还没收敛，速度判据会立刻判无效，状态机来回跳。"),
    ("1972", "g_sl_closed = true", "标志「闭环已建立」，后面的控制逻辑据此决定用哪个角度。"),
    ("1973", "Iq_set = 0", "<strong>先不给转矩。</strong>等确认真的转起来了再加电流，避免堵转时一直顶着大电流发热。"),
    ("1974", "foc_trace_arm()", "打开录波，之后 75 ms 的逐拍数据直接落进环形缓冲，出问题可以回放。"),
])

MOTION = table([
    ("242–243", "di = i[n] − i[n−1]<br>= 0.10 A",
     "本拍电流相对上一拍变了多少。注意它用的是<strong>两拍的电流差</strong>，不是单拍采样值。"),
    ("244–245", "i_avg = i[n] − 0.5·di<br>= 0.45 A",
     "等价于两端点平均 <code>(0.40+0.50)/2</code>。写成这个形式少一次加法、少一个中间变量——嵌入式里常见的小技巧。"),
    ("247–249", "Δψ += T(u − R·i_avg) − L·di<br>= 50 µs×(0.20−0.009) − 6 µH×0.10<br>= 9.55 − 0.60 = 8.95 µWb",
     "<strong>这一行就是「剥离自产磁链」的时域版本</strong>，和 136 行的 <code>ψs − L·i</code> 是同一个思想："
     "先算总变化，再把电流引起的那一部分扣掉，剩下的才是磁铁转出来的。"
     "注意 <code>R</code> 乘的是<strong>平均电流</strong>——因为电阻压降在这一拍里也是变化的。"),
    ("250–252", "β 轴同理", "两个轴各累各的，后面要合成一个矢量来比。"),
    ("253", "ticks++", "本窗已经累了几拍。"),
    ("255–256", "存回当前电流", "<strong>在 if 之外</strong>：每拍都要更新，哪怕观测器还没初始化，否则下一拍的 <code>di</code> 会算成两拍之差。"),
    ("257–258", "没满窗口就 return",
     "只有攒满 <code>window_ticks</code>（75 拍 = 3.75 ms）才往下比较。窗口太短，信号淹没在噪声里；太长，确认太慢。"),
])

WINDOW = table([
    ("279–280", "measured = 本窗 − 上窗<br>= 18 − 13 = 5 µWb",
     "<strong>两个等长窗相减，恒定偏差自动消掉。</strong>假设两窗里都含 3 µWb 的同一份电压偏置误差："
     "<code>(15+3) − (10+3) = 5</code>，那个 3 就不见了。这比「先估计偏差再减」简单得多，也不需要知道偏差是多少。"),
    ("281–283", "model 同样相减",
     "模型侧也要做同样的处理。<strong>两边必须同口径</strong>，否则一个有偏置一个没有，比出来的差全是假的。"),
    ("284–285", "error = measured − model<br>= 5 − 4 = 1 µWb",
     "实测与模型的残差。它越小，说明真实转子和模型假设越一致。"),
    ("286", "error_sq = 1²<br>= 1 (µWb)²",
     "两轴残差平方和。平方是为了<strong>省一次开方</strong>，比较平方和比较长度结论相同。"),
    ("287–289", "1 &lt; 25 &amp;&amp; 1 &lt; 16",
     "两个条件必须同时成立：①<strong>实测信号</strong>要比残差大（5 &gt; 1）；②<strong>模型预测</strong>也要比残差大（4 &gt; 1）。"
     "只有第一个条件不够——静止时模型可能算出很小但非零的变化，靠第二个条件才能排除。"),
])

WINDOW_NOTE = ('<div class="note"><p>为什么不能直接看「磁链长度是否接近 λ」？因为<strong>转子卡住时磁链长度照样是对的</strong>：'
               '磁铁没动，磁链矢量也就不动，长度当然合格。只有「矢量在按模型的方向和速度转动」才能证明轴真的转了。'
               '这套窗口差分做的正是这件事——它检测的是<em>变化量</em>，不是<em>长度</em>。</p></div>\n')

ASSIST = table([
    ("1612–1617", "五个提前返回",
     "已站稳、极对数非法、限流非法、交接频率超出速度能力、速度已经够高——任意一条成立就不需要助启动。"
     "<strong>先判条件、后算电流</strong>，可以避免无谓的计算，也让逻辑一眼看清。"),
    ("1619–1621", "取当前模式的目标值",
     "电流模式取 <code>input_current</code>，速度模式取 <code>input_velocity</code>。助启动最终要的是一个<strong>电流</strong>目标。"),
    ("1622–1623", "目标非法或为 0 → 退出", "没有目标就不要动。"),
    ("1625", "limit = min(8, 5)<br>= 5 A",
     "两个上限取小的：板子的总限流 8 A，I/f 自己的上限 5 A。取小是安全做法——任一限制都不该被突破。"),
    ("1626", "从预定位电流起步",
     "不是从 0 开始。<strong>电流突变会引起机械冲击和电流环饱和</strong>，所以必须从当前已有的电流接上。"),
    ("1627–1628", "current = max(当前, |目标|)",
     "电流模式下至少要给到目标那么大，否则带不动。"),
    ("1629", "copysignf(min(current, limit), target)",
     "<strong>一行完成两件事：</strong><code>min</code> 限幅，<code>copysign</code> 把目标的正负号还给结果。"
     "这样「往哪个方向转」和「给多大电流」就不会打架。"),
    ("1630–1632", "sl_start_assist(…)",
     "交给状态机按斜坡把电流带上去。注意传入 <code>FOC.Iq_set</code> 作为起点，也是为了避免突变。"),
])

STATE = table([
    ("524", "t_s += dt", "本状态已经停留多久。超时判断全靠它。"),
    ("525", "直启 && 已捕获 && 未站稳",
     "三段条件依次收窄：走的是直启路径、已经初次捕获到有效速度、但还没被认定为「站稳」。"),
    ("526–527", "nfo 一旦失效就清零",
     "<strong>允许偶尔抖，不允许连续抖。</strong>计数一断就归零，判据看的是「连续多久」，不是「出现过几次」。"),
    ("528–529", "连续 valid ≥ 0.20 s → proven",
     "站稳的门槛比捕获高得多（7.5 ms → 0.2 s），因为「偶尔估对」和「持续估对」是两件事。"),
    ("534–539", "超时 → SL_FAILED",
     "1.5 s 还没站稳，说明直启这条路走不通。置失败状态，外层就会去试助启动。"),
    ("540–542", "if_angle += 2π·f·dt",
     "<strong>非直启时角度是软件强给的。</strong>I/f 模式下根本没有观测器参与，角度就是一个按设定频率匀速累加的数。"),
    ("545–552", "数「连续 valid」 的拍数",
     "和 528 行是同一套逻辑，但门槛低得多（<code>handover_hold</code>，默认 150 拍 = 7.5 ms），用于<strong>初次捕获</strong>。"),
    ("553–555", "达到门槛 → acquired",
     "捕获成功后把计数清零，从这一拍起才开始累计「站稳」时间。两个计数器串成两级判据：先捕获、再站稳。"),
])

PATCHES = [
    {"section": "lesson-startup", "anchor": "sl_step(&amp;g_sl, CURRENT_MEASURE_PERIOD, quality,", "html": RESET},
    {"section": "lesson-startup", "anchor": "float di_alpha = current_alpha - motion-&gt;previous_current.alpha;", "html": MOTION},
    {"section": "lesson-startup", "anchor": "measured_a = delta.alpha - motion-&gt;previous_delta.alpha;", "html": WINDOW + WINDOW_NOTE},
    {"section": "lesson-startup", "anchor": "if (g_sl.direct_proven || Config.pole_pairs &lt;= 0 ||", "html": ASSIST},
    {"section": "lesson-startup", "anchor": "case SL_NFO:", "html": STATE},
]
