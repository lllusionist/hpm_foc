# -*- coding: utf-8 -*-
"""第 7 批：10 I/f 交接、11 读波形。"""

T_HEAD = ('<h4>逐行读法</h4>\n<div class="tablebox"><table class="steps">\n'
          '<thead><tr><th>行</th><th>这一行算出的量</th>'
          '<th>为什么这样写 / 读出来是什么</th></tr></thead>\n<tbody>\n')
T_TAIL = '</tbody></table></div>\n'


def table(rows):
    body = "".join(
        f'<tr><td>{r[0]}</td><td class="expr">{r[1]}</td><td>{r[2]}</td></tr>\n'
        for r in rows)
    return T_HEAD + body + T_TAIL


HANDOVER = table([
    ("447–449", "四个前提",
     "观测器 valid、角度与速度都有限、而且<strong>估算方向与强制方向同号</strong>。最后一条排除的反转情况——"
     "方向反了，后面减出来的速度差会是个大数，根本不该拿来判「跟上没有」。"),
    ("450–453", "四行注释",
     "<strong>这是台架实测换来的教训，值得单独读。</strong>若先取绝对值再平均，"
     "「平均绝对偏差」会恒等于 <code>≈114 rad/s</code>（正比于噪声标准差），判据永远不可能达标。"
     "所以必须<strong>先做有符号差、再平滑</strong>——符号里的信息不能丢。"),
    ("454", "dv = 480 − 502.655<br>= −22.655 rad/s",
     "有符号速度差：估算值减强制值。注释说估速噪声 std≈128 rad/s，单次值完全不可用，所以下面必须平滑。"),
    ("458–459", "首个样本直接赋值",
     "<strong>防止「假通过」。</strong>若 EMA 从 0 慢慢爬，头几拍会停在容差以内，看起来已经跟上，其实还没开始跟。"
     "第一个有效样本直接灌进去，就绕开这个陷阱。"),
    ("460–463", "EMA 平滑",
     "一阶指数平均，权重 <code>SL_VEL_DIFF_ALPHA</code>。噪声 std 是 128 rad/s，不平滑根本判不了 31 rad/s 的容差。"),
    ("465–466", "|EMA| ≤ 31.416 rad/s",
     "容差约等于 5 Hz 电频率。本例 22.655 通过。"),
    ("468–469", "注释：不重置 EMA",
     "观测器偶发失效时<strong>不要</strong>把 EMA 清零。否则判据反复归零，连续拍数永远攒不满——"
     "这也是台架实证记录下来的坑。"),
    ("471–474", "连续 150 拍 → SL_NFO",
     "和起转确认同一个思路：看「连续满足多久」，不看「是否出现过」。"),
])

CURRENT = table([
    ("1637–1638", "ticks、blend",
     "当前已进入 NFO 的拍数，和过渡长度（默认 200 拍 = 10 ms）。"),
    ("1641", "ticks ≤ blend → 过渡阶段",
     "整个函数分两段：<strong>先保电流连续，再退 d 轴电流</strong>。阶段一是几何问题，阶段二是电流规划问题。"),
    ("1642", "hold = 当前 q 电流",
     "取 I/f 阶段正在施加的那个电流，并限幅。"),
    ("1643", "phase_delta = 30°",
     "新旧两个坐标之间的夹角。<strong>这是整个交接最关键的一个数</strong>：它只差 30°，电流矢量就差不少。"),
    ("1646", "park(0, hold, Δ, &amp;id, &amp;iq)<br>→ (1.0, 1.732)",
     "<strong>核心一行。</strong>把「旧坐标下的 (0, hold)」投影到新坐标。"
     "输入之所以写 <code>(0, hold)</code> 而不是旧的 (id, iq)，是因为 I/f 阶段 d 轴本来就是 0。"
     "算完两个数变了，但<strong>定子里那股电流还是同一股</strong>——这就是「保持连续」的含义。"),
    ("1647", "id_base = *id",
     "记下过渡瞬间产生的 d 轴电流。阶段二要把它按斜坡退到 0，不能一直留着（d 轴电流不产生转矩，只发热）。"),
    ("1649–1651", "target、step",
     "阶段二的目标电流和每拍允许的步长。<code>step = 斜坡率 × 50 µs</code>，保证电流是爬上去而不是跳上去。"),
    ("1653", "id = sl_id_ref(...)",
     "d 轴按规划退出。"),
    ("1654–1655", "iq += clamp(target − iq, ±step)",
     "q 轴也走斜坡。夹在 ±step 之内就是「限速」，一步最多挪这么多。"),
    ("1658", "FOC.Iq_set = iq",
     "发布给电流环，下一拍就按这个值出力。"),
    ("1659–1664", "把 PI 的起点设成当前值",
     "<strong>这一段是防阶跃的关键。</strong>速度给定、速度环积分、电流给定都从「此刻已经施加的量」起步，"
     "所以切模式的那一拍，PI 的输出不会突然跳一下。"),
])

CURRENT_NOTE = ('<div class="note"><p>为什么不能「直接换角、dq 数值照旧」？因为 d、q 是两个<strong>跟着坐标转的读数</strong>。'
                '坐标一转 30°，同一个电流在这两个轴上的投影就变了。若数值不改，等于把电流矢量在定子上硬生生转了 30°，'
                '转矩会瞬间跳变，机械上就是「咯噔」一下。第 1646 行做的正是把这个转角补回来。</p></div>\n')

PUBLISH = table([
    ("751", "ctrl_error = 观测角 − 控制角",
     "注意比的是<strong>控制角</strong>。接管之后控制角就等于 <code>nfo_phase</code> 本身，所以这个差值恒为 0。"),
    ("753–756", "四行注释",
     "<strong>这段注释是整篇文档里最值钱的一段。</strong>早期一直显示 0.014 rad（0.8°），看起来准得离谱，"
     "实际上是自己跟自己比——完全没有对照。只有拿编码器当真值，才看得出观测器的真实误差。"),
    ("757–759", "发布 phase / vel / flux",
     "三个量直接搬运，不做任何处理。上位机看到的就是观测器的原始输出。"),
    ("760–766", "每 100 拍算一次",
     "<code>atan2</code> 和编码器比较都贵，降到 200 Hz（每 5 ms 一次）足够看趋势。"),
    ("762–763", "nfo_phase_error = 观测角 − 编码器角",
     "<strong>这才是真正的误差。</strong>波形上看到这条线抖动多大，就是观测器实际有多准。"),
    ("764–765", "flux_phase = atan2(sine, cosine)",
     "直接从磁链读出的角度，<strong>不经过 PLL</strong>。把它和 <code>nfo_phase</code> 放在一起看，"
     "两者之差就是 PLL 平滑掉的抖动，一眼能看出 PLL 干了多少活。"),
    ("768–772", "valid 的四个条件",
     "有步进过、观测器自己 valid、速度够 10 Hz、<strong>并且与控制角一致</strong>。"
     "最后一条是「接管门限」用的语义：只有估算角和控制角对得上，才允许把控制权交出去。"),
])

PUBLISH_NOTE = ('<div class="note"><p>读波形时的顺序建议：<strong>先看编码器轴速确认轴在转，再看 <code>nfo_phase_error</code> 判断估算准不准，'
                '最后才看 <code>nfo_valid</code> 和状态码</strong>。反过来看容易被「状态到了 4」骗过去——'
                '那只是程序进了这个分支，不代表转子真的被带起来了。</p></div>\n')

PATCHES = [
    {"section": "lesson-handoff", "anchor": "if (nfo_valid &amp;&amp; isfinite(nfo_phase) &amp;&amp;", "html": HANDOVER},
    {"section": "lesson-handoff", "anchor": "static void foc_if_handover_current(float *id, float *iq)", "html": CURRENT + CURRENT_NOTE},
    {"section": "lesson-wave", "anchor": "static void foc_nfo_publish(float phase, float phase_vel)", "html": PUBLISH + PUBLISH_NOTE},
]
