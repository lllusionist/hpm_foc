# -*- coding: utf-8 -*-
"""第 8 批：进阶部分的导读，以及进阶各节里原先没有逐行解释的代码块。"""

T_HEAD = ('<h4>逐行读法</h4>\n<div class="tablebox"><table class="steps">\n'
          '<thead><tr><th>行</th><th>这一行算出的量</th>'
          '<th>为什么这样写 / 读出来是什么</th></tr></thead>\n<tbody>\n')
T_TAIL = '</tbody></table></div>\n'


def table(rows):
    body = "".join(
        f'<tr><td>{r[0]}</td><td class="expr">{r[1]}</td><td>{r[2]}</td></tr>\n'
        for r in rows)
    return T_HEAD + body + T_TAIL


GUIDE = r"""
<div class="note"><p><strong>这一部分是入门层的「第二遍」。</strong>入门层（00–11）回答「为什么这么做」，
每个结论都配一条手算；这里回答「公式从哪来、源码为什么组织成这样」，用来查细节，不是用来从头读的。</p>
<p>建议的读法是：先把 00–11 读完，手算过至少一拍，再按需要挑这里的某一节。对应关系大致是——
A03 是「先看 NFO 本体」第二步的完整推导，A04 是第三步和 PLL 的离散化细节，
A05 是把第 07 章那一拍拆成七小步逐步展开，A06 是第 09 章转动确认的出处。
编号以 A 开头，避免和入门层的 01–12 混在一起。</p>
<p>入门层的每个代码块都带「逐行读法」表；这一部分挑关键块加了同样的表，与入门层重复的源码块则用链接回指，
不重复贴一遍。A02、A05、A09 三节的开头各有一段说明，告诉你哪些内容该回入门层查。</p></div>
"""

INIT = table([
    ("110–111", "phase_vel 夹到 ±限值",
     "种子速度也可能越界（比如从编码器或上一次残留读来的），先夹再存。"),
    ("112–113", "lock_speed、pll_integral 都设成种子速度",
     "<strong>这两行容易被忽略，但很关键。</strong>积分项若从 0 起步，PLL 会先「忘记」当前转速再重新爬上去，"
     "中间几百毫秒角度都是滞后的。直接从种子速度起步，就没有这段爬升。"),
    ("114–115", "cosine/sine = 种子角的三角函数",
     "初始化时方向是已知的，直接存 cos、sin，后面不需要 <code>atan</code>。"),
    ("116", "flux_magnitude = ψf",
     "第一拍没有任何观测值，先假设「长度就是标定值」。下一拍起才会被真正算出的长度覆盖。"),
    ("118–119", "valid 只看速度",
     "刚初始化时只能检查速度够不够 10 Hz。转动是否真实发生，要靠第 09 章那套窗口判据另判。"),
    ("120", "return true", "返回「初始化成功」，和 <code>valid</code> 不是一回事。"),
])

OBSERVE = table([
    ("1282–1286", "六项合法性检查",
     "没上使能、标定无效、极对/电阻/电感/磁链/限速 任一不合格，就直接返回。"
     "<strong>这一步是「不许用未标定的参数跑观测器」的硬门禁</strong>，比事后修错便宜得多。"),
    ("1287–1293", "全部写 NaN、valid=0",
     "NaN 是<strong>刻意</strong>的：上位机看到 NaN 就知道「这一拍没有有效数据」，"
     "不会把上一拍的旧值当成新值画在曲线上，误判成观测器还在正常输出。"),
    ("1296", "!initialized",
     "第一次进来或刚被重置时才走初始化分支，之后每拍都走 <code>nfo_step</code>。"),
    ("1297–1302", "nfo_init(…, phase, phase_vel, …)",
     "把「当前控制角和当前速度」当种子传进去。最后一个参数 <code>M_2PI × pole_pairs × velocity_limit</code>，"
     "是把机械限速换成<strong>电角速度</strong>上限——这一步忘乘极对数，速度上限就会小 14 倍。"),
    ("1313", "publish 后立刻 return",
     "<strong>初始化这一拍不步进。</strong>它已经把这对电压电流当种子用掉了，再走一次 <code>nfo_step</code> 就重复计了一次。"),
    ("1317", "reversal_active",
     "把「当前是否正在反向过零」告诉观测器，它据此调整径向校正的强弱（见 <code>nfo_step</code> 里的分支）。"),
    ("1319–1325", "步进失败也填 NaN",
     "但 1322 行<strong>保留了 flux_magnitude</strong>：长度是有意义的诊断量，即使这拍无效也该让上位机看到。"),
    ("1328", "nfo_has_step = true",
     "记下「至少成功跑过一步」。valid 的判据要用到它，避免刚启动就把「还没算过」当成「算过且合格」。"),
])

MODEL = table([
    ("261", "gain = ψf² / |ψm|",
     "把归一化的单位矢量还原成「长度 = ψf」的模型磁链。<code>cosine/sine</code> 是除以 ψf 得到的，乘回去正好是标定长度。"),
    ("262–263", "model_flux = gain × (cos, sin)",
     "模型此刻认为的转子磁链矢量：长度恒为 ψf，方向来自观测器。<strong>这就是「应该变成什么样」的预测。</strong>"),
    ("264–267", "首次只记起点",
     "第一个窗口没有前值可比，只把 <code>start_model_flux</code> 存下来当基准，然后直接返回。"),
    ("270", "delta = 本窗累加值",
     "实测侧：这一窗里磁链总共变了多少（由 239–253 行逐拍累加而来）。"),
    ("271–274", "model_delta = 当前模型磁链 − 窗起点",
     "模型侧：同一个窗口内，模型认为应该变了多少。<strong>两边必须是同一段时间</strong>，否则相减没有意义。"),
    ("291–295", "存本窗、重置累加器",
     "滑动窗口的实现：本窗结果转成「上一窗」；累加器清零；起点更新为当前模型磁链。<code>have_previous_delta</code> 置真之后，"
     "下一窗就能做两次相减了。"),
])

ALIGN = table([
    ("392–394", "三个计时器",
     "<code>t_s</code> 是本状态停留时间，<code>ticks_f</code> 是浮点拍数（用于算进度），<code>ticks</code> 是整数拍数。"
     "三个都是为了后续判据方便，分别在不同地方用。"),
    ("396", "角度固定不动",
     "预定位的核心：<strong>角度锁死</strong>，让电流始终指向同一个方向，把转子硬拉到那里。"
     "<code>direct</code> 与助启动用不同的固定角，是为了避免单一方向的死点。"),
    ("397", "elec_vel = 0",
     "角度不动，速度自然为零。这一行让观测器和速度判据都知道「现在是静止的」。"),
    ("398–406", "时间到 → 分岔",
     "直接启动进 SL_NFO（开始试着用观测器）；否则进 <code>sl_enter_if</code> 走强制升频。<strong>两条路从这里分开。</strong>"),
    ("402", "id_base = 预定位电流",
     "把预定位时施加的电流记下来。它不是转矩电流，交接后要按斜坡退掉，否则白发热。"),
])

ENTER_IF = table([
    ("332–336", "state、计时、起始频率、电角速度",
     "进入强制升频：清计时，把频率设成起始值（默认 2 Hz），速度按 <code>2π·f·方向</code> 算出来。"),
    ("342–346", "sl_start_assist 的五个前置条件",
     "必须是直启、还没站稳、当前确实失败或中止、电流与目标有限、斜坡率合法。"
     "<strong>助启动是「补救」，不是「常规路径」</strong>，所以条件收得很紧。"),
    ("348–350", "direct = false、acquired = false",
     "切换身份：从现在起不再是直启，也不再期待观测器直接捕获。"),
    ("351", "assist_iq = 当前 q 电流",
     "<strong>从正在施加的电流起步</strong>，这是避免转矩阶跃的关键一行。"),
    ("356", "sl_enter_if(sl)", "真正跳到强制升频状态。上面那些赋值都是为它做准备。"),
])

IFRAMP = table([
    ("414–419", "电流按斜坡逼近目标",
     "<code>step = 斜坡率 × dt</code>，<code>diff</code> 夹在 ±step 之内。这就是「限速」：一拍最多挪这么多，永远不会突变。"),
    ("421–429", "频率爬升到交接频率",
     "每个周期 <code>if_hz += 升频率 × dt</code>。到达 <code>handover_hz</code>（默认 80 Hz）后进入 SL_HANDOVER，"
     "同时把 <code>vel_diff_ema</code> 置成无效值——让下一阶段重新采样速度差。"),
    ("432", "elec_vel = 2π·f·方向",
     "强制速度由频率决定。<strong>这个速度和真实转子无关</strong>，是软件「假定」的转速，"
     "I/f 起转的全部风险就来自这个假定。"),
])

HOLDIQ = table([
    ("229–230", "助启动时直接返回 assist_iq",
     "助启动有自己的电流斜坡，不走这里的固定值。"),
    ("231–232", "按交接锥度选电流",
     "<code>handover_taper_hz &gt; 0</code> 时用 <code>handover_current_a</code>，否则用 <code>if_current_a</code>。"
     "前者是「接近交接时降下来的电流」，后者是全程恒定的电流。"),
    ("234", "乘方向",
     "<code>if_direction</code> 是 ±1，把幅度变成有符号的 q 轴电流。正反转靠它。"),
    ("243–248", "按状态分支",
     "交接状态直接给保持值；升频状态还要判断是否需要锥度过渡。"
     "<strong>I/f 的全部电流逻辑就集中在这十几行</strong>，比想象中短得多。"),
])

ANGLE_BLEND = table([
    ("605–616", "k = 已过渡拍数 ÷ 总拍数",
     "过渡系数，从 0 线性长到 1。<code>angle_blend_ticks = 0</code> 时 k 直接取 1，表示<strong>立刻换帧</strong>。"),
    ("617–618", "target = nfo_phase − blend_off × (1−k)",
     "目标角 = NFO 角，减去一个随时间衰减的偏置。<code>blend_off</code> 是两个坐标系的固定夹角，"
     "连它一起衰减，才能从旧坐标系平滑滑到新坐标系。"),
    ("620–625", "phase_step_limit",
     "本拍允许的最大角变化。<strong>高速时要先给「正常相位增量」留空间</strong>（<code>|ω|·dt</code>），"
     "限幅只限制额外那次校正，否则高速时限幅会把正常转动也削掉。"),
    ("626–631", "d 夹在 ±limit 后加到旧角",
     "这就是「每拍角增量限幅」。它挡住的是噪声引起的单拍跳变，不是正常转动。"),
    ("633", "elec_vel = nfo_elec_vel",
     "角度平滑过渡的同时，速度<strong>直接</strong>换成 NFO 的估速——速度不需要平滑，角度才需要。"),
])

IDREF = table([
    ("296", "id = id_base",
     "从交接时产生的 d 轴电流起步。这个电流是「换坐标的副产物」，不产生转矩，必须退掉。"),
    ("299–306", "直启时按 q 电流比例释放",
     "<strong>这一段的逻辑是：d 轴电流让位给转矩电流。</strong>q 电流越大，d 电流退得越快；"
     "两者之和受 <code>id</code> 限制，不会因为退出过程反而超限。"),
    ("307", "乘 sl_id_blend",
     "再乘一个时间上的淡出系数，保证最终归零。"),
    ("316–317", "非 NFO 状态返回 1",
     "还在预定位或升频阶段时，d 轴电流保持全额（那就是预定位电流本身）。"),
    ("321–322", "blend 随时间线性降",
     "从 1 降到 0。归零那一刻，预定位电流彻底退出，电机完全由 NFO 的转矩电流驱动。"),
])

TRACK = table([
    ("370", "elec_vel 一阶平滑到 PLL 速度",
     "速度先平滑。<strong>速度不平滑，角度就会被单拍噪声带着抖。</strong>"),
    ("371", "predicted = 上一拍角 + 速度 × dt",
     "先用速度「预测」这一拍角度该到哪。这一步是外推，不含新信息。"),
    ("372", "error = PLL 角 − 预测角",
     "再用新测量去修正预测。<strong>这就是一个简化的卡尔曼结构</strong>：先预测、再校正。"),
    ("373", "correction = α × error",
     "只取误差的一部分，不全部接受——这就是「平滑」的本质，用响应速度换稳定性。"),
    ("375–378", "correction 夹在 ±step",
     "单拍修正量限幅。防止某一拍测量异常时，角度被拉飞。"),
])

SPEED = table([
    ("2016–2019", "取 nfo_phase_vel",
     "正常情况下用 PLL 估速。<strong>起转阶段若判据为 INVALID，直接把速度当 0</strong>——"
     "宁可慢一点，也不要拿不可信的速度去外推角度。"),
    ("2020–2021", "NaN 时回退到旧滤波值",
     "观测器没输出时不能把 NaN 传下去，否则一帧就污染整个滤波器。"),
    ("2022–2023", "一阶逼近",
     "<code>step = (新值 − 旧值) × α</code>，标准的指数平滑。"),
    ("2025–2026", "step 斜率限幅",
     "即使 α 很小，遇到突变也可能一步挪太多，所以再限一次单拍变化量。"),
])

CURLIM = table([
    ("1596", "magnitude² = id² + iq²",
     "电流矢量长度的平方。省一次开方。"),
    ("1598–1603", "超限才缩放",
     "<strong>等比缩放而不是分别限幅</strong>：<code>id</code>、<code>iq</code> 同乘一个 <code>scale</code>，"
     "电流矢量的<em>方向</em>就不变。分别限幅会把方向扭歪，转矩和磁链的比例就乱了。"),
    ("1604", "交给 foc_current",
     "限好幅才进电流环。<strong>限幅必须在 PI 之前</strong>，否则 PI 会把超出的部分积分进去。"),
])

PATCHES = [
    {"section": None, "anchor": '<section id="map">', "where": "before", "html": GUIDE},
    {"section": "discrete", "anchor": "observer-&gt;phase_vel = clamp(seed_phase_vel,", "html": INIT},
    {"section": "discrete", "anchor": "if (!FOC.is_armed || !Config.calib_valid || Config.pole_pairs &lt;= 0 ||", "html": OBSERVE},
    {"section": "motion", "anchor": "gain = observer-&gt;flux_squared / observer-&gt;flux_magnitude;", "html": MODEL},
    {"section": "state", "anchor": "sl-&gt;angle = sl-&gt;direct ? SL_DIRECT_ALIGN_PHASE_RAD : 0.0f;", "html": ALIGN},
    {"section": "state", "anchor": "sl-&gt;if_hz = sl-&gt;cfg.if_start_hz;", "html": ENTER_IF},
    {"section": "state", "anchor": "sl-&gt;assist_iq += fminf(fmaxf(diff, -step), step);", "html": IFRAMP},
    {"section": "state", "anchor": "return sl-&gt;if_direction * current;", "html": HOLDIQ},
    {"section": "handoff", "anchor": "target = wrap_2pi(nfo_phase -", "html": ANGLE_BLEND},
    {"section": "handoff", "anchor": "float id = sl-&gt;id_base;", "html": IDREF},
    {"section": "handoff", "anchor": "*elec_vel += SL_NFO_PHASE_FILTER_ALPHA * (pll_elec_vel - *elec_vel);", "html": TRACK},
    {"section": "handoff", "anchor": "float step = (spd - g_nfo_speed_filt) *", "html": SPEED},
    {"section": "handoff", "anchor": "float magnitude_squared = id * id + iq * iq;", "html": CURLIM},
]
