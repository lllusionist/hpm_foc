# -*- coding: utf-8 -*-
"""第 1 批：新增「读前须知」一节，并在目录里挂上入口。"""

NAV = r"""
<a href="#primer">00 读前须知</a>"""

PRIMER = r"""
<section id="primer">
<h2>00　读前须知　符号、单位、三个坐标系</h2>
<p>本章不涉及代码，只把后面反复出现的十几个符号、两套坐标和四个常数一次交代清楚。读完这一章，后面任何一段代码里出现 <code>i_alpha</code>、<code>flux_alpha</code> 或 <code>phase</code>，都能立刻对上它的物理含义。已经熟悉 FOC 的读者可以直接跳到第 01 章。</p>

<h3>一句话的物理模型</h3>
<p>电机里只有两样东西：固定在壳上的三个绕组（A、B、C，空间上互差 120°），和轴上转动的永磁体。给绕组通电，它们造出一个磁场，这个磁场拽着永磁体转。控制器手里也只有两样工具：<strong>能改的是电压</strong>（通过 PWM 的占空比），<strong>能看的是电流</strong>（通过 ADC 采样）。</p>
<p>所以整份代码要回答的其实只有一个问题：<strong>磁铁现在指在哪，我该给它加什么电压。</strong> 前半个问题由 NFO 回答，后半个由电流环回答。本文只讲前半个。</p>

<h3>符号表：代码里的变量名对应哪个物理量</h3>
<p>表里的「代码里的名字」就是后面代码块里真正出现的标识符。看到不认识的名字，先回这张表查。</p>
<div class="tablebox"><table>
<thead><tr><th>符号</th><th>读作</th><th>物理含义</th><th>单位</th><th>代码里的名字</th></tr></thead>
<tbody>
<tr><td><code>u<sub>α</sub></code> <code>u<sub>β</sub></code></td><td>阿尔法、贝塔轴电压</td><td>真正加在三相绕组上的电压，已折算到相电压口径</td><td>V</td><td><code>voltage_alpha</code> <code>obs_va</code></td></tr>
<tr><td><code>i<sub>α</sub></code> <code>i<sub>β</sub></code></td><td>阿尔法、贝塔轴电流</td><td>同一时刻流进绕组的电流，同样折成两个轴</td><td>A</td><td><code>current_alpha</code></td></tr>
<tr><td><code>R</code></td><td>相电阻</td><td>绕组铜阻，电流流过它必然掉一部分电压</td><td>Ω</td><td><code>resistance</code></td></tr>
<tr><td><code>L</code></td><td>相电感</td><td>绕组自己造磁链的能力，电流乘它就是它造出的磁链</td><td>H</td><td><code>inductance</code></td></tr>
<tr><td><code>ψf</code></td><td>永磁磁链幅值（也叫 λ）</td><td>磁铁在绕组里能交链的最大磁通量（已乘匝数）</td><td>Wb</td><td><code>flux_linkage</code></td></tr>
<tr><td><code>ψs</code></td><td>定子磁链</td><td>绕组里实际交链的总磁链，等于 <code>ψf + L·i</code></td><td>Wb</td><td><code>flux_alpha</code> <code>flux_beta</code></td></tr>
<tr><td><code>ψm</code></td><td>转子磁链</td><td><code>ψs − L·i</code>，只由磁铁产生的部分，方向就是磁铁方向</td><td>Wb</td><td><code>magnet_flux_alpha</code></td></tr>
<tr><td><code>θ</code></td><td>电角度</td><td>磁铁 N 极相对 A 相轴线的夹角</td><td>rad</td><td><code>phase</code></td></tr>
<tr><td><code>ω<sub>e</sub></code></td><td>电角速度</td><td><code>θ</code> 每秒变化多少弧度</td><td>rad/s</td><td><code>phase_vel</code></td></tr>
<tr><td><code>p</code></td><td>极对数</td><td>一对 N/S 算一对；本机 <code>14</code>。机械角乘 <code>p</code> 才是电角度</td><td>—</td><td><code>pole_pairs</code></td></tr>
<tr><td><code>T</code></td><td>一拍</td><td>一次 PWM 周期的长度，本工程 <code>50 µs</code></td><td>s</td><td><code>period</code></td></tr>
<tr><td><code>D</code></td><td>占空比</td><td>一拍里上桥导通时间所占比例，<code>0~1</code></td><td>—</td><td><code>duty</code> / 比较值</td></tr>
<tr><td><code>V<sub>bus</sub></code></td><td>母线电压</td><td>逆变器直流侧电压，占空比乘它就是平均相电压</td><td>V</td><td><code>vbus</code></td></tr>
</tbody></table></div>
<div class="note"><p><strong>单位只有三种关系要记牢。</strong> 磁链 <code>Wb = V·s</code>，也就是「电压乘时间」；本文算例为了好读，常把磁链写成 <code>µWb</code>（<code>1 µWb = 10⁻⁶ Wb</code>），代入代码前要乘回 <code>10⁻⁶</code>。电角度一律用 <code>rad</code>，<code>360° = 2π rad</code>。</p></div>

<h3>三个坐标系：同一支箭，换一套轴来读</h3>
<p>磁链、电流、电压都是<strong>有方向的量</strong>。要把一个有方向的量写成数字，必须先选定一组参考轴。整套 FOC 其实就在三组轴之间来回换。</p>
<div class="tablebox"><table>
<thead><tr><th>坐标系</th><th>轴怎么摆</th><th>写出来是什么样</th><th>谁在用</th></tr></thead>
<tbody>
<tr><td><code>abc</code></td><td>三根轴分别对准 A、B、C 三个绕组的轴线，互差 120°</td><td>三个数 <code>ia ib ic</code>，三者之和恒为 0，所以只有两个自由度</td><td>ADC 采样的原始结果</td></tr>
<tr><td><code>αβ</code></td><td>α 轴贴在 A 相轴线上，β 轴超前 90°。<strong>轴固定不动</strong></td><td>两个数，转子转起来时它们按正弦来回摆</td><td>NFO 全程都在这里算</td></tr>
<tr><td><code>dq</code></td><td>d 轴对准磁铁 N 极，q 轴超前 90°。<strong>轴跟着转子转</strong></td><td>两个数，稳态下是常数</td><td>电流环 PI、速度环</td></tr>
</tbody></table></div>
<p>为什么要分两套？因为两个任务的需求正好相反。<strong>NFO 在 αβ 里算</strong>：磁链圆的圆心固定在原点，圆的形状不随坐标系变，观测器只有在这种「不转的轴」上才能积分出稳定的轨迹。<strong>电流环在 dq 里算</strong>：PI 控制器对直流量的增益是无穷大，能把误差压到零；对 700 Hz 的交流量则永远追不上。所以信号必须先转成 dq 的直流量，再去喂 PI。</p>
<p>两套坐标之间只差一个旋转角，这就是后面反复出现的 <strong>Park 变换</strong>，一行 <code>cos</code>、一行 <code>sin</code> 就能完成。<strong>Clarke 变换</strong>则是把 <code>abc</code> 的三个数压成 <code>αβ</code> 的两个数。</p>

<h3>这台电机的四个常数</h3>
<div class="tablebox"><table class="steps">
<thead><tr><th>量</th><th>数值</th><th>它是怎么算出来的 / 为什么重要</th></tr></thead>
<tbody>
<tr><td>PWM 频率</td><td class="expr">20 kHz</td><td>一拍 <code>T = 1/20000 = 50 µs</code>。本文所有「每拍前进多少」都基于这个数</td></tr>
<tr><td>极对数</td><td class="expr">14</td><td>轴机械转 1 圈，电角度转 14 圈：<code>θe = 14·θm</code></td></tr>
<tr><td>3000 rpm 时的电频率</td><td class="expr">700 Hz</td><td><code>3000/60 × 14</code>。此时一个电周期只有 <code>28.6</code> 拍，每拍 12.6° 电角——这是观测器离散误差的主要来源</td></tr>
<tr><td>永磁磁链 ψf</td><td class="expr">≈ 650 µWb</td><td>由标定程序测出，写进 <code>Config.flux_linkage</code>。它是磁链圆的半径，后面所有算例都用这个值</td></tr>
</tbody></table></div>

<h3>怎么读本文的代码块</h3>
<ol class="plain-step">
<li><strong>先看代码块左上角的路径和行号。</strong> 那是仓库里的真实文件和真实行号，可以直接打开源码对照，不必相信本文的转述。</li>
<li><strong>再看代码块下面的「逐行读法」表。</strong> 第一列是行号，第二列是这一行算出的量，第三列是<em>为什么这样写</em>、以及算完得到了什么。看不懂某一行时，先在这张表里找它的行号。</li>
<li><strong>表里的数字来自同一条算例。</strong> 从第 07 章起，全篇用的是同一组电压、电流和标定值，前后可以互相验证。自己手算一遍，比读十遍更快。</li>
</ol>
<div class="note"><p><strong>读代码时只要盯住三件事：</strong>①这一行的输入是哪个物理量；②它改变了哪个状态变量；③两边的单位对不对得上（V 只能加 V，Wb 只能和 Wb 比）。三件事都对上，这行代码就懂了。</p></div>
</section>
"""

PATCHES = [
    {"section": None,
     "anchor": '<a href="#lesson-start">01 电机为什么需要角度</a>',
     "where": "before",
     "html": NAV},
    {"section": None,
     "anchor": '<section id="lesson-start">',
     "where": "before",
     "html": PRIMER},
]
