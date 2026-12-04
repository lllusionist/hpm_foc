# -*- coding: utf-8 -*-
"""第 9 批：给进阶中「与入门层重复」的几节加导读回指，避免读者以为漏了讲解。"""

A02 = r"""
<div class="note"><p><strong>本节和入门层第 03–07 章讲的是同一条输入链</strong>，代码块也取自同一批源码。
不重复贴逐行读法表，直接回查即可：</p>
<ul>
<li>电流零点与 <code>FOC_CURRENT_SCALE</code> → 第 03 章「先把没有电流时的读数减掉」</li>
<li><code>clarke_transform</code> → 第 03 章「再记录固定横轴和纵轴上的分量」</li>
<li>死区补偿 <code>dt_comp</code> 与 <code>dtc_a -= …</code> → 第 04 章 3.3 节</li>
<li>用比较值重建 αβ 电压 → 第 05 章</li>
<li>两路电压混合与实测电压换算 → 第 07 章</li>
<li>电压偏置学习 <code>dc_gain</code> → 第 08 章 7.1 节</li>
</ul>
<p>本节多出来的部分，是<strong>时间配对</strong>与<strong>去偏置的完整算法</strong>——这两块入门层只给了结论，这里给出全部条件判断。</p></div>
"""

A05 = r"""
<div class="note"><p><strong>本节是把第 08 章那一拍拆成七小步，逐步展开。</strong>每个小节的代码块与入门层是同一段源码，
逐行解释见对应章节；这里补的是<em>中间每一步的中间值</em>，方便你拿计算器一格一格核对。</p>
<p>读法建议：手边放一张纸，从 5.1 开始按顺序把每个数抄一遍。抄到 5.6 时，你应该能不看正文就把 PLL 那一拍的
<code>error</code>、<code>integral</code>、<code>phase_vel</code>、<code>phase</code> 四个数算出来——能做到这一步，
这套观测器就算读通了。</p></div>
"""

A09 = r"""
<div class="note"><p><strong>本节讲的是「怎么确认观测器对不对」，比读代码更重要。</strong>
上位机上那些量各是什么、该按什么顺序看，入门层第 12 章给了速查表；这里补的是每个字段在源码里怎么来的。</p>
<p>其中 <code>foc_nfo_publish</code> 的逐行解释在第 12 章，本节不再重复。这里新增的是三类判据：
磁链是否可用、数值是否有效、失锁后怎样惯性外推——它们决定了波形上那些「跳一下又回来」到底是故障还是正常。</p></div>
"""

PATCHES = [
    {"section": None, "anchor": "<h2>A02　观测器输入是怎样得到的</h2>", "where": "raw", "html": A02},
    {"section": None, "anchor": "<h2>A05　完整手算一拍</h2>", "where": "raw", "html": A05},
    {"section": None, "anchor": "<h2>A09　怎么把状态和实机波形对上</h2>", "where": "raw", "html": A09},
]
