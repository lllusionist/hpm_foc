#!/usr/bin/env python3
"""把 FOC_非线性磁链观测器_公式与代码精读.html 的两套章节编号统一。

改动内容：
  1. 入门层：无编号插入节补成 02，原 02-11 整体后移为 03-12
  2. 入门层子节：3.x -> 4.x，7.x -> 8.x，8.x -> 9.x
  3. 进阶层：01-10 改为 A01-A10，子节 x.y 改为 Ax.y
  4. 入门目录 nav、进阶导航 appendix-links 同步
  5. 正文 8 处交叉引用同步（"进阶第 03 节" -> "A03 节" 等）

用法：python tools/reflow_nfo_doc.py [--dry-run]
"""
import sys
from pathlib import Path

DOC = Path(__file__).resolve().parents[2] / "docs" / "FOC_非线性磁链观测器_公式与代码精读.html"

LESSON_H2 = [
    ("02", "为什么先测电流，再把三相换成两轴", "03"),
    ("03", "为什么电流目标最后要变成 PWM 脉冲", "04"),
    ("04", "已经算过电压，为什么还要从 PWM 反推一次", "05"),
    ("05", "为什么测完电流要找回上一段电压", "06"),
    ("06", "为什么切换电压来源时要逐拍混合", "07"),
    ("07", "接上采样链，再完整算一拍 NFO", "08"),
    ("08", "已经知道磁链方向，为什么还要 PLL", "09"),
    ("09", "为什么直启要确认转子真的动了", "10"),
    ("10", "为什么 I/f 交给 NFO 时不能直接换角", "11"),
    ("11", "为什么读波形先看电机有没有真的转", "12"),
]

LESSON_H3 = [
    ("3", "4", "1　为什么要换一套跟着转子走的坐标"),
    ("3", "4", "2　为什么把伏特换成无单位的比例"),
    ("3", "4", "3　PWM 已经留了死区，为什么还要补偿"),
    ("7", "8", "1　为什么先减掉一小项电压偏置"),
    ("7", "8", "2　为什么要给磁链长度一个校正"),
    ("7", "8", "3　为什么把新旧两次变化率一起用于更新"),
    ("8", "9", "1　先看当前角度需要往哪边追"),
    ("8", "9", "2　先改速度，再用速度让角度向前走"),
    ("8", "9", "3　算出了数字，为什么还需要判断它能不能用"),
]

ADV_H2 = [
    ("01", "先找到观测器在控制链里的位置"),
    ("02", "观测器输入是怎样得到的"),
    ("03", "从电机电压方程推到非线性观测器"),
    ("04", "初始化、离散积分和 PLL"),
    ("05", "完整手算一拍"),
    ("06", "直启怎样确认磁链真的在转"),
    ("07", "三条启动路径怎样进入同一个 NFO 电流环"),
    ("08", "坐标系交接与 NFO 电流、速度模式"),
    ("09", "怎么把状态和实机波形对上"),
    ("10", "源码与参考"),
]

ADV_H3 = [
    ("2.1", "为什么读到 ADC 就要先减零点"),
    ("2.2", "为什么用比较值重建电压，还要单独算死区"),
    ("2.3", "怎么把电压和电流对上，再送进观测器"),
    ("3.1", "为什么减去 L·i 能拿到角度"),
    ("3.2", "把磁链幅值误差反馈到导数"),
    ("4.1", "初始化用种子把 L·i 和 λ 放回状态"),
    ("4.2", "为什么积分时需要新旧两次变化率"),
    ("4.3", "PLL 从正弦差算电角速度"),
    ("5.1", "三相电流换算（foc.c 与 util.c）"),
    ("5.2", "经时间配对的占空比重建和电压去偏（foc.c）"),
    ("5.3", "若这一笔是 nfo_init 的输入（示例种子角 0.5 rad）"),
    ("5.4", "正式 nfo_step：先算径向项，再对导数积分"),
    ("5.5", "从积分后的状态分离转子磁链"),
    ("5.6", "PLL 鉴相、速度更新、角度与内部有效性"),
    ("5.7", "同拍 Park 反馈示例（回调用 0.5 rad 作为传入控制角）"),
    ("6.1", "从相邻两拍直接算永磁体磁链增量"),
    ("6.2", "窗口差分与两道一致性比较"),
    ("7.1", "预定位及直启的时间窗"),
    ("7.2", "助启动为什么从已给的电流起步"),
    ("7.3", "为什么看速度差来决定接管"),
    ("8.1", "把同一个定子电流投影到两套坐标"),
    ("8.2", "为什么角度和速度要分开平滑"),
    ("8.3", "为什么调速度最终也要算电流"),
    ("8.4", "为什么运行中反转在零速附近要单独处理"),
]

NAV = [
    ('<a href="#lesson-nfo">先看 NFO 本体</a>', '<a href="#lesson-nfo">02 先看 NFO 本体</a>'),
    ('<a href="#lesson-current">02 从 ADC 到电流</a>', '<a href="#lesson-current">03 从 ADC 到电流</a>'),
    ('<a href="#lesson-duty">03 PWM 与死区补偿</a>', '<a href="#lesson-duty">04 PWM 与死区补偿</a>'),
    ('<a href="#lesson-reconstruct">04 从 PWM 重建电压</a>', '<a href="#lesson-reconstruct">05 从 PWM 重建电压</a>'),
    ('<a href="#lesson-timing">05 电压缓存的顺序</a>', '<a href="#lesson-timing">06 电压缓存的顺序</a>'),
    ('<a href="#lesson-blend">06 两路电压怎样混合</a>', '<a href="#lesson-blend">07 两路电压怎样混合</a>'),
    ('<a href="#lesson-flux">07 接上采样链，完整算一拍 NFO</a>', '<a href="#lesson-flux">08 接上采样链，完整算一拍 NFO</a>'),
    ('<a href="#lesson-pll">08 PLL 怎样跟踪方向</a>', '<a href="#lesson-pll">09 PLL 怎样跟踪方向</a>'),
    ('<a href="#lesson-startup">09 怎样确认已经起转</a>', '<a href="#lesson-startup">10 怎样确认已经起转</a>'),
    ('<a href="#lesson-handoff">10 I/f 怎样交给 NFO</a>', '<a href="#lesson-handoff">11 I/f 怎样交给 NFO</a>'),
    ('<a href="#lesson-wave">11 读上位机波形</a>', '<a href="#lesson-wave">12 读上位机波形</a>'),
]

APPENDIX = [
    ('<a href="#map">01 数据流与变量</a>', '<a href="#map">A01 数据流与变量</a>'),
    ('<a href="#sampling">02 电流与电压输入</a>', '<a href="#sampling">A02 电流与电压输入</a>'),
    ('<a href="#model">03 电机方程与径向校正</a>', '<a href="#model">A03 电机方程与径向校正</a>'),
    ('<a href="#discrete">04 初始化、梯形积分与 PLL</a>', '<a href="#discrete">A04 初始化、梯形积分与 PLL</a>'),
    ('<a href="#example">05 一拍从 ADC 算到底</a>', '<a href="#example">A05 一拍从 ADC 算到底</a>'),
    ('<a href="#motion">06 直启的转动证据</a>', '<a href="#motion">A06 直启的转动证据</a>'),
    ('<a href="#state">07 三条启动路径与判据</a>', '<a href="#state">A07 三条启动路径与判据</a>'),
    ('<a href="#handoff">08 接管计算与两个外层模式</a>', '<a href="#handoff">A08 接管计算与两个外层模式</a>'),
    ('<a href="#wave">09 读实机波形</a>', '<a href="#wave">A09 读实机波形</a>'),
    ('<a href="#sources">10 源码与参考</a>', '<a href="#sources">A10 源码与参考</a>'),
]

REFS = [
    ("进阶第 03 节推导这个衰减率", "A03 节推导这个衰减率"),
    ("进阶第 03 节从长度误差推导这个增益", "A03 节从长度误差推导这个增益"),
    ("进阶第 04 节给出这两个系数的来历", "A04 节给出这两个系数的来历"),
    ("进阶第 06 节的转动确认", "A06 节的转动确认"),
    ("接下来第 03 节讲这两种量怎样参与磁链估算", "接下来 A03 节讲这两种量怎样参与磁链估算"),
    ("依第 03 节的磁链拆分", "依 A03 节的磁链拆分"),
    ("第 03 节有 z = x − L·i", "A03 节有 z = x − L·i"),
    ("再回到第 02 节的电压重建链", "再回到 A02 节的电压重建链"),
]


def build_pairs():
    pairs = [
        (">先看 NFO 本体怎样从电压、电流估出转子方向</h2>",
         ">02　先看 NFO 本体怎样从电压、电流估出转子方向</h2>"),
    ]
    for old, txt, new in LESSON_H2:
        pairs.append((f"{old}　{txt}", f"{new}　{txt}"))
    for old, new, rest in LESSON_H3:
        pairs.append((f"{old}.{rest}", f"{new}.{rest}"))
    for num, txt in ADV_H2:
        pairs.append((f"{num}　{txt}", f"A{num}　{txt}"))
    for num, txt in ADV_H3:
        pairs.append((f"{num}　{txt}", f"A{num}　{txt}"))
    pairs.extend(NAV)
    pairs.extend(APPENDIX)
    pairs.extend(REFS)

    # 两处导语：说明入门层"先给结论"的读法，以及进阶层的 A 编号规则
    pairs.append((
        ">02　先看 NFO 本体怎样从电压、电流估出转子方向</h2>",
        ">02　先看 NFO 本体怎样从电压、电流估出转子方向</h2>\n"
        "<p><strong>读法提示</strong>　本节先给结论：磁链怎样从两个数变成转子方向，"
        "暂不追问电压和电流从哪里来。它们的来源在第 03–07 节补齐，第 08 节再把整条链完整走一遍。"
        "只想先建立概念的话，读完本节可以直接跳到第 09 节的 PLL。</p>",
    ))
    pairs.append((
        "后面回到启动、交接和实测波形。</p>",
        "后面回到启动、交接和实测波形。</p>\n"
        "<p><strong>编号说明</strong>　本部分各节以 A 开头（A01–A10），与上方入门层的 01–12 彼此独立，"
        "不会混读。A05、A06 与入门层第 08、10 节主题相近，前者偏推导，后者偏概念，可以对照看。</p>",
    ))
    pairs.append((
        "前两节把代码串到同一次采样上，第三、四节推导估算，第五节用另一组",
        "前两节把代码串到同一次采样上，A03、A04 推导估算，A05 用另一组",
    ))
    return pairs


def main():
    dry = "--dry-run" in sys.argv
    if not DOC.exists():
        print(f"找不到文件: {DOC}")
        return 1
    text = DOC.read_text(encoding="utf-8")
    pairs = build_pairs()

    # 顺序执行：后面的替换可能依赖前面的结果（如插入导语依赖补好的编号）
    for idx, (old, new) in enumerate(pairs, 1):
        count = text.count(old)
        if count != 1:
            print(f"中止：第 {idx} 组片段命中 {count} 次（应为 1，文件可能已改过）")
            print(f"  {old[:60]}")
            return 1
        text = text.replace(old, new)

    if dry:
        print(f"dry-run: {len(pairs)} 组替换校验通过，未写入")
        return 0

    DOC.write_text(text, encoding="utf-8")
    print(f"完成：{len(pairs)} 组替换，已写入 {DOC.name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
