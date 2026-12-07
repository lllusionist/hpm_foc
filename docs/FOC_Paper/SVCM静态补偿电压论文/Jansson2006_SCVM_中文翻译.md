# 无凸极永磁同步电机无传感器驱动系统的起动同步与稳定反转

> **Synchronization at Startup and Stable Rotation Reversal of Sensorless Nonsalient PMSM Drives**
>
> Magnus Jansson, Lennart Harnefors（IEEE 会员）, Oskar Wallmark（IEEE 学生会员）, Mats Leksell（IEEE 会员）
>
> IEEE Transactions on Industrial Electronics, Vol. 53, No. 2, April 2006, pp. 379–387
> DOI: 10.1109/TIE.2006.870731
>
> 中文翻译说明：本文为逐段全译，保留原文章节结构、公式编号、图表编号与参考文献序号。公式以 LaTeX 表达。极性/符号约定与原文一致：`˜` 表示参数误差，`^` 表示估计值，`⋆` 表示稳态值。

---

## 摘要

本文将熟知的"电压模型"的一种变体应用于**非凸极永磁同步电机（PMSM）**无传感器控制中的转子位置估计，重点放在低速运行。研究表明：无论初始转子位置如何，都能实现**有保证的同步**以及**稳定的旋转反转**，且两种情况均在带载条件下成立。稳定的反转是通过使估计器对定子电阻不敏感来实现的。文中还表明：只要模型定子电感取值偏低（低估），在约 0.1 pu 以上的转速，闭环速度动态特性就与带传感器系统相近。实验结果支持了上述理论。

**关键词**：永磁同步电机（PMSM）、位置估计、无传感器控制、稳定性分析。

---

## I. 引言

**凸极**永磁同步电机（转子采用内置式或嵌入式磁钢）可利用信号注入法 [1]、[2] 来估计转子位置。信号注入法在所有转速下都能给出准确的转子位置估计。近期的改进使得注入法也可用于凸极率很小的电机（为简化起见，本文称之为**非凸极电机**），即表贴式磁钢的 PMSM [3]、[4]。然而，为抑制阻抗分布非正弦、逆变器非线性效应等问题，似乎需要相当复杂的算法。信号注入的另一个缺点是多多少少会带来额外损耗与转矩脉动。

基于反电动势（EMF）的位置估计方法（即所谓反电势法¹）通常在额定转速与高速下性能良好。但由于反电势正比于转速，任何基于反电势的无传感器方案在零速时都会"失明"。此时无法保证估计的转子位置收敛到真实位置。结果是，低速下常出现三种失稳现象：

1. **初始转向错误**：由于转子位置未知，统计上有 50% 的起动电机会先"倒转"。这无法避免，但"倒转"应尽快翻转过来。
2. **同步失败、低速锁死**：起动时估计位置可能不收敛到真实位置，导致锁死在某个低转速（且符号错误）。反转时也可能发生。
3. **极限环**：在旋转即将反转时，可能出现围绕某低速的持续振荡。这主要是带载反转时的问题。

从静止可靠起动与同步，可以通过适当的电流与频率控制、无需任何转子位置反馈来实现：逐步提高定子频率，直到足够高、可以安全切入位置估计器，例如文献 [5]。但该方法要求起动过程中负载转矩较低。

能在带载情况下给出可靠起动与反转的闭环无传感器方案报道较少。文献 [6] 指出，对 [7] 的算法而言同步并无保证，但经过修改后可以保证。[8] 在扩展卡尔曼滤波类算法中加入了防止反转的措施。[9]、[10] 的算法经实验证明具有保证同步的能力，但未给出严格证明。

本文在第 II 节铺垫之后，第 III 节分析并进一步发展了 [11]、[12] 中提出并验证的位置估计器的低速特性。该估计器是熟知的"电压模型"的一种变体。本文的贡献在于**防止上述低速失稳现象**：

1. 相比 [11]，以更严格的方式——分析与多次仿真相结合——确立了**保证起动同步**（即使先经历短暂的瞬时"倒转"）的结论；在此过程中导出了估计器增益参数的选择建议。
2. 低速下定子电阻的精确估计通常对良好性能至关重要。本文通过使用 `id ≠ 0`（但保持 |id| 相对较小，`|id| ≤ |iq|/2`）消除了对定子电阻的敏感性，从而使**带载反转**成为可能。

此外，第 III 节从解析上论证了模型定子电感低估时闭环速度控制的良好动态；第 IV 节给出验证该理论的实验结果。

如附录 C 所见，所提估计器在数字信号处理器（DSP）上实现相当简单——事实上比上述电流/频率控制起动法更简单。虽然本文考察的是一个具体的估计器，但分析方法是通用的，应同样适用于其他候选估计器。

---

¹ 不要与无刷直流电机无传感器控制中的反电势**检测法**（back-EMF-sensing）混淆。

---

## II. 模型与估计器

在同步（dq）坐标系中，非凸极 PMSM 的动态电气模型由 [11] 给出：

$$
\mathbf{v}_s = L_s \underbrace{\frac{d\mathbf{i}_s}{dt}}_{\approx\,0} + (R_s + j\omega_1 L_s)\,\mathbf{i}_s + j\omega_r \psi_m e^{j\tilde{\theta}} \tag{1}
$$

其中 `v_s = v_d + j v_q` 为施加的定子电压矢量，`i_s = i_d + j i_q` 为定子电流矢量，`ψ_m` 为永磁磁链模值，`L_s` 为定子电感（假设为常数，即不随转子位置变化），`R_s` 为定子电阻。与 [11] 相同，假设存在快速而精确的闭环电流控制，使得 `i_s = i_s^ref = i_d^ref + j i_q^ref`（上标 "ref" 表示电流控制器的给定值）。由于位置估计器的动态更慢，从估计器的时间尺度看，式 (1) 中的 `L_s(d i_s/dt)` 项可以忽略（如式 (1) 所标注）。

注意：这里的 dq 坐标系是控制系统"看到"的坐标系，它相对静止（αβ）坐标系旋转了估计转子位置 `θ̂`。该 dq 坐标系一般并不与电机真实坐标系重合——后者由真实转子位置 `θ` 定向。因此反电势项 `jω_r ψ_m e^{jθ̃}` 中出现了变换因子 `e^{jθ̃}`，其中 `θ̃ = θ − θ̂`。于是电磁转矩正比于 `Re{i_s e^{jθ̃}} = i_q cos θ̃ − i_d sin θ̃`，当 `θ̃ = 0` 时退化为理想的 `i_q`。最后，`ω_r = θ̇`、`ω_1 = θ̂̇`，因此

$$
\dot{\tilde{\theta}} = \omega_r - \omega_1 \tag{2}
$$

反电势中同时包含转速与位置误差信息，但二者并不相互独立 [11]。从式 (1) 中减去电阻与电感压降，即可得到反电势的估计：

$$
\mathbf{e} = \mathbf{v}_s - (\hat{R}_s + j\omega_1 \hat{L}_s)\,\mathbf{i}_s^{ref} \tag{3}
$$

或者写成分量形式（令 `e = e_d + j e_q`）：

$$
e_d = v_d - \hat{R}_s i_d^{ref} + \omega_1 \hat{L}_s i_q^{ref} \tag{4}
$$

$$
e_q = v_q - \hat{R}_s i_q^{ref} - \omega_1 \hat{L}_s i_d^{ref} \tag{5}
$$

其中 `R̂_s`、`L̂_s` 分别为模型定子电阻与模型定子电感。

采用 [11] 中的**静态补偿电压模型**作为位置估计器：

$$
\begin{aligned}
\dot{\omega}_1 &= \alpha\left(\frac{e_q - \lambda_s e_d}{\hat{\psi}_m} - \omega_1\right) \\
\dot{\hat{\theta}} &= \omega_1
\end{aligned} \tag{6}
$$

其中 `ψ̂_m` 是永磁磁链模值的静态估计值（取 1 pu），`λ_s = λ sgn(ω_1)`，`sgn(·)` 为符号函数。正增益 `λ` 与 `α`（后者是嵌入了 ω1 选择环节的低通滤波器带宽）将在下一节选取。无传感器矢量控制系统的框图如图 1 所示。注意，估计器可以利用电流控制器的输出电压矢量——该矢量经 αβ 变换后作为逆变器脉宽调制器的给定，从而**避免了定子电压测量**。附录 C 给出了一个 C 语言实现示例。

![图1 无传感器矢量控制系统框图](figures/fig1.png)

> **图 1**：无传感器矢量控制系统，其中 "CC" 为电流控制器，`λ_s = λ sgn(ω_1)`，`α = α_0 + 2λ|ω_1|`。

---

## III. 分析

本节分析估计器的特性，目标是避免引言中讨论的失稳现象。在此过程中，得到估计器增益参数以及模型电机参数的有用选择规则。为便于分析动态以及错误的模型参数所带来的影响，将式 (1) 右端的实部与虚部代入式 (4)、(5) 中的 `v_d`、`v_q`：

$$
e_d = \underbrace{\tilde{R}_s i_d - \omega_1 \tilde{L}_s i_q}_{\tilde{e}_d} - \omega_r \psi_m \sin\tilde{\theta} \tag{7}
$$

$$
e_q = \underbrace{\tilde{R}_s i_q + \omega_1 \tilde{L}_s i_d}_{\tilde{e}_q} + \omega_r \psi_m \cos\tilde{\theta} \tag{8}
$$

其中 `R̃_s = R_s − R̂_s`、`L̃_s = L_s − L̂_s`。将式 (7)、(8) 代入式 (6)，得到

$$
\dot{\omega}_1 = \alpha\left(\frac{\tilde{e}_q + \omega_r \psi_m \cos\tilde{\theta} - \lambda_s(\tilde{e}_d - \omega_r \psi_m \sin\tilde{\theta})}{\hat{\psi}_m} - \omega_1\right) \tag{9}
$$

这个基本关系——包含了对无传感器控制系统动态与稳态性能至关重要的所有参数——与位置误差动态式 (2) 一起，构成接下来要分析的二阶非线性系统。

### A. 同步运行时的增益参数选择

暂且假设 `ẽ_d = ẽ_q = 0`、`ψ̂_m = ψ_m`，且 `θ̃` 很小，使得 `cos θ̃ ≈ 1`、`sin θ̃ ≈ θ̃`。于是式 (9) 简化为

$$
\dot{\omega}_1 = \alpha(\omega_r - \omega_1 + \lambda_s \omega_r \tilde{\theta}) \tag{10}
$$

因此只要 `λ_s ω_r > 0`，转速误差 `ω_r − ω_1` 与位置误差 `θ̃ = θ − θ̂` 都会得到正反馈。假设转子转速缓慢变化（`ω̇_r ≈ 0`），引入 `ω̃ = ω_r − ω_1`（假设很小），式 (10) 与式 (2) 一起构成如下线性化二阶系统：

$$
\dot{\tilde{\omega}} = -\alpha\tilde{\omega} - \alpha\lambda|\omega_1|\tilde{\theta} \tag{11}
$$

$$
\dot{\tilde{\theta}} = \tilde{\omega} \tag{12}
$$

在微分算子 `p = d/dt` 下，其特征多项式为 `p² + αp + αλ|ω_1|`。设根为复数，则该多项式的根——即线性化系统的极点——为

$$
p = -\frac{\alpha}{2} \pm j\sqrt{\alpha\lambda|\omega_1| - \left(\frac{\alpha}{2}\right)^2} \tag{13}
$$

为使系统具有良好阻尼，共轭极点对的虚部模值应小于或等于实部模值，由此得到 `α ≥ 2λ|ω_1|`。为防止 `ω_1 = 0` 时 `α = 0`（这会妨碍起动），提出如下选择规则：

$$
\alpha = \alpha_0 + 2\lambda|\omega_1| \tag{14}
$$

其中根据经验法则，`α_0 = 0.1 ω_base`，`ω_base` 为基波频率。随着 `ω_1` 增大，极点渐近趋向 `p = λ|ω_1|(−1 ± j)`。因此，对于恒定 λ，估计器的收敛速率随转子转速提高而增大。

### B. 起动同步

本节回答一个问题：**电机静止、转子初始位置未知时，估计器能不能把 `θ̂` 拉到真实位置 `θ`？** 为了得到解析结论，先做两个简化假设。

**假设 1：模型参数准确**，即 `R̃_s = L̃_s = 0`，于是误差项 `ẽ_d = ẽ_q = 0`。

**假设 2：暂时认为 α "足够大"**。式 (9) 本质是一阶低通 `ω̇₁ = α(输入 − ω₁)`，时间常数 `1/α`。α 大意味着 `ω₁` 几乎瞬间跟上输入；站在位置误差 `θ̃` 的慢尺度上看，`ω₁` 已处于稳态，可以令 `ω̇₁ ≈ 0`。

这两条把微分方程降成了代数方程，于是可由式 (9) 右端直接解出 `ω₁`：

$$
\omega_1 = \omega_r \cos\tilde{\theta} + \lambda_s \omega_r \sin\tilde{\theta} \tag{15}
$$

当 `θ̃ = 0` 时 `ω₁ = ω_r`，符合预期——位置一旦对齐，估计转速就等于真实转速。把式 (15) 代入式 (2)（`θ̃̇ = ω_r − ω₁`），`ω₁` 被消掉，只剩一个关于 `θ̃` 的一阶方程：

$$
\dot{\tilde{\theta}} = \omega_r(1 - \cos\tilde{\theta}) - \lambda_s \omega_r \sin\tilde{\theta} \tag{16}
$$

**求解的前提**：式 (16) 中 `ω_r` 必须当作常数才能解析求解。实践中可放宽为"准恒定"——只要估计器收敛远快于转速变化即可。在此前提下式 (16) 有解析解：

$$
\cot\frac{\tilde{\theta}(t)}{2} = \frac{1}{\lambda_s}\left[1 + \left(\lambda_s \cot\frac{\tilde{\theta}(0)}{2} - 1\right)e^{\lambda_s \omega_r t}\right] \tag{17}
$$

**从解析解读出收敛性**：式 (17) 右端含指数项 `e^{λ_s ω_r t}`。当 `λ_s ω_r > 0`（即 `ω₁` 与 `ω_r` 同号，`sgn(ω₁) = sgn(ω_r)`）时，指数项随时间发散，右端趋于 `±∞`。而 `cot` 函数只在 `0、π、2π…`（即 `nπ`，n 为整数）这些点上取无穷大，论文记作 `lim_{x→π} cot nx = (−1)^n ∞`。于是反过来推断：既然 `cot(θ̃/2) → ±∞`，它的自变量 `θ̃/2` 必然逼近某个 `nπ`，故

$$
\lim_{t\to\infty}\tilde{\theta}(t) = 2n\pi
$$

由于电角度以 `2π` 为周期，`2nπ` 与 `0` 表示同一个转子位置。这就是期望的收敛点：**无论初始位置误差多大，`θ̂` 最终都会追上 `θ`，同步成功。**

**反转时的困难**：上面的结论有个前提——`ω₁` 与 `ω_r` 同号。当电机因较大的初始误差 `θ̃(0)` 而**朝错误方向**起转时，`ω_r` 与 `ω₁` 符号相反，`λ_s ω_r < 0`，指数项不再发散而是衰减到零，式 (17) 右端收敛到有限值 `1/λ_s`，`θ̃` 卡在非零角度不再收敛。此时关键在于估计器能否让 `ω₁` 尽快换号、追上真实转速。然而 `sgn(ω₁)` 的不连续非线性，加上按式 (14) 选取的 α 未必真的"足够大"（零速附近 `α ≈ α₀` 很小），使严格证明变得困难——必须回头分析式 (2)、(9) 构成的完整二阶系统。因此作者改用仿真：对 `θ̃(0) = nΔθ`（`n = 1, 2, …, 360°/Δθ`，Δθ 取较小值）遍历各种初值反复仿真，以几乎与理论分析相同的严格程度考察给定 λ 下的收敛特性。

**仿真设置与结论**：式 (16) 中 `ω_r` 只充当增益，真正关键的只有它的符号；较大的 `|ω_r|` 只是让收敛更快，不改变动态特性。和解析解 (17) 一样假设准恒定 `ω_r`，系统可在归一化时间尺度 `τ = |ω_r|t` 下仿真。图 2 给出 `ω_r > 0`、`λ = {1, 2, 5}`、`Δθ = 10°` 的结果（`ω_r < 0` 的曲线是图 2 的垂直镜像）：

1. 同步得到保证：三种 λ 下 `θ̃` 都收敛，且与初始位置误差无关。
2. `λ < 2` 收敛明显变慢（对比 λ=1 与 λ=2 的曲线）。
3. `λ > 2` 只有边际改善（对比 λ=2 与 λ=5 的曲线）。

因此推荐 `λ = 2`（或略大）。但要记住，大增益也会成倍放大噪声 [14]。

![图2 λ取三种值时的同步仿真](figures/fig2.png)

> **图 2**：`ω_r > 0` 且 λ 取三种不同值时的仿真。

### C. 稳态位置误差

现在考虑模型电机参数不准确的情况。再次由式 (9) 右端解出 `ω_1`（注意此时 `ω_1` 也出现在 `ẽ_d`、`ẽ_q` 中），并将所得表达式代入式 (2)，得到

$$
\dot{\tilde{\theta}} = \omega_r - \frac{\tilde{R}_s(i_q - \lambda_s i_d) + \omega_r\psi_m(\cos\tilde{\theta} + \lambda_s\sin\tilde{\theta})}{\hat{\psi}_m - \tilde{L}_s(i_d + \lambda_s i_q)} \tag{18}
$$

令 `θ̃̇ = 0` 即可由此求出稳态位置误差。在位置误差较小的简化假设下（`cos θ̃ ≈ 1`），解出 `sin θ̃`：

$$
\sin\tilde{\theta}^\star = \frac{\tilde{R}_s(\lambda_s i_d - i_q)}{\lambda_s\omega_r\psi_m} - \frac{\tilde{\psi}_m}{\lambda_s\psi_m} - \frac{\tilde{L}_s(i_d + \lambda_s i_q)}{\lambda_s\psi_m} \tag{19}
$$

其中上标 "⋆" 表示稳态值（平衡点），`ψ̃_m = ψ_m − ψ̂_m`。可得出以下结论：

1. 低速下，由于式 (19) 右端第一项与 `ω_r` 成反比，该项占主导。非凸极 PMSM 通常按 `id = 0` 运行，此时小 `ω_r` 下 `sin θ̃* ≈ R̃_s i_q/(λ_s ω_r ψ_m)`。较大的定子电阻误差 `R̃_s` 和/或较大的电流 `i_q`（即高转矩）意味着必须遵守某个最低运行转速，才能使位置误差保持足够小。显然，除非定子电阻已知得非常精确，否则 `id = 0` 时带载反转很困难。
2. 若将定子电流控制为 `id = i_q/λ_s`（而非通常的 `id = 0`），则对 `R̃_s` 的敏感性消失。使用非零 id 会在某种程度上减少可用于产生转矩的电流，因为 `i_d² + i_q² ≤ I_max²`（`I_max` 为最大允许电流模值）。由此得到限制：

$$
|i_q| \le \frac{I_{max}}{\sqrt{1 + 1/\lambda^2}} \tag{20}
$$

对于较大的 λ，`i_q` 的减小并不显著。例如 λ=2 时 `|i_q| ≤ 0.89 I_max`，λ=3 时 `|i_q| ≤ 0.95 I_max`。因此，将定子电流控制为 `id = i_q/λ_s` 应作为**首选策略**。

3. 由于磁链相当恒定，参数误差 `ψ̃_m` 通常很小。
4. 对于较大的 λ，由 `L̃_s i_d/(λ_s ψ_m) = L̃_s i_q/(λ² ψ_m)` 项引起的位置误差很小。
5. 因此，当 `id = i_q/λ_s` 且 λ 足够大（`λ ≥ 2`）时，不可避免的位置误差为

$$
\sin\tilde{\theta}^\star \approx -\frac{\tilde{L}_s i_q}{\psi_m} \tag{21}
$$

巧的是，这与文献 [14] 中估计器的位置误差相同。

**注 1**：注意，对于恒定或恒号负载转矩，`id` 将在旋转反转的瞬间改变符号。由于在精确磁场定向条件下 id 在非凸极 PMSM 中不产生转矩这一众所周知的事实，使用非零 id 除了按式 (20) 减小 `|i_q|` 之外，不会以其他方式影响电机运行。不过，只在低速才需要 `id = i_q/λ_s`，因为高速下定子电阻并非敏感参数。一旦脱离低速区（基速的 20%–30% 应该足够），可安全地令 `id = 0`。此时虽然 `R̂_s` 仍出现在估计器方程中，但其影响很小，粗略估计（甚至 `R̂_s = 0`）就足够了。

**注 2**：消除对定子电阻的敏感性，等价于将**瞬时无功功率** `q = v_d i_q − v_q i_d` 用于估计 [13]、[15]。由式 (6)，在 `λ_s = i_q/i_d` 时，稳态下有

$$
\omega_1 = \frac{e_q - \frac{i_q}{i_d}e_d}{\hat{\psi}_m} = \frac{e_q i_d - e_d i_q}{\hat{\psi}_m i_d} \tag{22}
$$

此时分子中隐含了 q，参见式 (3)。

**注 3**：文献 [16] 表明，使用 `id ≠ 0` 对基于信号注入的无传感器控制同样有益。

### D. 防止低速锁死

如引言所述，反转时低速锁死问题源于反电势正比于转速。考察式 (18) 可见：若 `id = i_q/λ_s`，锁死只可能发生在 `ω_r = 0` 处，因为此时右端为零。这并不严重，因为 `ω_r = 0`（施加定子电流下的静止状态）本质上必然是临界稳定工作点，只可能出现**暂时**锁死。

为完整起见，也研究 `id = 0`（即使在低速）的运行——如果出于某种原因希望如此。此时，由于式 (18) 中正比于 `R̃_s` 的项，锁死转速从 `ω_r = 0` 移至某个低速（正或负）。这严重得多，因为这种锁死可能是**永久性**的。附录 A 给出了分析，结论为：若 `R̃_s > 0` 且 `L̃_s > 0`，则 `ω_1` 为负时锁死转速为正，反之亦然。这使得反转能够完成而不被锁死，因为当 `ω_1` 换号时 `ω_r*` 也换号。然而，仿真与实验表明，这并不能消除带载反转时极限环的发生。一般而言，当 `id = 0` 时，带载反转成功的前提是定子电阻被精确估计（`R̃_s/R_s` 为正但很小）。

### E. 闭环速度控制的稳定性与动态

对无传感器驱动闭合速度环，意味着将 `ω_1` 反馈并与速度给定 `ω_ref` 比较，速度控制器的输出即（`i_q` 的给定）。比例积分（PI）控制器是传统的速度控制器；[17] 给出了一种 PI 型速度控制器的设计方法，可在闭环系统中获得带宽 `α_s`。

附录 B 从解析上表明：即使模型定子电感只是中等程度高估，只要速度环较快（`α_s` 大），闭环速度环也可能失稳。因此建议确保 `L̃_s > 0`。

用数值例子考察速度环动态也很有启发性。取 λ=2、`a = 25 pu`、`α_s = 0.1 pu`（这是相当高的带宽，见下一节）并改变 `ω_ref`，通过数值求解系统极点（附录 B 导出的特征多项式之根）。极点轨迹见图 3、图 4。可观察到：

1. 实极点来自速度环动态。对无传感器控制而言，低速下动态必然较差（因反电势消失）。但如图 3 所示，在 `ω_ref = 0.1 pu` 时已获得期望的速度环动态（极点位于 `p ≈ −α_s = −0.1`）。
2. 模型定子电感误差 `L̃_s ≠ 0` 在低速下只有边际影响。
3. `L̃_s = 0` 时（图 4(b)），得到的极点接近期望值：`p = −α_s` 与 `p = λ|ω_1|(−1 ± j)`。
4. `L̃_s = 0.1 pu` 时，随 `ω_ref` 增大三个极点都变为实数，估计器动态分裂为慢、快两种模式（一个极点远比另一个靠近原点）。不过，"慢"极点比 `p = −α_s` 的极点更远离原点，因此不会对速度动态产生大的负面影响。
5. `L̃_s = −0.1 pu` 时，系统如预期般阻尼变差，复极点穿过虚轴进入右半平面（在图示范围之外）。

综上，当模型定子电感取低估值时，除极低转速外都可期望良好的动态性能。

![图3 低速极点轨迹](figures/fig3.png)

> **图 3**：`0 ≤ ω_ref ≤ 0.1 pu`、`L̃_s = {0.1, 0, −0.1} pu` 时的极点轨迹，分别对应 (a)、(b)、(c)。

![图4 全速极点轨迹](figures/fig4.png)

> **图 4**：`0 ≤ ω_ref ≤ 1 pu`、`L̃_s = {0.1, 0, −0.1} pu` 时的极点轨迹，分别对应 (a)、(b)、(c)。

---

## IV. 实验验证

本节目的是验证估计器在低速下的关键特性，即起动同步与稳定反转，尤其是带载情况。由于估计器在额定转速下的性能已由 [11] 验证，这里只研究 0.1 pu 以下的转速。数据如下。

1. **电机**：ELMO 制造，4.2 kW，6 极，连接至直流负载电机。基值：195 V、12 A、1500 r/min、16 Ω、35 mH。标幺参数：`L_s = 0.27`、`R_s = 0.03`、`ψ_m = 1.0`、`J = 3500`。
2. **逆变器**：FRABIL 制造，采用 5.3 kHz 开关频率与 540 V 直流母线电压。
3. **控制**：Texas Instruments TMS320C40 浮点 DSP，采样频率 5.3 kHz。为抑制开关谐波，对定子电流采用同步采样；采用 rms 值空间矢量缩放，`K = 1/√2`。速度与电流环（PI 型控制器 [17]）整定到 10%–90% 上升时间分别约为 0.5 s 与 1.5 ms。由公式"上升时间 × 带宽 ≈ ln 9"可得 `α_s = 4.4 rad/s = 0.028 pu`（低于图 3、图 4 所用的 0.1 pu），进而 `k_p = 3.6`。位置估计器中取 λ=2 及 `id = i_q/λ_s`。

图 5、图 6 分别展示了空载与约半额定负载（正转速时 `i_q = 0.5 pu`，通过在直流负载机上施加电枢电压产生）下的成功起动与正→负反转。注意，即使初始位置误差很大，位置误差 `θ̃` 仍迅速收敛到很小的值；还要注意瞬时倒转非常小（仅 −0.01 pu），且闭环速度动态很快，至多有很小的超调。由于图 6 中的反转是顺着负载转矩方向的，反转得到助力，因此几乎没有偏离小稳态位置误差的瞬态。最后应指出，负转速下的平均稳态位置误差略大于正转速。这与式 (19) 一致：即使在 `id = i_q/λ_s` 下，式 (19) 预测的位置误差也会通过 `λ_s` 而依赖于转速符号。

![图5 空载起动与正反转](figures/fig5.png)

> **图 5**：空载条件下的起动与正→负旋转反转。

![图6 带载起动与正反转](figures/fig6.png)

> **图 6**：带载条件下的起动与正→负旋转反转。

图 7 给出了更困难的**逆负载转矩**的负→正反转（瞬态与稳态分别需要 1 pu 与 0.6 pu 的转矩产生电流分量）。虽然此处产生了较大的瞬态位置误差——很可能是由于极低转速下速度环动态较慢——但同步得以保持，反转成功完成。

图 8 中，速度给定在 `0.1 → −0.1 pu` 间斜坡变化，反之亦然；每次反转耗时 6 s。与图 7 一样，在旋转反转瞬间出现较大的瞬态位置误差，但同步保持，两次反转均成功完成。

**注 4**：`ω_1` 中的噪声（纹波）相当大，尤其在图 7 中；但由于增益 λ 恒定，噪声水平不会随转速升高而增加，相反相对噪声水平会下降。还要注意实际速度是平滑的，这从图 7 中可以清楚看出。

![图7 逆负载负正反转](figures/fig7.png)

> **图 7**：带载条件下的负→正旋转反转。

![图8 斜坡式反转](figures/fig8.png)

> **图 8**：带载条件下的斜坡式旋转反转。

---

## V. 结论

所提出的估计器——称为**静态补偿电压模型**——经理论、仿真与实验证实：即使在初始转向错误之后，也能实现起动同步，以及带载下的稳定反转。除极低转速外，均可获得期望的速度环动态（带宽 `α_s`）。要求如下：

1. 低速下定子电流必须控制为 `id = i_q sgn(ω_1)/λ`，该增益参数的推荐范围为 `2 ≤ λ ≤ 3`。这意味着将瞬时无功功率用于估计，从而消除对定子电阻的敏感性。由此位置误差保持很小（旋转反转瞬间除外）。
2. 定子电感应取低估：`L̂_s < L_s`，以保证闭环速度环稳定。

如果出于某种原因希望 `id = 0`，则应遵循以下建议：

1. 定子电阻也应取低估：`R̂_s < R_s`。否则，尝试反转时可能在低速发生锁死。这一结果最初在 [11] 中由经验发现，本文从解析上予以验证。
2. 除非 `R̂_s` 估计得非常准确，否则只应在轻载下尝试反转；否则低速下位置误差会变得很大，导致转矩损失，反转无法完成，转而以围绕低速的极限环振荡取代。

未来研究应聚焦于减小反转瞬态误差的方法，以及降低速度估计中的噪声成分。

最后，由于该估计器稍作修改也可用于感应电机的无传感器控制 [11]，值得指出的是：对感应电机不能采用 `id = i_q sgn(ω_1)/λ` 策略，因为 id 控制磁通、不可随意操纵。对感应电机，当转速与转矩符号相反时，无功功率法无法给出稳定系统 [13]。

---

## 附录 A：id = 0 时的锁死防止

利用机械动力学可求出锁死位置 `θ̃*`：

$$
\frac{J}{n_p}\dot{\omega}_r = k(i_q\cos\tilde{\theta} - i_d\sin\tilde{\theta}) - \tau_L \tag{23}
$$

其中 J 为转动惯量，`n_p` 为极对数，`τ_L` 为负载转矩，`k = 3 n_p ψ_m/(2K²)`，K 为空间矢量缩放常数。对 `id = 0` 且轻载（`τ_L ≈ 0`），但仍需相当大的 `i_q` 以产生足够反转转矩，可以看出：若转速锁死（`ω̇_r = 0`），则位置必须锁死在接近 `90° sgn(i_q)` 的误差 `θ̃*` 处。随负载转矩增大，`θ̃*` 会减小，但只要 `τ_L` 与 `i_q` 同号就不改变符号，故

$$
\tilde{\theta}^\star = \operatorname{sgn}(i_q)\,\vartheta, \quad 0 < \vartheta < 90^\circ \tag{24}
$$

为简化起见，假设式 (18) 中 `ψ̂_m = ψ_m`。令 `θ̃̇ = 0` 并解出 `ω_r`，在 `θ̃ = sgn(i_q)ϑ` 下得到锁死转速的表达式：

$$
\omega_r^\star = \frac{\tilde{R}_s i_q}{\psi_m D(\vartheta)}
$$

$$
D(\vartheta) = 1 - \frac{\lambda_s \tilde{L}_s i_q}{\psi_m} - \cos\vartheta - \lambda_s \operatorname{sgn}(i_q)\sin\vartheta \tag{25}
$$

容易验证：对 `0 < ϑ < 90°` 且 `L̃_s ≥ 0`，对任意 `λ > 1`，`D(ϑ)` 与 `sgn(ω_1)sgn(i_q)` 符号相反。因此

$$
\omega_r^\star \sim -\tilde{R}_s i_q \operatorname{sgn}(\omega_1)\operatorname{sgn}(i_q) = -\tilde{R}_s |i_q| \operatorname{sgn}(\omega_1) \tag{26}
$$

其中 "∼" 表示"正比于"。因此，通过同时低估定子电阻与定子电感（`R̃_s > 0`、`L̃_s > 0`），当 `ω_1` 为负时锁死转速为正，反之亦然。

---

## 附录 B：闭环速度环分析

为简化起见，忽略 PI 速度控制器的积分部分，令 `iq = k_p(ω_ref − ω_1)`。在 `p = d/dt`、`ω_1 = ω_r`、`θ̃ = τ_L = 0` 下，机械动力学 (23) 可表示为

$$
\omega_r = \frac{1}{p}\frac{k_p n_p k}{J}(\omega_{ref} - \omega_r) \;\Rightarrow\; \omega_r = \frac{\alpha_s}{p + \alpha_s}\omega_{ref} \tag{27}
$$

其中 `k_p = α_s J/(k n_p)`。然而，对无传感器驱动不能立即假设 `ω_1 = ω_r`：分析速度环时必须考虑位置估计器。假设 `θ̃` 很小、`ψ̂_m = ψ_m`、`id = i_q/λ_s`，由式 (9) 得

$$
\frac{e_q - \lambda_s e_d}{\hat{\psi}_m} = \left(\lambda + \frac{1}{\lambda}\right)|\omega_1|\frac{\tilde{L}_s i_q}{\psi_m} + \omega_r + \lambda_s \omega_r \tilde{\theta} - \omega_1 \tag{28}
$$

引入误差变量 `ω̃ = ω_r − ω_1` 与 `ε = ω_ref − ω_1`，于是 `iq = k_p ε = (α_s J/(k n_p))ε`。再引入参数

$$
a = \left(\lambda + \frac{1}{\lambda}\right)\frac{\alpha_s J}{k n_p \psi_m} = \left(\lambda + \frac{1}{\lambda}\right)\frac{k_p}{\psi_m} \tag{29}
$$

于是，取 `α ≈ 2λ|ω_1|`，将式 (28) 代入式 (6) 得

$$
\dot{\omega}_1 = 2\lambda|\omega_1|\left(a|\omega_1|\tilde{L}_s\varepsilon + \tilde{\omega} + \lambda_s\omega_r\tilde{\theta}\right) = -\dot{\varepsilon} \tag{30}
$$

其中第二个等式假设了 `ω_ref` 为常数。在 `τ_L = 0`、`iq = (α_s J/(k n_p))ε` 下，机械动力学 (23) 可表示为

$$
\dot{\omega}_r = \alpha_s\varepsilon\left(1 - \frac{1}{\lambda_s}\tilde{\theta}\right) = \dot{\tilde{\omega}} - \dot{\varepsilon} \tag{31}
$$

在 `ω_r = ω_1 = ω_ref` 附近对式 (30)、(31) 线性化，并在式 (31) 中近似 `θ̃ ≈ 0`，与式 (2) 一起得到如下三阶系统：

$$
\dot{\varepsilon} = -2\lambda|\omega_{ref}|\left(a|\omega_{ref}|\tilde{L}_s\varepsilon + \tilde{\omega} + \lambda|\omega_{ref}|\tilde{\theta}\right) \tag{32}
$$

$$
\dot{\tilde{\omega}} = \alpha_s\varepsilon - 2\lambda|\omega_{ref}|\left(a|\omega_{ref}|\tilde{L}_s\varepsilon + \tilde{\omega} + \lambda|\omega_{ref}|\tilde{\theta}\right) \tag{33}
$$

$$
\dot{\tilde{\theta}} = \tilde{\omega} \tag{34}
$$

其特征多项式为 `p³ + a₂p² + a₁p + a₀`，其中

$$
a_2 = 2\lambda|\omega_{ref}|\left(1 + a|\omega_{ref}|\tilde{L}_s\right) \tag{35}
$$

$$
a_1 = 2\lambda|\omega_{ref}|\left(\alpha_s + \lambda|\omega_{ref}|\right) \tag{36}
$$

$$
a_0 = 2\alpha_s(\lambda\omega_{ref})^2 \tag{37}
$$

三阶系统渐近稳定要求 `{a₀, a₁, a₂} > 0`，且根据劳斯判据还要求

$$
a_1 a_2 - a_0 = 2(\lambda\omega_{ref})^2\left\{\alpha_s + 2|\omega_{ref}|\left[\lambda + a(\lambda|\omega_{ref}| + \alpha_s)\tilde{L}_s\right]\right\} > 0 \tag{38}
$$

当 `L̃_s ≥ 0`（即模型定子电感低估）时稳定性得到保证。考察合理的 `L̃_s < 0` 是否存在失稳风险：为使 `a₂ > 0`，要求 `L̃_s > −1/(a|ω_ref|)`；而式 (38) 给出

$$
\tilde{L}_s > -\frac{1}{a|\omega_{ref}|}\underbrace{\frac{1 + \frac{\alpha_s}{2\lambda|\omega_{ref}|}}{1 + \frac{\alpha_s}{\lambda|\omega_{ref}|}}}_{q} \tag{39}
$$

由于 `1/2 < q < 1`，这是更严格的条件。以第 IV 节参数为例，得到 `L̃_s > −0.11 pu`，即允许 Ls 高估 41%。虽然这看起来相当宽松，但对于速度环更快的驱动，容差会缩小，因此始终建议使用 `L̂_s < L_s`。

---

## 附录 C：C 代码实现示例

以下代码示例说明如何用前向差分离散化（采样周期 T）、以几行 C 语言代码实现该估计器。WLIM 是频率阈值（0.2 至 0.3 pu），低于该频率时应采用选择 `i_d^ref = i_q^ref/λ_s`；fsgn 假定为一个取浮点参数符号的函数。其余变量与常量均可由文中记号直接识别。

```c
if (fabs(w1) > WLIM) idref = 0;
else idref = iqref/LAMBDA * fsgn(w1);

current_controller(&vdref, &vqref, &idref, &iqref, theta);

ed = vdref - RSH * idref + w1 * LSH * iqref;
eq = vqref - RSH * iqref - w1 * LSH * idref;

alpha = ALPHA0 + 2 * LAMBDA * fabs(w1);
w1 += T * alpha * ((eq - LAMBDA * fsgn(w1) * ed) / PSIMH - w1);
theta += T * w1;
while (theta > PI) theta -= 2 * PI;
while (theta < -PI) theta += 2 * PI;
```

---

## 参考文献

[1] M. Schroedl, "Sensorless control of permanent magnet synchronous motors," *Electr. Mach. Power Syst.*, vol. 22, no. 2, pp. 173–185, Mar./Apr. 1994.

[2] M. J. Corley and R. D. Lorenz, "Rotor position and velocity estimation for a salient-pole permanent magnet synchronous machine at standstill and high speeds," *IEEE Trans. Ind. Appl.*, vol. 34, no. 4, pp. 784–789, Jul./Aug. 1998.

[3] C. Silva, G. M. Asher, M. Sumner, and K. J. Bradley, "Sensorless rotor position control in a surface mounted PM machine using HF rotating injection," *EPE J.*, vol. 13, no. 3, pp. 12–17, Aug. 2003.

[4] J.-H. Jang, S.-K. Sul, J.-I. Ha, K. Ide, and M. Sawamura, "Sensorless drive of surface-mounted permanent-magnet motor by high-frequency signal injection based on magnetic saliency," *IEEE Trans. Ind. Appl.*, vol. 39, no. 4, pp. 1031–1039, Jul./Aug. 2003.

[5] L. Harnefors, "On analysis, control and estimation of variable-speed drives," Ph.D. dissertation, Electrical Machines and Drives, Dept. Electr. Power Eng., Royal Inst. Technol., Stockholm, Sweden, 1997.

[6] B. Nahid Mobarakeh, F. Meibody-Tabar, and F. M. Sargos, "A globally converging observer of mechanical variables for sensorless PMSM," in *Proc. IEEE Power Electron. Specialists Conf.*, vol. 2, pp. 885–890.

[7] N. Matsui, "Sensorless PM brushless DC motor drives," *IEEE Trans. Ind. Electron.*, vol. 43, no. 2, pp. 300–308, Apr. 1996.

[8] S. Bolognani, R. Oboe, and M. Zigliotto, "Sensorless full-digital PMSM drive with EKF estimation of speed and rotor position," *IEEE Trans. Ind. Electron.*, vol. 46, no. 1, pp. 184–191, Feb. 1999.

[9] K. Tatematsu, D. Hamada, K. Uchida, S. Wakao, and T. Onuki, "New approaches with sensorless drives," *IEEE Ind. Appl. Mag.*, vol. 6, no. 4, pp. 44–50, Jul./Aug. 2000.

[10] L. Ying and N. Ertugrul, "A novel, robust DSP-based indirect rotor position estimation for permanent magnet AC motors without rotor saliency," *IEEE Trans. Power Electron.*, vol. 18, no. 2, pp. 539–546, Mar. 2003.

[11] L. Harnefors, M. Jansson, R. Ottersten, and K. Pietiläinen, "Unified sensorless vector control of synchronous and induction motors," *IEEE Trans. Ind. Electron.*, vol. 50, no. 1, pp. 153–160, Feb. 2003.

[12] M. Jansson, L. Harnefors, and K. Pietiläinen, "Guaranteed synchronization of non-salient PMSM drives," in *Proc. Eur. Conf. Power Electron. and Applications*, Toulouse, France, Sep. 2003, CD-ROM.

[13] L. Harnefors, "Design and analysis of general rotor-flux-oriented vector control systems," *IEEE Trans. Ind. Electron.*, vol. 48, no. 2, pp. 383–390, Apr. 2001.

[14] L. Harnefors and H.-P. Nee, "A general algorithm for speed and position estimation of AC motors," *IEEE Trans. Ind. Electron.*, vol. 47, no. 1, pp. 77–83, Feb. 2000.

[15] F.-Z. Peng and T. Fukao, "Robust speed identification for speed-sensorless vector control of induction motors," *IEEE Trans. Ind. Appl.*, vol. 30, no. 5, pp. 1234–1240, Sep./Oct. 1994.

[16] E. Robeischl and M. Schroedl, "Direct axis current utilization for intelligent sensorless permanent magnet synchronous drives," in *Proc. Conf. Rec. IEEE 36th IAS Annu. Meeting*, Sep./Oct. 2001, vol. 1, pp. 475–481.

[17] L. Harnefors, K. Pietiläinen, and L. Gertmar, "Torque-maximizing field-weakening control: Design, analysis, and parameter selection," *IEEE Trans. Ind. Electron.*, vol. 48, no. 1, pp. 161–168, Feb. 2001.

---

## 作者简介（译）

**Magnus Jansson** 1973 年生于瑞典埃斯基尔斯蒂纳。1999 年获瑞典韦斯特罗斯梅拉达伦大学电气工程硕士学位，2005 年在该校通过博士论文答辩。1999 至 2004 年任梅拉达伦大学电子系研究助理。现任职于 ABB Automation Products（韦斯特罗斯）。研究兴趣包括变速驱动控制与电机设计。

**Lennart Harnefors**（S'93–M'97）1968 年生于瑞典埃斯基尔斯蒂纳。分别于 1993、1995、1997 年获瑞典皇家理工学院电气工程硕士、副博士与博士学位，2000 年获瑞典隆德大学工业自动化 Docent（D.Sc.）学位。1994 至 2005 年任职于梅拉达伦大学，2001 年被聘为电气工程教授。现任职于 ABB Power Systems（卢德维卡）。自 2001 年起兼任查尔姆斯理工大学电气传动客座教授。研究兴趣包括应用信号处理与控制，特别是电力电子系统与交流驱动控制。曾获 2000 年 ABB Gunnar Engström 能源奖与 2002 年 IEEE Transactions on Industrial Electronics 最佳论文奖，现任该刊副主编。

**Oskar Wallmark**（S'01）1976 年生于瑞典法伦。2001 年获查尔姆斯理工大学工程物理硕士学位，2004 年获电气工程副博士学位，目前在该校能源与环境系攻读博士学位。研究兴趣包括电气驱动控制，尤其是混合动力与电动汽车应用。

**Mats Leksell**（S'91–M'99）1957 年生于瑞典斯德哥尔摩。1984 年与 1992 年分别获瑞典皇家理工学院电气工程硕士与副博士学位。自 1992 年起任皇家理工学院研究工程师，现属电气工程学院。研究兴趣为电力电子、变速驱动与电机设计。
