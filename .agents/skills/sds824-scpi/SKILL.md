---
name: sds824-scpi
description: 当需要读取或抓取台架鼎阳 SDS824X HD 示波器（默认 169.254.134.73:5025）的屏幕画面、CH1~CH4 波形 CSV、硬件测量值（频率/Vpp/RMS/反电动势 Ke），或将示波器波形与 FOC 上位机（foc_scope / foc_trace_dump.py）联合分析时使用。
---

# SDS824X HD 示波器联合调试助手

本仓库已内置适配 **Siglent SDS824X HD**（`5025` Raw SCPI Socket）的无依赖工具 [tools/sds824_scope.py](../../../tools/sds824_scope.py)，可直接抓屏幕 PNG（用 `read_file` 查看画面）、导 CH1~CH4 真实物理单位 CSV，并与 FOC 上位机实时录波及 `20 kHz` 板内录波对照分析。

## 默认连接参数

- 默认地址：`169.254.134.73`，端口：`5025`（可通过环境变量 `SDS824_HOST` / `SDS824_PORT` 或 `--host` 覆盖）。
- 示波器无密码，且与网页 noVNC 监控可同时只读访问。

## 标准操作指令

### 1. 只读查看示波器状态、通道配置与硬件测量值

```powershell
python .\tools\sds824_scope.py status
```

返回型号、触发状态、时基、采样率、存储深度，以及所有开启通道的档位/偏置/探头倍率/耦合和 `FREQ/PKPK/RMS/MEAN` 测量值（加 `--all` 可查看关闭的通道）。

### 2. 直接抓取当前示波器屏幕 PNG

```powershell
python .\tools\sds824_scope.py screenshot
```

保存路径在 `D:\Desktop\FOC\output\sds824_screen_*.png`。生成后**立即用 `read_file` 打开该 PNG** 观察真实波形、触发点、量程与过冲细节。

### 3. 同步抓取屏幕 PNG + CH1~CH4 对齐波形 CSV + 统计 JSON

```powershell
python .\tools\sds824_scope.py capture --stop-first
```

- `--stop-first`：先发送 `:TRIGger:STOP` 保证截屏与各已开启通道来自**同一次触发采集**，抓完后自动恢复 `:TRIGger:RUN`（加 `--keep-stop` 保持停在当前帧）。
- 输出位于 `D:\Desktop\FOC\output\sds824_capture_<时间>\`：
  - `screen.png`（可直接用 `read_file` 查看）
  - `waveforms.csv`（时间轴 `t_s` + 各开启通道物理值列，如 `C3_V`）
  - `summary.json`（含 `Vpp`、`RMS`、`Mean`、估算电频率 `est_freq_hz`、单相 `Ke = V_peak / f_e` 与磁链估算值 `flux_mwb_single_phase_est`）
- 默认抽样上限 `20000` 点（兼顾速度与精度）；看高频开关/死区细节时可加 `--full` 导出全存储深度。

### 4. 与 FOC 上位机联合分析时的工作约定

1. **只读优先**：除 `--stop-first` 同步抓波或用户明确要求调整时基/触发外，**不擅自修改**示波器通道探头倍率、耦合、垂直偏置或触发电平。
2. **探头倍率核对**：SCPI 返回的电压已按示波器当前设置过的探头倍率（`probe`）换算；但若现场实际接了 `10X` 探头却在示波器里设成了 `1X`（或反之），必须在报告中提醒用户按实测倍率修正。
3. **联调对照方法**：
   - 测电机磁链 / 反电动势常数 `Ke`（停机滑行法）：用 `capture --stop-first` 抓滑行段正弦反电势，核对 `screen.png` 中的纯滑行周期窗口（无 PWM 开关毛刺），用窗口内局部峰峰值与电频率 `f_e` 计算（单相对地单端测法 `ψf = V_phase_peak / (2π·f_e)`；线电压法需先 `/ √3` 换算相峰值）。
   - 对照 FOC 上位机 `200 Hz` / `2 kHz` CSV 或 `tools/foc_trace_dump.py` 的 `20 kHz` 缓冲：比较同一转速/电流工况下的相电流峰峰值（`adc_pp` vs 示波器实测）、母线跌落/过压、死区台阶与相电压延迟。
