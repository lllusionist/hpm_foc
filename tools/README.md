# `tools/` 工具目录总览

日常台架调试只需使用根目录的三个核心入口；其余专题脚本已按职责分入 `bench_scripts/`、`offline_sim/` 与 `doc_gen/`。完整调试与烧录流程请先看 [FOC_台架调试与烧录标准手册.md](../docs/FOC_台架调试与烧录标准手册.md)。

---

## 1. 日常核心入口（顶层）

| 路径 | 用途 | 常用命令 |
| --- | --- | --- |
| [foc_scope/](foc_scope/foc_scope.py) | PySide6 上位机（连接、双模式填参、实时波形、录波与回放） | `python .\tools\foc_scope\foc_scope.py` |
| [foc_trace_dump.py](foc_trace_dump.py) | 取回固件 `20 kHz` 板内环形录波（`0x6C`/`0x6D`，1500 拍 / 75 ms） | `python .\tools\foc_trace_dump.py --port COM23 --phase-csv out.csv` |
| [sds824_scope.py](sds824_scope.py) | 鼎阳 `SDS824X HD`（`169.254.134.73:5025`）示波器截屏与 CH1~CH4 波形导出（配套 Skill 见 [.agents/skills/sds824-scpi/](../.agents/skills/sds824-scpi/SKILL.md)） | `python .\tools\sds824_scope.py capture --stop-first` |
| [tests/](tests/test_trace_dump.py) | 工具单元测试 | `python -m unittest discover -s tools/tests -p "test_*.py"` |
| [bench_results/](bench_results/) | 历史台架实验输出归档（CSV / JSON / 报告） | — |

---

## 2. 台架专项调参与排查脚本（[bench_scripts/](bench_scripts/)）

> 注意：以下脚本多为单次台架试验或专项标定工具，使用前请确认串口 `COM23` 未被上位机占用，并严格对照当前固件版本与电机参数。

| 脚本 | 职责 |
| --- | --- |
| [foc_scope_mask.py](bench_scripts/foc_scope_mask.py) | VOFA 通道掩码表（与 `USB_CMD_VOFA_MASK_LO/HI` 对应，供下述脚本共用） |
| [foc_poweron_check.py](bench_scripts/foc_poweron_check.py) | 上电自检（不使能，只读状态字与 ADC 就绪状态） |
| [foc_sense_baseline.py](bench_scripts/foc_sense_baseline.py) | 有感基线低速空载回归 |
| [foc_apply_baseline.py](bench_scripts/foc_apply_baseline.py) | 烧录后一次性下发基线参数并存 Flash |
| [foc_sensorless_run.py](bench_scripts/foc_sensorless_run.py) | 历史无感启动实验脚本（会改写速度 PI 与通道掩码，日常请优先用上位机） |
| [foc_sl_soak.py](bench_scripts/foc_sl_soak.py) | 无感闭环长时浸泡测试（soak test） |
| [foc_sl_tune.py](bench_scripts/foc_sl_tune.py) | 无感启动参数在线扫参（`0x32~0x39`） |
| [foc_nfo_reversal_run.py](bench_scripts/foc_nfo_reversal_run.py) | 无感闭环 `+2 -> -2 -> +2 rps` 换向验证 |
| [foc_oc_snapshot.py](bench_scripts/foc_oc_snapshot.py) | 读取相过流跳闸瞬间快照 |
| [foc_set_limit.py](bench_scripts/foc_set_limit.py) | 在线设置 dq 软件限流（`0x6B`） |
| [foc_set_sl.py](bench_scripts/foc_set_sl.py) | 单独调整状态机单个无感参数（`foc_sensorless_set_param` id 0~9） |
| [foc_dead_calib.py](bench_scripts/foc_dead_calib.py) | 在线标定死区补偿等效时间（`0x6A`） |
| [foc_tau_calib.py](bench_scripts/foc_tau_calib.py) | 在线标定相电压 RC 滤波时间常数 τ（`0x67`/`0x68`） |
| [foc_vel_gain_sweep.py](bench_scripts/foc_vel_gain_sweep.py) | 速度环 Kp/Ki 在线扫描（`0x42`/`0x43`） |
| [foc_vphase_check.py](bench_scripts/foc_vphase_check.py) | 实测相电压幅值与相序自检 |

---

## 3. 离线仿真与波形分析（[offline_sim/](offline_sim/)）

> 纯 Python 软件工具，不连接串口，可用于离线复现 NFO、死区效应或生成报告。

| 脚本 | 职责 |
| --- | --- |
| [foc_nfo_offline.py](offline_sim/foc_nfo_offline.py) | 固件 `nfo.c` 观测器的 Python 逐行离线移植与敏感度扫描（供同目录其它仿真脚本复用） |
| [foc_wave_replay.py](offline_sim/foc_wave_replay.py) | 读取录波 CSV 离线回放观测器与反推输入误差 |
| [foc_wave_synth.py](offline_sim/foc_wave_synth.py) | 生成带已知误差的合成录波验证 `foc_wave_replay.py` |
| [foc_handover_sim.py](offline_sim/foc_handover_sim.py) | `I-f -> NFO` 接管全链路离线仿真 |
| [foc_nfo_noise_sweep.py](offline_sim/foc_nfo_noise_sweep.py) | 按实测噪声统计量离线扫参 |
| [foc_dt_stability_sim.py](offline_sim/foc_dt_stability_sim.py) | 40 kHz 三相平均死区稳定性快速核查 |
| [foc_vsrc_rc_eval.py](offline_sim/foc_vsrc_rc_eval.py) | 实测相电压硬件 RC 衰减/滞后对 NFO 角差影响评估 |
| [foc_vsrc_sampling_sim.py](offline_sim/foc_vsrc_sampling_sim.py) | 相电压采样方式可行性仿真 |
| [foc_wave_diagnose.py](offline_sim/foc_wave_diagnose.py) | 录波通用诊断分析脚本 |
| [foc_current_diag_report.py](offline_sim/foc_current_diag_report.py) | 电流模式录波生成 HTML 诊断报告 |

---

## 4. 文档构建辅助（[doc_gen/](doc_gen/)）

| 路径 | 职责 |
| --- | --- |
| [doc_build.py](doc_gen/doc_build.py) / [patches/](doc_gen/patches/) | 教程 HTML 补丁合成脚本 |
| [doc_extract.py](doc_gen/doc_extract.py) | 教程 HTML 章节文本提取 |
| [reflow_nfo_doc.py](doc_gen/reflow_nfo_doc.py) | 教程文档章节编号整理 |
