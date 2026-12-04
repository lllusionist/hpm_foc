# FOC 台架调试与烧录标准手册（Standard SOP）

> **适用对象**：新接手本项目的工程师，或任何新会话 / 新接入的 AI 编程助手。  
> **基准仓库**：`D:\Desktop\FOC`（参考提交 `4471e39`，主板 HPM5E31 / `hpm5e00evk`）。  
> **使用原则**：开始任何实机操作前，先读当前 Git 状态与设备回读；如现场参数、提交号或接线与本手册存在差异，以实测回读为准并记录差异。

---

## 0. AI / 调试者接手必读红线（30 秒检查单）

1. **只读优先，先查后动**：读源码、查日志、跑单测、执行固件编译可随时做；**复位、烧录、调试器 halt、转电机、跑校准前，必须确认本轮任务明确授权、PWM 已失能（`ARM=0, ON=0`）、转子静止、联轴器/负载状态已知**。
2. **严禁整片擦除 Flash**：配置参数使用双扇区轮转保存在板载 Flash 末尾（见 [flash.h](../foc/core/outer/inc/flash.h)）。烧录必须只写入应用镜像到 `0x80000400`，禁止整片擦除。
3. **`COM23` 严格单主占用**：上位机 `foc_scope` 与命令行串口脚本互斥；报 `PermissionError(13)` 时先关闭另一端或点上位机「断开连接」。`COM22` 可同时打开仅用于查看文本 `printf` 日志。
4. **Windows 下用 `JLink.exe` 烧录**：本机已装 SEGGER 官方 J-Link 驱动，直接调用 `openocd` 的 libusb J-Link 驱动通常会报 `LIBUSB_ERROR_NOT_FOUND`；烧录与读芯片统一使用 `D:\SEGGER\JLink_V850\JLink.exe`，且必须带 `-JTAGConf "-1,-1"`。
5. **不以发包成功代替物理转动**：`START=0`、`sl_state=4` 或上位机显示“已使能”都不代表转子真的在转；必须以编码器 `vel/phase/pos_actual` 或现场目视确认持续转动。异常响声、堵转、失控或过流立即失能（`0x22`），**保留 `$FOCFG`/`$FOCSW` 快照与波形后再清故障（`0x26`）**。

---

## 1. 台架硬件、端口与本地工具链

### 1.1 硬件与通信映射

| 项目 | 当前台架配置 | 核对方法 / 用途 |
| --- | --- | --- |
| 控制板 / MCU | HPM5E31，SDK 板型 `hpm5e00evk` | 核对构建输出 ELF/BIN 与 J-Link 芯片识别 `HPM5E31XGNX` |
| 母线供电 | 约 `24 V` 直流电源 | 对照稳压电源与上位机/遥测 `Vbus` 读数（分压比 `16:1`） |
| 控制与遥测口 | `COM23`（HPM USB CDC，`VID:PID = 34B7:FFFF`） | `python -m serial.tools.list_ports -v`；5 字节二进制命令 + VOFA+ 波形 + `$FOCFG`/`$FOCSW`/`$TRACE` |
| 固件日志口 | `COM22`（J-Link CDC UART，`115200 8N1`） | `python -m serial.tools.miniterm COM22 115200`；打印故障详情与校准日志 |
| 烧录调试器 | J-Link OB，序列号 `24060501`，**JTAG**（非 cJTAG） | `JLink.exe -Device HPM5E31xGNx -If JTAG -JTAGConf "-1,-1" -Speed 4000 -SelectEmuBySN 24060501` |

### 1.2 本地编译与烧录工具路径

| 工具 | 路径 |
| --- | --- |
| HPM SDK 根 | `D:\Env\sdk_env_v1.11.0`（工程已本地化 `foc/hpm_sdk_localized_for_hpm5e00evk`） |
| CMake / Ninja | `D:\Env\sdk_env_v1.11.0\tools\cmake\bin\cmake.exe`、`...\tools\ninja\ninja.exe` |
| RISC-V GCC 工具链 | `D:\Env\sdk_env_v1.11.0\toolchains\rv32imac_zicsr_zifencei_multilib_b_ext-win`（赋给 `GNURISCV_TOOLCHAIN_PATH`） |
| J-Link CLI | `D:\SEGGER\JLink_V850\JLink.exe` |
| 固件构建目录 | `D:\Desktop\FOC\foc\build_verify\build_tmp`（产物 `output\foc.bin` / `output\foc.elf`） |

### 1.3 仓库内置电机基线参考（见 [config.c](../foc/core/outer/src/config.c)）

| 配置档 (`PROF`) | 典型参数 (`R` / `L` / `PP`) | 保护与电流默认 (`PHASEOC` / `IBUSOC` / `CLIM`) | 带宽与速度 PI (`CURBW` / `VELKP` / `VELKI`) | 说明 |
| --- | --- | --- | --- | --- |
| `0` (`4310` 云台) | `8.29 Ω` / `3400 µH` / `14 PP` | `2.0 A` / `1.5 A` / `1.5 A` | `300 Hz` / `0.17` / `5.3` | **固件 `config_init()` 默认档位**；不可直接用其限流与速度 PI 跑 `5210` |
| `1` (`5210` 航模) | `0.030 Ω`（实机常见 `0.0192 Ω` / `5.74 µH` / `λ≈0.84~0.87 mWb`） / `14 PP` | `12.0 A` / `12.0 A` / `8.0 A` | `300 Hz` / `0.66` / `20.8` | 当前台架常用电机；`curbw` 切勿设 `1000 Hz`（会越过电气极点自激） |
| `2` (`2312` 航模) | `0.144 Ω` / `28.5 µH` / `7 PP` | `12.0 A` / `8.0 A` / `10.8 A` | `600 Hz` / `0.5` / `16.0` | 备选小电机档 |

---

## 2. 第一步：版本核对与设备只读体检

每次接手或烧录前后，先执行本节只读检查（若 `COM23` 正由上位机占用，先在上位机读数或断开串口）。

```powershell
Set-Location -LiteralPath 'D:\Desktop\FOC'
git log -1 --oneline
git status --short
python -m serial.tools.list_ports -v

Push-Location -LiteralPath '.\tools\foc_scope'
try {
@'
import time
from focscope.protocol import CMD
from focscope.serial_io import SerialIO

io = SerialIO()
try:
    io.open("COM23")
    if not io.send(CMD["getcfg"]) or not io.send(CMD["get_status"]):
        raise RuntimeError("读取请求发送失败")
    config, status = [], []
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline and not (config and status):
        config.extend(io.poll_config())
        status.extend(io.poll_status())
        io.poll()
        time.sleep(0.02)
    if not (config and status):
        raise RuntimeError("未收到完整的 $FOCFG 或 $FOCSW")
    print(config[-1])
    print(status[-1])
finally:
    io.close()
'@ | python -
    if ($LASTEXITCODE -ne 0) { throw '设备状态读取失败' }
} finally {
    Pop-Location
}
```

### `$FOCSW` 与 `$FOCFG` 关键字段速查

| 字段 | 正常空闲判据与含义 |
| --- | --- |
| `ARM`, `ON`, `STAGE`, `ADC`, `ERRORS` | 启动前应满足 **`ARM=0, ON=0, STAGE=1, ADC=1, ERRORS=0x0000`**。<br>`STAGE`: `0=BOOT_UP, 1=IDLE, 2=RUN, 3=CALIBRATION, 4=ANTICOGGING`。 |
| `ERRORS` 位掩码（[foc.h](../foc/core/outer/inc/foc.h#L65-L73)） | `0x01=PHASE_OC(5kHz)`，`0x02=OVER_VOLTAGE`，`0x04=UNDER_VOLTAGE`，`0x08=ADC`，`0x10=IBUS_OC`，`0x20=PHASE_OC_ISR(20kHz)`，`0x40=ENCODER`，`0x80=SENSORLESS`。 |
| `SL`, `START` | `SL`（`sl_state`）: `0=IDLE, 1=ALIGN, 2=IF_RAMP, 3=HANDOVER, 4=NFO, 5=ABORTED, 6=FAILED`。<br>`START`（`foc_sensorless_start_result`）: `0=接受, -1=无请求, 1=未初始化, 2=已使能, 3=状态机拒绝, 4=模式不支持, 5=RUN被拒, 6=I-f参数无效, 7=电机参数未就绪, 10+STAGE=非IDLE拒绝`。 |
| `CAL`, `PMODE`, `PP`, `R`, `L`, `LAM` | `PMODE=0` 自动校准（需 `CAL=1`），`PMODE=1` 手动填参无感（无需 `CAL=1`）。核对电机参数是否与实物一致。 |
| `CLIM`, `PHASEOC`, `IBUSOC`, `VLIM`, `UV`, `OV` | `CLIM`（电流给定限幅）最高为 `PHASEOC × 0.9`；`PHASEOC` 必须大于 `align_current`（默认 `3.0 A`）和 `if_current`（默认 `5.0 A`），否则一启动即跳 `0x20`。 |
| `OP`, `INV`, `NFOI`, `IFHZ`, `IFCUR`, `IFHOLD` | `OP`: `0=电流, 1=速度, 2=位置, 3=轨迹`；`NFOI=1` 支持 NFO 电流；`IFHZ` 默认 `80 Hz`，必须满足 `IFHZ ≤ VLIM × PP`。 |
| `VFS`, `VFAST`, `VDROP`, `VTXFAIL` | 默认 `200 Hz` / 高速 `2000 Hz` 波形流；比较同一轮运行前后 `VDROP`、`VTXFAIL` 增量判断串口是否拥塞。 |

---

## 3. 第二步：固件编译与 J-Link 下载烧录

### 3.1 编译 Flash XIP 固件

> 首次构建或切分支后建议运行完整 configure + build；仅改 C/H 源码可省略 configure 直接 `cmake --build`。

```powershell
$repo = 'D:\Desktop\FOC'
$sdk = 'D:\Env\sdk_env_v1.11.0'
$build = Join-Path $repo 'foc\build_verify\build_tmp'
$cmake = Join-Path $sdk 'tools\cmake\bin\cmake.exe'
$ninja = Join-Path $sdk 'tools\ninja\ninja.exe'
$env:GNURISCV_TOOLCHAIN_PATH = Join-Path $sdk 'toolchains\rv32imac_zicsr_zifencei_multilib_b_ext-win'

& $cmake -S (Join-Path $repo 'foc') -B $build -G Ninja `
    "-DCMAKE_MAKE_PROGRAM=$ninja" '-DBOARD=hpm5e00evk' '-DCMAKE_BUILD_TYPE=debug'
if ($LASTEXITCODE -ne 0) { throw 'CMake 配置失败' }

& $cmake --build $build
if ($LASTEXITCODE -ne 0) { throw '固件编译失败' }

$firmwareBin = Join-Path $build 'output\foc.bin'
$firmwareElf = Join-Path $build 'output\foc.elf'
Get-Item -LiteralPath $firmwareBin, $firmwareElf
Get-FileHash -Algorithm SHA256 -LiteralPath $firmwareBin
```

- **镜像地址核对**：用 `riscv32-unknown-elf-objdump.exe -h $firmwareElf` 可确认首个装载段 `.nor_cfg_option` 的 LMA 为 **`0x80000400`**，因此 `loadfile` / `verifybin` 必须对齐 `0x80000400`。

### 3.2 J-Link 烧录与回读校验

> 执行条件：已获得烧录授权、驱动器已失能（`ARM=0`）、转子静止、无其他程序占用 J-Link。

```powershell
$repo = 'D:\Desktop\FOC'
$firmwareBin = Join-Path $repo 'foc\build_verify\build_tmp\output\foc.bin'
$jlink = 'D:\SEGGER\JLink_V850\JLink.exe'
$output = Join-Path $repo 'output'
New-Item -ItemType Directory -Path $output -Force | Out-Null
$flashScript = Join-Path $output 'foc_bench_flash.jlink'

@"
r
h
loadfile $firmwareBin 0x80000400
verifybin $firmwareBin 0x80000400
r
g
exit
"@ | Set-Content -LiteralPath $flashScript -Encoding ascii

$flashOutput = & $jlink -Device HPM5E31xGNx -If JTAG -JTAGConf '-1,-1' `
    -Speed 4000 -SelectEmuBySN 24060501 -AutoConnect 1 -ExitOnError 1 `
    -NoGui 1 -CommandFile $flashScript 2>&1
$flashExit = $LASTEXITCODE
$flashOutput | Tee-Object -FilePath (Join-Path $output 'foc_bench_flash.log')
if ($flashExit -ne 0 -or -not ($flashOutput -match 'Verify successful')) {
    throw '未核实固件已经烧录并校验成功'
}
```

### 3.3 烧录后必检

1. 确认日志出现 `Verify successful.` 且无报错。
2. 等待 1 秒后重新枚举串口确认 `COM23` / `COM22` 在线。
3. 重跑第 2 节只读脚本，确认 `$FOCSW` 回到 `ARM=0, ON=0, STAGE=1, ADC=1, ERRORS=0x0000`。
4. **注意版本变更影响**：若改动了 `CONFIG_MAGIC` 或 `CONFIG_VERSION`（[config.h](../foc/core/outer/inc/config.h)），上电首次读取 Flash 会自动失效并回退到 `4310` 默认档；此时必须先按电机实物重填参数，不能直接启动 `5210`。

---

## 4. 第三步：启动、停机与参数调试

### 4.1 上位机（`foc_scope`）标准流程

```powershell
Set-Location -LiteralPath 'D:\Desktop\FOC'
python .\tools\foc_scope\foc_scope.py
```

1. **连接与清障**：在左侧选 `COM23` 点「连接」，等待状态栏回读参数；若存在锁定故障，先点工具栏「清除故障」（会先发失能 `0x22` 再发清故障 `0x26`）。
2. **参数模式核对**（「参数配置」页）：
   - **有编码器（自动校准 `PMODE=0`）**：确认电机档位正确、联轴器脱开且可自由旋转，点工具栏「校准」(0x27)，观察 `COM22` 输出直到校准完成并自动存 Flash。
   - **无编码器（手动填参 `PMODE=1`）**：填写与实物一致的参数并点「写入手动参数到驱动器」：
     - `5210` 典型参考：`PP=14`、`R≈0.019~0.030 Ω`、`L≈5.7~9.0 µH`、`λ≈0.836~0.866 mWb`、`VLIM=40 rps`、`CLIM=8.0 A`、`PHASEOC=12.0 A`、`CURBW=300 Hz`、`VELKP=0.66`、`VELKI=20.8`（确保 `IBUSOC ≥ CLIM`）。
     - 调试满意后再点「保存到 Flash (3F)」固化，不要把未验证参数直接写死进 Flash。
3. **运行与录制**：
   - 选择模式：有感「速度 / 电流 / 位置 / 轨迹」，或无感「NFO 无感（单位 `rps`，下限满足 `|rps| × PP ≥ 10 Hz`）」/「NFO 电流（单位 `A`）」。
   - **无感直启 vs I/f 启动**：不勾选「I/f + NFO」时先尝试零速直启，若 `1.5 s` 未起转则自动触发 `foc_try_start_assist()` 切入 I/f 助启动；**对表贴 14 对极低感电机（如 5210），推荐直接勾选「I/f + NFO」跳过 1.5 s 直启等待**。默认 I/f 从 `2 Hz` 以 `8 Hz/s` 升频到 `80 Hz`（约 `9.75 s`，14 PP 下约 `5.71 rps`），锁相后交接给 NFO 闭环并回到用户目标。
   - 顺序：**「记录波形」→「使能」→ 输入目标并回车 / 松开滑条**。
   - 实机验收标准：确认转子沿预期方向**持续稳定转动至少 5 秒**（自确认持续转动起计时）。
4. **安全停机**：点「失能」，确认 `ARM=0, ON=0` 且转子完全停稳后再停止录波。

### 4.2 无界面程序化控制（`SerialIO`）

串口每帧固定 **5 字节**：`[cmd_id (1B)] + [float32 小端 (4B)]`（无参补 `0.0`）。核心命令字（完整定义见 [usb_driver.h](../foc/core/outer/inc/usb_driver.h) 与 [protocol.py](../tools/foc_scope/focscope/protocol.py)）：

| 命令键 (`CMD`) | 命令码 | 参数含义 |
| --- | --- | --- |
| `opmode` | `0x20` | `0.0=电流, 1.0=速度, 2.0=位置, 3.0=轨迹` |
| `enable` / `disable` / `clear_fault` | `0x21` / `0x22` / `0x26` | 有感使能(需`CAL=1`) / 失能 / 清除锁存故障 |
| `torque` / `velocity` / `position` | `0x23` / `0x24` / `0x25` | 目标电流(`A`) / 机械转速(`rps`) / 单圈位置(`rad`) |
| `heartbeat` | `0x29` | 无参；运行期间每 `~100 ms` 必发一次（超时 `500 ms` 固件自动失能） |
| `set_anticog` | `0x2A` | `0.0=关, 1.0=开`（无感起转前须先传 `0.0`） |
| `sensorless_start` / `sensorless_start_if` / abort | `0x30` / `0x72` / `0x31` | NFO 直启(失败可自动I/f) / 强制 I/f+NFO / 中止无感 |
| `sensorless_if_current` | `0x33` | 设定 I/f 强拖电流 (`A`，仅 IDLE 可改) |
| `getcfg` / `get_status` | `0x3E` / `0x62` | 读取 `$FOCFG` / `$FOCSW` |
| `param_mode` / `pole_pairs` / `phase_r` / `phase_l` / `vel_lim` / `flux_linkage` | `0x73`..`0x77`, `0x69` | 手动模式开关及电机参数（注意 **`0x69` 磁链单位是 `mWb`**，`0x76` 电感单位是 `H`） |
| `curbw` / `velkp` / `velki` / `clim` / `ibus_oc` / `phase_oc` | `0x58`/`0x42`/`0x43`/`0x6B`/`0x70`/`0x71` | 电流带宽 / 速度 PI / 限流与过流保护 |
| `save` / `reset` / `vofa_fast` | `0x3F` / `0x3B` / `0x78` | 存 Flash / 恢复出厂 / 切换 `2 kHz` 高速流 |

- **程序化无感启动标准顺序**：
  `读回确认 IDLE 且无故障 → opmode(0x20) → 读回确认 OP → set_anticog(0.0) → 检查并下发给定(0x23/0x24) → 启动命令(0x30/0x72)`。
- **脚本保底要求**：启动前开 `~100 ms` 心跳线程；`try/finally` 中无条件发 `disable(0x22)` 并回读确认 `ARM=0, ON=0` 再关串口。避免直接用历史脚本 [foc_sensorless_run.py](../tools/bench_scripts/foc_sensorless_run.py)（它会改写速度 PI、改波形掩码且只认 `SL=4`）。其它台架专项/离线脚本分类索引见 [tools/README.md](../tools/README.md)。

---

## 5. 录波分析与故障排查手册

### 5.1 实时波形与 20 kHz 板内高速录波

1. **实时波形（200 Hz / 2 kHz）**：新版固件支持 `2 kHz` 高速上传（上位机连上 USB 后自动发 `0x78=1.0` 请求）。查看三相电流峰顶时把时间窗缩放到 `50–100 ms`。
   - **混叠提醒**：若记录运行在 `200 Hz`（5 ms/点）下且电机电频率达 `50–80 Hz`（每周期仅 2.5–4 个点），GUI 折线会把正弦波画成**三角形**——此时看 `Id`/`Iq`、`isum≈0` 及 `2 kHz` / `20 kHz` 数据确认真实波形，勿误判为波形畸变。
2. **20 kHz 板内环形录波（1500 点 / 75 ms / 12 通道）**：
   - 进入 `SL_NFO` 时固件自动 arm，失能或保护关断时冻结；抓 I/f 等阶段可先发 `0x6C` 手动 arm。
   - **操作顺序**：稳定运行或故障停机后点「失能」→ 上位机点「断开连接」（保持板子供电）→ 运行导出命令（读后板内缓冲自动清空，可用上位机「回放」打开 `--phase-csv`）：

```powershell
Set-Location -LiteralPath 'D:\Desktop\FOC'
$capture = Join-Path 'D:\Desktop\FOC\output' ('phase_' + (Get-Date -Format 'yyyyMMdd_HHmmss') + '.csv')
New-Item -ItemType Directory -Path (Split-Path -Parent $capture) -Force | Out-Null
python .\tools\foc_trace_dump.py --port COM23 --phase-csv $capture
if ($LASTEXITCODE -ne 0) { throw '板内录波读取失败' }
```

### 5.2 启动结果判读表

| `sl_state` 轨迹与现实现象 | 标准判定 |
| --- | --- |
| `1 → 4`，无 `2/3`，且编码器或现场确认持续转动 | **NFO 直启成功** |
| 未勾 I/f，出现 `1 → 4 → 2 → 4`，随后持续转动 | **直启失败，I/f 保底助启动成功** |
| 勾选 I/f，`1 → 2 → 3 → 4`，随后持续转动 | **I/f + NFO 按预期启动** |
| 出现故障位掩码、未持续转动或状态停在 `5/6` | **启动或运行失败**（先保留 CSV 与 `$FOCFG/$FOCSW` 再排错） |

### 5.3 高频故障定位剧本

| 现象 | 第一排查方向与核验要点 |
| --- | --- |
| **点击启动无反应 / 报错被拒** | 查 `$FOCSW`：`STAGE` 是否为 `1`、`ADC` 是否为 `1`、`ERRORS` 是否非零（上轮故障锁存需先 `0x22` 再 `0x26` 清除）。再查 `$FOCFG`：`OP` 是否匹配当前模式、`PMODE/CAL` 及 `R/L/LAM/PP/VLIM` 是否有效、`IFHZ ≤ VLIM×PP`。 |
| **一给目标立即报「相过流 (`0x20`)」** | 读 `$FOCFG` 核对 `R/L/CLIM/PHASEOC/CURBW` 与快照 `OCIA/OCIB/OCIC/OCLIM/OCFR`。<br>常见坑：`CONFIG_VERSION` 更新回退到 `4310`（`PHASEOC=2.0 A, R=8.29 Ω, L=3400 µH`）去跑 `5210` 低感电机，或 `CURBW=1000 Hz` 越过极点自激。 |
| **NFO 直启 1.5 s 超时走保底 I/f** | 在低阻低磁链 14 对极电机上，`0 rpm` 反电势小于死区非线性残差，转子仅扭转 `90°` 电角度（`6.4°` 机械角）即吸死在固定 `Iq` 轴上，直到 `SL_DIRECT_START_TIMEOUT_S = 1.5 s` 超时切换 I/f。日常无感建议直接勾选 `I/f + NFO`。 |
| **I/f 加速正常但 `80 Hz` 交接瞬间掉速失锁 (`sl_status=5`)** | 1) 查 `VELKP/VELKI`：若仍是 `4310` 默认 `0.17 / 5.3`（NFO 下有效仅 `0.057 / 1.59`），交接瞬态 `Iq` 跌落后拉不起转矩会掉速失锁；`5210` 需 `0.66 / 20.8`。<br>2) 查 `LAM`：对照 I/f 稳态 `nfo_flux`（如实测 `0.866 mWb`），避免磁链填太小撞上 `1.8×λ` 上限。 |
| **上位机/脚本波形丢帧或串口占死** | 查 `$FOCSW` 中 `VDROP`、`VTXFAIL` 增量；确认 `COM23` 未被第二个程序打开，或通过 `0x64/0x65` 掩码减少非必要通道。 |

---

## 6. 回归测试与标准交接记录

### 6.1 宿主机全套测试命令（改完代码后必跑）

```powershell
Set-Location -LiteralPath 'D:\Desktop\FOC'
python -m unittest discover -s foc/tests -p "test_*.py"
python -m unittest discover -s tools/tests -p "test_trace_dump.py"

Push-Location -LiteralPath '.\tools\foc_scope'
try {
    $previousQtPlatform = $env:QT_QPA_PLATFORM
    $env:QT_QPA_PLATFORM = 'offscreen'
    python -m unittest discover -s tests -p "test_*.py"
    if ($LASTEXITCODE -ne 0) { throw '上位机测试失败' }
} finally {
    $env:QT_QPA_PLATFORM = $previousQtPlatform
    Pop-Location
}
```

*(注：`foc/tests` 需要本机有 `gcc`/`clang` 支持宿主机编译状态机与契约测试。)*

### 6.2 标准实验与交接记录模板

每次完成烧录或实机试车后，在汇报或交接记录中固定包含以下字段（分别记录 **编译通过 / 烧录校验通过 / 实机转动通过**）：

```markdown
- 代码提交 / 工作区状态：`git log -1 --oneline` / dirty 文件列表
- 编译镜像与 SHA256：`foc/build_verify/build_tmp/output/foc.bin` (`<sha256>`)
- 烧录校验：J-Link `loadfile` + `verifybin` (`Verify successful.`)，复位后 `$FOCSW` (`STAGE=1, ADC=1, ARM=0, ERRORS=0x0000`)
- 硬件条件：母线电压 `xx V`，编码器（已接/未接），联轴器（空载脱开/带载状态）
- 回读配置：`$FOCFG` 关键值（`PROF, PMODE, CAL, PP, R, L, LAM, CLIM, PHASEOC, CURBW, VELKP, VELKI`）
- 试验工况与结果：模式 + 给定目标、启动路径（`1→4` / `1→4→2→4` / `1→2→4`）、实际转向、稳定持续时长（`≥ 5 s`）、峰值相电流、故障码、录波 CSV 路径
```

### 6.3 核心源码速查表

| 模块 | 文件路径 | 核心职责 |
| --- | --- | --- |
| 电机与保护配置 | [config.h](../foc/core/outer/inc/config.h) / [config.c](../foc/core/outer/src/config.c) | `tConfig`、`CONFIG_MAGIC/VERSION`、4310/5210/2312 预设档 |
| Flash 双扇区 | [flash.h](../foc/core/outer/inc/flash.h) / [flash.c](../foc/core/outer/src/flash.c) | 末尾双扇区配置读写与 CRC 校验 |
| 电流环与 NFO 调度 | [foc.h](../foc/core/outer/inc/foc.h) / [foc.c](../foc/core/outer/src/foc.c) | 20 kHz ISR、死区补偿、I/f 交接、20 kHz 环形录波、过流快照 |
| 无感状态机 | [sensorless.h](../foc/core/outer/inc/sensorless.h) / [sensorless.c](../foc/core/outer/src/sensorless.c) | `SL_ALIGN → SL_IF_RAMP → SL_HANDOVER → SL_NFO` 状态迁移 |
| 观测器与运动检测 | [nfo.h](../foc/core/outer/inc/nfo.h) / [nfo.c](../foc/core/outer/src/nfo.c) | NLFO 磁链观测、PLL、零速起转双向运动校验 |
| 外环控制 | [foc_ctrl.h](../foc/core/outer/inc/foc_ctrl.h) / [foc_ctrl.c](../foc/core/outer/src/foc_ctrl.c) | 5 kHz 速度/电流/位置环与 NFO 增益调度 |
| 状态机与心跳 | [foc_task.h](../foc/core/outer/inc/foc_task.h) / [foc_task.c](../foc/core/outer/src/foc_task.c) | `BOOT_UP/IDLE/RUN/CALIBRATION/ANTICOGGING`、500 ms 心跳看门狗 |
| USB 协议与遥测 | [usb_driver.h](../foc/core/outer/inc/usb_driver.h) / [usb_driver.c](../foc/core/outer/src/usb_driver.c) / [vofa.c](../foc/core/outer/src/vofa.c) | 5B 命令解码、53 通道 Justfloat 波形、`$FOCFG`/`$FOCSW`/`$TRACE` |
| 上位机 | [foc_scope.py](../tools/foc_scope/foc_scope.py) / [main_window.py](../tools/foc_scope/focscope/main_window.py) / [protocol.py](../tools/foc_scope/focscope/protocol.py) | 串口连接、启动预检、双参数模式 UI、CSV 录波与回放 |
| 20 kHz 导波工具 | [foc_trace_dump.py](../tools/foc_trace_dump.py) | `0x6C/0x6D` 取回 1500 拍 20 kHz 数据并生成 CSV |
| 示波器联合抓取 (`SDS824X HD`) | [sds824_scope.py](../tools/sds824_scope.py) / [sds824-scpi](../.agents/skills/sds824-scpi/SKILL.md) | 经 `5025` SCPI Socket 抓取屏幕 PNG 与 CH1~CH4 波形 CSV，与上位机联合分析 |
| 示波器测反电动势与磁链手册 | [示波器测反电动势与电机磁链计算手册.md](示波器测反电动势与电机磁链计算手册.md) / [电机参数实测表.xlsx](电机参数实测表.xlsx) | 对拖/滑行反电动势公式、去毛刺取值法与 5210/风机实测归档 |
