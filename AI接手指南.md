# AI 接手指南（DJ-Omni_Infantry 全向轮步兵）

> **接手这个仓库的 AI，请按顺序读完本文。** 它只讲三件事：
> ① 环境怎么起、变量怎么读；② 哪些操作会让车摔或让你读到错数；
> ③ 当前代码做到哪一步、还剩什么。
>
> 更细的内容：`代码架构说明.md`（架构与陷阱清单）、`Yaw调参总结.md`（Yaw 已定稿的结论）、
> `AI修改手册.md`（改代码的硬性规则）、`MDK-ARM/varscope/实时采集手册.md`（采集细节）。

---

## 0. 先记住五条硬规则

1. **绝不发 `reset` / `reset halt`。** `init` 本身会让 CPU 短暂停机做 target examine 然后自动 resume，
   这是 VarScope 也在做的事，可以接受；显式 reset 会真的复位车，**车会摔**。
2. **符号地址必须来自「和板子里固件同一次编译」的 `.map`。** 重烧后全部失效。
   用 `live-trace.ps1` 这类运行时解析 `.map` 的工具，不要手抄地址。
3. **CubeMX 生成的文件禁止手改。** 共 21 个带 `USER CODE BEGIN` 的文件 + 3 个无标记的
   （`gimbal_task.ioc` / `startup_stm32f407xx.s` / `system_stm32f4xx.c`）。
   必须让用户在 CubeMX 里改，给出分步操作。清单见 `AI修改手册.md` §1。
4. **GBK 文件必须按 GBK 读写。** 本仓库 120 个 `.c/.h` 里 34 个是 GBK、86 个是 UTF-8。
   用通用文本工具读 GBK 会得到 `invalid UTF-8` 或乱码。
5. **改完代码必须自己编译验证。** 用 `armcc` 全量自检（§4.3），**不要**每次都让用户开 Keil 试。
   没跑过就说"应该能编译"属于假装编译。

---

## 1. 环境事实（本机已验证）

| 项 | 值 |
|---|---|
| 工程 | `MDK-ARM/gimbal_task.uvprojx`（Keil MDK，ARMCC **V5.06 update 5 build 528**） |
| 编译器 | `C:\Keil5\ARM\ARMCC\Bin\armcc.exe`（可脱离 Keil GUI 直接编译） |
| MCU | STM32F407IGHx @168 MHz，FreeRTOS + CMSIS-RTOS v1，`configTICK_RATE_HZ = 1000` |
| 调试器 | OpenOCD 0.12.0：`C:\cliontoolchain\OpenOCD-20231002-0.12.0\bin\openocd.exe` |
| 探针 | CMSIS-DAPv2（Horco，`VID:PID = 0xfaed:0x4870`），cfg：`MDK-ARM/varscope/stm32f407-daplink.cfg` |
| 无线串口 | USART6 115200 8N1 → 本机 **`COM33`**（`COM16` 也是 USB 串口但**无数据**，别连错） |
| 编译产物 | `MDK-ARM/gimbal_task/gimbal_task.{axf,map,hex}` + 根目录 `gimbal_task.elf` |

---

## 2. ★ 怎么挂载采样（核心）

### 2.1 两条链路，用途完全不同

| 链路 | 速率 | 优点 | 缺点 |
|---|---|---|---|
| **SWD / TCL RPC**（端口 6666） | 3.5 Hz（完整）/ **12.8 Hz**（只读状态块） | 能读**任意**全局变量，还能写 | 慢；每读一次要 30~40 ms 开销 + 约 3 ms/字 |
| **无线串口**（`COM33`） | **200 Hz**（12 通道） | 快，15 倍于 SWD | 只能读固件里**写死的 12 个诊断通道**（含四轮转速） |

**结论：看动态行为用串口，看其它变量用 SWD。** 两者可以同时跑，互不干扰。

### 2.2 启动 OpenOCD（★ 有个致命细节）

必须用 **独立进程** 启动，不要让它挂在你自己的任务树里：

```powershell
$exe = 'C:\cliontoolchain\OpenOCD-20231002-0.12.0\bin\openocd.exe'
$cfg = '<repo>\MDK-ARM\varscope\stm32f407-daplink.cfg'
$log = Join-Path $env:TEMP 'djomni_openocd.log'
# 注意：-ArgumentList 必须传【一个已经带引号的字符串】，不能传数组
Start-Process -FilePath $exe -PassThru -NoNewWindow `
  -RedirectStandardError $log -RedirectStandardOutput "$log.out" `
  -ArgumentList ('-f "{0}" -c "telnet_port 4444" -c "gdb_port 3333" -c "tcl_port 6666" -c "init"' -f $cfg)
# 然后轮询端口 6666 直到 Listen（通常 0.5~1 s）
```

> ⚠ **致命细节**：如果你的启动命令跑在一个会被"取消/终止"的后台任务里，
> 取消该任务会**连带杀掉 openocd**（我踩过：以为 openocd 会幸存，结果采样全空）。
> 让启动命令**正常结束**，openocd 作为独立进程才会留下。

### 2.3 只用现成脚本（推荐，别自己写协议）

```powershell
cd MDK-ARM\varscope

# ① 先自校验（★ 每次上车都先跑这个，只校验不采样）
powershell -NoProfile -ExecutionPolicy Bypass -File .\live-trace.ps1 -NoLaunch -SelfTest

# ② 串口采 Yaw（12 通道 200 Hz，90 秒足够）
powershell -NoProfile -ExecutionPolicy Bypass -File .\capture-vofa.ps1 -PortName COM33 -Seconds 90

# ②' 分析这份采集：滑窗 σ + 爆发检测 + 主频 + 控制器各项反推 + 候选判定
powershell -NoProfile -ExecutionPolicy Bypass -File .\analyze-vofa.ps1 -Fs 200

# ③ SWD 全量采底盘（3.5 Hz）
powershell -NoProfile -ExecutionPolicy Bypass -File .\live-trace.ps1 -NoLaunch -Seconds 60

# ④ 一趟自动扫参（发命令→等收敛→测量→出表→自动恢复基准）
powershell -NoProfile -ExecutionPolicy Bypass -File .\sweep-param.ps1 -Steps 'SK=6,SK=8,SK=10' -Settle 6 -Measure 12

# ⑤ 单条 VOFA 调参命令
powershell -NoProfile -ExecutionPolicy Bypass -File .\vofa-send.ps1 -Command 'YM=150'
```

本机只有 `powershell.exe`（5.1），**没有 `pwsh`**，所以所有脚本必须加 `-ExecutionPolicy Bypass`，
且刻意写成 **ASCII-only**（避免 cmd/PowerShell 代码页把中文搞坏）。

### 2.4 自校验的四条判据（`-SelfTest` 内置）

1. `uwTick` 隔 1 s 增量 ≈ 1000 ms —— 证明地址对 + 链路活
2. `chassis_mode ∈ 0..4`
3. 四个轮子的 `encoder.angle` 都落在 `0..8191`
4. `DM_KP`/`DM_KD` 是合理浮点（应为 130.0 / 1.5）

**四条全过才认为链路可信。** 只靠"读到的数值看起来像 FOLLOW"是**不能**证明地址正确的。

### 2.5 收尾（别忘了）

```powershell
# 优雅关闭 openocd（释放探针，否则 VarScope 连不上）
# 发 RPC: shutdown
$cli=New-Object System.Net.Sockets.TcpClient; $cli.Connect('127.0.0.1',6666)
$st=$cli.GetStream(); $b=[Text.Encoding]::ASCII.GetBytes('shutdown'); $sep=[byte]0x1A
$st.Write([byte[]]@($sep),0,1); $st.Write($b,0,$b.Length); $st.Write([byte[]]@($sep),0,1); $st.Flush()
Start-Sleep -Milliseconds 900
Get-Process openocd -ErrorAction SilentlyContinue | Stop-Process -Force
```

---

## 3. RPC 协议（要自己写工具时才看）

帧格式：`0x1A` + 命令文本 + `0x1A`，响应同样被 `0x1A` 包裹。

```powershell
# 发命令
$st.Write([byte[]]@(0x1A),0,1); $st.Write($bytes,0,$bytes.Length); $st.Write([byte[]]@(0x1A),0,1)
# 收：读到第 2 个 0x1A 为止，中间的就是正文
```

- 读内存：`mdw 0x2000848c 10` → 返回 `0x2000848c: 00000002 ... \n0x200084ac: ...`
  **输出每 8 字换行并以地址前缀开头**，解析时要用正则 `(?<!0x)\b[0-9a-fA-F]{8}\b` 抓所有非地址的 8 位 hex
- 写内存：`mww 0x200002d4 0xC33A3D71`（float 的位模式，可用来在线改 `volatile` 增益）
- **每次发送前先 Drain 掉残留数据**，并验证返回的第一个地址 == 请求的地址

---

## 4. 坑清单（全是真实踩过的，按被坑次数排序）

### 4.1 采集类

| # | 坑 | 对策 |
|---|---|---|
| 1 | **telnet 4444 做程序化读取会截断/错位**（靠 `> ` 提示符判断帧尾，TCP 分段就出错） | 改用 TCL RPC 6666 + `0x1A` 定界 |
| 2 | **字节偏移 ≠ 字下标** | `Motor_MotorTypeDef` 88 B：`encoder` @+0（48 B）、`.encoder.speed` @**+8**；`Chassis_StatusTypeDef` 40 B = 10 字 |
| 3 | **非原子块读会撕裂**（每 2 ms 有任务在写） | 一次 `mdw` 读 10 字要 ~32 ms，期间会被写。要么接受，要么分多次小读后校验恒等式 |
| 4 | **RPC 偶发返回错帧**，读到"看起来正常"的垃圾值（例如 `chassis_mode = 536933128`） | 发送前 Drain + 校验首地址 + 丢弃非法枚举值 + 只重建 socket 不重启 openocd |
| 5 | **采样循环静默卡死**（0 行） | 加有界重试（4×60 ms）+ 进度输出；区分「无数据」和「有数据但解析失败」 |
| 6 | **探针被反复 connect/disconnect 弄死**（`CMSIS-DAP command CMD_INFO failed`） | 复用已存在的 openocd，不要每次杀+重启（每次都是一次探测循环） |
| 7 | **残留 openocd 占着 6666** → 后续读全空 | 每次 attach 前先检查/清理 |

### 4.2 判读类

| # | 坑 | 对策 |
|---|---|---|
| 8 | **遥测撕裂帧**：`Debug_Task`(`osPriorityNormal`) 填 `send_data[7]` 时被 `Gimbal_Task`(`osPriorityRealtime`) 抢占，个别帧混进两个控制周期的值 | 识别 ±7.9x 离群值（`|CH5|>7.0` 约 0.02%）；分析时按 ±2° 剔除 |
| 9 | **把陀螺积分噪声当成系统性漂移** | 先算 `σ_∫ = σ_gyro × √(T/fs)`。90 s → 2.05°、180 s → 2.90°。**90 秒数据不足以判定有没有漂移** |
| 10 | **只看稳态数据选 PID** | 积分在稳态测量里永远完美，问题全在工况切换时（我因此把外环大积分当成成功，实车直接不能用） |

### 4.3 编译类

| # | 坑 | 对策 |
|---|---|---|
| 11 | **`armcc` 的 cwd 必须是 `MDK-ARM`** | `uvprojx` 的 IncludePath 全是 `../Inc` 相对路径，在仓库根跑会一路 `cannot open source input file` |
| 12 | **不要用 `-match 'error'` 判断编译失败** | ARMCC 汇总行是 `1 warning, 0 errors`，含 `errors`，会把判断搞反。只认 `: Error: ` 和 `Warning: #` |
| 13 | 全量自检 87 个 `.c` ≈ 1~2 分钟，命令模板见 `AI修改手册.md` §8 | 每轮改完都跑，能拦下 95% 低级错误 |

### 4.4 PowerShell / 工具类（曾造成真实破坏）

| # | 坑 | 对策 |
|---|---|---|
| 14 | **`rd` 是 `Remove-Item` 的别名**！内联 `rd file` 曾**误删 3 个核心文件** | 禁用 1~3 字符的函数名/别名；删文件前必须显式确认 |
| 15 | **`"`t"` 是字面反斜杠+t，不是制表符** | 用 `[char]9` 或 `` "`t" `` |
| 16 | **`$pid` 是只读**，`$R`/`R` 是 `Invoke-History` 的别名 | 换名 |
| 17 | **`$arr[$null]` 抛异常**、`$h[$null]=1` 抛异常 | 用 `ContainsKey` 先判断 |
| 18 | **`ForEach-Object` 会拍平数组** | 用 `,` 或显式 `New-Object object[] N` |
| 19 | **here-string 插入会丢/并掉尾部换行**，产生 `}\t\t}`、`*/\}` 这类坏行 | 写完必须 `bareLF == 0` + 花括号配平复核 |
| 20 | **`Get-Content` 默认 ANSI**，读 UTF-8 会乱码 | 显式 `[System.IO.File]::ReadAllBytes` + 指定编码 |
| 21 | **`System.IO.Ports.SerialPort` 没有 `Flush()`** | 写入已在 `Write()` 内完成；端口必须在 `finally` 里 `Close()` |
| 22 | **中文直接写在 pwsh 命令里会被解析器破坏**（`表达式中有意外的标记`） | 把中文内容用 `write` 工具写成 **UTF-8 patch 文件**，再用 PowerShell 读文件、转 GBK 注入 |
| 23 | **VOFA+ 占着 COM33 时脚本无法打开串口** | 采集前让用户关掉 VOFA+ |

### 4.5 编码类

| # | 坑 | 对策 |
|---|---|---|
| 24 | `read` / `edit` 工具在 GBK 文件上直接失败（`invalid UTF-8`） | 用 `[System.IO.File]::ReadAllBytes` + `Encoding::GetEncoding(936)` 读写，写完做**字节级往返校验** |
| 25 | 判断编码不要靠猜 | 先试严格 UTF-8 解码并对 `GetBytes` 做逐字节比对，失败再当 GBK |

---

## 5. 工具清单（`MDK-ARM/varscope/`）

| 脚本 | 用途 | 占用 |
|---|---|---|
| `live-trace.ps1` | SWD 全量采样（3.5 Hz），自带四条地址自校验；`-SelfTest` 只校验 | 探针（6666） |
| `probe-status.ps1` | SWD 只读状态块 + uwTick（12.8 Hz） | 探针 |
| `capture-vofa.ps1` | 串口采 12 通道 200 Hz，自动对齐 JustFloat 帧尾 | **COM33** |
| `pitch-step-test.ps1` | pitch 阶跃试验（`PR=` ±1.15°）。**本车不需要**，用户用手动扫掠代替，保留作备用 | **COM33** |
| `analyze-vofa.ps1` | 静止/跟随分析：滑窗 σ / 爆发检测 / 主频 DFT / 控制器各项反推 | — |
| `analyze-xtl.ps1` | 小陀螺分析：模式验证 / 跟踪质量 / 单边过冲比 / 阻尼 / 控制项反推 | — |
| `analyze-wheels.ps1` | 四轮一致性：反解 Vx/Vy 平移、给出新的 `Chassis_WheelBias` | — |
| `swd-float.ps1` | SWD 在线读/写任意 float 全局（`-Symbol` 自动从 .map 解析地址） | 探针 6666 |
| `analyze-pitch.ps1` | Pitch 分析：**安全审计优先** → 异常帧/掉线帧剔除 → **KPI=`INS.Roll` sd** → 主频 → **`[7]` 手动扫掠回归给出符号/增益/滞后** | — |
| `compare-xtl.ps1` | 两次小陀螺采集的 A/B 对比（绝对门限占比，跨轮可比） | — |
| `sweep-param.ps1` | 自动扫参：发命令 → 等收敛 → 测量（含 DRIFT 列）→ 出表 → 自动恢复基准 | **COM33** |
| `vofa-send.ps1` | 单条 VOFA 调参命令下发 | **COM33** |
| `实时采集手册.md` | 采集方法论 + §8.5~§8.12 全部实测原始记录 | — |

---

## 6. 当前代码状态

### 已完成（2026-12-01）

- **INA226 功率计全链路移除**（裁判系统侧），相关 `.c/.h` 已删
- **裁判系统停用**，USART6 改作 VOFA 调试通道（115200，7 通道 × 360 Hz）
- **VOFA 在线调参可用**：**28 条**命令（`YP/YD/YI/YM/SK/SD/SI/SM/PA/AP/PS/SP/MT/FF`
  + 底盘四轮标定 `B1..B4`/`K1..K4` + pitch 惯性环 `PU/PD/PX/PY/PZ/PR`）
- **2026-12-02 Pitch 立项**：小陀螺下 pitch 晃动明显。**先读 `Pitch调参总结.md` §0 的安全准则**
  （pitch 目标必须永远在 `[-0.68, +0.04] rad`；`DM_KP<=500`、`DM_KD<=5.0` 是 MIT 打包硬上限，
  超了会静默发错帧）。第一版改动只有遥测（改成 pitch 专用 12 通道），控制律未动
- **2026-12-02 Pitch 机理定案（★ 推翻了"阻尼不足"）**：60 s 小陀螺实测（先剔除 2 个损坏帧 +
  3 个 CAN 掉线帧）显示 —— 编码器相对角 **sd 0.00000 rad / pp 0.02°**（连杆被锁死），
  而 `INS.Roll` **sd 0.479° / pp 2.261° / 主频 0.70 Hz**（= 自转 0.69 Hz）。
  ⇒ 电机把连杆刚性焊在基座上，MIT 的 `kd` 用的是编码器**相对**速度（0.44 °/s），
  与真实惯性角速度相干度 ≈0，**等于没有阻尼**。唯一出路是 C 板 IMU 惯性稳定环。
  详见 `Pitch调参总结.md` §2.5 与 `实时采集手册.md` §8.17
- **2026-12-02 Pitch 惯性环已启用（`PU=1.0f`，已烧进默认值）**：静止手动扫掠 60 s 实测
  `corr(pos,INS.Roll)=0.994`、`gain=+0.885 deg/deg`、`lag=50 ms` ⇒ 符号为**正**、IMU 在
  电机下游、环路可行。理论衰减 `1/(1+0.885·PU)`：PU=1 → 0.259°，PU=2 → 0.174°。
  **首次小陀螺实测 `INS.Roll sd` 0.479° → 0.307°（−35.8%）**，但当时实现里把一阶低通
  当成高通用了（见下条）。手感变重就发 `PU=0`。详见 `Pitch调参总结.md` §3 第四步
- **★ 已修复的实现 bug（2026-12-02）**：`trim = -(PU * s_pitchThetaHp + ...)` 里的
  `s_pitchThetaHp` 是 `y += α(x−y)` 算出来的**低通**，却被当作高通使用。证据：`pitch_ref`
  恒定时 `pos_set` 均值却偏移 **+1.16°**（瞄准角被系统性抬高）。已改为
  `theta -= s_pitchThetaHp;`（高通 = 原值 − 低通）。教训：**一阶 EMA 的残差 `x−y` 才是高通**，
  且上线后必须核对 `pos_set` 均值 ≈ `pitch_ref`（带环时不应有常值偏置）
- **2026-12-02 小陀螺平移：已重标 + 已结案**。`Chassis_WheelBias` 由
  `{-0.07,-0.82,-0.77,-0.06}` 改为 **`{0.77,-0.98,-1.95,0.67}`**，四轮极差 2.00→**1.21 rpm**
  （FR −120.42 / FL −120.05 / BL −119.21 / BR −120.05，目标 −120）。
  **但实测证明可见的朝固定方向平移不是轮速失衡造成的**（残余失衡折算只是 1.7 mm 的圆），
  而是**麦轮横向打滑 / 地面坡度 / 车体不对称**，软件补不了 ⇒ **本项停止，不要再调 bias**。
  另：四轮在 120 rpm 已顶到附着力上限（指令 +0.84 rpm 只换来 +0.11 rpm）。
  在线标定命令 `B1..B4`（bias）/ `K1..K4`（trim）已就位。详见 `实时采集手册.md` §8.16
- **2026-12-02 定稿**：Yaw 角度环 kp **0.55**（小陀螺过冲整定，σ 0.0991→0.0787°、
  顺时针过冲峰值 −55%）；摇杆中位死区 **6 count**（修小陀螺平移）；遥测 **12 通道**
  （加四轮实测转速）。参数快照与性能表见 `Yaw调参总结.md` 顶部「定稿快照」。
- **Yaw 轴整定完成**：静差 4.87°→0.0000°，抖动 σ 0.517°→0.082°，
  结构 = 前馈 + 角度环小积分 + 速度环 P+I。详见 `Yaw调参总结.md`
- **无 GUI 实时采集打通**：SWD 12.8 Hz + 串口 360 Hz 双链路
- 编译状态：**87 个源文件 0 Error 0 Warning**

### 未完成 / 待查

1. 物理漂移率未证实（< 0.016 °/s，需 10 分钟窗口）
2. 静止摩擦死区是机械属性，`YM` 需随机械状态重标
3. 残余 XTL 抖动 σ 0.082°（1.87 Hz），疑似机械耦合，软件收益有限
4. `Chassis_XtlCompMag/Phase/Vx/Vy` 全为 0，旋转中心偏移从未补偿
5. `代码架构说明.md` §11.5 列出的历史缺陷：`gm6020_encoder_callback` 从不更新
   `last_update_time`（导致 `Dog_Bowl` bit1 失效）、`autoaim_yaw/pitch` 未初始化、
   pitch 插值空实现、`apply_low_pass_filter` 未使用、`Remote_IsRemoteOffline` 语义反了
6. ★ **跟随模式静止间歇震荡（2026-12-02）**：文档里「静止 σ 0.081°」是平均值，
   滑窗重算后安静段 0.006°、爆发段 0.27°（1 Hz、3~6 s 衰减、12~18 s 一次）。
   两个候选泵（速度环积分 / 跟随模式假前馈）待判定，方法见 `实时采集手册.md` §8.13

---

## 7. 交接后第一件事怎么做

1. **读 `代码架构说明.md` 的 §0（阅读协议）和 §11（陷阱清单）** —— 不要跳过，坑都在那儿
2. **确认代码与固件是否对齐**：比对 `MDK-ARM/gimbal_task/gimbal_task.axf` 的修改时间
   与 `Src/` 下最新源文件的时间。**源码比 axf 新 = 板子里跑的不是这份代码。**
3. **挂载前先问用户三件事**：车能不能自由转动（会不会摔）、探针是否插好、VOFA+ 是否已关闭
4. 跑 `-SelfTest` 自校验，四条全过再开始采
5. 采集时**同时告诉用户在做什么**（模式、是否动遥控器），否则会把人的操作误判成控制现象

---

## 8. 与用户协作的约定

- **CubeMX 配置必须用户自己改**，你只能给分步操作 —— 手改会在下次 CubeMX 生成时被覆盖
- 改完代码先用 `armcc` 自检，再请用户烧录；**不要假装编译过**
- 涉及实车运动的实验（自转、转动云台），**先确认场地安全再开始**
- 每次采集都记录：固件时间戳、模式、用户动作、采样窗口长度 —— 否则数据无法复现
- 发现自己的推断被数据推翻时**明确说出来并更正文档**（本轮有 3 个猜想被推翻，都记录在案）

---

*建立于 2026-12-01，随本轮 Yaw 整定归档。后续每次大规模改动后请更新 §6。*
