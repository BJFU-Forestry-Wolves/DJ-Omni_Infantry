# AI 修改手册（本仓库的硬性规则）

> **给所有要动这个仓库的 AI / 自动化脚本。**
> 这里的规则全部来自真实事故，**不是建议**。尤其 §1，违反后**不会报错**，
> 但用户下次用 CubeMX 重新生成代码时会**静默丢失**改动，且很难查。

阅读顺序：本文 → `代码架构说明.md`（代码结构）→ `MDK-ARM/varscope/实时采集手册.md`（在线调试）

---

## 1. ★★★★★ CubeMX 生成的文件：**禁止手改**，必须交给用户在 CubeMX 里改

### 为什么

`gimbal_task.ioc` 是 CubeMX 工程本体。用户每次在 CubeMX 里改配置再生成代码，CubeMX 会
**整体重写**下列文件，**只保留** `/* USER CODE BEGIN x */ … /* USER CODE END x */` 之间的内容。

在 `USER CODE` 区域之外手改的内容，下次生成就没了，**而且没有任何报错、没有 diff 提示**。
用户根本不知道有这么一行改动存在。

### 禁止手改的文件清单（21 个，`USER CODE BEGIN` 标记核对于 2026-12-01）

```
Src/can.c                     Inc/can.h
Src/dma.c                     Inc/dma.h
Src/freertos.c                Inc/FreeRTOSConfig.h
Src/gpio.c                    Inc/gpio.h
Src/main.c                    Inc/main.h
Src/spi.c                     Inc/spi.h
Src/stm32f4xx_hal_msp.c       Inc/stm32f4xx_hal_conf.h
Src/stm32f4xx_hal_timebase_tim.c  Inc/stm32f4xx_it.h
Src/stm32f4xx_it.c            Inc/tim.h
Src/tim.c                     Inc/usart.h
Src/usart.c
```

**另有 3 个 CubeMX 也会覆盖、但没有 `USER CODE` 标记（更危险）：**

| 文件 | 说明 |
|---|---|
| `gimbal_task.ioc` | CubeMX 工程本体，**绝对不要手改** |
| `MDK-ARM/startup_stm32f407xx.s` | 启动文件 |
| `Src/system_stm32f4xx.c` | CMSIS 系统文件 |

> **判别方法**：在文件里搜 `USER CODE BEGIN`。有标记 = CubeMX 生成。
> 但注意 `ioc` / `startup_*.s` / `system_stm32f4xx.c` 没有标记也属于 CubeMX 管理范围。

### 正确做法

当改动必须落在上述文件里：

1. **不要手改。** 在回复中明确写：「**这需要你在 CubeMX 里改，我不动这个文件**」
2. 给出**可直接照做的步骤**：CubeMX 哪个页面 → 哪个字段 → 填什么值 → 生成时的注意事项
3. 说明**配套的代码侧改动**（非生成文件部分）你做了什么，让用户知道两边要配对
4. 如已有手改先**回退**（`git checkout -- <file>`），再交给用户

### `USER CODE` 区域的处理

`/* USER CODE BEGIN x */ … /* USER CODE END x */` 之间 CubeMX 会保留，写在那里**不会**被覆盖。
但**仍应优先让用户在 CubeMX 里配置**；若确实必须写在 `USER CODE` 区，也要**先告知用户**并说明具体位置。

### 已知案例（2026-12-01）

启用 VOFA 调试任务需要在 `freertos.c` 里创建 `Debug_Task`：
`freertos.c` 是 CubeMX 生成文件 → **AI 已将该文件的改动全部回退（与 `git HEAD` 零差异）**，
改为由用户在 CubeMX 加任务。详见 §7 的完整步骤。

---

## 2. ★★★★ 编码：GBK 与 UTF-8 混杂，必须按原编码读写

| 项 | 事实 |
|---|---|
| 文件总数 | `Src/` + `Inc/` 共 120 个 `.c/.h` |
| GBK 编码 | **34 个** |
| UTF-8 编码 | **86 个** |

- 用只接受 UTF-8 的工具直读 GBK 文件会报 `invalid UTF-8`
- **改 GBK 文件必须"按 GBK 读、按 GBK 写"**，否则会把队友的 Keil `Chinese GB2312` 设置搞乱，
  而且会产生整片的假 diff
- 改完必须验证**往返无损**：
  ```powershell
  $g = [System.Text.Encoding]::GetEncoding(936)
  [System.Linq.Enumerable]::SequenceEqual($g.GetBytes($g.GetString([IO.File]::ReadAllBytes($p))), [IO.File]::ReadAllBytes($p))
  # 必须返回 True
  ```
- 完整转码镜像脚本见 `代码架构说明.md` 附录 A

---

## 3. ★★★★ 文件操作安全（真实事故：曾误删 3 个核心文件）

### 事故经过

2026-12-01，为了"读文件"写了一个 PowerShell 短函数：

```powershell
function Rd($p){ [System.IO.File]::ReadAllBytes($p) }
$text = (Rd 'Inc\Algorithm\alg_math.h')
```

**PowerShell 的命令解析顺序是 Alias > Function > Cmdlet**，而 `rd` 是 **`Remove-Item` 的内置别名**。
所以 `Rd 'Inc\Algorithm\alg_math.h'` 实际执行的是**删文件**。

一次命令删掉：
`Inc/Algorithm/alg_math.h`、`Src/System/sys_const.c`、`Src/Algorithm/alg_pid.c`

### 强制规则

1. **禁止定义 1~3 个字符的短函数名/变量名。** PowerShell 内置别名极多，已知踩过的：
   | 名字 | 实际是 | 后果 |
   |---|---|---|
   | `r` | `Invoke-History` | 报"找不到命令行的历史记录" |
   | `rd` | `Remove-Item` | **删文件** |
   | `$pid` | 只读自动变量 | `无法覆盖变量` 报错 |
   | `$host` / `$input` / `$error` … | 自动变量 | 赋值失败 |
2. **读文件只用** `[System.IO.File]::ReadAllBytes` / `[System.IO.File]::ReadAllText`，或只读工具。
   **不要**用可能被别名劫持的短名字包装。
3. **删任何文件前先 `git status` 确认**它是否被 git 跟踪；误删后立刻
   `git checkout -- <path>` 恢复并**主动告知用户**。
4. **不要用 `Remove-Item` / `del` / `rm` 做批量清理**，除非用户明确要求。

---

## 4. ★★★ 改动后必须做的验证清单

每轮改完，逐条过：

- [ ] **大括号配平**：`{` 数量 == `}` 数量（逐文件检查）
- [ ] **行尾统一 CRLF**：`bareLF == 0`（用 here-string 写代码块极易混入 LF）
- [ ] **编码往返无损**（GBK 文件）
- [ ] **保持 0 Error 0 Warning**：注释掉唯一使用者后留下的变量要用 `(void)x;`，
      否则 ARMCC 会报 `#550-D: variable was set but never used`
- [ ] **符号已声明**：新引用的函数/宏/全局，确认对应头文件已 `#include`
- [ ] **结构体偏移/地址表仍有效**：改过全局变量后，`.map` 里的地址会变（见 `实时采集手册.md` §2）
- [ ] **编译验证**：先用 armcc 全量自检（见 §8），**不需要麻烦用户开 Keil**；最终仍需用户在 Keil 里编一次并烧录

> ⚠ `UV4 -b` 在 Keil GUI 开着时返回退出码 15。不过用 §8 的 armcc 自检就绕过了这个限制。
> **没跑过 §8 就说"应该能编译"属于假装编译，禁止。**

---

## 5. ★★★ 文档同步义务

改代码后，必须同步更新对应文档，否则下一个人（或 AI）会被误导：

| 改了什么 | 同步哪里 |
|---|---|
| 架构、数据流、任务表、调用链 | `代码架构说明.md` 对应章节 |
| 新增/删除全局变量、模块 | `代码架构说明.md` §7 / §9 / §12 |
| 调参常量默认值 | `代码架构说明.md` §10 调参入口地图 |
| **改 Yaw 参数 / 控制结构** | **`Yaw调参总结.md` §0 性能数字 + §1 参数表**（唯一权威） |
| 环境/挂载/坑清单 | `AI接手指南.md`（接手必读；改动采集方式时同步更新） |
| 新增遥控/VOFA 调试能力 | `Yaw调参总结.md` §5 工具表 + `代码架构说明.md` §7 |
| 又发现一个坑 | `代码架构说明.md` §11 陷阱清单 |
| 改动了在线调试方法/地址 | `MDK-ARM/varscope/实时采集手册.md` |
| 本条规则相关 | 本文 |

**不要只改代码不文档。** 本仓库的注释历史上大量与代码不符（§11.2 有完整清单），
文档是唯一的"可信索引"。

---

## 6. ★★ 其他既有约定

- **注释不可信，一律以代码 + 实测为准**（`代码架构说明.md` §11.2）
- `Src/freertos.c` 里的 9 个任务函数全是 `__weak` 空壳，真身在 `Src/Application/app_*.c`
  （强符号覆盖）。新增任务也是同样模式。
- `Drivers/`、`Middlewares/`、`MDK-ARM/gc_chass/` 整体跳过，不要改也不要读
- 目录名是 `Periphal`（拼写少一个 e），不是 `Peripheral`
- 修改 `.uvprojx`（Keil 工程文件）不算 CubeMX，但要**先关 Keil**，否则会被回写覆盖

---

## 7. 案例：启用 VOFA 调试任务（需要用户在 CubeMX 操作）

代码侧 AI 已完成（非生成文件）：

| 文件 | 改动 |
|---|---|
| `Src/Application/app_Debug.c` | `Debug_Task` 改成 Yaw 诊断 7 通道，周期 5 ms（200 Hz） |
| `Src/Application/app_init.c` | 注释 `Referee_InitReferee()`/`Referee_Setup()`；新增 `Debug_Init()` |
| `Src/Utility/util_uart.c` | USART6 RX 消费者：`Referee_RXCallback` → `Debug_RXCallback` |
| `Src/Periphal/periph_referee.c` | 注释裁判系统唯一 TX 出口（一处静音所有 UI 帧） |

**用户需要在 CubeMX 里做的（AI 不动 `freertos.c`）：**

1. 打开 `gimbal_task.ioc` → **Middleware → FREERTOS → Tasks and Queues**
2. **Add** 一个新任务，字段按下表填（**与现有 9 个任务保持一致**）：

   | 字段 | 值 |
   |---|---|
   | Task Name | `Debug_Task` |
   | Priority | `Normal`（= `osPriorityNormal`，比控制任务低） |
   | Stack Size | `256`（词，≈1 KB；现有任务多为 128） |
   | Entry Function | `Debug_Task` |
   | Code Generation Option | **As weak**（必须，和现有任务同一模式） |
   | Allocation | `Dynamic` |
   | Buffer Name / Control Block Name | 默认即可 |

3. **Generate Code**
4. 生成后打开 `Src/freertos.c` 核对应有：
   ```c
   osThreadId Debug_TaskHandle;
   ...
   void Debug_Task(void const * argument);
   ...
   osThreadDef(Debug_Task, Debug_Task, osPriorityNormal, 0, 256);
   Debug_TaskHandle = osThreadCreate(osThread(Debug_Task), NULL);
   ```
   （句柄变量名可能是 `Debug_TaskHandle` 或 `Debug_TaskHandleHandle`，取决于 CubeMX，都无影响）
5. Keil 重新编译 → `0 Error 0 Warning` → 烧录

> `app_Debug.c` 里的强符号 `Debug_Task` 会自动覆盖 CubeMX 生成的 `__weak` 空壳，
> 与其余 9 个任务完全同一套路，**不需要改 `app_Debug.c`**。

## 8. ★★★★ 编译自检：用 armcc 全量校验，不要每次麻烦用户开 Keil

`C:\Keil5\ARM\ARMCC\Bin\armcc.exe` 就是 Keil 用的同一个编译器（V5.06 update 5 / build 528），
可以完全脱离 Keil GUI 逐文件编译。**87 个源文件全量跑一遍只要 1~3 分钟就能确认 0 Error**，
比"改完 → 让用户开 Keil → 报错 → 再改"快一个数量级。

### 关键坑：cwd 必须是 `MDK-ARM`
`uvprojx` 里的 IncludePath 全是 `../Inc` 这类相对路径，armcc 按**当前工作目录**解析。
在仓库根目录跑会一路报 `cannot open source input file "xxx.h"`——那不是代码错，是 cwd 错。

### 现成脚本
```powershell
# 在 MDK-ARM 目录下执行
$armcc = "C:\Keil5\ARM\ARMCC\Bin\armcc.exe"
$inc = @('../Inc','../Drivers/STM32F4xx_HAL_Driver/Inc','../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy',
         '../Middlewares/Third_Party/FreeRTOS/Source/include','../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS',
         '../Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F',
         '../Drivers/CMSIS/Device/ST/STM32F4xx/Include','../Drivers/CMSIS/Include',
         '../Inc/Algorithm','../Inc/Application','../Inc/etc','../Inc/Library','../Inc/Modules',
         '../Inc/Periphal','../Inc/Protocol','../Inc/System','../Inc/Utility','../Drivers/CMSIS/DSP/Include') | % { "-I$_" }
$defs = @("-DUSE_HAL_DRIVER","-DSTM32F407xx","-D__TARGET_FPU_VFP","-D__CC_ARM","-DARM_MATH_CM4")
$files = ([regex]::Matches([IO.File]::ReadAllText("gimbal_task.uvprojx"),"<FilePath>([^<]*)</FilePath>") |
          % { $_.Groups[1].Value.Trim() }) | ? { $_ -match "\.c$" } | % { $_ -replace "/","\" } | Select-Object -Unique
$out = Join-Path $env:TEMP "armcc_chk"; New-Item -ItemType Directory -Force $out | Out-Null
$bad = 0
foreach ($f in $files) {
  $o = Join-Path $out ((Split-Path $f -Leaf) -replace "\.c$",".o")
  $r = & $armcc @("--c99","--cpu=Cortex-M4.fp","--apcs=interwork","-c","-O1","-o$o") + $inc + $defs + @($f) 2>&1
  if ($LASTEXITCODE -ne 0) { $bad++; "ERROR $f"; $r | ? { $_ -match ": Error: " } }
}
"失败 $bad / $($files.Count)"
```

### 判读规则
- **只有 `: Error: ` 才是真错误**，只有 `Warning: #` 才是真告警。
- 千万别用 `-match 'error'` 判断：ARMCC 的汇总行是 `1 warning, 0 errors`，含 `errors`，
  会把这个明明含报错的判断分支搞反（本仓库踩过，误报"FAIL"）。
- 全量自检通过 ≠ 用户 Keil 一定一次过：`_attribute__`、分散加载、链接期符号冲突
  只有真正链接才暴露。所以最终还是要用户在 Keil 里编 + 烧录，但**自检能把 95% 的低级错误拦下来**。

---

## 9. ★★★ 全局符号必须"定义在 .c、声明在 .h"

真实事故（2026-12-01）：`Const_Debug_UART_HANDLER` 定义在 `Src/Utility/util_debug.c`，
但漏了在 `Inc/Utility/util_debug.h` 写 `extern`，于是 `util_uart.c` 直接报
`error: #20: identifier "Const_Debug_UART_HANDLER" is undefined`。

规则：
- 任何**非 static** 的全局变量/函数，只要可能被第二个 `.c` 用到，**必须**在对应 `.h` 写 `extern`。
- 反过来，写了 `extern` 就**必须**真有定义，否则链接期 `Undefined symbol` 比编译期难查得多。
- 函数原型要写 `(void)`，不要写 `()`：`void Foo();` 在 C 里意为"参数未知"，
  ARMCC 会报 `#1295-D: Deprecated declaration ... - give arg types`。
  （已清理 `Inc/Periphal/periph_draw.h` 的 6 处）
- 改原型要**同步改 `.c` 里的定义**，否则报 `#223-D: function declared implicitly`
  （已修 `app_init.c` 缺 `#include "app_Debug.h"` 导致 `Debug_InitPidTunables` 隐式声明）。
- 有意保留但暂时不用的变量，写 `(void)变量名;` 消掉 `#177-D`，**不要直接删**——
  删了以后想恢复就找不到上下文了（已用于 `periph_referee.c` 的 `seq`）。

---

*本文档随事故增补。新增规则请追加到对应章节，并在 §5 表格里登记。*
