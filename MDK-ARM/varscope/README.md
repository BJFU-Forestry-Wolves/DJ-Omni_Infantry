# VarScope 配套目录

给 VarScope 用的 **elf + OpenOCD cfg + 同步工具**。
VarScope 需要两样东西才能工作：**带 DWARF 的 `.elf`** 和 **OpenOCD `.cfg`**，本目录提供这两样。

## 目录内容

| 文件 | 作用 |
|---|---|
| **`同步 ELF.cmd`** | 双击：把最新 `.axf` 同步成 `.elf` |
| **`编译后自动同步-开关.cmd`** | 双击：开启/关闭「Keil 编译后自动同步」 |
| **`初始化 VarScope 配套.cmd`** | 双击：给**任意其它 Keil5 工程**生成同样的配套目录 |
| `sync-elf.ps1` | 同步脚本本体，自动发现工程下所有 `.axf` |
| `keil-autosync.ps1` | 编译后钩子的开关实现 |
| `setup-varscope.ps1` | 「初始化」的实现 |
| `stm32f407-{stlink,daplink,jlink}.cfg` | 三种探针的 OpenOCD 配置 |
| **`实时采集手册.md`** | **免 GUI 实时读固件变量**：命令行 OpenOCD + TCL RPC 的完整做法、地址表、15 条踩坑记录 |
| `gimbal_task.elf` / `gc_chass.elf` | 由 `.axf` 复制而来（生成物，不入库） |
| `varscope-history-autofit.patch` | 对 VarScope 源码的全部改动，可提给上游 |

## 同步 elf（核心）

Keil 编译只更新 `.axf`，不会动这里的 `.elf`。**改完代码必须同步一次**，
否则 VarScope 按旧地址读，看到的是乱七八糟的值。

### 手动：双击 `同步 ELF.cmd`

脚本会自动发现本工程下所有 `.axf`，只在比 `.elf` 新时才复制：

```
================================================
  Keil 编译产出 .axf  -->  VarScope 使用的 .elf
================================================
[gimbal_task] 已同步 → gimbal_task.elf  (1551 KB, 11-30 23:04:14)
[gc_chass] 已是最新（10-26 19:41:40）

完成：更新 1，跳过 1，失败 0
```

脚本不写死工程名 —— 会递归找 `MDK-ARM` 下所有 `*.axf`（排除本目录），
所以加新工程、改输出名都不用改脚本。

### 自动：双击 `编译后自动同步-开关.cmd` 选 `1`

会在工程里每个 `.uvprojx` 的 `<AfterMake>` 写入一条命令，之后 **Keil 一编译完就自动同步**。

安全设计：

- 改动前自动备份 `*.uvprojx.bak-时间戳`
- 写入后回读校验，不过就自动回滚
- 选 `2` 取消后工程文件**逐字节还原**（已实测一致）
- Keil（UV4）开着时拒绝写入；`-Status` 只读不受影响
- 若工程里原本手动配过别的命令（例如 `copy axf`），`-Enable` 会替换成统一脚本

## 给其它工程用

双击 **`初始化 VarScope 配套.cmd`**，输入目标工程根目录（或把工程文件夹拖到它上面）。

它会自动：

1. 递归找 `.uvprojx`，在它们共同父目录（通常是 `MDK-ARM`）下建 `varscope\`
2. 读 `<Device>` 判断芯片，生成对应 OpenOCD target 的 cfg
3. 复制同步脚本 + 两个启动器 + `.gitignore` + `README.md`
4. 立刻同步一次，生成 `.elf`
5. 最后打印出 VarScope 里该填的两个路径

命令行等价写法：

```powershell
powershell -ExecutionPolicy Bypass -File .\setup-varscope.ps1 `
    -ProjectRoot "C:\Users\ghko5\Documents\Github\DJ-Mailun_Infantry" `
    -EnableAutoSync          # 可选，顺便开启编译后自动同步
```

支持按 `<Device>` 自动映射到 `stm32f0x/f1x/f2x/f3x/f4x/f7x/h7x/g0x/g4x/l0x/l1x/l4x/l5x/u5x/wbx`；
映射不到时默认 `stm32f4x` 并给出提示，可手动改 cfg。

## 为什么 .axf 就是 .elf

Keil 的 `.axf`（ARM Executable Format）本身就是标准 **ELF32 little-endian ARM**：

```
7F 45 4C 46 01 01 01 00 ... 02 00 28 00
.  E  L  F  | ELF32 | LE   | EXEC | 0x28 = ARM
```

`.axf` 里的 DWARF 段也齐全（`.debug_info` / `.debug_abbrev` / `.debug_line` / `.symtab` / `.strtab`），
所以 VarScope 能解析全局变量。同步成 `.elf` 只是为了配合文件对话框的后缀过滤。

## 连接失败的排查

**增强版 VarScope 已经把这些做进软件了**，正常情况下不用手动干预：

- 每次连接前会**自动清理残留的 `openocd.exe`**（这是 `CMD_INFO failed` 最常见的原因），
  日志里会出现 `[varscope] 检测到残留 openocd 进程 [...]，正在清理`
- 连接失败时会在原始日志后面**自动附一段中文诊断**，按日志内容给出具体动作

| 日志特征 | 含义 | 该做什么 |
|---|---|---|
| `could not claim interface` | WinUSB 设备接口 GUID 丢失 | 见下方「GUID 修复」 |
| `Entity not found` | USB 管道卡死 | **拔插调试器的 USB 头**，等 2 秒再插 |
| `CMD_INFO failed` | 调试器不响应 | 先拔插 USB；再确认目标板已上电 |
| `unable to find ... device` | 没找到调试器 | 检查 USB |

### GUID 修复（一次性，需管理员）

症状：`libusb` 报 `could not claim interface: Operation not supported`，
而设备管理器里一切正常。

原因：设备被重新枚举成了新的注册表实例，该实例缺 `DeviceInterfaceGUIDs`。

1. 注册表定位到
   `HKLM\SYSTEM\CurrentControlSet\Enum\USB\VID_FAED&PID_4870&MI_00\<在用实例>\Device Parameters`
2. 新建**多字符串值** `DeviceInterfaceGUIDs`，内容 `{CDB3B5AD-293B-4663-AA36-1AAE46463776}`
3. 设备管理器里禁用再启用该设备

（早期版本有 `修复调试器.cmd` 一键做这件事，现已删除，需要时可以 `git log` 找回。）

### 「重新枚举」和「断电重启」不是一回事

`pnputil /restart-device` 只让 Windows 重新枚举，**不会给调试器断电**。
调试器 MCU 死机时，必须把它的 **USB 头**从电脑上拔下再插回 —— 拔 SWD 那一侧没用。

## 已知的上游问题（已在增强版修掉）

1. **多余的 `-c`**：`openocd.py` 里参数拼装写成 `["-c", "-c", "gdb_port ..."]`，
   命令行变成 `openocd ... -c -c "gdb_port 61709"`，OpenOCD 报
   `Unexpected command line argument` 直接退出。
2. **孤儿进程**：`start()` 失败时不回收子进程、`connect()` 失败时不关闭 client，
   残留的 `openocd` 会一直占着调试器。
3. **历史窗口太小**：硬编码 30 s / 12 000 点。
4. **右键菜单被禁**：`NoAutoButtonPlotItem` 里 `enableMenu=False`，连带把「自适应」也关了。

源码在 `C:\Users\ghko5\Documents\Github\VarScope-src`（来自 `github.com/Wheat-001/VarScope` 的 main 分支），
全部改动见 `varscope-history-autofit.patch`。

## 增强版安装位置与重新打包

| 位置 | 说明 |
|---|---|
| `电控小工具4\VarScope\` | 增强版（日常用这个） |
| `电控小工具4\VarScope-v1.1-backup\` | 原版备份 |
| `电控小工具4\VarScope-portable-v1.2-enhanced.zip` | 发给队友的分发包 |

```powershell
cd C:\Users\ghko5\Documents\Github\VarScope-src
python -m PyInstaller --noconfirm --clean --windowed --onedir --name VarScope `
    --icon resources\VarScope.ico `
    --add-data "Wheat.jpg;." --add-data "VarScope.ico;." `
    --add-data "runtime\default.varscope.json;runtime" `
    --exclude-module tkinter launch_varscope.py

# 关键：裁掉原版没有的 Qt 模块，否则体积会大几十 MB
$int = "dist\VarScope\_internal\PySide6"
Remove-Item "$int\opengl32sw.dll","$int\translations","$int\Qt6Quick.dll","$int\Qt6Qml.dll",
  "$int\Qt6QmlModels.dll","$int\Qt6QmlMeta.dll","$int\Qt6QmlWorkerScript.dll",
  "$int\Qt6Pdf.dll","$int\Qt6VirtualKeyboard.dll","$int\Qt6Test.dll",
  "$int\Qt6Network.dll","$int\QtNetwork.pyd","$int\QtTest.pyd" -Recurse -Force

# 若装了 matplotlib/Pillow，hook 会把它们捎进来，也一起删
Remove-Item "dist\VarScope\_internal\matplotlib","dist\VarScope\_internal\PIL" -Recurse -Force -ErrorAction SilentlyContinue
```

裁剪后约 120 MB（原版 111 MB）。**不要忘了裁 matplotlib / PIL**，否则会多出 25 MB。

## 相关文档

- **`AI修改手册.md`（仓库根目录）★ 动代码前必读**：CubeMX 生成文件禁止手改（21 个文件的清单）、
  GBK 编码规则、文件操作安全（曾因 PowerShell 别名 `rd`=`Remove-Item` 误删 3 个核心文件）、改动验证清单
- `代码架构说明.md`（仓库根目录）：工程整体架构
- **`实时采集手册.md`（本目录）**：不开 VarScope GUI，直接用命令行 OpenOCD + TCL RPC
  实时读固件全局变量。含地址表、结构体字节偏移、完整采集脚本、15 条踩坑记录。
  适合**脚本化 / AI 自动化采集**；日常人工调参仍建议用 VarScope GUI。
- `tests/`：源码仓库里的回归测试
  - `test_auto_cleanup.py` 验证自动清理残留进程
  - `test_openocd_leak.py` 验证进程不泄漏
  - `smoke_history_and_fit.py` 验证历史窗口与右键自适应
  - `e2e_full_pipeline.py` 真实硬件全链路
