# MC02 开发交接 · a34010f 五轴整机

最近一轮的版本对照、A/B 数据和接续步骤见 [25 Hz MOVE 专项交接](README_MOVE25.md)。

**交接日期：2026-11-29，北京时间。当前开发目录是 `E:/stm32_projects/mc-02-a34010f/stm32project/rm_campus`。** 04:22 已烧录普通五轴 UART7 固定 30 ms 硬件错误恢复窗口版，回读校验通过并复位运行。该版保留 CH9 分档隔离、USB 原始接收镜像、25 Hz MOVE 和逐轴故障隔离。现场单字节 `00` 异常仍待实测。

## 工程与版本

| 目录 | 用途 |
|---|---|
| `E:/stm32_projects/mc-02-a34010f` | 本次从团队仓库克隆的 Git 根。HEAD 分离在 `a34010f1244506937f890e495341f7e50b6e3728`，固件位于其下 `stm32project/rm_campus`。 |
| `E:/stm32_projects/rm_campus` | 先前的五轴开发工程。它有受控轴每 40 ms 重发持位、每台 10 Hz 回读、400 ms 位置过期和另一套杆位分配。 |
| `E:/stm32_projects/rm_campus_servo001` | 独立的 001 单轴副本。普通整机在 CH9 中档用 CH3 控制 001。 |
| `C:/Users/34116/Documents/ChatGPT/rm校赛` | 对话工作区，`tmp` 保存各次烧录的独立镜像、回读数据与 JSON 记录。 |

用户选择了曾在实机验证的 [a34010f 提交](https://github.com/rm-campus/mc-02/commit/a34010f1244506937f890e495341f7e50b6e3728) 作为基线。克隆时逐字节核对了 1684 个受版本控制的文件。与先前五轴工程的源码相比，关节总线编号已经一致，当时无需改号。随后按用户要求在此克隆上先做分档隔离，再打开 USB 监听。此次交接没有重新查询远端 `main`；当前工作树包含该提交之后的本地代码。

接续时在本目录运行 `git status --short --branch` 和 `git diff HEAD`。分档回归文件 [robot_servo_gear_test.c](tests/robot_servo_gear_test.c) 交接时仍未跟踪，普通 `git diff` 不含其内容。以后发布、备份或同步时，连同该测试及本交接文件一起核对。用户分别指定分析、修改、烧录运行和推送的范围。本对话的子智能体约定为 GPT-6.2 Sol，推理强度 high。

## 最后一次实板记录

| 11 月 29 日烧录时间 | 普通五轴镜像 | Flash 载荷 |
|---|---|---:|
| 00:24 | 原样 `a34010f` | 119,280 B |
| 01:20 | 加入 CH9 通信隔离 | 120,780 B |
| 01:40 | CH9 隔离 + USB UART7 原始 RX 监听 | 132,732 B |
| **03:31** | **25 Hz MOVE + 逐轴故障隔离** | **133,996 B** |
| 03:54 | 重刷同一逐轴故障隔离版 | 133,996 B |
| 04:22 | [UART7 固定 30 ms 硬件错误恢复窗口](<C:/Users/34116/Documents/ChatGPT/rm校赛/tmp/mc02-uart7-fixed30-20261129-042200-3xkh9zii/result.json>) | 134,720 B |

- 03:31 校验后复位运行，FreeRTOS 节拍从 902 增至 1405，`xSchedulerRunning=1`。[本次烧录记录](<C:/Users/34116/Documents/ChatGPT/rm校赛/tmp/mc02-move25-axis-isolation-20261129-033051-lw4hy6p6/result.json>)
- 最后一次核对了 MC02 芯片 UID，对应板标识 `374E39523233`。完整回读两个 128 KiB 扇区，共 262,144 B，确认镜像区一致，擦写范围内镜像末尾以后的原有字节也一致。
- 01:40 烧录所用 ELF 的 SHA-256 为 `67158cdeed50387d6a034f68ac54da589df812f54c89cc4a0d2bba9fc272f3a0`。可烧录 BIN 与对应区域回读的 SHA-256 均为 `3d240b0257e215300c353e496a08cd99ed4559b8004cb4342731f7a91cfd56b3`。本轮重新构建的 [整机 ELF](build/RobotControl/rm_campus_robot.elf) 对应当前工作树。
- 01:40 校验后执行了 `reset run`。相隔约 0.5 秒的两次 SWD 读取中，`uwTick` 和 `xTickCount` 均从 903 增至 1407，`xSchedulerRunning=1`。这是烧录当时的运行证据。烧录后电脑当时未枚举出 MC02 虚拟串口，尚无该版实机 USB 输出或机械运动验收记录。[01:40 烧录记录](<C:/Users/34116/Documents/ChatGPT/rm校赛/tmp/mc02-gear-usb-rx-run-20261129-014049-u8s1h1df/result.json>)

## 当前普通五轴的遥控与通信

表中关节名称来自**当前源码**。此前更换肩舵机时的实物记录为 001 新 60 kg 肩、003 ZP45 肘、002 ZP35 腕俯仰。现场后续装配与编号仍待按实物核对；此次克隆采用的是用户指定的源码映射。普通版 005 使用众灵协议。提交标题中的华馨京 U25-M 对应另一个构建预设。

| CH9 | 实际操纵 | MC02 允许新发起的 UART7 通信 |
|---|---|---|
| 上档 +1，绿灯 | CH2 底盘前后、CH4 横移、CH1 转向 | 夹爪基准未建立时，只向 005 发 `#005PRAD!`。首次取得有效限内位置后，上档静默。 |
| 中档 0，蓝灯 | CH2 → 003 肩；CH4 → 002 肘 | 动作、查询、重试均仅针对 **002、003**。 |
| 下档 −1，青灯 | CH2 → 001 腕俯仰；CH4 → 004 腕滚转；CH3 → 005 夹爪；CH1 → 底盘原地转向 | 仅针对 **001、004、005**。底盘转向通过 CAN1。 |
| 等待确认、切档过渡或遥控失联，红灯 | 暂停舵机控制 | 停止发起新事务，包括向旧组补发 `PDST`。已在线路上开始的帧允许自然结束。 |

- **遥控接管。** FS-i6X 经 iA6B、板载反相电路进入 UART5/PD2，100000 baud、8E2。CH1 右横，CH2 左竖，CH3 右竖且不自回中，CH4 左横；CH5/6 是旋钮，CH7～10 是从左至右的四个拨杆。普通整机至少收到 3 个不同有效新帧且首末跨度达到 50 ms，CH9 稳定 30 ms 后确认新档，接管时短鸣约 100 ms。丢帧/失控标志、失步或 100 ms 没有新有效帧均可撤销接管。[接管判定](App/Src/robot_control.c) · [SBUS 驱动](Bsp/Src/fxi6x.c)
- **切档与清零。** 检测到换档即撤销旧档，清零 MCU 的累计目标、待发目标以及上次杆位产生的运动意图。速度由当前杆值逐周期计算。清零不会向舵机发 P0000，舵机可能继续执行切档前已收到的动作。总线在提交发送和处理回包时均检查档位代数。新档每台必须先收到**本次入档后发起的 PRAD** 的有效回复，以实测 P 建立初始目标，再从下一完整控制周期推进。[目标计算](App/Src/robot_servo.c) · [UART7 事务调度](App/Src/servo_app.c)
- **夹爪。** 每次上电先将夹爪放在预期全开位置，再拨上档采集 `P_boot`。直接进入下档时，两个腕轴可以工作，005 在取得上档基准前只读。以后每次进入下档，用本档新测的夹爪位置计算当前闭合比例，CH3 从正侧或负侧经过对应杆位后接管。目标为 `P_boot + abs(CH3)/660 × (P_closed − P_boot)`。当前 `ROBOT_GRIPPER_CLOSED_P=2500` 取自协议上限，真实机械闭合点和方向仍需标定。[夹爪参数](App/Inc/robot_control_config.h)
- **速率与限位。** 关节默认方向 +1，满杆目标按 30°/s 推进，每 20 ms 计算一次（50 Hz）。整数目标 P 变化时才发 MOVE，同一 ID 最短间隔 40 ms（最高 25 Hz），帧内名义运动时间为 `T0040`。活动档内在线舵机的位置轮询目标仍为每台约 50 ms（20 Hz）。普通分档预设的位置年龄门槛为 300 ms，达到门槛或连续 3 次位置查询失败即判离线。普通应答窗口 20 ms，模式查询通常 100 ms，超时恢复静默 30 ms。003 允许 P834～2166，其余四轴表内为 P500～2500。已确认模式 3/4 按 180°换算，其余情况按 270°估算步长。连续旋转模式下，P/T 无法保证物理角度或轴速。[舵机配置](App/Inc/servo_config.h)
- **底盘。** FDCAN1 经典 CAN 1 Mbit/s，1 ms 四轮独立速度 PI，一帧 `0x200` 发送四路电流。上限 400 轮端 rpm、每轮 ±9.5 A、轮反馈过期 100 ms。轴距/轮距仍为占位值，纯转按轮端比例，上档和下档满杆分别约 400 和 133 rpm。底盘的限流和温度保护作用于 C620/M3508。机械臂采用直接关节控制，速度 IK 和 Flash 离线日志属于其它配置。[底盘与档位参数](App/Inc/robot_control_config.h) · [电机参数](App/Inc/motor_debug_config.h)

## USB 监听与现场验收

当前普通版的 `SERVO_ROBOT_GEAR_ISOLATION=1`、`SERVO_RX_TRACE_ENABLE=1`、`SERVO_STATUS_ONLY=0`。UART7 是 PE7/AF7、P13-3、TX/RX Swap、开漏、115200/8N1 单线半双工；P13-2 为地。舵机动力电源与 MCU 共地。USB CDC 走妙板自己的 USB 数据口。[编译开关](App/Inc/servo_config.h) · [接线资料](SERVO_INTEGRATION.md)

1. 接妙板 USB **数据口**和数据线。Windows 中按本次枚举结果选择 COM，可用 VID/PID `0483:5740` 核对，COM 号由系统分配。串口助手可选 115200、8N1、ASCII。普通整机自动输出镜像，丢弃电脑发来的所有命令，包括 `servo_status`；USB 的波特率选项不会改变 UART7 的物理速率。
2. 等待档、失联或已取得夹爪基准的上档，若没有实际接收字节，已枚举的 COM 也会安静。在摇杆回中、确认机械行程的情况下进中档，观察 002/003 的位置回复；已建立夹爪基准后再核对下档的 001/004/005。诊断时区分“系统未枚举 COM”和“COM 已连接但没有 RX”。
3. `SERVO_RX` 的 `HEX` 与 `ASCII` 来自协议解析前的接收字节。`seq` 是字节偏移，`n` 是片段长度，`tx` 是最近发送完成的一条指令，`dt_ms` 是该次发送完成到片段首字节的时间差。监听环 64 段，每段最多 48 字节，`lost` 反映监听缓冲的缺口。MOVE 通常无回复，RX 镜像不能还原每一条 TX。验证切档后实际出线的全部地址应抓 UART7 的 S 线；定位推杆延迟应同步采集 UART5 有效杆量、UART7 首条对应 MOVE 和实轴起动。[USB 协议与样例](COMMUNICATION_PROTOCOL.md) · [接收捕获](Bsp/Src/servo_uart.c) · [USB 输出](App/Src/servo_usb.c)

台架 `Debug` / `Release` 可用 `servo_status`、`servo_test_001_1` 和 `servo_test_001_2` 等点动命令。`RobotControlTelemetry` / `RobotControlFashionStar` 输出 50 Hz 的 `servo_wave:`，沿用基线的分档策略。普通五轴的严格隔离和 RX 监听使用 `RobotControl`。[构建预设](CMakePresets.json)

## 构建、验证与 CLion

在上述固件目录运行：

```powershell
cmake --preset RobotControl
cmake --build --preset RobotControl
python -B tests/run_robot_motion_tests.py
python -B tests/run_robot_link_tests.py
```

本机 CMake 在 `E:/CLion/CLion 2026.2.2/bin/cmake/win/x64/bin/cmake.exe`，Ninja 在同一 CLion 安装的 `bin/ninja/win/x64`，ARM GCC 在 `E:/DevEnv/GNU-tools-for-STM32/bin`。主机测试可通过 `--cc` 指定 CLion 的 `bin/mingw/bin/gcc.exe`。普通预设的 `build/RobotControl/CMakeCache.txt` 应显示 `ROBOT_CONTROL_PROFILE=ON`，`SERVO_STATUS_ONLY`、`ROBOT_SERVO_TELEMETRY`、`ROBOT_FASHIONSTAR_GRIPPER` 均为 OFF。

- **CLion 下载。** 本机选中 `RobotControl - RobotControl` 和 `STM32H723 ST-Link`，OpenOCD 使用克隆内的 [openocd_stlink.cfg](openocd_stlink.cfg)，SWD 1800 kHz，下载后复位运行。以前失败时选中的是普通 CMake 应用和 Debug 预设，控制台报 `could not connect` 和 `monitor command not supported by this target`。本机 `.idea` 下的烧录配置受 Git 忽略，重新克隆到其他路径时需重新核对。上一版已在 CLion 内验证编译，实板回读来自独立 OpenOCD 流程。
- **此前已完成的验证。** 分档隔离和 USB 镜像版本的普通、Debug、Telemetry 和 FashionStar 构建通过。主机夹具截获交给模拟 HAL 的发送帧，覆盖组外地址、夹爪基准与重入、跨档回包和在途帧，以及普通版 USB 镜像、背压、重连和关闭宏。台架命令、波形输出、USB 队列及底盘也有对应回归。[整机回归脚本](tests/run_robot_motion_tests.py) · [分档与镜像用例](tests/robot_servo_gear_test.c) · [USB 队列测试](tests/run_usb_serial_tests.py) · [底盘测试](tests/run_motor_debug_tests.py)
- **首次 25 Hz 调整的历史验证。** 七个 CMake 预设均构建通过。当时的普通整机 Flash 载荷为 132,788 B，BIN SHA-256 为 `0ec2f3e932d2b7611dcd50f601bee413d9326b28091ba251b837b9add009d31e`。当前多轴故障隔离版的镜像标识与验证见 [最新交接](README_MOVE25.md)。模拟 HAL 下，002、003 从 P1500 同时满杆 1 秒，每轴成功发送的 MOVE 由 50 条降至 25 条；回中排空后两版均到 P1722（270° 模式）和 P1833（180° 模式）。静置 1 秒两轴各有 20 次 PRAD、0 条 MOVE。已覆盖查询在途时只发最新目标、跨档限频、300 ms 反馈年龄与连续三次失败两条独立判定。[主机测试结果](<C:/Users/34116/Documents/ChatGPT/rm校赛/tmp/a340-move25-ab-20261129-020550/final-test-robot_motion.txt>)
- **现场待验证。** 取得真实 USB 枚举及串口样本，再检查两档实轴行为、夹爪机械端点及推杆延迟。以后烧录时，从当次 ELF 确认 Flash 范围、向量表与运行符号地址。
