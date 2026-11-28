# 新对话交接 · MC02 普通五轴 RobotControl · 25 Hz MOVE

带换档锁存和限时重入读位的遥控组帧版本另见 [RobotControlFactoryGroups 操作说明](ROBOT_FACTORY_GROUPS.md)。这里记录原 `RobotControl` 回读预设的历史。

**2026-11-29，北京时间。当前固件目录为 `E:/stm32_projects/mc-02-a34010f/stm32project/rm_campus`。04:22 已烧录 UART7 固定 30 ms 恢复窗口版，回读两个 Flash 扇区共 262,144 字节，逐字节校验通过后已复位运行。FreeRTOS 节拍从 904 增至 1409。** [本次烧录记录](<C:/Users/34116/Documents/ChatGPT/rm校赛/tmp/mc02-uart7-fixed30-20261129-042200-3xkh9zii/result.json>)

## 本机 UART7 固定等待版

普通五轴预设在首次 UART7 硬件错误时释放单线并记录 tick。经过 30 ms 后，总线任务尝试一次硬件恢复。恢复失败则间隔 30 ms 重试，成功后按 1 ms 总线空闲规则调度。单纯应答超时仍可监听迟到字节。硬件隔离期间不会采样 UART7，先前已捕获的 USB 监听数据仍可发送。

调试器中 `published.uart.quiesced` 表示硬件已隔离，`published.uart.first_error_ms` 是最近一次隔离的起始 tick，`published.uart_recovery_attempts` 统计启动后实际恢复尝试次数（包含失败重试）。[本机整机 ELF](build/RobotControl/rm_campus_robot.elf) 的 SHA-256 为 `c67435be24418e1e7f2f686cfd0926b4289f8b16eb5c920abf4b14a9345f1ec8`，BIN 为 134,720 字节，SHA-256 为 `627d3ba4c8f508e3b9a381f92d209c1dc97c20969373045e92bfbde8025cb8fc`。[模拟 HAL 回归入口](tests/run_robot_motion_tests.py)

## 固定等待版之前的烧录记录

| 项目 | 03:31 烧录、03:54 重刷 | 前一版（01:40） |
|---|---|---|
| 功能 | CH9 分档隔离、USB `SERVO_RX`、25 Hz MOVE、逐轴故障隔离 | CH9 分档隔离、USB `SERVO_RX`、50 Hz MOVE |
| 目标计算周期／同轴 MOVE 最短间隔 | 20 ms／40 ms | 20 ms／20 ms |
| 普通遥控运动帧名义 T | `T0040` | `T0020` |
| 活动轴位置回读周期／反馈过期门槛 | 约 50 ms／300 ms | 约 50 ms／200 ms |
| Flash 载荷 | 133,996 字节 | 132,732 字节 |
| BIN SHA-256 | `45d431c035211022123b881b241eaafc81371c9f96e0a9d1c0531ac716386754` | `3d240b0257e215300c353e496a08cd99ed4559b8004cb4342731f7a91cfd56b3` |

03:54 所用 ELF 的 SHA-256 为 `b78af1c1fa777cef5dd7a6934333a787d58a0cb6beade19848b30c015f13f353`。01:40 的记录对应板标识 `374E39523233`，回读两个 128 KiB 扇区均一致，复位后 FreeRTOS 节拍从 903 增至 1407。[01:40 烧录记录](<C:/Users/34116/Documents/ChatGPT/rm校赛/tmp/mc02-gear-usb-rx-run-20261129-014049-u8s1h1df/result.json>)

03:31 回读的 133,996 字节固件与当时烧录的 BIN 的 SHA-256 一致，两个扇区均逐字节校验通过。复位后 FreeRTOS 节拍从 902 增至 1405，调度器保持运行。[03:31 实板记录](<C:/Users/34116/Documents/ChatGPT/rm校赛/tmp/mc02-move25-axis-isolation-20261129-033051-lw4hy6p6/result.json>)

Git 根为 `E:/stm32_projects/mc-02-a34010f`，HEAD 分离在 `a34010f1244506937f890e495341f7e50b6e3728`。分档隔离、USB 监听、MOVE 限频和多轴故障隔离均在未提交工作树中。接续时运行 `git status --short --branch` 与 `git diff HEAD`，并核对未跟踪的 [分档回归文件](tests/robot_servo_gear_test.c) 和交接文件。另一个 `E:/stm32_projects/rm_campus` 五轴工程采用 25 Hz 周期持位重发、10 Hz 位置回读和 400 ms 过期；`E:/stm32_projects/rm_campus_servo001` 是 001 单轴副本。本轮使用 a34010f 克隆。

## 当前控制规则

- `SERVO_RC_PERIOD_MS=20U` 决定目标计算周期，满杆按 30°/s 积分。`SERVO_MOVE_INTERVAL_MS=40U` 决定每个 ID 的发帧最短间隔和普通遥控 MOVE 的名义 T。每轴独立计时，冷却从 UART 成功接受 MOVE 时的毫秒 tick 起算，跨档仍有效。整数 P 发生变化才入队，等待期间同轴只保留最新目标。回中后最后一条已经产生的目标可以发完，随后静置不会定时重发。[配置宏](App/Inc/servo_config.h) · [遥控目标生成](App/Src/robot_servo.c) · [UART7 调度](App/Src/servo_app.c)
- 用户已确认“300”指**舵机位置反馈年龄 300 ms**。健康时每台活动轴仍以约 20 Hz 回读；连续三次位置查询失败也可提前判离线。遥控器无有效帧 100 ms 的失联保护独立生效。UART7 保持 115200、8N1。本轮节拍改动只用于普通分档整机。
- **CH9 上档**用 CH2、CH4、CH1 控制底盘前后、横移、转向。夹爪先置于预期全开位置，上档只向 005 发 `PRAD` 取得本次上电的开度基准，成功后上档静默。**中档**仅访问 002 肘（CH4）、003 肩（CH2）。**下档**仅访问 001 腕俯仰（CH2）、004 腕滚转（CH4）、005 夹爪（CH3），CH1 仍可通过 CAN 控制底盘原地转向。直接开机进下档时，005 在取得上档基准前只读。关节名称依据当前源码，实物换装记录见 [整机总交接](README_HANDOFF.md)。
- 换档撤销旧目标与待发帧。等待及失联期间停止发起新的 UART7 事务，退出时也不给旧组补发 STOP；舵机可能继续执行切档前已收到的运动。重新进档后，每台从本档新 `PRAD` 的实测位置接管。003 的软件范围是 P834～2166，其余设备表范围是 P500～2500；005 的闭合端 P2500 尚待机械标定。

## 多轴掉线与恢复

普通整机按轴处理失联与停止。故障轴清除旧目标，重新收到本档有效且在限位内的位置后，从实测位置接管。健康轴仍可更新和发送 MOVE。位置查询按反馈年龄安排，首次进档、重连时的 ID／模式／版本查询，以及失联轴的探测，都要给健康轴预留回读时间。持续噪声占用 UART7 时，调试器可查看 `published.rx_quiet_wait_ms`、`published.rx_quiet_wait_max_ms` 和各 `published.device[i].position_age_ms`（单位 ms，位置从未读到时为 `UINT32_MAX`）。

模拟下档屏蔽 004、005 的应答，001 持续回读并运动。屏蔽全部下档 PMOD 回复时，三台的位置均保持在线。中档持续 360 ms 每毫秒收到一个杂字节时，两轴因位置过期暂停，遥控档位和接管次数保持稳定。噪声消失后，两轴在 160 ms 的观测窗口内重新取得位置并恢复 MOVE。注入 SBUS failsafe 仍会进入 WAIT。[故障注入测试](tests/robot_servo_gear_test.c)

## MOVE 降频时的 A/B 验证

同一套主机夹具分别运行改前和改后的源码，以模拟 `HAL_UART_Transmit_IT` 成功接受的帧计数。中档两轴从 P1500 同时满杆一秒，然后回中并给最后一个待发目标 100 ms 排空，再静置一秒。

| 观测量 | 改前 | 改后 |
|---|---:|---:|
| 持杆一秒，每轴成功发送 MOVE | 50 条 | 25 条 |
| 回中排空窗口，每轴额外发送 | 0 条 | 1 条末目标 |
| 同轴最短实发间隔（模拟 HAL） | 20 ms | 40 ms |
| 排空后的 002／003 目标 P | 1722／1833 | 1722／1833 |
| 稳定静置一秒，每轴 MOVE／PRAD | 0／20 条 | 0／20 条 |

002 模拟为 270° 模式，003 为 180° 模式，两者的目标位移均约为 30°。实轴带载速度和实际起动延迟仍需现场测量。[改前数据](<C:/Users/34116/Documents/ChatGPT/rm校赛/tmp/a340-move25-ab-20261129-020550/evidence/before.json>) · [改后数据](<C:/Users/34116/Documents/ChatGPT/rm校赛/tmp/a340-move25-ab-20261129-020550/evidence/after.json>)

七个 CMake 预设均已构建通过。回归覆盖不同轴可以在同一 40 ms 窗口发送、另一轴 PRAD 在途时只发最新待发 P、快速切档不漏发旧组动作、跨档同轴限频、299/300 ms 位置年龄边界以及三次连续失败。USB 原始镜像和背压、台架与波形、遥控链路及底盘 CAN 回归也已通过。[测试入口](tests/run_robot_motion_tests.py) · [整机测试输出](<C:/Users/34116/Documents/ChatGPT/rm校赛/tmp/a340-move25-ab-20261129-020550/final-test-robot_motion.txt>)

## 下次接续

1. CLion 打开本文件所在的固件目录，选择 `RobotControl - RobotControl`。本机烧录配置为 `STM32H723 ST-Link`，点击运行会下载后复位。仅需本机验证时，在固件目录执行 `cmake --build --preset RobotControl` 和 `python -B tests/run_robot_motion_tests.py`。[工具路径与构建说明](README_HANDOFF.md)
2. 固定等待版的实板恢复时序与带载操作待验证。烧录、运行、推送分别按用户当次指示进行。若要求烧录，先核对当次 ELF 和镜像大小，按实际涉及的 Flash 扇区回读校验。
3. 现场仍需确认妙板 USB 数据口枚举（`0483:5740`），在中档或下档取得真实 `SERVO_RX`。普通整机忽略电脑输入，包括 `servo_status`。上档建立基准后可能没有 RX 输出。要量所有 MOVE 的发送间隔，应抓 UART7 S 线；MOVE 通常没有应答，USB 接收镜像只记录实际收到的字节。[USB 协议](COMMUNICATION_PROTOCOL.md)
