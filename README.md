# 黄金矿工 · 四麦轮 C99 控制与 PC 仿真

先运行一次无头验收，看 FL 轮从静止升到 18 rad/s，再打开 VOFA+ 调同一套 PI。PC 物理模型和真机 BSP 共用 `chassis_app_tick()`。默认几何按项目给定的 48 mm 轮径、56 mm 半长和 84 mm 半宽设置。

## Windows 一键运行

在 PowerShell 中进入本工程，任选一条运行。已有可执行文件可直接使用。

```powershell
Set-Location D:\Goldminer\SmartCar22_Mecanum_Control
.\build.ps1                              # 编译、单测、三实验、出图
.\sim_pc\mecanum_sim.exe --live          # 直接启动，默认 JustFloat
```

- 一键编译并进入实时模式用 ` .\build.ps1 -Live `。FireWater 可用 ` .\sim_pc\mecanum_sim.exe --live --proto firewater `。
- 分步复跑依次执行 ` .\tests\test_algo.exe `、` .\sim_pc\mecanum_sim.exe --headless ` 和 `python tools/plot_verify.py`。从项目根目录启动无头程序，CSV 和报告写到当前目录的 `outputs/`。
- 构建自动查找 MinGW GCC 或带 MinGW 系统库的 Clang。编译开关为 `-std=c99 -O2 -Wall -Wextra -Werror -pedantic`。Windows 额外链接 `ws2_32`、`winmm`。可传 `-BuildOnly` 或 `-Compiler <可执行文件>`。
- 绘图使用 Python 3.9+ 和 Matplotlib。已有 Matplotlib 时直接使用；缺少时脚本首次联网，在系统临时目录的 `smartcar22-control-plot` 专用虚拟环境安装。后续出图可离线运行。
- Linux / WSL 可用 `make verify CC=clang` 或 `make verify CC=gcc`，实时入口为 `./sim_pc/mecanum_sim --live`。切换编译器时加 `-B` 强制重编。

[Windows 编译与测试日志](outputs/build.log) · [Clang / POSIX 日志](outputs/clang_posix.log) · [本次无头验收报告](outputs/acceptance.md)

## VOFA+ 零驱动连接

1. 打开 VOFA+，数据接口选 **UDP**。本地地址 `127.0.0.1`，本地接收端口 **1347**；目标地址 `127.0.0.1`，目标端口 **1348**。打开连接，数据引擎选 **JustFloat**。如选择 FireWater，程序端也加 `--proto firewater`。
2. 启动 `mecanum_sim.exe --live`。每 10 ms 会到一帧。前 2 秒在静止状态进行零漂标定；此时目标轮速为 0。分别添加波形控件，先绑定通道 0 和 1，再按下表添加所需通道。
3. 在命令编辑区新建一条 **Str / ASCII** 命令，填写 `mode=step` 并发送。控制台应打印 `OK mode=step`，通道 0 跳到 18，通道 1 随后跟上。UDP 每个数据报可独立携带一条无换行命令，也可用实际 LF 发送多行。
4. 新建四条 **Str** 命令，命令内容分别为下表的模板。拖入四个滑动条，逐个右键选 **绑定命令**，绑定对应模板。右键设置最小值、最大值和步进。滑动时 VOFA+ 会用当前数值替换 `%f`，例如发送 `sp_kp=0.030000`；终端的 `OK` 表示该拍已采用新参数。切到真机 UART 后请在每条命令末尾附加实际 LF（字节 `0A`），不要发送反斜杠和字母 n 两个字符。
5. 发送 `mode=stop` 观察轮速衰减。完全静止后发送 `mode=reset` 回到待机，再发 `mode=square`。图表上可用通道 8、9 查看编码器里程计位置。

| 控件命令 | 默认值 | 建议起步滑动范围 / 步进 | 观察什么 |
|---|---:|---|---|
| `sp_kp=%f` | 0.023 | 0–0.060 / 0.001 | 速度比例增大，起步响应更快；观察超调 |
| `sp_ki=%f` | 0.280 | 0–0.600 / 0.010 | 速度积分消除静差；过大易振荡 |
| `hd_kp=%f` | 0.095 | 0–0.200 / 0.005 | 每度角差产生的修正角速度，单位 (rad/s)/° |
| `hd_kd=%f` | 0.004 | 0–0.020 / 0.001 | 陀螺阻尼，单位 (rad/s)/(°/s) |

速度 PI 的输出是归一化占空比，输入轮速为 rad/s；`ki` 在积分时乘采样周期。调参对四轮同时生效，四个 PI 各自保留动态状态。重启程序恢复代码默认值。[VOFA+ 命令占位符](https://www.vofa.plus/docs/learning/start/data_cmd_parameter/) · [滑动条绑定说明](https://www.vofa.plus/docs/learning/widgets/slider/)

| 通道 | 信号 | 单位 |
|---|---|---|
| 0 / 1 | FL 目标 / 编码器实测轮速 | rad/s |
| 2 / 3 | FR 目标 / 编码器实测轮速 | rad/s |
| 4 | 去零漂积分得到的航向，相对上电静置方向 | ° |
| 5 / 6 | 斜坡后目标 Vx / 编码器正解 Vx | m/s |
| 7 | 编码器正解 Vy，向左为正 | m/s |
| 8 / 9 | 里程计地面坐标 X / Y | m |

JustFloat 每帧 44 字节，前 40 字节为 10 个小端 IEEE-754 binary32，后 4 字节为 `00 00 80 7F`。FireWater 每帧是一行 10 个逗号分隔的十进制数。若看不到波形，先查引擎是否一致、1347 是否已被其他程序占用；若只有波形而无回执，检查命令目的端口是否为 1348，内容是否为 ASCII。[JustFloat 协议](https://www.vofa.plus/docs/learning/dataengines/justfloat/)

## 100 Hz 控制与状态

```text
上电 → CALIBRATING ──200 个连续静止样本通过──→ IDLE
                                                │
                          mode=step / cmd=... / mode=square
                                                ↓
                     RUNNING_STEP / RUNNING_MANUAL / RUNNING_SQUARE
                           方形完成后自动回 IDLE
任意状态 ──mode=stop 或传感器读失败──→ ESTOP
ESTOP ──静止、传感器有效且显式 mode=reset──→ IDLE 或重新标定
```

- **标定**使用样本方差，门限 0.04 (°/s)²。某轮编码器出现计数即重新取样，整窗方差超限也重新取样。上电应保持车身静止，单个陀螺无法区分恒定转动与固定零漂。失去有效传感器数据会急停、清除原参考，恢复后静置建立新原点。
- **手动**使用 `cmd=vx,vy,wz`，单位依次为 m/s、m/s、rad/s。例如 `cmd=0,-0.30,0` 表示向右平移。接受范围为平移每轴 ±2、旋转 ±8。先将平移加速度模长限制为 1.8 m/s²，角加速度限制为 6 rad/s²；再叠加固定 0° 航向 PD。非零 `wz` 是旋转前馈，持续输入时仍有回正力矩。停止发送手动命令后保留最后一条目标，停车请显式发送 `mode=stop`。
- **阶跃**直接给 FL 轮 18 rad/s，其余三路 PWM 保持零。该模式用于架空单轮调速，绕过车体斜坡和航向修正，便于读出内环真实上升时间。
- **方形**从起步里程计位置出发，沿初始地面坐标前、右、后、左各 0.6 m。每拍用编码器正解和 IMU 中点航向积分更新位置，以到顶点的距离减速，巡航上限 0.38 m/s。距离 <4 mm 且估计平移速度 <0.025 m/s 时切边。运行中的模式指令会切换模式，重复发送 `mode=square` 会在当前位置重启方形。
- **急停**在命令解析当拍清速度 PI、清斜坡与目标，四轮 PWM 归零并锁存。普通速度或模式指令不能解锁；同一拍紧跟 stop 的 reset 会被拒绝。未标定时 reset 回标定，已标定时回待机。一阶电机断驱后仍会滑行。
- **键盘**在模拟器控制台按 `1` 阶跃、`2` 方形、`3` 向前 0.25 m/s、空格急停、`r` 复位、`q` 退出。实时调度以单调时钟的绝对期限运行，遇到系统长暂停跳过迟到周期，退出时打印跳过周期数。CSV 采用物理模型时钟。

## 运算与工程入口

| 位置 | 责任与调节入口 |
|---|---|
| `algo/mecanum_kinematics.*` | X 型轮序和坐标见头文件。轮径 48 mm，周长约 150.8 mm；默认最大轮速 42 rad/s，超限四轮等比缩小。实例可通过 `app.geometry` 在启动时设置正的半径、半长、半宽和轮速上限。 |
| `algo/ramp_limiter.*`、`pid_controller.*` | 平移矢量限加速度，四个增量 PI；含角差折返和陀螺阻尼的航向 PD。 |
| `algo/imu_heading.*`、`vofa_protocol.*` | 在线均值/方差、零漂扣除和角度积分；行解析、文本与二进制打包、带临界区钩子的环形缓冲。 |
| `app/chassis_app.*` | 读取传感器 → 里程计 → 状态/命令 → 斜坡 → 航向 PD → 逆解 → 四轮 PI → PWM → 遥测。 |
| `bsp/bsp_chassis.h`、`bsp_port_guide.c` | 接口表、16 位计数回绕、两类 MCU 对接工作页。 |
| `sim_pc/` | `motor_plant.c` 实现电机与底盘；`sim_chassis.c` 把模型封装成 BSP；`main_sim.c` / `vofa_udp_bridge.c` 负责实时时钟、按键、UDP；`headless.c` 记录并判定实验。 |
| `tests/`、`tools/`、`outputs/` | C 算法及状态机测试、真实 UDP 集成测试、Python 出图、原始采样与报告。 |

车体坐标为 x 前、y 左、逆时针转动为正。轮序始终为 FL、FR、RL、RR。令 `turn=(Lx+Ly)·wz`，四轮地面线速度依次为 `vx-vy-turn`、`vx+vy+turn`、`vx+vy-turn`、`vx-vy+turn`。各自除以轮半径得到 rad/s。车体里程计以正解得到的速度和 IMU 航向融合积分，VOFA+ 的位置通道使用该估计量。

## 读懂验收数据

每项实验使用一辆重新上电的虚拟车，前 200 帧走实际标定流程。模型含四种电机增益、死区和时间常数，零输出时自然衰减；16 位计数器保留子脉冲余数，陀螺叠加 0.83 °/s 固定偏置和固定种子的均匀白噪声。模型另加 1.8% 横向速度损失与 0.3% 纵向耦合横漂。控制器只能读 BSP 传感器。

| 实验与数据 | 判定口径 |
|---|---|
| [阶跃 CSV](outputs/step.csv) | FL 编码器首次跨越 10% 至 90% <0.50 s；全段峰值超调 <10%，末 1 s 平均稳态误差 <2%。检查另三轮始终断驱。 |
| [抗扰 CSV](outputs/heading.csv) | 施加角冲量，真实偏航峰值须 >3°。回到 ±1° 用时 <2.0 s，持续保持 ≥0.5 s，末端绝对偏航 <0.3°。 |
| [方形 CSV](outputs/square.csv) | 四个真实顶点误差各 <30 mm，回原点静置 1 s 后误差 <30 mm。全程最大真实航向误差 <2°。随后另起横移，速度 >0.25 m/s 时急停，后续 1 s 最大滑移 <60 mm、额外偏航 <1°、末速 <0.01 m/s。 |

以上时间、位置和制动距离门槛是本工程将“快速、可控、无甩尾”量化后的验收约定。CSV 的 `*_true_*` 是物理真值，`*_odom_*` 与 `yaw_imu_deg` 是控制器估计，`*_ref` / `*_meas` 是各轮目标 / 编码器测量（rad/s）。`time_s` 从标定结束计时，`phase` 区分方形、静置、追加横移和急停。图中向右为 -Y、向前为 +X。

[单轮阶跃与四轮跟踪图](outputs/pid_step_response.png) · [方形轨迹与全程航向图](outputs/square_path_verify.png)

关闭占用 1347/1348 的程序后，可单独运行 `python tests/test_live_udp.py`。它依次启动两次真正的 `--live` 进程，解包波形并按墙钟测频，验证参数回执、模式切换、标定/急停拒动和损坏数据报丢弃。[Windows UDP 实测日志](outputs/live_udp.log)

## 真机接入

1. 将 `algo/`、`app/`、`bsp/bsp_chassis.h` 加入 MCU 工程并设置包含路径。默认 IEEE-754 单精度、C99 数学库和 C 数字区域；FireWater 需要启用浮点 `snprintf`，newlib-nano 常用 `-u _printf_float`。使用 JustFloat 时也要保留命令解析用的 `strtof`。
2. 依据本车原理图分配四路编码器、PWM/DIR、SPI IMU、UART。工作页含 STM32 HAL 的 TIM、SPI、循环 RX DMA、持久 TX DMA 缓冲示例，以及 NXP/TC264 逐飞库的编码器、PWM、IMU 示例。其 `board_*` 与资源表均需替换。具体 MCU 固件由所选厂商工程构建。[移植工作页](bsp/bsp_port_guide.c) · [STM32 UART DMA 示例](https://github.com/STMicroelectronics/STM32CubeF4/blob/master/Projects/STM32446E-Nucleo/Examples/UART/UART_ReceptionToIdle_CircularDMA/readme.txt)
3. 每转计数填**减速箱输出轮实际转一圈得到的有符号计数绝对值**，计入减速比与硬件倍频。PC 默认 4096 CPR。真机使用 `app.encoder_counts_per_turn` 在初始化后填入实测正值。16 位自由运行计数器每拍增量绝对值须 <32768；当 SDK 已缩放或读后清零时，按该接口语义取增量。
4. 上电静置校准。架空检查各轮正转命令对应正编码器增量，俯视逆时针缓慢转动车身时 `gyro_z_dps` 应为正。确认 IMU 量程换算、安装方向和四个滚子朝向，再分别做前、左、逆时针小幅测试。
5. 唯一的 100 Hz 周期任务拥有 `chassis_app_t`，每拍读取一次新样本。UART 接收用单生产者环形缓冲；临界区成对保存/恢复中断状态。发送必须非阻塞且在返回前复制帧，DMA 忙则整帧丢弃并累计 `dropped_frames`。JustFloat 在 100 Hz、8N1 时约需 44 kbit/s，可从 115200 baud 起；FireWater 按最长文本帧另算带宽。
6. 首次落地按真实电源、负载和地面重新测死区、轮速响应、侧滑、急停距离和偏航。PWM=0 的滑行/制动由 H 桥决定。本次实际执行了 PC 编译、协议及模型验收；MCU 引脚资源、板级时序和实车效果仍须现场验证。
