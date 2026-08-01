# MSPM0G3507 八路红外循线底盘

本项目是 2026 年电赛赛区赛 H 题“车载平衡滚球运动控制系统”的底盘程序。
MSPM0G3507 负责八路红外循线、双轮速度控制、A 点启停线识别和单圈计时；
滚球视觉与摆杆控制不在本仓库的闭环内。

## 赛题对应关系

- 赛道由两段 1.5 m 直线和两段半径 0.5 m 的半圆组成，周长约 6.14 m。
- A 点有一条长 5 cm、线宽约 1.8 cm 的横向黑色启停线。
- 小车必须按键启动并顺时针行驶。
- 基础停车项要求单圈不超过 20 s、停车偏差不超过 2 cm。
- 其余动态滚球项目要求单圈不超过 30 s。
- 140 mm/s 低速基线已实车稳定完成整圈，耗时约 51 s，A 点停车偏差可忽略。
- 180 mm/s 旧逻辑实测暴露出明显直线摆动和弯道转向滞后；因此曾回到 140 mm/s 验证
  直接加权 PD 的控制基线。新逻辑已在 140 mm/s 下稳定完成 51.366 s 整圈，
  160 mm/s 又以 45.491 s 稳定完成整圈并正常停车。无滤波直接 D 的 180 mm/s
  首圈用时 40.706 s，但出现 3 次 X8 单探头极限状态，因此暂不继续提速。
  随后的滤波 D 试验使慢振荡逐渐放大，并出现 2 个日志采样周期丢线，现已撤销。
  170 mm/s 在当前加权控制下仅运行 13.369 s 就因 X1/X8 往复震荡而丢线，当前退回
  已实车完成 45.491 s 整圈的 160 mm/s；新组合在 160 mm/s 下仍于 13.789 s 丢线，
  证明速度不是根因。中心 D 死区试验在 13.881 s 再次以相同模式失效；成功与失败
  日志的目标轮速相同，当前恢复成功版 X1～X7 的 20 ms 输入迟滞以隔离传感器毛刺。
  恢复迟滞后的两次测试仍在约 14 s 出现 X1/X8 往复并丢线。旧 500 ms 日志还会把
  不同 10 ms 周期的红外、控制指令和电机反馈拼在同一行，因此当前版本保持所有
  控制参数不变，改用带采样序号的诊断追踪。追踪发现电机 UART 逐字节等待使外环
  实际只有约 32 Hz，修复后已恢复稳定 100 Hz；随后一次 13.87 s 丢线日志进一步
  证明左右轮稳态响应接近镜像，主要问题是失败版把已验证的转向增益随速度放大，
  并取消了成功版的 X4/X5 直行死区。当前只恢复这两项已实车验证的控制轮廓。

## 已确认硬件

| 模块 | 配置 |
|---|---|
| 主控 | MSPM0G3507，32 MHz |
| RTOS | FreeRTOS，1 kHz tick |
| 巡线模块 | 八路数字红外，白=1、黑=0 |
| 探头方向 | X1 在车头视角左侧，X8 在右侧 |
| 探头引脚 | X1～X4：PA14～PA17；X5～X8：PB6～PB9 |
| 启动按键 | PA18，内部下拉，程序按高电平按下处理 |
| 电机通信 | UART1，PA8 TX、PA9 RX，115200 8N1 |
| 左轮 | 驱动板 M4，正速度为前进（实车已确认） |
| 右轮 | 驱动板 M2，正速度为前进（实车已确认） |
| 电机 | MG513，500 线，30:1，12 V |
| 轮径 | 67 mm |
| 调试串口 | UART0，PA10 TX、PA11 RX，115200 8N1 |

八路红外模块上电后需要至少 20 s 稳定。程序在此期间保持电机停止，
稳定完成且检测到按键“先释放、再连续按下 30 ms”后才允许运行。

## 控制数据流

```text
X1～X8 GPIO
  → line8_gpio.c 读取电平
  → line8_filter.c 对 X1～X7 做 20 ms 迟滞，对容易误报的 X8 做 30 ms 确认
  → line8_reg.c 生成 line mask、active_count、加权位置和误差
  → task_telemetry.c 在完整更新后发布带序号的一致快照
  → line_follow_logic.c 进行图案分类和直接外环 PD
  → task_control.c 管理预热/启动/运行/结束/丢线状态
  → motor_driver_uart.c 发送 $spd:0,右轮,0,左轮#
  → 驱动板内部速度 PID
  → MG513 左右轮
```

加权位置范围为 0～7000，中心为 3500：

- 误差小于 0：黑线在车体左侧，左轮减速、右轮加速。
- 误差大于 0：黑线在车体右侧，左轮加速、右轮减速。
- 普通轨迹：通常 1～2 个探头检测到黑线；叠加 X8 误触时最多约 3 个。
- A 点横向启停线：至少 4 个探头同时检测到黑线，兼容斜向通过。
- 丢线：8 个探头全白；短暂按最后方向低速搜索，连续 80 ms 后停车。
- X1～X7 连续 20 ms 黑线才确认，连续 20 ms 白底才释放，拒绝单周期毛刺。
- 容易误报的 X8 连续 30 ms 黑线才确认，连续 20 ms 白底后释放。

外环不使用积分项。八路数字探头的误差本身是离散跳变，且驱动板已经有
轮速积分闭环；再叠加未限幅的外环积分会造成直线摆动和丢线后的积分饱和。
X1～X8 分别使用 0、1000、2000、3000、4000、5000、6000、7000 的位置权重，
相对中心 3500 形成 -3500～+3500 的单调误差。已成功跑圈的控制轮廓把
X4=-500、X5=+500 都归入直行死区；从 X3/X6 开始按离中心距离逐级增强转向，
避免车仍在中心附近时不断反向修正。
数字探头的位置会阶跃变化，D 项只使用当前与上一 10 ms 周期的位置差。曾尝试
对 D 项增加 α=0.5 低通，但实车证明额外相位滞后会导致直线慢振荡逐渐放大，
因此已经撤销，不把滤波状态带到后续周期。
从外侧探头回到 X4/X5 直行死区时，单周期 D 项会短暂给出反向差速，用来制动
尚未消失的转向趋势；下一周期即恢复等速，不额外引入滤波滞后。
实车进一步证明，左右轮目标速度的外层斜坡也会与电机板内部速度 PID 形成双重
滞后：直线摆动逐渐到达 X1/X8，进入半圆时又因内轮降速不及时而出线。因此外环
必须在当前 10 ms 周期直接下发目标轮速，不再叠加软件斜坡或其他延迟环节。
P、D、弯道降速、最低跟踪速度和最大修正保持为已跑通 140/160/180 mm/s 日志中
使用的固定值；提速只改变直行基速，不再同比放大转向，避免高车速时过度修正。

控制结构参考：

- [Pololu QTRSensors PID 使用说明](https://pololu.github.io/qtr-sensors-arduino/md_usage.html#pid-control)
- [Pololu 3pi+ 2040 官方开源巡线示例](https://github.com/pololu/pololu-3pi-2040-robot/blob/master/micropython_demo/line_follower.py)

## 单圈状态机

```text
WARMUP
  └─ 上电满 20 s → WAIT_START

WAIT_START
  └─ 按键消抖且当前能看到黑线 → RUNNING

RUNNING
  ├─ 电机开始运行满 5 s 后，终点检测才会被使能
  ├─ 再次出现经探头滤波确认的 A 横线（≥4 路）→ FINISHED 并停车
  └─ 连续丢线 80 ms → LINE_LOST 并停车
```

控制状态编号会出现在 UART0 日志中：

| 编号 | 状态 |
|---:|---|
| 0 | 传感器预热 |
| 1 | 等待启动 |
| 2 | 正在运行 |
| 3 | 完成一圈 |
| 4 | 丢线停车 |

## 电机板配置

程序启动时配置：

- `$mtype:3#`
- `$deadzone:1810#`
- `$mline:500#`
- `$mphase:30#`
- `$wdiameter:67#`
- `$mpid:0.800,0.060,0.500#`
- `$upload:0,1,0#`

`$spd` 参数直接使用 mm/s。左轮目标写入 M4，右轮目标写入 M2；
MTEP/MSPD 反馈也按 M4=左轮、M2=右轮回填日志和里程数据。
编码器上传只启用 10 ms 增量 MTEP，使 100 Hz 生产速率与 100 Hz
接收任务匹配，避免原先三路上传造成 UART 队列持续溢出。

nRST 只复位 MSPM0，不会复位独立供电的电机板。初始化因此会先发送零速、
关闭电机板上一次遗留的自动上传并清空接收队列；电压握手会跳过途中收到的
MTEP/MSPD 帧，失败时最多重试 3 次，避免复位后控制任务因误收遥测帧而不启动。

## 关键任务周期

| 任务 | 周期 |
|---|---:|
| 八路 GPIO 同步 | 10 ms |
| 巡线控制 | 10 ms |
| 电机编码器同步 | 10 ms |
| 调试日志（运行中） | 10 ms |
| 调试日志（等待/停车） | 500 ms |
| IMU 同步 | 100 ms |

等待和停车状态仍输出原来的可读状态行。进入运行状态后先输出 `TRACE v1`，随后每个
控制周期输出一条 CSV：

```text
T,cseq,run_ms,lseq,mask,err,ctrl,act,cmdL,cmdR,mseq,wheelL,wheelR,d10L,d10R,ring_drop,uart_drop
```

- `cseq`：控制周期序号；不连续表示该周期没有出现在串口文件里。
- `lseq` / `mseq`：完整红外样本和完整电机反馈样本的序号，避免跨周期拼接字段。
- `mask`：十六进制红外掩码；`err` 是本周期实际送入控制器的位置误差。
- `ctrl`：控制器内部误差；短时丢线时会保留最后方向，因此可能与 `err=0` 不同。
- `act`：`S` 表示实际发送速度指令，`X` 表示实际发送停车指令。
- `cmdL/R` 与 `wheelL/R`：实际目标轮速与最新实测轮速，单位均为 mm/s。
- `d10L/R`：该电机样本的 10 ms 编码器增量。
- `ring_drop`：控制追踪缓冲覆盖数；`uart_drop`：UART0 忙或格式失败造成的输出丢样数。

诊断时重点比较 `(cmdL-cmdR)` 和随后若干行 `(wheelL-wheelR)` 的方向及延迟。
如果目标差速已经反向而实测差速长时间保持旧方向，问题更接近电机板速度环或
机械响应滞后；如果目标差速本身先于红外误差快速反复翻转，再检查外环 D 项。

## 构建

```powershell
cargo run --manifest-path build_tool/Cargo.toml
```

输出文件：

- `Debug/empty.out`
- `Debug/empty.hex`
- `Debug/empty.map`

### PA10/PA11 独立串口接收测试

下面的诊断镜像与巡线程序完全分离，只初始化 UART0，不启动 FreeRTOS，
也不初始化巡线、I2C、UART1 或电机控制：

```powershell
cargo run --manifest-path build_tool/Cargo.toml --release -- --uart0-rx-test
```

输出文件为 `Debug/uart0_rx_test.out` 和 `Debug/uart0_rx_test.hex`。烧录并重新上电后，
115200 8N1 串口应首先收到：

```text
# UART0_RX_TEST READY PA10=TX PA11=RX BAUD=115200
# SEND ASCII TEXT FOLLOWED BY CR OR LF
```

电脑发送 `TEST123` 并附带 CR 或 LF 后，应收到类似：

```text
# RX_LINE:1 LEN:7 TOTAL:8 DATA:TEST123
```

- 能看到 `READY` 但没有 `RX_LINE`：PA10 上行正常，故障在无线下行、模块 TX 到
  PA11 的接线或 PA11 电气输入路径。
- 能看到 `RX_LINE`：PA11 与无线双向链路正常，再检查正式固件的接收任务和协议。
- 连 `READY` 都没有：先检查 PA10、波特率、模块配对和串口号。

诊断固件不会向电机板发送停车命令，烧录前应确认电机板最后指令为零并架空驱动轮。
测试结束后重新运行普通构建命令并烧录 `Debug/empty.out`，即可恢复巡线固件。

无硬件依赖的巡线、探头消抖和电机映射测试位于 `tests/`。如果电脑上安装了 Zig：

```powershell
zig cc -std=c11 -Wall -Wextra -Werror -Isrc `
  tests/line_follow_logic_test.c src/software/line_follow_logic.c `
  -o line_follow_logic_test.exe
./line_follow_logic_test.exe

zig cc -std=c11 -Wall -Wextra -Werror -Isrc `
  tests/line8_filter_test.c src/software/line8_filter.c `
  -o line8_filter_test.exe
./line8_filter_test.exe

zig cc -std=c11 -Wall -Wextra -Werror -Isrc `
  tests/motor_channel_map_test.c src/software/motor_channel_map.c `
  -o motor_channel_map_test.exe
./motor_channel_map_test.exe

zig cc -std=c11 -Wall -Wextra -Werror -Isrc `
  tests/control_trace_test.c src/software/control_trace.c `
  -o control_trace_test.exe
./control_trace_test.exe

python tests/motor_uart_tx_source_test.py -v
python tests/line_follow_profile_source_test.py -v
```

## 实车调试顺序

### Auto PID 整圈调参模式

当前固件在 `src/include/app_tasks.h` 中启用了
`LINE_PID_TUNING_ENABLED=1`，用于对接
`E:\项目\大一下\IT杯电赛\auto PID` 的
`mspm0_line_follower` 硬件 profile。调参对象仅为 100 Hz 巡线外环；
电机驱动板的速度内环 PID 保持 `0.8 / 0.06 / 0.5` 不变。

UART0（PA10 TX / PA11 RX，115200 8N1）的每轮数据为：

```text
# RUN_START
timestamp_ms,0,-line_error,steering_mm_s,line_error,p,i,d
...
# RUN_END:FINISHED|LINE_LOST|HOST_STOP|RUN_TIMEOUT|CONTROL_FAULT
```

上位机可在停车状态发送：

```text
SET P:14 I:0 D:30
STATUS
STOP
```

控制环保持 100 Hz，调参 CSV 为适配无线串口降采样到 20 Hz；停车样本始终
立即发送，不参与降采样。每条有效命令都会返回如下回执，上位机必须收到匹配
的 `ACK` 才能继续，运行中发送 `SET` 会收到 `NACK`：

```text
# ACK:STATUS seq:1 state:1 P:14.000 I:0.000 D:30.000
# ACK:SET seq:2 state:1 P:14.000 I:0.000 D:30.000
# ACK:STOP seq:3 state:5 P:14.000 I:0.000 D:30.000
# NACK:SET seq:4 state:2 P:14.000 I:0.000 D:30.000
```

固件拒绝越界参数（`P > 25`、`I > 0.5`、`D > 50` 或任一负值），
也拒绝运行中改参。丢线、主机 `STOP`、完成一圈或连续运行 60 秒都会停车；
独立的高优先级监护任务还会在控制心跳中断 250 ms 时锁存停车，锁存解除前
电机驱动层拒绝任何非零速度或 PWM 命令。
工具只在收到 `RUN_END` 后分析本圈并产生下一组参数。每轮看到工具输出
`Applied new PID parameters` 后，把车放回 A 点并按正常启动键开始下一圈。

调参结束并固化最佳参数后，应把 `LINE_PID_TUNING_ENABLED` 改为 `0`，
恢复比赛用的详细 trace 日志并重新构建。

1. 电机映射已确认：M4 左轮、M2 右轮，正速度均向前。
2. 手持黑线依次移到 X4、X5、X3、X6，确认 X4/X5 均为左右等速，X3/X6
   开始产生方向相反且大小对称的轮速差。
3. 当前先保持 160 mm/s、外环基线 `14 / 0 / 30`、探头迟滞和电机板 PID
   全部不变，让 Auto PID 采集一整圈基准 CSV；每秒应约有 20 条记录。
4. 检查起点横线能正常驶离，并在下一次经过 A 时停车。
5. 测量传感器阵列到车身指定测试点的纵向距离和实际停车偏差。
6. 确定均匀巡航稳定上限后，改为直线提速、弯道降速，而不是继续整体提速。

当前版本是第一轮安全调试固件，不应直接以最高速度测试。停车误差必须结合
传感器安装位置和实车制动距离标定；赛题要求的 2 英寸以内显示装置也尚未接入。
