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
- 当前默认巡航速度为 140 mm/s，目标是先验证直接 PD 的阻尼效果，理论单圈约 44 s；
  稳定后需要逐步提高到约 330 mm/s 才能冲击 20 s 项。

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
  → line8_filter.c 对数字输入积分消抖（X8 使用更严格确认阈值）
  → line8_reg.c 生成 line mask、active_count、加权位置和误差
  → line_follow_logic.c 进行图案分类、中心死区和直接外环 PD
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
- X1～X7 连续 20 ms 黑线才确认；容易误报的 X8 连续 30 ms 才确认。
- 已确认的黑线需连续 20 ms 白底才释放，抑制边缘抖动。

外环不使用积分项。八路数字探头的误差本身是离散跳变，且驱动板已经有
轮速积分闭环；再叠加未限幅的外环积分会造成直线摆动和丢线后的积分饱和。
X4 或 X5 单独检测到黑线均进入中心死区并直行；偏离中心后直接使用当前
位置误差及其单周期差分，D 项负责在回到中心时提前撤销转向。

控制结构参考：

- [Pololu QTRSensors PID 使用说明](https://pololu.github.io/qtr-sensors-arduino/md_usage.html#pid-control)
- [Pololu 3pi+ 2040 官方开源巡线示例](https://github.com/pololu/pololu-3pi-2040-robot/blob/master/micropython_demo/line_follower.py)
- [八路数字传感器赛道实测实现](https://github.com/samannoy/Line-Follower-Robot-8-sensor/blob/master/Linefollower_race_track/Linefollower_race_track.ino)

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
| 调试日志 | 500 ms |
| IMU 同步 | 100 ms |

日志重点字段：

```text
state / run
line mask / cnt / pos / err / ctrl
cmd L/R
wheel L/R
d10 L/R
msync
```

## 构建

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File ".\build_tool\build.ps1"
```

输出文件：

- `Debug/empty.out`
- `Debug/empty.hex`
- `Debug/empty.map`

构建并通过 XDS110/DSLite 烧录：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File ".\build_tool\build.ps1" -Flash
```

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
```

## 实车调试顺序

1. 电机映射已确认：M4 左轮、M2 右轮，正速度均向前。
2. 手持黑线依次移到 X1、中心、X8，检查日志误差分别为负、接近零、正。
3. 140 mm/s 在直线上验证不摆动、不丢线，再进入半圆测试。
4. 检查起点横线能正常驶离，并在下一次经过 A 时停车。
5. 测量传感器阵列到车身指定测试点的纵向距离和实际停车偏差。
6. 根据日志逐级提高巡航速度，再调整 PD、弯道降速和终点制动补偿。

当前版本是第一轮安全调试固件，不应直接以最高速度测试。停车误差必须结合
传感器安装位置和实车制动距离标定；赛题要求的 2 英寸以内显示装置也尚未接入。
