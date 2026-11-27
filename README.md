# 车载平衡滚球运动控制系统（2026 电赛 TI 杯 H 题）

2026 年全国大学生电子设计竞赛赛区赛暨 TI 杯模拟电子系统设计专题赛初赛
**H 题「车载平衡滚球运动控制系统」** 参赛作品完整代码。

小车沿黑色环形线路循迹行驶，行驶过程中由视觉闭环控制摆杆倾角，
使钢球在摆杆凹槽内稳定于指定位置。赛题原文见 [docs/contest_problem.png](docs/contest_problem.png)。

## 系统组成

| 部分 | 硬件 | 职责 | 代码目录 |
| --- | --- | --- | --- |
| 主控 | TI MSPM0G3507 | 八路红外循迹、电机驱动、按键调度、OLED 计时 | [mspm0/](mspm0/) |
| 视觉 | CanMV K230（创乐博开发板） | 钢球检测（YOLO 单类别检测模型）、PID 舵机平衡控制、触摸交互 | [k230/](k230/) |
| 图传 | FPV 外置无线图传模块 | 摆球位置实时监测与记录（赛题要求1） | 纯硬件，无代码 |

图传说明：摄像头画面经车上 FPV 图传发送模块无线发出，接收模块连接显示存储装置
整体置于环形线路以外，满足要求1「稳定实时显示钢球滚动画面并完整记录、可回放」。
该部分为成品模拟图传模块，不涉及软件。

## 赛题要求与代码对应关系

| 赛题要求 | 实现方式 | 使用代码 |
| --- | --- | --- |
| 要求1：摆球位置监测图传装置 | FPV 外置无线图传模块（成品硬件） | 无 |
| 要求2：A 点出发顺时针一圈停回 A 点，≤20s | MSPM0 **K1** 键：全速循迹 + 停止线（任意三路压线）检测停车 | `mspm0/` 全程共用 |
| 要求3：静止时球 O→+5cm→折返 −5cm 停稳，≤5s | K230 航点序列平衡（dx=±160 像素） | `k230/task3_waypoint_balance.py` |
| 要求4：A→B ≤8s，球稳定中心点 O | MSPM0 **K2** 键（6s 缓提速+2s 匀速，共 8s）+ K230 固定中线平衡 | `k230/task4_center_balance.py` |
| 要求5：整圈 ≤30s，球稳定中心点 O | MSPM0 **K3** 键（30s 慢速循迹）+ K230 动态中线平衡 | `k230/task56_dynamic_center_balance.py` |
| 要求6：整圈 ≤30s，球稳定**任意指定位置** | 与要求5 **共用同一程序**：球置于指定位置，静止 3s 后自动锁定该位置为中线 | `k230/task56_dynamic_center_balance.py` |
| 要求3/4/6 整合固件 | 上电触摸 START → 选择功能（3/4/6）→ 运行，单固件覆盖全部视觉任务 | `k230/integrated_tasks_346.py` |

> MSPM0 主控代码**全程使用同一工程**，要求2/4/5/6 仅通过不同按键选择运行模式；
> 各要求之间只有 K230 视觉端程序不同。

## 仓库结构

```
nuedc-2026-h-ball-beam-car/
├── README.md                       # 本文件
├── LICENSE                         # MIT
├── docs/
│   └── contest_problem.png         # 赛题原文（公示图）
├── mspm0/                          # MSPM0G3507 主控（CCS 工程）
│   ├── README.md                   # 主控端说明：导入/编译/接线/调参
│   └── FourWayPortal_USART/        # CCS 工程（SysConfig + DriverLib）
│       ├── main.c                  # 主程序：K1/K2/K3 三种循迹模式调度
│       ├── FourWayPortal_USART.syscfg
│       ├── BSP/                    # 循迹/电机/串口/OLED/延时驱动
│       └── targetConfigs/          # MSPM0G3507 调试配置
└── k230/                           # K230 视觉端（MicroPython）
    ├── README.md                   # 视觉端说明：部署/模型/调参
    ├── integrated_tasks_346.py     # 要求3/4/6 整合版（比赛推荐）
    ├── task3_waypoint_balance.py   # 要求3：航点序列平衡
    ├── task4_center_balance.py     # 要求4：固定中线平衡
    ├── task56_dynamic_center_balance.py  # 要求5/6 共用：动态中线平衡
    ├── mp_deployment_source/       # K230 SD 卡模型目录（原样拷到 SD 卡根目录）
    │   ├── deploy_config.json      # 模型部署配置（后处理参数）
    │   └── best_AnchorBaseDet_can2_5_n_20260730052458.kmodel
    └── tools/
        └── touch_screen_test.py    # 工具：触摸屏诊断（确定 TP_DEV）
```

## 快速开始

### 1. MSPM0 主控端

1. 安装 CCS（Theia）与 MSPM0 SDK（工程基于 `mspm0_sdk@2.02.00.05`，nortos + ti-clang）。
2. CCS 中 `File → Import → CCS Projects`，选择 `mspm0/FourWayPortal_USART` 导入。
3. 编译（SysConfig 会由 `FourWayPortal_USART.syscfg` 自动生成 `ti_msp_dl_config`），
   通过 XDS110 烧录到 MSPM0G3507。
4. 上电后 OLED 显示 `time: 0.00s`，按 K1/K2/K3 选择赛题要求对应的运行模式。

详见 [mspm0/README.md](mspm0/README.md)。

### 2. K230 视觉端

1. 将 `k230/mp_deployment_source/` **整个文件夹**拷到 K230 SD 卡根目录
   （脚本从 `/sdcard/mp_deployment_source/deploy_config.json` 读取模型与后处理配置）。
2. 将 `k230/` 下的 `.py` 脚本拷入 SD 卡（或经 CanMV IDE 直接运行）。
3. 比赛推荐运行 `integrated_tasks_346.py`：触摸 START → 选择要求 3/4/6 →
   REV/FWD 手动校正摆杆水平 → OK 进入闭环。
4. 也可按赛题要求单独运行对应脚本（task3 / task4 / task56）。

详见 [k230/README.md](k230/README.md)。

## 主要硬件与接线

| 模块 | 接口 | MSPM0 引脚 |
| --- | --- | --- |
| SSD1306 OLED (I2C0) | SDA / SCL | PA0 / PA1 |
| 调试串口 (UART0) | TX / RX | PA10 / PA11 |
| 电机驱动板 (UART1) | TX / RX | PB6 / PB7 |
| 八路红外循迹 X1~X8 | GPIO | PA24, PA25, PA26, PA27, PA28, PA21, PA22, PA31 |
| 按键 K1(START) / K2 / K3 | GPIO（内部上拉，按下低电平） | PA2 / PB19 / PB20 |

K230 侧：270° 舵机接 GPIO42（排针物理引脚 9，PWM0，50Hz，500~2500µs）。

## 调参入口

| 要调什么 | 位置 |
| --- | --- |
| 循迹直线速度 / PID / 状态阈值 | `mspm0/.../BSP/four_linewalking.h`、`four_linewalking.c` 顶部参数区 |
| K1/K2/K3 速度与运行时间 | `mspm0/.../main.c` 顶部 `K1_TOP_SPEED` 等宏 |
| 视觉平衡 PID / 方向 / 机械零点 | 各 `task*.py` 顶部「控制参数」区（`KP/KD/KI/KP_RIGHT_BOOST/TRIM/DIR`） |
| 触摸屏设备号 | 先运行 `k230/tools/touch_screen_test.py`，再改主程序 `TP_DEV` |

> 注意：所有控制参数均与具体车辆、场地、摄像头安装位置强相关，
> 复现时必须在实物上重新整定。

## License

[MIT](LICENSE) © 2026 1syY
