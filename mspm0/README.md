# MSPM0G3507 主控端

车载平衡滚球运动控制系统的小车底盘主控：**八路红外循迹 + 电机驱动 + 按键调度 + OLED 计时**。
赛题要求2/4/5/6 全程使用本工程同一固件，仅通过按键选择运行模式。

## 开发环境

- IDE：Code Composer Studio（Theia 版）
- SDK：`mspm0_sdk@2.02.00.05`（nortos + ti-clang）
- 芯片：MSPM0G3507（LQFP-64）
- 配置工具：SysConfig（引脚/外设配置见 `FourWayPortal_USART.syscfg`，
  编译时自动生成 `ti_msp_dl_config.c/h`）

## 导入与编译

1. 安装 CCS 与 MSPM0 SDK。
2. `File → Import → CCS Projects...`，选择本目录下的 `FourWayPortal_USART`。
3. 直接 Build（首次编译 SysConfig 自动生成配置代码），用 XDS110 烧录。

> 工程由 TI `empty_mspm0g3507_nortos_ticlang` 模板发展而来，
> 主程序文件为 `main.c`（模板原 `empty.c` 已重命名）。

## 按键与运行模式（对应赛题要求）

| 按键 | 引脚 | 行为 | 对应要求 |
| --- | --- | --- | --- |
| K1 (START) | PA2 | 全速循迹，检测到停止线（任意三路同时压线）立即停车并定格时间 | 要求2（一圈 ≤20s） |
| K2 | PB19 | 6s 内从起步速度缓提速到 K2 满速，再匀速运行 2s 停车（共 8s） | 要求4（A→B ≤8s） |
| K3 | PB20 | 6s 缓提速到慢速后维持，行驶满 30s 停车（不检测停止线） | 要求5/6（整圈 ≤30s） |

按键均为内部上拉、按下低电平；按下消抖并等待松手后开始计时，OLED 实时刷新秒表。

## 接线

| 模块 | 接口 | 引脚 |
| --- | --- | --- |
| SSD1306 OLED | I2C0：SDA / SCL | PA0 / PA1 |
| 调试串口（printf 日志） | UART0：TX / RX | PA10 / PA11 |
| 电机驱动板 | UART1：TX / RX | PB6 / PB7 |
| 八路红外循迹 X1~X8 | GPIOA | PA24, PA25, PA26, PA27, PA28, PA21, PA22, PA31 |
| 按键 K1 / K2 / K3 | GPIO（内部上拉） | PA2 / PB19 / PB20 |

电机：后两轮独立驱动（左轮接驱动板 M2、右轮接 M4，M1/M3 悬空），前一万向轮；
默认 `MOTOR_TYPE = 3`（带编码器 TT 电机），其他电机型号见 `main.c` 顶部注释。

## 源码结构

| 文件 | 说明 |
| --- | --- |
| `main.c` | 主程序：按键调度 K1/K2/K3 三种循迹模式、计时与 OLED 显示 |
| `BSP/four_linewalking.c/h` | 八路循迹差速控制器：误差加权 + 低通滤波 + PID，CENTER/CORRECT/TURN/LOST 四态状态机，停止线检测 |
| `BSP/app_motor.c/h` | 电机型号配置（减速比/轮径/死区）与底盘运动解算 |
| `BSP/app_motor_usart.c/h` | 电机驱动板串口协议：配置下发、编码器/速度回传解析 |
| `BSP/bsp_motor_usart.c/h` | 电机串口底层收发（UART1） |
| `BSP/oled.c/h` | SSD1306 OLED 驱动与秒表显示 |
| `BSP/usart.c/h` | 调试串口（printf 重定向） |
| `BSP/delay.c/h` | SysTick 精确延时与毫秒级运行时钟 `g_run_ms` |

## 调参指南

- **整车直线速度**：`BSP/four_linewalking.h` 中 `LINE_STRAIGHT_SPEED`（唯一基准，K1 全速/K2、K3 加速目标均引用它）。
- **循迹 PID 与状态阈值**：`BSP/four_linewalking.c` 顶部参数区
  （`LINE_KP/KI/KD`、`E_DEAD/E_SHARP/E_LOST`、`CORRECT_GAIN`、弯道降速等）。
- **三键速度/时间**：`main.c` 顶部 `K1_TOP_SPEED / K2_TOP_SPEED / K3_TOP_SPEED / K2_RAMP_MS / K2_HOLD_MS / K3_RUN_MS`。
- **电机速度环 PID**：`main.c` 中 `send_motor_PID(1.9, 0.2, 0.8)`，底盘不同需实测调整。
