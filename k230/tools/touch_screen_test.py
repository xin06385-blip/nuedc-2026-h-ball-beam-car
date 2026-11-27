# =============================================================================
# @file    touch_screen_test.py
# @brief   工具：K230 触摸屏诊断脚本
#          依次尝试 TOUCH(0)/TOUCH(1)，打印触摸坐标；
#          用其确定可用设备号后，修改主程序中的 TP_DEV 参数
# @author  1syY
# @date    2026-08
# @target  CanMV K230（创乐博开发板）MicroPython
# =============================================================================
# 触摸屏诊断脚本：依次尝试 TOUCH(0) / TOUCH(1)，成功后打印触摸坐标。
# 用手指触摸屏幕，看串口终端输出。
# 哪个设备号能用，就把要求6.py 里的 TP_DEV 改成哪个。

from machine import TOUCH
import time

tp = None
for dev in (0, 1):
    try:
        tp = TOUCH(dev)
        print("TOUCH(%d) OK" % dev)
        break
    except Exception as e:
        print("TOUCH(%d) failed:" % dev, e)

if tp is None:
    print("所有设备号都初始化失败：固件可能未启用触摸，或触摸IC不是默认支持型号")
else:
    while True:
        p = tp.read(1)
        if len(p) > 0:
            print("x =", p[0].x, " y =", p[0].y, " event =", p[0].event)
        time.sleep_ms(50)
