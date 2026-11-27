# =============================================================================
# @file    task3_waypoint_balance.py
# @brief   赛题要求3：航点序列平衡控制（小车静止）
#          球放中位 -> 滚到 dx=+160 -> 折返 dx=-160 -> 在 -160 高精度停稳
# @author  1syY
# @date    2026-08
# @target  CanMV K230（创乐博开发板）MicroPython
# @note    2026 年全国大学生电子设计竞赛赛区赛暨 TI 杯模拟电子系统设计专题赛初赛 H 题
# =============================================================================
# 要求3：航点序列平衡控制
# 流程：球放中位（MID）-> 倾斜滚到 dx=+160 -> 折返到 dx=-160 -> 在 -160 高精度平衡停住。
# 屏上显示中线及 dx=±160 两条竖线和坐标标注。
# 基于 PID + 轨迹预测框架，误差相对当前目标点计算。
# 模型部署方式：K230 原生 SDK（deploy_config.json + nncase_runtime + aicube 后处理），
# 模型与后处理配置从 /sdcard/mp_deployment_source/deploy_config.json 读取。
# 舵机方向约定：正转 -> 小球向 dx 负侧滚动；反转 -> 向 dx 正侧滚动。
# 若实际动作相反，将 DIR 改为 -1 即可。

import os, sys, gc, time
import ujson
import aicube
import image
import ulab.numpy as np
import nncase_runtime as nn
from media.sensor import *
from media.display import *
from media.media import *
from machine import PWM, FPIOA

# ---------------- 模型部署配置（同 mp_deployment 示例） ----------------
root_path  = "/sdcard/mp_deployment_source/"
config_path = root_path + "deploy_config.json"

def read_deploy_config(config_path):
    # 打开JSON文件以进行读取deploy_config
    with open(config_path, 'r') as json_file:
        try:
            config = ujson.load(json_file)
        except ValueError as e:
            print("JSON 解析错误:", e)
    return config

deploy_conf = read_deploy_config(config_path)
kmodel_name = deploy_conf["kmodel_path"]          # kmodel 文件名（相对 root_path）
labels = deploy_conf["categories"]                # 类别名列表
confidence_threshold = deploy_conf["confidence_threshold"]
nms_threshold = deploy_conf["nms_threshold"]
img_size = deploy_conf["img_size"]                # 模型输入尺寸 [w, h]
num_classes = deploy_conf["num_classes"]
nms_option = deploy_conf["nms_option"]
model_type = deploy_conf["model_type"]
if model_type == "AnchorBaseDet":
    anchors = deploy_conf["anchors"][0] + deploy_conf["anchors"][1] + deploy_conf["anchors"][2]
strides = [8, 16, 32]

# 重叠检测框合并阈值（IoU > 此值则合并），同一个球被检出多个重叠框时合并为一个
MERGE_IOU_THRESH = 0.3

def merge_overlap_boxes(boxes):
    """合并重叠的检测框（IoU > 阈值则合并为一个外接框）"""
    if len(boxes) <= 1:
        return boxes
    merged = []
    used = [False] * len(boxes)
    for i in range(len(boxes)):
        if used[i]:
            continue
        # 取当前框作为起始
        x1, y1, x2, y2 = boxes[i][2], boxes[i][3], boxes[i][4], boxes[i][5]
        best_conf = boxes[i][1]
        best_cls = boxes[i][0]
        used[i] = True
        changed = True
        while changed:
            changed = False
            for j in range(len(boxes)):
                if used[j]:
                    continue
                bx1, by1, bx2, by2 = boxes[j][2], boxes[j][3], boxes[j][4], boxes[j][5]
                # 计算IoU
                ix1 = max(x1, bx1); iy1 = max(y1, by1)
                ix2 = min(x2, bx2); iy2 = min(y2, by2)
                inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
                area_a = (x2 - x1) * (y2 - y1)
                area_b = (bx2 - bx1) * (by2 - by1)
                union = area_a + area_b - inter
                iou = inter / union if union > 0 else 0
                if iou > MERGE_IOU_THRESH:
                    # 合并：扩大外接框
                    x1 = min(x1, bx1); y1 = min(y1, by1)
                    x2 = max(x2, bx2); y2 = max(y2, by2)
                    if boxes[j][1] > best_conf:
                        best_conf = boxes[j][1]
                        best_cls = boxes[j][0]
                    used[j] = True
                    changed = True
        merged.append([best_cls, best_conf, x1, y1, x2, y2])
    return merged

# ---------------- 显示/采集配置（同 mp_deployment 示例） ----------------
display_mode = "lcd"
if display_mode == "lcd":
    DISPLAY_WIDTH = ALIGN_UP(800, 16)
    DISPLAY_HEIGHT = 480
else:
    DISPLAY_WIDTH = ALIGN_UP(1920, 16)
    DISPLAY_HEIGHT = 1080

OUT_RGB888P_WIDTH = ALIGN_UP(1080, 16)   # AI 采集通道分辨率（chn2, RGB888P）
OUT_RGB888P_HEIGH = 720

GREEN = (0, 255, 0)
YELLOW = (255, 255, 0)
RED = (255, 0, 0)
CYAN = (0, 255, 255)
MID_X = 400  # 屏幕中间竖直线 x 坐标（DISPLAY 坐标系）

# ---------------- 舵机配置（方式同 importnumpy.py） ----------------
SERVO_PIN   = 42        # GPIO42，排针物理引脚 9
PWM_CHANNEL = 0         # PWM0
PWM_FREQ    = 50        # 50Hz，周期 20000us
MIN_US      = 500       # 0°   对应脉宽
MAX_US      = 2500      # 270° 对应脉宽
MAX_ANGLE   = 270
CENTER      = MAX_ANGLE / 2   # 135°，中位（平台水平）

# ---------------- 控制参数（调参改这里） ----------------
KP            = 0.12    # 比例系数：度/像素
KD            = 0.100   # 微分系数：度/(像素/秒)，速度阻尼，防止球冲过目标点，光滑管道必须够大
KI            = 0.030   # 低速积分系数：度/(像素·秒)，消除稳态偏移（球停住偏一侧时缓慢修正）
I_MAX         = 8.0     # 积分项限幅（度），防 windup
V_STILL       = 30.0    # 判静止速度（像素/秒），球速低于该值才允许积分累积
TRIM          = 4.1     # 平台机械零点手动微调（度）：球稳定停在右侧就加大，停左侧就减小
CALIB         = False   # 校准模式：舵机固定在中位+TRIM不控制，用于调TRIM补偿管子倾斜。需要校准时改为 True
MAX_OFFSET    = 24.0    # 平滑饱和的渐近上限（度），大偏差时实际倾角明显小于该值
U_MIN         = 5.0     # 最小有效倾角（度），克服静摩擦，让球在目标点附近也能启动
STUCK_RATE    = 1.5     # 卡死增压速率（度/秒）：已倾斜但球不动时，每秒额外加大的倾角
STUCK_MAX     = 8.0     # 卡死增压上限（度）
APPROACH_K    = 16.0    # 接近限速系数：允许速度 = APPROACH_K*sqrt(剩余距离) + V_STILL（像素/秒）
APPROACH_BRAKE= 0.05    # 超速刹车增益：度/(像素/秒)，超出允许速度部分转为刹车倾角
BRAKE_MAX     = 6.0     # 额外刹车倾角上限（度），不宜过大防止中途减速过多卡死
DEADBAND      = 3       # 像素死区，距目标点小于该值视为已到达
EMA_ALPHA     = 0.35    # dx 一阶低通滤波系数（0~1，越小越平滑但响应越慢）
V_ALPHA       = 0.30    # 速度估计滤波系数（用于轨迹预测和微分项）
PREDICT_MAX   = 0.4     # 检测丢失后轨迹外推的最长时间（秒），超时回中
MAX_STEP      = 2.5     # 每帧舵机角度最大变化量（度），防止突跳冲击小球
DIR           = 1       # 方向：角度增大=正转(小球滚向 dx 负侧)。实际相反则改为 -1
LOST_RECENTER = 0.3     # 目标丢失时每帧回中速度（度）

# ---------------- 航点任务（要求3） ----------------
WAYPOINTS   = [160, -160]  # dx 目标序列：中位 -> +160 -> -160，最后停在 -160 保持平衡
REACH_TOL   = 15           # 到达判定容差（像素），需同时满足低速；放宽可防止球停在容差带外不触发折返
REACH_HOLD  = 0.0          # 在容差内保持该时长（秒）才折返；0=到达即折返不停留
START_TOL   = 25           # 启动判定范围：球在中位 ±该像素内静止才计时
START_HOLD  = 3.0          # 开局球在中位放稳该时长（秒）后自动开始执行序列

# ============ 最后一段（+160 -> -160）调参区 ============
# 本区参数只影响最后一段，第一段和全局参数不受牵连。

# ---- 滚动速度：嫌快调小 KP_SCALE / APPROACH_K；中途停下就调大 ----
FINAL_KP_SCALE   = 0.35   # 比例增益缩放：决定滚动加速度，越小球滚得越慢
FINAL_APPROACH_K = 11.0  # 允许速度系数：允许速度 = 该值*sqrt(剩余距离) + V_STILL
FINAL_KD_SCALE   = 0.6   # 微分阻尼缩放：调大减速更狠，调小不易中途刹停

# ---- 刹车：超速时的反向修正 ----
FINAL_BRAKE_SCALE= 0.4   # 刹车增益缩放：越大刹得越狠
FINAL_BRAKE_MAX  = 2.8   # 刹车倾角上限（度）

# ---- 回正速度：球滚向 -160 时倾角收回的快慢 ----
FINAL_LEVEL_STEP = 3.0   # 回正限速（度/帧）：调小=回正慢、球不易停半路但易过冲；调大反之

# ---- 过冲回修：冲过 -160 后的往回拉 ----
FINAL_RETURN_SCALE= 0.08  # 回拉增益缩放：越小越柔和，太大易来回振荡
FINAL_DEADBAND   = 10    # 死区（像素）：-160 ±该值内不纠偏，靠摩擦停稳
RETURN_DELAY     = 0.4   # 回修延时（秒）：冲过后需停稳该时长才开始回拉，嫌回修过早就加大

# ---- 到达缓冲与停稳 ----
DIP_ANGLE        = 0.0   # 到达 -160 时反向缓冲倾角（度），小幅快速倾斜后回正
DIP_TIME         = 0.2  # 反向缓冲持续时间（秒）
SETTLE_TOL       = 20    # 停稳判定范围（像素）：在 -160 ±该值内且静止时开始计时
SETTLE_HOLD      = 3.0   # 停稳保持时长（秒）：满后彻底不再调整

# ---------------- 舵机初始化 ----------------
fpioa = FPIOA()
fpioa.set_function(SERVO_PIN, getattr(FPIOA, "PWM%d" % PWM_CHANNEL))
pwm = PWM(PWM_CHANNEL, PWM_FREQ, 0)
pwm.enable(True)

def set_angle(angle):
    """设置舵机角度（0~270）"""
    angle = max(0.0, min(MAX_ANGLE, angle))
    pulse_us = MIN_US + (MAX_US - MIN_US) * angle / MAX_ANGLE
    pwm.duty(pulse_us / 20000 * 100)

set_angle(CENTER)
time.sleep(1)

# ---------------- KPU / AI2D 初始化（同 mp_deployment 示例） ----------------
kmodel_frame_size = img_size
frame_size = [OUT_RGB888P_WIDTH, OUT_RGB888P_HEIGH]

# 计算padding值（保持长宽比缩放后四周补灰边）
ori_w = OUT_RGB888P_WIDTH
ori_h = OUT_RGB888P_HEIGH
width = kmodel_frame_size[0]
height = kmodel_frame_size[1]
ratiow = float(width) / ori_w
ratioh = float(height) / ori_h
ratio = ratiow if ratiow < ratioh else ratioh
new_w = int(ratio * ori_w)
new_h = int(ratio * ori_h)
dw = float(width - new_w) / 2
dh = float(height - new_h) / 2
top = int(round(dh - 0.1))
bottom = int(round(dh + 0.1))
left = int(round(dw - 0.1))
right = int(round(dw + 0.1))

# init kpu and load kmodel
kpu = nn.kpu()
ai2d = nn.ai2d()
kpu.load_kmodel(root_path + kmodel_name)
ai2d.set_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT, np.uint8, np.uint8)
ai2d.set_pad_param(True, [0, 0, 0, 0, top, bottom, left, right], 0, [114, 114, 114])
ai2d.set_resize_param(True, nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
ai2d_builder = ai2d.build([1, 3, OUT_RGB888P_HEIGH, OUT_RGB888P_WIDTH], [1, 3, height, width])

# ---------------- 传感器与显示初始化 ----------------
sensor = Sensor()
sensor.reset()
# 镜像/翻转保持原方向约定（画面旋转180度），控制方向参数 DIR 才有意义
sensor.set_hmirror(True)
sensor.set_vflip(True)
# 通道0直接给到显示VO，格式为YUV420
sensor.set_framesize(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT)
sensor.set_pixformat(PIXEL_FORMAT_YUV_SEMIPLANAR_420)
# 通道2给到AI做算法处理，格式为RGB888
sensor.set_framesize(width=OUT_RGB888P_WIDTH, height=OUT_RGB888P_HEIGH, chn=CAM_CHN_ID_2)
sensor.set_pixformat(PIXEL_FORMAT_RGB_888_PLANAR, chn=CAM_CHN_ID_2)
# 绑定通道0的输出到vo
sensor_bind_info = sensor.bind_info(x=0, y=0, chn=CAM_CHN_ID_0)
Display.bind_layer(**sensor_bind_info, layer=Display.LAYER_VIDEO1)
if display_mode == "lcd":
    Display.init(Display.ST7701, to_ide=True)
else:
    Display.init(Display.LT9611, to_ide=True)

# 创建OSD图像
osd_img = image.Image(DISPLAY_WIDTH, DISPLAY_HEIGHT, image.ARGB8888)

# media初始化并启动sensor
MediaManager.init()
sensor.run()

# AI 输入/输出张量预分配
rgb888p_img = None
ai2d_input_tensor = None
data = np.ones((1, 3, width, height), dtype=np.uint8)
ai2d_output_tensor = nn.from_numpy(data)

clock = time.clock()

# ---------------- 控制状态 ----------------
servo_angle = CENTER   # 当前舵机角度
dx_f        = None     # 滤波/外推后的 dx（None 表示无目标且不预测）
dx_prev     = None     # 上一帧 dx_f，用于速度估计
v_f         = 0.0      # 滤波后的球速估计（像素/秒），用于轨迹预测和微分项
lost_t      = 0.0      # 检测连续丢失时长（秒）
i_term      = 0.0      # 低速积分项（度），消除稳态偏移
wp_index    = -1       # -1=等待球在中位放稳；0..len(WAYPOINTS)-1=当前航点序号
hold_t      = 0.0      # 启动/到达判定计时（秒）
stuck_t     = 0.0      # 卡死计时（秒）：已倾斜但球不动的持续时长
dip_t       = 0.0      # 反向缓冲剩余时间（秒）
dip_sign    = -1       # 反向缓冲倾斜方向（逆着来球方向）
dip_done    = False    # 到达 -160 的反向缓冲是否已触发（只触发一次）
settle_t    = 0.0      # 停稳计时（秒）：在 -160 ±SETTLE_TOL 内静止的持续时长
return_wait_t = 0.0    # 过冲回修计时（秒）：冲过 -160 后静止等待回修的时长
u_prev      = 0.0      # 上一帧控制输出（度），用于最后一段回正限速
t_prev      = time.ticks_us()

try:
    while True:
        clock.tick()
        rgb888p_img = sensor.snapshot(chn=CAM_CHN_ID_2)
        if rgb888p_img.format() == image.RGBP888:
            # ---- AI 推理（同 mp_deployment 示例） ----
            ai2d_input = rgb888p_img.to_numpy_ref()
            ai2d_input_tensor = nn.from_numpy(ai2d_input)
            ai2d_builder.run(ai2d_input_tensor, ai2d_output_tensor)

            kpu.set_input_tensor(0, ai2d_output_tensor)
            kpu.run()
            results = []
            for i in range(kpu.outputs_size()):
                out_data = kpu.get_output_tensor(i)
                result = out_data.to_numpy()
                result = result.reshape((result.shape[0] * result.shape[1] * result.shape[2] * result.shape[3]))
                del out_data
                results.append(result)
            gc.collect()

            # 后处理（按 deploy_config.json 中的模型类型选择）
            if model_type == "AnchorBaseDet":
                det_boxes = aicube.anchorbasedet_post_process(results[0], results[1], results[2], kmodel_frame_size, frame_size, strides, num_classes, confidence_threshold, nms_threshold, anchors, nms_option)
            elif model_type == "GFLDet":
                det_boxes = aicube.gfldet_post_process(results[0], results[1], results[2], kmodel_frame_size, frame_size, strides, num_classes, confidence_threshold, nms_threshold, nms_option)
            else:
                det_boxes = aicube.anchorfreedet_post_process(results[0], results[1], results[2], kmodel_frame_size, frame_size, strides, num_classes, confidence_threshold, nms_threshold, nms_option)
            # 合并重叠的检测框：同一个球的多个重叠框合并为一个外接框
            det_boxes = merge_overlap_boxes(det_boxes)
            # 只保留置信度最高的一个框，其余丢弃
            if len(det_boxes) > 1:
                best_det = det_boxes[0]
                for b in det_boxes:
                    if b[1] > best_det[1]:
                        best_det = b
                det_boxes = [best_det]

            osd_img.clear()

            # 中线 + 要求3：dx=±160 航点竖直线及坐标标注
            osd_img.draw_line(MID_X, 0, MID_X, 480, color=YELLOW, thickness=2)
            osd_img.draw_line(MID_X + 160, 0, MID_X + 160, 480, color=CYAN, thickness=2)
            osd_img.draw_line(MID_X - 160, 0, MID_X - 160, 480, color=CYAN, thickness=2)
            osd_img.draw_string_advanced(MID_X + 166, 12, 24, "+160", color=CYAN)
            osd_img.draw_string_advanced(MID_X - 226, 12, 24, "-160", color=CYAN)

            # 实际帧间隔（秒），PID 的时间基准，不能假设固定帧率
            t_now = time.ticks_us()
            dt = time.ticks_diff(t_now, t_prev) / 1000000
            t_prev = t_now
            if dt <= 0:
                dt = 0.001

            # 从检测结果中选最可能的目标（面积最大的框），并画出所有框。
            # 检测框坐标为 AI 坐标系（1088x720），换算到显示坐标系（800x480）再使用
            best_cx = None
            best_area = -1
            if det_boxes:
                for det in det_boxes:
                    x1 = int(det[2] * DISPLAY_WIDTH / OUT_RGB888P_WIDTH)
                    y1 = int(det[3] * DISPLAY_HEIGHT / OUT_RGB888P_HEIGH)
                    x2 = int(det[4] * DISPLAY_WIDTH / OUT_RGB888P_WIDTH)
                    y2 = int(det[5] * DISPLAY_HEIGHT / OUT_RGB888P_HEIGH)
                    w = x2 - x1
                    h = y2 - y1
                    osd_img.draw_rectangle(x1, y1, w, h, color=RED, thickness=3)
                    cx = (x1 + x2) // 2
                    cy = (y1 + y2) // 2
                    osd_img.draw_line(cx, cy, MID_X, cy, color=GREEN, thickness=2)
                    if w * h > best_area:
                        best_area = w * h
                        best_cx = cx

            if best_cx is not None:
                dx = best_cx - MID_X

                # 一阶低通滤波，抑制检测抖动（首次捕获直接初始化）
                if dx_f is None:
                    dx_f = dx
                    dx_prev = dx
                    v_f = 0.0
                else:
                    dx_f = dx_f + EMA_ALPHA * (dx - dx_f)
                    # 速度估计并滤波，供轨迹预测和微分项使用
                    v_meas = (dx_f - dx_prev) / dt
                    v_f = v_f + V_ALPHA * (v_meas - v_f)
                    dx_prev = dx_f
                lost_t = 0.0
            elif dx_f is not None and lost_t < PREDICT_MAX:
                # 检测丢失：按估计速度匀速外推小球轨迹，补偿识别掉帧/帧率不足
                lost_t += dt
                dx_f = dx_f + v_f * dt
                dx_f = max(-450, min(450, dx_f))  # 限制外推不漂出画面
                dx_prev = dx_f                    # 保持连续性，防再捕获时速度尖峰
                v_f = v_f * 0.98                  # 外推期间速度缓慢衰减，防止长时间漂移
            else:
                # 丢失超过 PREDICT_MAX：放弃预测，缓慢回中
                dx_f = None
                dx_prev = None
                v_f = 0.0

            if CALIB:
                # 校准模式：舵机固定在中位+TRIM，不做闭环控制。
                # 调 TRIM 直到球放在管子任意位置都基本不动，即为管子的真实水平补偿值
                i_term = 0.0
                target = CENTER + TRIM
            elif dx_f is not None:
                # ---- 航点序列状态机（要求3）：中位放稳 -> +160 -> -160 -> 停在 -160 ----
                if wp_index < 0:
                    sp = 0  # 等待阶段目标保持中位（该阶段不做闭环控制，仅计时判定启动）
                    # 球在中位 ±START_TOL 内且静止，累计 START_HOLD 秒后启动序列
                    if abs(dx_f) <= START_TOL and abs(v_f) < V_STILL:
                        hold_t += dt
                        if hold_t >= START_HOLD:
                            wp_index = 0
                            hold_t = 0.0
                    else:
                        hold_t = 0.0
                else:
                    sp = WAYPOINTS[wp_index]
                    # 到达判定：必须是真实检测（非轨迹预测）、进入容差且低速保持 REACH_HOLD
                    if (best_cx is not None and wp_index < len(WAYPOINTS) - 1
                            and abs(dx_f - sp) <= REACH_TOL and abs(v_f) < V_STILL):
                        hold_t += dt
                        if hold_t >= REACH_HOLD:
                            wp_index += 1
                            hold_t = 0.0
                    else:
                        hold_t = 0.0

                    # 到达 -160（最后航点，真实检测）时触发一次小幅反向倾斜缓冲，
                    # 吸收小球剩余冲量后自动回正继续平衡
                    if (wp_index == len(WAYPOINTS) - 1 and not dip_done
                            and best_cx is not None and abs(dx_f - sp) <= REACH_TOL):
                        dip_done = True
                        dip_t = DIP_TIME
                        dip_sign = 1 if v_f > 0 else -1  # 逆着来球方向倾斜，接住小球

                # 误差相对当前目标点计算，死区以目标点为中心（高精度定位关键）
                err = dx_f - sp
                # 停稳计时：在 -160 ±SETTLE_TOL 内且静止时累计，否则清零
                if (wp_index == len(WAYPOINTS) - 1 and abs(err) <= SETTLE_TOL
                        and abs(v_f) < V_STILL):
                    settle_t += dt
                else:
                    settle_t = 0.0

                # 等待启动（wait）阶段：不做调整，e 置 0 让平台只回正到水平
                # 停稳 SETTLE_HOLD 秒后：彻底不再调整（e=0 时积分/卡死/刹车/静摩擦补偿全部不生效，平台回水平）
                if wp_index < 0 or settle_t >= SETTLE_HOLD:
                    e = 0.0
                else:
                    # 最后一段用加宽死区，进入 -160 附近后不纠偏
                    db = FINAL_DEADBAND if wp_index == len(WAYPOINTS) - 1 else DEADBAND
                    e = err if abs(err) > db else 0.0

                # 最后一段冲过 -160（err<0）后：停稳 RETURN_DELAY 秒才开始往回带，
                # 且误差按比例缩小，防止过早/过猛拉回在目标点两侧来回振荡；
                # 等待期间 e=0 平台水平，球靠摩擦停稳
                return_side = wp_index == len(WAYPOINTS) - 1 and err < 0
                if return_side and abs(v_f) < V_STILL:
                    return_wait_t += dt
                else:
                    return_wait_t = 0.0
                if return_side:
                    if return_wait_t >= RETURN_DELAY:
                        e = e * FINAL_RETURN_SCALE
                    else:
                        e = 0.0

                # 低速积分：球基本静止且偏离目标点时缓慢累积推力，
                # 消除机械零点偏差和静摩擦导致的稳态偏移；球动起来则泄漏衰减
                if e != 0 and abs(v_f) < V_STILL:
                    i_term = i_term + KI * e * dt
                    i_term = max(-I_MAX, min(I_MAX, i_term))
                else:
                    i_term = i_term * 0.98

                # 微分阻尼加速度死区：低速时不刹车，
                # 避免球缓慢爬向目标点时被 KD 提前刹停在死区外；等待阶段也不刹车
                v_d = v_f if abs(v_f) > V_STILL and wp_index >= 0 else 0.0
                # 最后一段阻尼减弱，防止中途把球刹停
                if wp_index == len(WAYPOINTS) - 1:
                    v_d = v_d * FINAL_KD_SCALE

                # PID：比例按偏差、微分按滤波速度、积分按低速累积量
                # 最后一段（+160 -> -160）比例增益缩放，减慢滚动速度
                kp = KP * FINAL_KP_SCALE if wp_index == len(WAYPOINTS) - 1 else KP
                u = kp * e + KD * v_d + i_term

                # 平滑饱和：大偏差时增益自动变软，限制大误差下的倾角，
                # 防止球加速过快直接冲过目标点（等效限制最大滚动速度）
                u = MAX_OFFSET * u / (MAX_OFFSET + abs(u))

                # 卡死增压：有偏差且球持续不动（倾斜了但球不走）时，
                # 随时间线性加大倾角，直到球开始滚动；球一动立即复位
                # 最后一段过冲侧不启用，避免往回修正被额外加大
                if e != 0 and abs(v_f) < V_STILL and not return_side:
                    stuck_t += dt
                    boost = STUCK_RATE * stuck_t
                    if boost > STUCK_MAX:
                        boost = STUCK_MAX
                    u = u + boost if e > 0 else u - boost
                else:
                    stuck_t = 0.0

                # 提前减速（柔和）：只在朝目标运动且明显超速时刹车，
                # 允许速度随剩余距离减小，让球接近 -160 时提前降速平稳滑入。
                # 允许速度有 V_STILL 兜底、刹车增益和上限都较小，不会把球刹停在半路
                if e != 0 and (v_f > 0) == (err < 0):
                    # 最后一段用更低的允许速度系数，且刹车更柔和（增益缩放+更低上限）
                    final_leg = wp_index == len(WAYPOINTS) - 1
                    ak = FINAL_APPROACH_K if final_leg else APPROACH_K
                    v_allow = ak * (abs(err) ** 0.5) + V_STILL
                    over = abs(v_f) - v_allow
                    if over > 0:
                        brake = APPROACH_BRAKE * over
                        if final_leg:
                            brake *= FINAL_BRAKE_SCALE
                        bmax = FINAL_BRAKE_MAX if final_leg else BRAKE_MAX
                        if brake > bmax:
                            brake = bmax
                        # 刹车方向与球速相反（与 KD 阻尼同向）：顶住小球减速
                        u = u + brake if v_f > 0 else u - brake

                # 静摩擦补偿：有有效误差且控制器在纠偏方向输出过小时，
                # 强制给到最小倾角让球启动；刹车方向（u 与 e 反向）不强制
                # 最后一段过冲侧不强制，往回修正只用柔和的比例+积分输出
                if e != 0 and -U_MIN < u < U_MIN and (u == 0 or (u > 0) == (e > 0)) and not return_side:
                    u = U_MIN if e > 0 else -U_MIN

                # 到达 -160 的反向缓冲：DIP_TIME 秒内覆盖正常输出，
                # 逆着来球方向小幅倾斜 DIP_ANGLE 度，时间到后恢复 PID 自动回正
                if dip_t > 0:
                    dip_t -= dt
                    u = dip_sign * DIP_ANGLE

                # 最后一段接近侧（err>0，球滚向 -160）回正限速：
                # 倾角每帧最多收回 FINAL_LEVEL_STEP 度，避免平台回正过快、
                # 球在低速时被摩擦力耗停在 -160 之前
                if wp_index == len(WAYPOINTS) - 1 and err > 0 and u < u_prev:
                    u = max(u, u_prev - FINAL_LEVEL_STEP)
                u_prev = u

                target = CENTER + TRIM + DIR * u
            else:
                # 无目标且不预测：缓慢回中，避免平台停在倾角极限
                i_term = 0.0
                stuck_t = 0.0
                settle_t = 0.0
                return_wait_t = 0.0
                if servo_angle > CENTER:
                    target = max(CENTER + TRIM, servo_angle - LOST_RECENTER)
                else:
                    target = min(CENTER + TRIM, servo_angle + LOST_RECENTER)

            # 步进限幅后输出到舵机
            if target > servo_angle + MAX_STEP:
                servo_angle += MAX_STEP
            elif target < servo_angle - MAX_STEP:
                servo_angle -= MAX_STEP
            else:
                servo_angle = target
            set_angle(servo_angle)

            # 帧率与控制状态显示在屏幕上（不再 print，节省串口打印耗时）
            fps = clock.fps()
            info = "FPS: {:.1f}".format(fps)
            osd_img.draw_string_advanced(5, 12, 24, info, color=GREEN)
            if dx_f is not None:
                stat = "dx:{:+.1f} ang:{:.1f}".format(dx_f, servo_angle)
                osd_img.draw_string_advanced(5, 44, 24, stat, color=GREEN)
            if wp_index < 0:
                sp_info = "sp: wait"
            else:
                sp_info = "sp: {:+d}".format(WAYPOINTS[wp_index])
            osd_img.draw_string_advanced(5, 76, 24, sp_info, color=CYAN)

            Display.show_image(osd_img, 0, 0, Display.LAYER_OSD3)
            gc.collect()
        rgb888p_img = None

except KeyboardInterrupt:
    pass
except Exception as e:
    print("error:", e)
finally:
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    # 退出前回中位，防止平台停在倾角上把钢珠甩出去
    set_angle(CENTER)
    time.sleep(0.5)
    pwm.enable(False)
    pwm.deinit()
    del ai2d_input_tensor
    del ai2d_output_tensor
    # 停止摄像头输出
    sensor.stop()
    # 去初始化显示设备
    Display.deinit()
    # 释放媒体缓冲区
    MediaManager.deinit()
    gc.collect()
    time.sleep(1)
    nn.shrink_memory_pool()
