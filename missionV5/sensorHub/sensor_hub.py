#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
=============================================================================
 ROV 核心传感器数据基座 (Sensor Hub Daemon V2.8)
 终极进化：航向动态对齐下沉、铁血保活心跳、上位机接管透传
=============================================================================
"""

import os
os.environ['MAVLINK20'] = '1'

import sys
import time
import socket
import json
import math
import serial
import threading
import configparser
import logging
from collections import deque
from pymavlink import mavutil

# 添加父目录到 Python 路径，以便导入 logger_config
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from ROVL_serial_thread import ROVLSerialThread
from logger_config import setup_logger

# --- 初始化日志系统 ---
logger = setup_logger(name="SensorHub", log_level=logging.INFO)

# --- 加载配置文件 ---
config = configparser.ConfigParser()
config_path = os.path.join(os.path.dirname(__file__), '..', 'config.ini')
config.read(config_path, encoding='utf-8')

# --- 硬件配置 (从配置文件读取) ---
MAV_CONN_STR = config.get('HARDWARE', 'MAV_CONN_STR', fallback='udpout:127.0.0.1:14552')
DVL_IP = config.get('HARDWARE', 'DVL_IP', fallback='192.168.2.150')
DVL_PORT = config.getint('HARDWARE', 'DVL_PORT', fallback=16171)
RTK_PORT = config.get('HARDWARE', 'RTK_PORT', fallback='/dev/ttyUSB1')
RTK_BAUD = config.getint('HARDWARE', 'RTK_BAUD', fallback=115200)
USBL_PORT = config.get('HARDWARE', 'USBL_PORT', fallback='/dev/ttyUSB0')
USBL_BAUD = config.getint('HARDWARE', 'USBL_BAUD', fallback=115200)

WINDOWS_IP = config.get('NETWORK', 'WINDOWS_IP', fallback='192.168.2.1')
WINDOWS_PORT = config.getint('NETWORK', 'WINDOWS_PORT', fallback=8888)
LOCAL_PUB_PORT = config.getint('NETWORK', 'LOCAL_PUB_PORT', fallback=9998)
LOCAL_SUB_PORT = config.getint('NETWORK', 'LOCAL_SUB_PORT', fallback=9999)  

# --- 内部状态黑板 ---
data_lock = threading.Lock()
fc_state = {"mode": "UNKNOWN", "is_armed": False, "raw_x": 0.0, "raw_y": 0.0, "qgc_depth": 0.0, "raw_yaw": 0.0, "raw_roll": 0.0, "raw_pitch": 0.0, "ekf_failed": False,"qgc_override": False}
dvl_state = {"active": False, "valid": False, "raw_x": 0.0, "raw_y": 0.0, "heading": 0.0, "altitude": 0.0}
rtk_state = {"active": False, "status": "未接入", "sats": 0, "lat": 0.0, "lon": 0.0, "heading": 0.0, "pitch": 0.0}
align_state = {"true_yaw": 0.0, "yaw_offset": 0.0, "is_aligned": False}
usbl_state = {"active": False, "status_msg": "离线", "raw_target_x": 0.0, "raw_target_y": 0.0, "raw_target_z": 0.0, "dist_to_target": 0.0}
vision_state = {"active": False, "dx": 0, "dy": 0, "ratio": 0.0, "status_msg": "待接入"}
last_vision_time = 0.0  # 👈 新增：视觉存活时间戳
mission_state = {"current_step": 0, "start_lat": 0, "start_lon": 0, "target_lat": 0, "target_lon": 0, "dist_to_target": 0, "target_rel_x": 0.0, "target_rel_y": 0.0, "curr_true_yaw": 0.0}

rc_cmd = {"fwd": 0, "lat": 0, "z": 500, "yaw": 0, "btns": 0}
last_rc_time = 0.0
main_running = False
last_qgc_override_time = 0.0

master = mavutil.mavlink_connection(MAV_CONN_STR, source_system=255, source_component=0)

# ==========================================
# 线程 1: 飞控底层通讯 (铁血保活版)
# ==========================================
def fc_io_thread():
    global last_rc_time, main_running
    global last_qgc_override_time
    sub_modes = {0: "STABILIZE", 2: "DEPTH_HOLD", 16: "POSHOLD", 19: "MANUAL", 4: "GUIDED"}
    last_hb_time = 0

    last_dbg_print_time = 0.0  # 👈 QA 补丁：必须在这里初始化它！！！
    
    while True:
        curr_time = time.time()

        # 👇 QA 增强：每 0.5 秒持续播报一次 C# 监听的 3 种状态！
        if curr_time - last_dbg_print_time > 0.5:
            last_dbg_print_time = curr_time
            if curr_time - last_qgc_override_time > 1.0: 
                # 超过 1 秒没收到包，判定为没收到/断开
                logger.debug("📡 [C# 监听雷达] ❌ 没收到消息 (连接断开/未发送)")
            else:
                # 1 秒内收到了包，持续打印它是 True 还是 False
                is_act = fc_state.get("qgc_override", False)
                if is_act:
                    logger.debug("📡 [C# 监听雷达] 🎮 收到持续心跳 -> active: True (上位机接管中)")
                else:
                    logger.debug("📡 [C# 监听雷达] ✅ 收到持续心跳 -> active: False (自动驾驶中)")
        # 👆 ======================================================== 👆
        
        if curr_time - last_hb_time > 0.5:
            master.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            last_hb_time = curr_time

        with data_lock:
            # 1. 检查上位机心跳超时机制 (500ms看门狗)
            if fc_state.get("qgc_override", False):
                if curr_time - last_qgc_override_time > 0.5:
                    fc_state["qgc_override"] = False
                    logger.warning("\n🔄 [安全恢复] 上位机接管心跳超时，自动驾驶解除静音！")
                    
            # 2. 检查业务引擎是否超时挂起
            if main_running and (curr_time - last_rc_time > 1.5):
                rc_cmd["fwd"] = rc_cmd["lat"] = rc_cmd["yaw"] = 0
                main_running = False
                logger.warning("\n⚠️ [Sensor Hub] 业务引擎 RC 指令超时，自动挂起！")

            # 🌟 3. 铁血保活防线：满足你的绝对需求！
            # 只要上位机没有要求接管，我们必须永远向飞控发送 manual_control！
            if not fc_state.get("qgc_override", False): 
                if main_running:
                    # 引擎狂飙时，发送真实推力
                    master.mav.manual_control_send(master.target_system, int(rc_cmd["fwd"]), int(rc_cmd["lat"]), int(rc_cmd["z"]), int(rc_cmd["yaw"]), int(rc_cmd["btns"]))
                else:
                    # 引擎待机或休眠时，强制发送 0 推力保活。绝对不能让飞控觉得失去了控制信号！
                    master.mav.manual_control_send(master.target_system, 0, 0, 500, 0, 0)
            
            # 👇 新增：视觉模块失联看门狗 (超过 0.5 秒未收到 YOLO 画面，强制解除锁定)
            if vision_state.get("active", False):
                if curr_time - last_vision_time > 0.5:
                    vision_state["active"] = False
                    vision_state["status_msg"] = "AI进程失联"
                    logger.error("\n🚨 [安全恢复] 视觉 AI 进程超时未响应，强制切断视觉锁定！")

        while True:
            msg = master.recv_match(blocking=False)
            if not msg: break
            if msg.get_srcComponent() == 1:
                msg_type = msg.get_type()
                with data_lock:
                    if msg_type == 'HEARTBEAT':
                        fc_state["is_armed"] = (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
                        fc_state["mode"] = sub_modes.get(msg.custom_mode, f"未知({msg.custom_mode})")
                    elif msg_type == 'LOCAL_POSITION_NED':
                        fc_state["raw_x"], fc_state["raw_y"] = msg.x, msg.y
                    elif msg_type == 'ATTITUDE':
                        fc_state["raw_yaw"] = msg.yaw
                        fc_state["raw_roll"] = msg.roll
                        fc_state["raw_pitch"] = msg.pitch
                    elif msg_type == 'GLOBAL_POSITION_INT':
                        fc_state["qgc_depth"] = msg.relative_alt / -1000.0 
                    elif msg_type == 'STATUSTEXT' and msg.severity <= 4:
                        if "stopped aiding" in msg.text.lower():
                            fc_state["ekf_failed"] = True
        time.sleep(0.05)

# ==========================================
# 线程 2: DVL 纯速度增量积分 (维持 V2.7 逻辑)
# ==========================================
def dvl_thread():
    last_roll, last_pitch, last_yaw = 0.0, 0.0, 0.0
    logger.info("DVL 线程启动，尝试连接 %s:%d", DVL_IP, DVL_PORT)
    while True:
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(2.0)
            sock.connect((DVL_IP, DVL_PORT))
            with data_lock: dvl_state["active"] = True
            logger.info("✅ DVL 连接成功")
            buffer = ""
            while True:
                recv_data = sock.recv(1024).decode('utf-8')
                if not recv_data: break
                buffer += recv_data
                while '\n' in buffer:
                    line, buffer = buffer.split('\n', 1)
                    try:
                        data = json.loads(line)
                        if data.get("type") == "velocity":
                            is_valid = data.get("velocity_valid", data.get("valid", True))
                            with data_lock:
                                dvl_state["valid"] = is_valid
                                curr_roll, curr_pitch, curr_yaw = fc_state["raw_roll"], fc_state["raw_pitch"], fc_state["raw_yaw"]

                            if is_valid:
                                vx, vy, vz = data.get("vx", 0.0), data.get("vy", 0.0), data.get("vz", 0.0)
                                dt_ms = data.get("time", 0.0)
                                dx, dy, dz = vx * (dt_ms/1000.0), vy * (dt_ms/1000.0), vz * (dt_ms/1000.0)
                                d_roll, d_pitch, d_yaw = curr_roll - last_roll, curr_pitch - last_pitch, curr_yaw - last_yaw
                                d_yaw = (d_yaw + math.pi) % (2 * math.pi) - math.pi
                                last_roll, last_pitch, last_yaw = curr_roll, curr_pitch, curr_yaw
                                
                                confidence = 100.0 * (1.0 - min(0.4, data.get("fom", 0.0)) / 0.4)
                                master.mav.vision_position_delta_send(0, int(dt_ms * 1000), [d_roll, d_pitch, d_yaw], [dx, dy, dz], confidence)
                                
                                # 👇 ================= QA 补丁 ================= 👇
                                # 手动积分 DVL 的原始速度，算出地球坐标系下的独立 X/Y 坐标给 UI 显示
                                world_dx = dx * math.cos(curr_yaw) - dy * math.sin(curr_yaw)
                                world_dy = dx * math.sin(curr_yaw) + dy * math.cos(curr_yaw)
                                with data_lock:
                                    dvl_state["raw_x"] += world_dx
                                    dvl_state["raw_y"] += world_dy
                                # 👆 =========================================== 👆

                                # 【修改前】
                                # alt = data.get("altitude", 0.0)
                                # if alt > 0.05: master.mav.distance_sensor_send(0, 0, 5000, int(alt * 100), 0, 0, 25, 0)
                                
                                # 【修改后：正确同步 altitude】
                                alt = data.get("altitude", 0.0)
                                if alt > 0.05: 
                                    master.mav.distance_sensor_send(0, 0, 5000, int(alt * 100), 0, 0, 25, 0)
                                    with data_lock:
                                        dvl_state["altitude"] = alt  # 🌟 将高度写入黑板，供上位机读取！
                                else:
                                # 👇 新增：失锁时必须将高度数据失效，防止上位机显示僵尸数据！
                                    dvl_state["altitude"] = 0.0
                    except json.JSONDecodeError as e:
                        logger.debug("DVL JSON 解析失败: %s", str(e))
                    except Exception as e:
                        logger.error("DVL 数据处理异常: %s", str(e), exc_info=True)
        except socket.timeout:
            with data_lock: dvl_state["active"] = False
            logger.warning("DVL 连接超时，1秒后重试...")
            time.sleep(1)
        except ConnectionRefusedError:
            with data_lock: dvl_state["active"] = False
            logger.error("DVL 连接被拒绝，请检查设备是否在线")
            time.sleep(2)
        except Exception as e:
            with data_lock: dvl_state["active"] = False
            logger.error("DVL 线程异常: %s", str(e), exc_info=True)
            time.sleep(1)

def parse_nmea_coord(raw_val, direction):
    if not raw_val: return 0.0
    val = float(raw_val)
    degrees = int(val / 100)
    minutes = val - (degrees * 100)
    decimal = degrees + (minutes / 60.0)
    if direction in ['S', 'W']: decimal = -decimal
    return decimal

# ==========================================
# 线程 3: RTK 绝对定位与双天线解析
# ==========================================
def rtk_thread():
    logger.info("RTK 线程启动，尝试打开串口 %s (波特率: %d)", RTK_PORT, RTK_BAUD)
    while True:
        try:
            ser = serial.Serial(RTK_PORT, RTK_BAUD, timeout=1)
            with data_lock: 
                rtk_state["active"] = True
                if rtk_state["status"] in ["未接入", "未知"]:
                    rtk_state["status"] = "串口通, 寻星中..." 
            logger.info("✅ RTK 串口打开成功") 
            # 👇 QA 终极修复：补齐 10Hz GGA 坐标输出，并写入 SAVECONFIG 永久固化！
            # 假设你的两根天线相距 50cm，允许 2cm 误差
            # 请根据你的实际物理测量值修改下面的 50 和 2 ！！！
            # 👇 QA 终极修复：效仿 test.py 的节奏，喂一句，等 0.1 秒！
            init_cmds = [
                "GNGGA 0.1\r\n",
                "GPTRA 0.1\r\n",
                "CONFIG HEADING LENGTH 51 20\r\n", # 长度误差约束
                "SAVECONFIG\r\n"
            ]
            for cmd in init_cmds:
                ser.write(cmd.encode('ascii'))
                time.sleep(0.5)  # 👈 这 0.1 秒的吞咽时间是救命的！
            # 👆 ========================================================= 👆
            
            while True:
                line = ser.readline().decode('ascii', errors='ignore').strip()
                # 👇 QA 透视眼补丁：只要串口吐了数据，就原封不动地打印出来！
                if line:
                    logger.debug("🛰️ [RTK 原始数据] %s", line)
                # 👆 ======================================================== 👆
                if line.startswith('$GPGGA') or line.startswith('$GNGGA') or line.startswith('$BDGGA'):
                    parts = line.split(',')
                    if len(parts) >= 10:
                        q = int(parts[6]) if parts[6] else 0
                        status_dict = {0: "无效(0星/未定位)", 1: "单点(误差大)", 2: "浮点(DGPS)", 4: "固定(Fix)", 5: "浮点(Float)"}
                        with data_lock:
                            rtk_state["sats"] = int(parts[7]) if parts[7] else 0
                            rtk_state["status"] = status_dict.get(q, f"未知({q})")
                            if q > 0 and parts[2] and parts[4]:
                                rtk_state["lat"] = parse_nmea_coord(parts[2], parts[3])
                                rtk_state["lon"] = parse_nmea_coord(parts[4], parts[5])
                
                # elif line.startswith('$GPHDT') or line.startswith('$GNHDT'):
                #     parts = line.split(',')
                #     if len(parts) >= 3 and parts[1]:
                #         with data_lock: rtk_state["heading"] = float(parts[1])
                
                elif line.startswith('$GPTRA') or line.startswith('$GNTRA'):
                    parts = line.split(',')
                    if len(parts) >= 6:
                        with data_lock:
                            if parts[2]: rtk_state["heading"] = float(parts[2])
                            if parts[3]: rtk_state["pitch"] = float(parts[3])
        except serial.SerialException as e:
            with data_lock: 
                rtk_state["active"] = False
                rtk_state["status"] = "串口断开/异常"
            logger.error("RTK 串口异常: %s，2秒后重试...", str(e))
            time.sleep(2)
        except Exception as e:
            with data_lock: 
                rtk_state["active"] = False
                rtk_state["status"] = "未知错误"
            logger.error("RTK 线程异常: %s", str(e), exc_info=True)
            time.sleep(2)

# ==========================================
# 线程 4: 动态航向对齐引擎 (V2.8 核心)
# ==========================================
def dynamic_alignment_thread():
    offset_buffer = deque(maxlen=50) # 滑动平均窗口
    
    while True:
        with data_lock:
            r_status = rtk_state["status"]
            r_heading = rtk_state["heading"]
            raw_yaw_rad = fc_state["raw_yaw"]
            
        # 1. 判断是否在水面且信号有效
        if r_status in ["固定(Fix)", "浮点(DGPS)", "浮点(Float)"] and r_heading > 0:
            raw_yaw_deg = math.degrees(raw_yaw_rad)
            # 计算瞬时偏置
            inst_offset_deg = (r_heading - raw_yaw_deg + 180) % 360 - 180
            inst_offset_rad = math.radians(inst_offset_deg)
            offset_buffer.append(inst_offset_rad)
            
            # 使用圆周平均法 (Circular Mean) 彻底抹平跳动并防止 180度翻转 Bug
            sin_sum = sum(math.sin(ang) for ang in offset_buffer)
            cos_sum = sum(math.cos(ang) for ang in offset_buffer)
            avg_offset_rad = math.atan2(sin_sum, cos_sum)
            
            with data_lock:
                align_state["yaw_offset"] = avg_offset_rad
                align_state["is_aligned"] = True
                
        # 2. 无论是否在水面，永远保持 True Yaw 实时输出
        with data_lock:
            final_true_yaw_rad = raw_yaw_rad + align_state["yaw_offset"]
            # 转换为 0-360 度给上位机显示
            align_state["true_yaw"] = (math.degrees(final_true_yaw_rad) + 360) % 360
            
        time.sleep(0.05) # 20Hz 刷新率

# ==========================================
# 线程 5: USBL 声学信标引擎 (V2.8 核心)
# ==========================================
def usbl_thread():
    last_valid_time = 0.0
    reader = None
    
    # 🌟【新增】：建立长度为 8 的滑动窗口（约 0.5~1 秒的历史数据）
    x_buffer = deque(maxlen=8)
    y_buffer = deque(maxlen=8)
    z_buffer = deque(maxlen=8)
    
    while True:
        try:
            if reader is None:
                reader = ROVLSerialThread(baudrate=USBL_BAUD, port_hint=USBL_PORT)
                reader.start()
                with data_lock: usbl_state["status_msg"] = "串口就绪,等待回波" 
                logger.info("📡 USBL 引擎已挂载至 %s", USBL_PORT)

            usrth = reader.get_latest_usrth()
            userr = reader.get_latest_userr()
            curr_time = time.time()
            
            if userr and userr.valid:
                with data_lock:
                    usbl_state["active"] = False
                    usbl_state["status_msg"] = "声学报错(丢失)"
                    x_buffer.clear(); y_buffer.clear(); z_buffer.clear() # 丢失时清空缓存
                    
            if usrth and usrth.valid:
                data = usrth.to_dict()
                ls = data.get("ls")
                xyz = usrth.get_position_vector() 
                
                with data_lock:
                    usbl_state["active"] = True
                    last_valid_time = curr_time
                    
                    if xyz is not None:
                        # 🌟【新增】：将新数据压入缓存队列
                        x_buffer.append(xyz[0])
                        y_buffer.append(xyz[1])
                        z_buffer.append(xyz[2])
                        
                        # 计算平均值以抹平瞬间跳动
                        smooth_x = sum(x_buffer) / len(x_buffer)
                        smooth_y = sum(y_buffer) / len(y_buffer)
                        smooth_z = sum(z_buffer) / len(z_buffer)

                        usbl_state["raw_target_x"] = smooth_x
                        usbl_state["raw_target_y"] = smooth_y
                        usbl_state["raw_target_z"] = smooth_z
                        usbl_state["dist_to_target"] = math.hypot(smooth_x, smooth_y, smooth_z)
                        
                        if ls is not None and ls < 0: usbl_state["status_msg"] = "需校准"
                        else: usbl_state["status_msg"] = "在线"
                    else:
                        usbl_state["status_msg"] = "无目标(搜寻中)"
            
            if curr_time - last_valid_time > 3.0:
                with data_lock:
                    usbl_state["active"] = False
                    if "串口" not in usbl_state["status_msg"]: 
                        usbl_state["status_msg"] = "声学离线/无信号"
                    x_buffer.clear(); y_buffer.clear(); z_buffer.clear()
                    
            time.sleep(0.1)
            
        except Exception as e:
            with data_lock:
                usbl_state["active"] = False
                usbl_state["status_msg"] = "端口异常断开"
            logger.error("USBL 线程异常: %s", str(e), exc_info=True)
            if reader:
                reader.stop()
                reader = None
            time.sleep(2)

# ==========================================
# 线程 6/7: 本地与网络遥测中心
# ==========================================
# ==========================================
# 线程 6/7: 本地与网络遥测中心 (透视查错版)
# ==========================================
def pub_telemetry_thread():
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)  # 允许广播
        logger.info("📡 遥测广播已启动 -> 目标 IP: %s:%d", WINDOWS_IP, WINDOWS_PORT)
    except OSError as e:
        logger.critical("无法创建遥测 Socket: %s", str(e))
        raise
    
    while True:
        try:
            with data_lock:
                payload = {
                    "main_running": main_running,
                    "nav": mission_state.copy(),  # 使用副本避免锁竞争
                    "fc": fc_state.copy(),
                    "dvl": dvl_state.copy(),
                    "rtk": rtk_state.copy(),
                    "align": align_state.copy(), 
                    "usbl": usbl_state.copy(),   
                    "vision": vision_state.copy() 
                }
            json_str = json.dumps(payload).encode('utf-8')
            sock.sendto(json_str, (WINDOWS_IP, WINDOWS_PORT)) 
            sock.sendto(json_str, ("127.0.0.1", LOCAL_PUB_PORT)) 
        except TypeError as e:
            logger.error("遥测数据序列化失败: %s", str(e), exc_info=True)
        except OSError as e:
            logger.error("遥测发送网络错误: %s", str(e))
        except Exception as e:
            logger.error("⚠️ 致命: 遥测发送异常 -> %s", str(e), exc_info=True)
        time.sleep(0.1)

# ==========================================
# 线程 7: UDP 指令接收 (带打印诊断)
# ==========================================
def sub_command_thread():
    global main_running, last_rc_time
    global last_qgc_override_time 
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)  # 允许端口复用
    try:
        sock.bind(("0.0.0.0", LOCAL_SUB_PORT))
        logger.info("指令接收器已绑定到端口 %d", LOCAL_SUB_PORT)
    except OSError as e:
        logger.critical("无法绑定到端口 %d: %s，程序退出", LOCAL_SUB_PORT, str(e))
        raise
    
    while True:
        try:
            data, addr = sock.recvfrom(2048)
            cmd = json.loads(data.decode('utf-8'))
            action = cmd.get("action")
            
            # 🚨 修复误触发 Bug：去掉了这里全局的 main_running = True
                
            if action == "rc":
                with data_lock:
                    main_running = True  # 只有真正收到推力包，才宣告引擎存活
                    rc_cmd["fwd"], rc_cmd["lat"] = cmd.get("fwd", 0), cmd.get("lat", 0)
                    rc_cmd["z"], rc_cmd["yaw"] = cmd.get("z", 500), cmd.get("yaw", 0)
                    last_rc_time = time.time()
            elif action == "update_mission":
                with data_lock: mission_state.update(cmd.get("nav_data", {}))
            elif action == "set_mode":
                try:
                    master.mav.set_mode_send(master.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, cmd["mode_id"])
                except (KeyError, AttributeError) as e:
                    logger.warning("设置模式失败: %s", str(e))
            elif action == "arm":
                try:
                    master.arducopter_arm()
                except AttributeError as e:
                    logger.warning("解锁命令失败: %s", str(e))
            elif action == "disarm":
                try:
                    master.arducopter_disarm()
                except AttributeError as e:
                    logger.warning("上锁命令失败: %s", str(e))
            elif action == "set_origin":
                try:
                    master.mav.set_gps_global_origin_send(master.target_system, int(cmd["lat"] * 1e7), int(cmd["lon"] * 1e7), 0)
                except (KeyError, ValueError) as e:
                    logger.warning("设置原点失败: %s", str(e))
            elif action == "clear_ekf":
                with data_lock: fc_state["ekf_failed"] = False
            # 👇 新增：拦截并更新视觉状态
            elif action == "update_vision":
                with data_lock:
                    vision_state.update(cmd.get("vision_data", {}))
                    last_vision_time = time.time()  # 喂狗
            # 👇 满足需求：接管逻辑与持续打印
            elif action == "qgc_override":
                with data_lock:
                    is_active = cmd.get("active", False)
                    fc_state["qgc_override"] = is_active
                    last_qgc_override_time = time.time()
            else:
                logger.debug("未知指令动作: %s (来自 %s)", action, addr)
        except json.JSONDecodeError as e:
            logger.warning("JSON 解析失败 (来自 %s): %s", addr, str(e))
        except KeyError as e:
            logger.warning("指令缺少必要字段: %s (来自 %s)", str(e), addr)
        except Exception as e:
            logger.error("指令处理异常 (来自 %s): %s", addr, str(e), exc_info=True)

if __name__ == "__main__":
    logger.info("🚀 守护基座 (Sensor Hub V2.8) 启动！全环境态势感知已就绪...")
    logger.info("配置信息 - MAV: %s, DVL: %s:%d, RTK: %s, USBL: %s", 
                MAV_CONN_STR, DVL_IP, DVL_PORT, RTK_PORT, USBL_PORT)
    
    threads = []
    try:
        # 🌟 必须启动所有 7 个感知与通讯线程！
        thread_targets = [
            (fc_io_thread, "飞控IO"),
            (dvl_thread, "DVL"),
            (rtk_thread, "RTK"),
            (dynamic_alignment_thread, "航向对齐"),
            (usbl_thread, "USBL"),
            (pub_telemetry_thread, "遥测广播"),
            (sub_command_thread, "指令接收")
        ]
        
        for target, name in thread_targets:
            t = threading.Thread(target=target, daemon=True, name=name)
            t.start()
            threads.append(t)
            logger.info("✅ 线程 [%s] 已启动", name)
        
        logger.info("🎉 所有线程启动成功，系统运行中...")
        
        # 主线程保持运行
        while True: 
            time.sleep(10)
            
    except KeyboardInterrupt:
        logger.info("\n🛑 收到中断信号，正在关闭...")
    except Exception as e:
        logger.critical("系统致命错误: %s", str(e), exc_info=True)
        raise
    finally:
        logger.info("👋 Sensor Hub 已退出")