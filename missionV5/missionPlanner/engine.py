#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
=============================================================================
 ROV 核心业务引擎 (Engine V3.0 - 异步状态机雏形)
 彻底移除 input() 阻塞，接入上位机 UDP 指令控制
=============================================================================
"""

import time
import math
import sys
import socket
import json
import threading
import configparser
import os
import logging
from collections import deque

# 添加父目录到 Python 路径，以便导入 logger_config
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from rov_api import ROVApi  
from logger_config import setup_logger

# --- 初始化日志系统 ---
logger = setup_logger(name="NavEngine", log_level=logging.INFO)  

# --- 加载配置文件 ---
config = configparser.ConfigParser()
config_path = os.path.join(os.path.dirname(__file__), '..', 'config.ini')
config.read(config_path, encoding='utf-8')

# --- 任务配置 (从配置文件读取) ---
ORIGIN_LAT = config.getfloat('MISSION', 'ORIGIN_LAT', fallback=31.600000)
ORIGIN_LON = config.getfloat('MISSION', 'ORIGIN_LON', fallback=117.300000)
ENGINE_CMD_PORT = config.getint('NETWORK', 'ENGINE_CMD_PORT', fallback=10000)  

# ==========================================
# 🌟 V3.0 核心：定义机器人的六大生命周期
# ==========================================
class EngineState:
    STANDBY = "STANDBY"         # 闲置待机，等待上位机下发任务配置
    READY = "READY"             # 任务已加载，等待“起飞”指令
    TAKEOFF = "TAKEOFF"         # 正在执行绕过安全检查的强制起飞序列
    NAVIGATING = "NAVIGATING"   # 航段执行中 (PID 狂飙)
    EVALUATING = "EVALUATING"   # 已悬停，进入 HMI 评估面板 (等待微调指令)
    ABORTED = "ABORTED"         # 紧急终止，电机锁死

class ROVNavEngine:
    def __init__(self, cmd_port=None):
        self.api = ROVApi()
        
        # --- V3.0 状态机核心变量 ---
        self.state = EngineState.STANDBY
        self.cmd_queue = deque()  # 无锁线程安全队列，存放上位机指令
        # 如果未指定端口，则使用配置文件中的值
        self.cmd_port = cmd_port if cmd_port is not None else ENGINE_CMD_PORT
        
        # --- 任务配置参数 (以前由 run_wizard 输入，现在由 UDP 接收) ---
        self.task_mode = 1        
        self.coord_sys = 1        
        self.heading_mode = 1     
        self.target_pts = []      
        self.current_pt_index = 0
        
        self.manual_yaw_offset_rad = 0.0
        self.current_target_true_x = 0.0
        self.current_target_true_y = 0.0
        
        self.display_lat = 0.0
        self.display_lon = 0.0
        self.display_fwd = 0.0
        self.display_right = 0.0

        self.home_raw_x = 0.0
        self.home_raw_y = 0.0

        # 👇 补上这两个虚拟的地球物理原点（用于局部 NED 坐标系的展开计算）
        # 从配置文件读取，允许动态修改
        self.origin_lat = ORIGIN_LAT
        self.origin_lon = ORIGIN_LON

        # PID 控制器的历史变量 (提升为类成员，防止跨帧丢失)
        self.integral_fwd = 0.0
        self.integral_yaw = 0.0
        self.last_err_dist = 0.0
        self.last_err_yaw = 0.0
        self.last_dvl_move_time = 0.0

        # 👇 QA 补丁：补上缺失的标记，防止属性报错！
        self.is_fine_tune = False

        # 👇 QA 新增：引擎静态偏置角
        self.mission_yaw_offset = 0.0
        # ==========================================
        # 🌟 V5.2 新增：Task=2 专用子状态机记忆体
        # ==========================================
        
        self.search_yaw_accumulated = 0.0 # 记录已扫海的累计角度
        self.search_anchor_x = 0.0        # 扫海物理抛锚点 X
        self.search_anchor_y = 0.0        # 扫海物理抛锚点 Y
        self.search_last_yaw = 0.0        # 用于积分旋转圈数
        
        # ==========================================
        # 🌟 V5.3 新增：Task=2 高级视觉状态机记忆体
        # ==========================================
        self.t2_phase = "HOMING"          # 初始为：盲区接敌
        self.last_vision_dx = 1.0         # 记忆目标最后消失的方位
        self.last_vision_seen_time = 0.0  # 🌟 新增：YOLO 防抖看门狗时间戳
        self.last_vision_x = 0.0          # 🌟 新增：最后看到目标时的绝对物理 X
        self.last_vision_y = 0.0          # 🌟 新增：最后看到目标时的绝对物理 Y
        self.last_vision_ratio = 0.15     # 🌟 新增：记忆目标最后消失时的大小比例

        # 扇形步进扫海参数 (Step-and-Stare)
        self.search_anchor_x = 0.0
        self.search_anchor_y = 0.0
        self.sweep_center_yaw = 0.0       # 扫海时的中心基准角
        self.sweep_sequence = []          # 🌟 新增：扫海的相对角度序列规划
        self.sweep_seq_index = 0          # 当前执行到序列的哪一步
        self.sweep_pause_start = 0.0      # 凝视停顿计时器
        self.is_sweep_pausing = False     # 是否处于凝视停顿状态
        
        # 🚀 启动专门接收上位机指令的监听线程
        # 🚀 启动专门接收上位机指令的监听线程
        threading.Thread(target=self.udp_command_listener, daemon=True).start()
        logger.info("👂 业务引擎 V3.0 已启动！监听上位机指令于 UDP 端口: %d", self.cmd_port)

    # ==========================================
    # 🌟 V3.0 新增：非阻塞 UDP 指令接收器
    # ==========================================
    def udp_command_listener(self):
        """专门接收从 dashboard.py 或 QGC 发来的控制 JSON"""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("0.0.0.0", self.cmd_port))
        logger.info("UDP 指令监听器已绑定到端口 %d", self.cmd_port)
        while True:
            try:
                data, addr = sock.recvfrom(2048)
                cmd_dict = json.loads(data.decode('utf-8'))
                logger.info("\n📩 收到上位机指令: %s (来自 %s)", cmd_dict['cmd'], addr)
                self.cmd_queue.append(cmd_dict)
            except json.JSONDecodeError as e:
                logger.warning("JSON 解析失败: %s", str(e))
            except Exception as e:
                logger.error("UDP 指令接收异常: %s", str(e), exc_info=True)

    def get_true_state(self):
        with self.api.data_lock:
            raw_x = self.api.fc_state["raw_x"]
            raw_y = self.api.fc_state["raw_y"]
            raw_yaw = self.api.fc_state["raw_yaw"]

        rel_raw_x = raw_x - self.home_raw_x
        rel_raw_y = raw_y - self.home_raw_y

        # 👇 兼容所有模式的底层解析：
        seg_x = rel_raw_x * math.cos(self.mission_yaw_offset) - rel_raw_y * math.sin(self.mission_yaw_offset)
        seg_y = rel_raw_x * math.sin(self.mission_yaw_offset) + rel_raw_y * math.cos(self.mission_yaw_offset)
        
        # 模式 1/2/3 中，segment_base 永远是 0.0；模式 4 才会用它累加
        true_x = self.segment_base_true_x + seg_x
        true_y = self.segment_base_true_y + seg_y
        true_yaw_rad = raw_yaw + self.mission_yaw_offset
        
        return true_x, true_y, true_yaw_rad

    def update_segment_frame(self, new_yaw_offset=None):
        """核心手术：分段式局部坐标系更新，仅在模式 4 下被调用"""
        curr_true_x, curr_true_y, _ = self.get_true_state()
        with self.api.data_lock:
            curr_raw_x = self.api.fc_state.get("raw_x", 0.0)
            curr_raw_y = self.api.fc_state.get("raw_y", 0.0)
        
        # 原点瞬间平移到脚底
        self.home_raw_x = curr_raw_x
        self.home_raw_y = curr_raw_y
        
        # 封存历史总里程
        self.segment_base_true_x = curr_true_x
        self.segment_base_true_y = curr_true_y

        if new_yaw_offset is not None:
            self.mission_yaw_offset = new_yaw_offset
            logger.info("\n🔄 [零速修正 ZUPT] 航向基准已重新校准！彻底切断陀螺仪历史漂移。")


    def gps_to_local_ned(self, lat, lon):
        R = 6378137.0
        d_lat = math.radians(lat - self.origin_lat)
        d_lon = math.radians(lon - self.origin_lon)
        return d_lat * R, d_lon * R * math.cos(math.radians(self.origin_lat))

    def local_ned_to_gps(self, x, y):
        if self.origin_lat == 0:
            return 0.0, 0.0
        R = 6378137.0
        d_lat = x / R
        d_lon = y / (R * math.cos(math.radians(self.origin_lat)))
        return self.origin_lat + math.degrees(d_lat), self.origin_lon + math.degrees(d_lon)

    def run(self):
        """V3.0 状态机主循环 (Tick 频率: 20Hz)"""
        last_tick_time = time.time()
        
        try:
            while True:
                try:
                    current_time = time.time()
                    dt = current_time - last_tick_time
                    if dt < 0.05:  # 限制最高 20Hz
                        time.sleep(0.01)
                        continue
                    last_tick_time = current_time

                    # 1. 优先处理高优先级指令 (如紧急停止)
                    self.process_commands()
                    
                    # 👇 QA 补丁：每秒 20 次，向全网广播自己当前的生命周期状态！
                    self.api.broadcast_engine_state(self.state)
                    
                    # 2. 状态机路由分发
                    if self.state == EngineState.STANDBY:
                        self.tick_standby()
                    elif self.state == EngineState.READY:
                        self.tick_ready()
                    elif self.state == EngineState.TAKEOFF:
                        self.tick_takeoff()
                    elif self.state == EngineState.NAVIGATING:
                        self.tick_navigating(dt)
                    elif self.state == EngineState.EVALUATING:
                        self.tick_evaluating()
                    elif self.state == EngineState.ABORTED:
                        self.tick_aborted()
                        
                except KeyboardInterrupt:
                    logger.info("\n🛑 收到中断信号，正在安全关闭...")
                    self.api.send_rc(0, 0, 0)
                    break
                except Exception as e:
                    logger.error("状态机循环异常: %s", str(e), exc_info=True)
                    # 发生异常时进入安全状态
                    self.state = EngineState.ABORTED
                    self.api.send_rc(0, 0, 0)
                    time.sleep(1)  # 防止异常循环过快
        finally:
            logger.info("👋 NavEngine 已退出")

    def process_commands(self):
        """消化队列中的 UI 指令"""
        while self.cmd_queue:
            try:
                cmd_dict = self.cmd_queue.popleft()
                cmd = cmd_dict.get("cmd")

                if cmd is None:
                    logger.warning("收到空指令，跳过")
                    continue

                # 🚨 全局抢占式指令：紧急终止
                if cmd == "abort":
                    logger.critical("🚨 收到全局终止指令！立即切断动力！")
                    self.api.send_rc(0, 0, 0, z=500)
                    self.api.send_command({"action": "disarm"})
                    self.state = EngineState.ABORTED
                    continue

                # 状态相关指令分发
                # 👇 QA 修复：允许从“正常待命”和“紧急终止”两种状态下，通过下发新任务来满血复活！
                if self.state in [EngineState.STANDBY, EngineState.ABORTED] and cmd == "upload_mission":
                    if self.state == EngineState.ABORTED:
                        logger.info("\n🔄 系统从紧急锁死状态中复位，准备接收新任务...")
                    self.handle_upload_mission(cmd_dict)
                
                elif self.state == EngineState.READY and cmd == "start":
                    # 1. 绝对坐标模式拦截：必须等待 RTK Fixed
                    if self.coord_sys == 2:
                        with self.api.data_lock:
                            r_stat = self.api.rtk_state.get("status", "")
                        if r_stat not in ["固定(Fix)", "浮点(DGPS)", "浮点(Float)"]:
                            logger.warning("\n🚨 拒绝起飞：绝对坐标模式必须等待 RTK 信号！当前状态: %s", r_stat)
                            logger.warning("👉 请在仪表盘观察 RTK 信号，变绿后再点击起飞！")
                            continue 
                    
                    # 2. 👇 QA 新增修复：双天线模式拦截：必须等待底层滤波收敛对齐！
                    if self.heading_mode == 1:
                        with self.api.data_lock:
                            is_aligned = self.api.align_state.get("is_aligned", False)
                            r_head = self.api.rtk_state.get("heading", 0.0)
                        if not is_aligned or r_head <= 0:
                            logger.warning("\n🚨 拒绝起飞：双天线系统正在执行圆周均值滤波对齐中...")
                            logger.warning("👉 必须等待系统完全收敛 (is_aligned=True) 才能起飞，请 2 秒后再试！")
                            continue 
                    
                    # 3. 👇 QA 新增修复：兼容手动航向注入 (Heading=2)
                    if self.heading_mode == 2:
                        real_yaw = cmd_dict.get("real_yaw", 0.0) # 需要上位机发 JSON 时带上 "real_yaw": xxx
                        with self.api.data_lock:
                            raw_yaw = self.api.fc_state.get("raw_yaw", 0.0)
                        self.manual_yaw_offset_rad = math.radians(real_yaw) - raw_yaw

                    print("🚀 各项安全锁均已通过！收到起飞指令，进入 TAKEOFF 序列！")
                    logger.info("🚀 起飞序列启动 - 任务模式: %d, 坐标系统: %d, 航向模式: %d", 
                               self.task_mode, self.coord_sys, self.heading_mode)
                    self.state = EngineState.TAKEOFF
                    
                elif self.state == EngineState.EVALUATING:
                    self.handle_evaluating_commands(cmd)
                else:
                    logger.debug("指令 '%s' 在当前状态 '%s' 下被忽略", cmd, self.state)
                    
            except Exception as e:
                logger.error("处理指令时发生异常: %s", str(e), exc_info=True)

    def handle_upload_mission(self, cmd_dict):
        """解析上位机下发的任务配置 (代替 run_wizard)"""
        self.task_mode = cmd_dict.get("task_mode", 1)
        self.coord_sys = cmd_dict.get("coord_sys", 1)
        self.heading_mode = cmd_dict.get("heading_mode", 1)
        self.target_pts = cmd_dict.get("waypoints", [])
        
        # 🚨 QA 核心修复：每次接收新任务时，必须将航点执行进度重置为 0！
        # 否则引擎会带着上一趟任务的进度，直接判定新任务已经执行完毕。
        self.current_pt_index = 0
        
        # 👇 QA 新增防呆拦截：声学搜寻模式物理信标唯一，严禁多点任务！
        if self.task_mode == 2 and len(self.target_pts) > 1:
            logger.warning("\n🚨 拦截：[声学搜寻模式] 仅支持单目标点搜索！")
            logger.warning("👉 系统强制覆盖：已自动丢弃后续 %d 个冗余航点！", len(self.target_pts)-1)
            self.target_pts = [self.target_pts[0]]  # 强行截断，只保留第一个目标点
            
        # 防呆拦截
        if self.coord_sys == 2 and self.heading_mode == 3:
            logger.warning("🚨 拦截：绝对坐标配合盲飞！强制转为双天线模式！")
            self.heading_mode = 1
            
        logger.info("✅ 任务下发成功！共 %d 个航点。等待起飞指令...", len(self.target_pts))
        self.state = EngineState.READY

    # ==========================================
    # 🌟 V3.0 状态机 Tick 动作 (绝对禁止使用 while True)
    # ==========================================
    def load_next_waypoint(self):
        """🌟 QA 修复：专门负责从队列中取出航点，并计算真实的局部控制坐标"""
        if self.current_pt_index < len(self.target_pts):
            pt = self.target_pts[self.current_pt_index]
            logger.info("\n📍 正在装载第 %d 个航点: %s", self.current_pt_index + 1, pt)
            
            if self.coord_sys == 1:  # 相对坐标模式
                fwd, right = pt[0], pt[1]
                
                # 👇 QA 补丁 1：补全 UI 透传变量，解决仪表盘显示 0.0 的问题！
                self.display_fwd = fwd
                self.display_right = right
                self.display_lat = 0.0
                self.display_lon = 0.0

                # 👇 QA 修复 1：局部控制靶心永远基于飞控内部推算坐标系！绝对不能混入 ref_yaw 发生旋转！
                self.current_target_true_x = self.mission_base_x + fwd * math.cos(self.mission_base_yaw) - right * math.sin(self.mission_base_yaw)
                self.current_target_true_y = self.mission_base_y + fwd * math.sin(self.mission_base_yaw) + right * math.cos(self.mission_base_yaw)
                
                # 👇 QA 修复 2：恢复 RTK 绝对靶心的计算！必须使用起飞时的真实地球航向 (ref_yaw) 进行投影！
                ref_yaw = self.mission_start_rtk_heading_rad if self.heading_mode == 3 else self.mission_base_yaw
                self.target_rtk_x = self.mission_base_rtk_x + fwd * math.cos(ref_yaw) - right * math.sin(ref_yaw)
                self.target_rtk_y = self.mission_base_rtk_y + fwd * math.sin(ref_yaw) + right * math.cos(ref_yaw)
                
            
            # 👇 新增：补回缺失的经纬度绝对坐标模式分支！
            elif self.coord_sys == 2:
                lat, lon = pt[0], pt[1]
                # 传入目标经纬度，相对于 origin_lat/lon 计算出 NED 的米数
                self.current_target_true_x, self.current_target_true_y = self.gps_to_local_ned(lat, lon)
                self.target_rtk_x, self.target_rtk_y = self.current_target_true_x, self.current_target_true_y

                # 👇 QA 补丁：多点切换时，必须重置积分和微调标记，防止猛冲！
            self.is_fine_tune = False
            self.integral_fwd = 0.0
            self.integral_yaw = 0.0
            self.last_err_dist = 0.0
            self.last_err_yaw = 0.0
            self.last_dvl_move_time = time.time()

            # 🚨 QA 核心修复 1：解除 POSHOLD 死锁，强行切回 DEPTH_HOLD！
            logger.info("\n🌊 正在切回 DEPTH_HOLD (定深) 模式准备航行...")
            self.api.send_command({"action": "set_mode", "mode_id": 2})
            time.sleep(0.5) # 给飞控 0.5 秒的模式切换响应时间

            # 👇 V5.3 新增：每次装载新航点，重置视觉子状态机！
            self.t2_phase = "HOMING"
            self.last_vision_seen_time = time.time()
            self.sweep_sequence = []
            self.is_sweep_pausing = False

            self.state = EngineState.NAVIGATING
        else:
            logger.info("\n🎉 全部航段执行完毕！ROV 进入待命模式。")
            self.api.send_rc(0, 0, 0)
            self.state = EngineState.STANDBY

    def tick_standby(self):
        """待机帧：发个低频看门狗，什么都不干，等任务"""
        self.api.send_rc(0, 0, 0)
        # 限制打印频率，防止刷屏
        if int(time.time() * 20) % 20 == 0: 
            sys.stdout.write("\r[STANDBY] 闲置待机中，等待上位机下发任务 (upload_mission)...  ")
            sys.stdout.flush()

    def tick_ready(self):
        """准备帧：任务已就绪，等起飞指令"""
        self.api.send_rc(0, 0, 0)
        if int(time.time() * 20) % 20 == 0:
            sys.stdout.write("\r[READY] 任务已加载，等待起飞指令 (start)...  ")
            sys.stdout.flush()

    def tick_takeoff(self):
        """起飞序列：执行强制解锁、获取起飞基准坐标、装载首个航点"""
        logger.info("\n🚀 执行自动解锁与强制下潜序列...")
        
        # 1. 绕过安全检查，强制切手动模式 -> 解锁
        if not self.api.fc_state["is_armed"]:
            self.api.send_command({"action": "set_mode", "mode_id": 19}) # 19 为 MANUAL
            time.sleep(1)
            self.api.send_command({"action": "arm"})
            time.sleep(1.5)
            
            # 👇 QA 强烈要求补上的防线：确认飞控是否真的解锁成功！撕开假高潮！
            with self.api.data_lock:
                if not self.api.fc_state["is_armed"]:
                    logger.critical("\n🚨 致命错误：飞控拒绝解锁！电机已被底层物理死锁！")
                    logger.critical("👉 请检查：1. 是否拔了手柄但没关飞控安全检查？ 2. QGC 报了什么 PreArm 错误？")
                    self.state = EngineState.ABORTED
                    return
            # 👆 ======================================================== 👆

        # 2. 切入定深模式 (DepthHold) 并清除底层 EKF 报错
        self.api.send_command({"action": "set_mode", "mode_id": 2}) # 2 为 DEPTH_HOLD
        time.sleep(1)
        self.api.send_command({"action": "clear_ekf"})
        time.sleep(0.2)
        
        # 3. 抓取底层原始坐标与 RTK 状态
        with self.api.data_lock:
            self.home_raw_x = self.api.fc_state.get("raw_x", 0.0)
            self.home_raw_y = self.api.fc_state.get("raw_y", 0.0)
            # 👇 QA 修复 1：补抓 raw_yaw，为盲飞模式提供机头朝向基准
            raw_yaw = self.api.fc_state.get("raw_yaw", 0.0) 
            
            r_lat = self.api.rtk_state.get("lat", 0.0)
            r_lon = self.api.rtk_state.get("lon", 0.0)
            r_head = self.api.rtk_state.get("heading", 0.0)
            
        # 🌟 终极修复 2：在起飞时，一次性锁死引擎基准偏置！
        # 👇 QA 补丁：模式 1 和 4 在起飞时都锁定双天线的初始偏置
        if self.heading_mode in [1, 4]:
            with self.api.data_lock:
                self.mission_yaw_offset = self.api.align_state.get("yaw_offset", 0.0)
        elif self.heading_mode == 2:
            self.mission_yaw_offset = self.manual_yaw_offset_rad
        elif self.heading_mode == 3:
            self.mission_yaw_offset = -raw_yaw

        # 👇 起飞时清空全局累加器
        self.segment_base_true_x = 0.0
        self.segment_base_true_y = 0.0
        self.mission_base_x, self.mission_base_y, self.mission_base_yaw = self.get_true_state()

        # 4. 计算推算体系下的(0,0)原点和初始航向
        self.mission_base_x, self.mission_base_y, self.mission_base_yaw = self.get_true_state()
        
        # 单独记录起飞瞬间的真实地球航向 (专门给盲飞计算相对转绝对时使用)
        self.mission_start_rtk_heading_rad = math.radians(r_head)
        
        # 5. 👇 QA 修复 3：刷新物理经纬度原点，并保存 RTK 体系下的绝对坐标
        if r_lat != 0 and r_lon != 0:
            # 极其关键：必须覆盖 origin_lat/lon，否则经纬度任务会引发千万米瞬移！
            self.origin_lat = r_lat  
            self.origin_lon = r_lon  
            self.mission_base_rtk_x, self.mission_base_rtk_y = self.gps_to_local_ned(r_lat, r_lon)
        else:
            self.mission_base_rtk_x, self.mission_base_rtk_y = 0.0, 0.0
            
        print(f"🎯 已锁定全局推算基准 -> X: {self.mission_base_x:.2f}, Y: {self.mission_base_y:.2f}")
        print(f"🌍 已锁定 RTK 绝对基准 -> 原点: {self.origin_lat:.6f}, {self.origin_lon:.6f} | 真实航向: {r_head:.1f}°")
        logger.info("🎯 起飞基准锁定 - X: %.2f, Y: %.2f, RTK原点: %.6f, %.6f", 
                   self.mission_base_x, self.mission_base_y, self.origin_lat, self.origin_lon)

        # 6. 初始化狂飙阶段的 PID 记忆变量，防止携带上一次任务的积分“残影”
        self.integral_fwd = 0.0
        self.integral_yaw = 0.0
        self.last_err_dist = 0.0
        self.last_err_yaw = 0.0
        self.last_dvl_move_time = time.time()
        
        # 7. 装载第一个航点，并在函数内部自动将状态机切入 NAVIGATING 狂飙模式
        logger.info("\n------------------ PID 狂飙航行阶段 ------------------")
        self.load_next_waypoint()

    def tick_navigating(self, dt):
        """
        🚀 狂飙帧：每次只计算 0.05 秒内的动作！(V5.0 视觉融合版)
        """
        with self.api.data_lock:
            if self.api.fc_state["ekf_failed"]:
                self.api.send_command({"action": "clear_ekf"})
            curr_qgc_depth = self.api.fc_state["qgc_depth"]
            is_dvl_valid = self.api.dvl_state["valid"] and self.api.dvl_state["active"]
            is_overridden = self.api.fc_state.get("qgc_override", False)
            # 🌟 新增：获取最高级视觉状态
            v_state = self.api.vision_state.copy() 
            is_vision_locked = v_state.get("active", False)

        curr_true_x, curr_true_y, curr_true_yaw_rad = self.get_true_state()
        current_time = time.time()

        # DVL 丢失防死锁保护 (保持不变)
        if is_dvl_valid:
            self.last_dvl_move_time = current_time
        elif current_time - self.last_dvl_move_time > 3.0:
            logger.error("\n🚨 致命告警：DVL 彻底丢失导致位置解算停滞！")
            self.api.send_rc(0, 0, 0)
            self.api.send_command({"action": "set_mode", "mode_id": 16})
            self.state = EngineState.EVALUATING
            return

        # ========================================================
        # 🌟 V5.3 高级视觉子状态跃迁引擎 (HSM)
        # ========================================================
        if self.task_mode == 2:
            if is_vision_locked:
                self.last_vision_seen_time = current_time # 持续喂狗
                # 👇 QA 修复：把 "HOMING" 加入列表，只要眼睛看到目标，立刻切入 16 开启狙击定点！
                if self.t2_phase in ["HOMING", "COASTING", "SWEEPING", "WAITING"]:
                    logger.info("\n🎯 目标捕获！切入 POSHOLD 定点狙击模式！")
                    self.api.send_command({"action": "set_mode", "mode_id": 16}) # 👈 改为 16
                    time.sleep(0.5)
                self.t2_phase = "TRACKING"
                
            else:
                if self.t2_phase == "TRACKING":
                    # 💡 痛点 1 解决：刚丢失，进入 COASTING (防抖/幽灵滑行)
                    self.t2_phase = "COASTING"
                    logger.warning("\n👻 目标闪烁丢失，启动 2.5 秒看门狗防抖...")

                elif self.t2_phase == "COASTING":
                    # 如果 2.5 秒内都没找回来，判定为彻底丢失，生成扫海规划
                    if current_time - self.last_vision_seen_time > 2.5:
                        self.t2_phase = "SWEEPING"
                        self.search_anchor_x = curr_true_x
                        self.search_anchor_y = curr_true_y
                        self.sweep_center_yaw = curr_true_yaw_rad
                        self.is_sweep_pausing = False
                        self.sweep_seq_index = 0

                        # 💡 痛点 3 解决：趋势预判与渐进式扇形扫海
                        dir_sign = -1.0 if self.last_vision_dx < 0 else 1.0 
                        # 基础扇形探测：同向 30度 -> 反向 30度 -> 同向 60度 -> 反向 60度
                        self.sweep_sequence = [dir_sign*30.0, -dir_sign*30.0, dir_sign*60.0, -dir_sign*60.0]

                        # 判断丢失后，ROV 靠惯性往前冲了多远？
                        drift_from_last_seen = math.hypot(curr_true_x - self.last_vision_x, curr_true_y - self.last_vision_y)
                        if drift_from_last_seen > 1.0:
                            logger.warning("\n⚠️ 惯性位移达 %.2fm！怀疑冲过目标，追加大范围环视序列！", drift_from_last_seen)
                            self.sweep_sequence.extend([dir_sign*120.0, -dir_sign*120.0, 180.0])

                        logger.warning("\n⚠️ 目标彻底丢失！抛锚点(X:%.2f)，启动步进式扇形扫海...", curr_true_x)

        # ========================================================
        # 🌟 核心状态机 MUX (多路复用)
        # ========================================================
        cmd_z = 500

        # 【阶段 A】：盲区接敌
        if self.task_mode == 2 and self.t2_phase == "HOMING":
            usbl = self.api.usbl_state
            if usbl.get("active") and usbl.get("status_msg") in ["在线", "需校准"]:
                u_fwd, u_right = usbl["raw_target_x"], usbl["raw_target_y"]
                usbl_world_x = curr_true_x + (u_fwd * math.cos(curr_true_yaw_rad) - u_right * math.sin(curr_true_yaw_rad))
                usbl_world_y = curr_true_y + (u_fwd * math.sin(curr_true_yaw_rad) + u_right * math.cos(curr_true_yaw_rad))
                self.current_target_true_x = 0.95 * self.current_target_true_x + 0.05 * usbl_world_x
                self.current_target_true_y = 0.95 * self.current_target_true_y + 0.05 * usbl_world_y

            dist = math.hypot(self.current_target_true_x - curr_true_x, self.current_target_true_y - curr_true_y)
            target_heading = math.atan2(self.current_target_true_y - curr_true_y, self.current_target_true_x - curr_true_x)
            err_yaw_deg = (math.degrees(target_heading) - math.degrees(curr_true_yaw_rad) + 180) % 360 - 180 
            
            if dist < 0.5:
                print(f"\n📍 抵达目标盲区，未发现目标。切入 POSHOLD 抛锚，启动周边扫海...")
                self.api.send_command({"action": "set_mode", "mode_id": 16}) # 👈 新增：强行切入定点抵抗水流
                time.sleep(0.5)
                self.t2_phase = "SWEEPING"
                self.search_anchor_x = curr_true_x
                self.search_anchor_y = curr_true_y
                self.sweep_center_yaw = curr_true_yaw_rad
                self.is_sweep_pausing = False
                self.sweep_seq_index = 0
                self.sweep_sequence = [45.0, -45.0, 90.0, -90.0, 180.0] # 盲飞抵达后的默认搜索序列

        # ================== MUX 核心替换 ==================

        # 【阶段 B】：视觉追踪死咬
        elif self.task_mode == 2 and self.t2_phase == "TRACKING":
            v_dx = v_state["dx"]
            v_ratio = v_state["ratio"]
            self.last_vision_dx = v_dx  
            self.last_vision_ratio = v_ratio # 🌟 记住比例
            self.last_vision_x = curr_true_x 
            self.last_vision_y = curr_true_y 
            
            err_yaw_deg = (v_dx / 960.0) * 45.0
            ratio_err = 0.15 - v_ratio
            dist = ratio_err * 8.0 
            # (注意：这里删除了原来的 sys.stdout.write，统一移到函数最后)

        # 【阶段 C1】：防抖滑行 (幽灵态)
        elif self.task_mode == 2 and self.t2_phase == "COASTING":
            # 💡 V5.5 真正的幽灵防抖：继承上一帧的误差，绝不踩刹车！维持推力惯性！
            err_yaw_deg = (self.last_vision_dx / 960.0) * 45.0
            ratio_err = 0.15 - getattr(self, "last_vision_ratio", 0.15)
            dist = ratio_err * 8.0

        # 【阶段 C2】：步进式扇形扫海 (Step-and-Stare)
        elif self.task_mode == 2 and self.t2_phase == "SWEEPING":
            anchor_dist = math.hypot(self.search_anchor_x - curr_true_x, self.search_anchor_y - curr_true_y)
            
            if anchor_dist > 0.8: 
                # 抗流归位
                dist = anchor_dist
                anchor_heading = math.atan2(self.search_anchor_y - curr_true_y, self.search_anchor_x - curr_true_x)
                err_yaw_deg = (math.degrees(anchor_heading) - math.degrees(curr_true_yaw_rad) + 180) % 360 - 180 
                sys.stdout.write(f"\r🌊 [抵抗水流] 偏离锚点 {anchor_dist:.2f}m，正在顶流归位...      ")
            else:
                dist = 0.0
                if self.sweep_seq_index >= len(self.sweep_sequence):
                    print("\n🛑 扇形扫海序列执行完毕未果！切入 POSHOLD 原地待命！")
                    self.api.send_rc(0, 0, 0, z=500)
                    self.api.send_command({"action": "set_mode", "mode_id": 16})
                    self.t2_phase = "WAITING"
                    return 
                
                # 获取当前小阶段的目标旋转角度
                target_offset = self.sweep_sequence[self.sweep_seq_index]
                target_yaw = self.sweep_center_yaw + math.radians(target_offset)
                
                # 计算当前需要转动的差值
                yaw_diff_rad = (target_yaw - curr_true_yaw_rad + math.pi) % (2 * math.pi) - math.pi
                yaw_diff_deg = math.degrees(yaw_diff_rad)
                
                # 💡 痛点 2 解决：扫一下，停一下
                if self.is_sweep_pausing:
                    err_yaw_deg = 0.0 # 停住机头
                    pause_elapsed = current_time - self.sweep_pause_start
                    sys.stdout.write(f"\r⏸️ [步进凝视] 方位角 {target_offset:+.0f}° 凝视中 ({pause_elapsed:.1f}s/1.5s)...     ")
                    
                    if pause_elapsed > 1.5: # 停顿 1.5 秒给 YOLO 计算时间
                        self.is_sweep_pausing = False
                        self.sweep_seq_index += 1 
                else:
                    # 💡 痛点 2 解决：限制扫海极速！将角度误差卡死在 15 度，让 PID 极其轻柔地转头
                    err_yaw_deg = max(-15.0, min(15.0, yaw_diff_deg))
                    sys.stdout.write(f"\r🔍 [扇形寻的] 缓慢转向 {target_offset:+.0f}° 扇区... (剩余 {abs(yaw_diff_deg):.1f}°)    ")
                    
                    if abs(yaw_diff_deg) < 4.0: # 抵达当前小扇区
                        self.is_sweep_pausing = True
                        self.sweep_pause_start = current_time

        # 【阶段 D】：超限休眠待命
        elif self.task_mode == 2 and self.t2_phase == "WAITING":
            sys.stdout.write("\r💤 [待命警戒] 扫海超时，引擎挂起，等待目标重新入框...       ")
            self.api.send_rc(0, 0, 0, z=500) 
            sys.stdout.flush()
            return 
            
        # 【模式 1】：常规点位巡航盲飞
        else:
            dist = math.hypot(self.current_target_true_x - curr_true_x, self.current_target_true_y - curr_true_y)
            target_heading = math.atan2(self.current_target_true_y - curr_true_y, self.current_target_true_x - curr_true_x)
            err_yaw_deg = (math.degrees(target_heading) - math.degrees(curr_true_yaw_rad) + 180) % 360 - 180 

        # ========================================================
        # ========================================================
        # 🌟 V5.1 终极到达判定：彻底拆除追踪模式的“刹车片”
        # ========================================================
        if self.task_mode == 2:
            # 【伴游/刺客模式】
            # 只要是模式 2，永远不进入 EVALUATING (微调悬停) 状态！
            # 目标距离完美时，推力自然为 0。目标一动，立刻继续追。
            pass 
        elif dist < 0.20: 
            # 只有常规的单/多点巡航 (模式 1)，到了坐标点才会悬停等待微调
            print(f"\n🏁 抵达目标区域！当前误差: {dist:.2f}m")
            print("🛑 切入 POSHOLD 进入评估阶段...")
            self.api.send_rc(0, 0, 0)
            self.api.send_command({"action": "set_mode", "mode_id": 16})
            self.state = EngineState.EVALUATING
            return 

        # ========================================================
        # 🚀 V5.6 混合双驱 PID 结算 (狙击手 vs 狂飙)
        # ========================================================
        # 1. 计算视觉模式专属的“柔性死区” (模拟人类微调时的容忍度)
        if self.task_mode == 2 and is_vision_locked:
            # 如果目标在正中心 ±5度，且距离占比在 ±5% 以内，视为“完美贴脸”
            if abs(err_yaw_deg) < 5.0: 
                err_yaw_deg = 0.0
            if abs(ratio_err) < 0.05: 
                dist = 0.0

        # 2. 积分与微分计算 (通用)
        self.integral_yaw = max(-300, min(300, self.integral_yaw + err_yaw_deg * dt))
        self.integral_fwd = max(-300, min(300, self.integral_fwd + dist * dt))
        
        d_yaw = (err_yaw_deg - self.last_err_yaw) / dt
        d_fwd = (dist - self.last_err_dist) / dt
        
        self.last_err_yaw = err_yaw_deg
        self.last_err_dist = dist

        # 3. 动力分流：视觉狙击模式 vs 盲飞狂飙模式
        if self.task_mode == 2 and self.t2_phase in ["TRACKING", "COASTING"]:
            # 🌟【视觉狙击模式】：极度柔和，降速微调，配合 POSHOLD 悬停
            Kp_pos_v, Ki_pos_v, Kd_pos_v = 100.0, 2.0, 20.0   # 前进推力大幅削弱
            Kp_yaw_v, Ki_yaw_v, Kd_yaw_v = 4.0, 0.5, 2.0      # 转头推力砍掉 2/3
            max_visual_speed = 250                            # 锁死极速，绝不猛窜
            
            cmd_yaw = (err_yaw_deg * Kp_yaw_v) + (self.integral_yaw * Ki_yaw_v) + (d_yaw * Kd_yaw_v)
            cmd_fwd = (dist * Kp_pos_v) + (self.integral_fwd * Ki_pos_v) + (d_fwd * Kd_pos_v)
            
            # 限制极速
            cmd_fwd = max(-max_visual_speed, min(max_visual_speed, cmd_fwd))
            cmd_yaw = max(-max_visual_speed, min(max_visual_speed, cmd_yaw))
            
            # 因为在 POSHOLD 模式下，推力=0就是最强刹车，所以彻底移除底部的防死区代码！
            
        else:
            # 🧭【盲飞巡航模式】：大刀阔斧，克服水流赶路
            Kp_pos, Ki_pos, Kd_pos = 350.0, 20.0, 60.0
            Kp_yaw, Ki_yaw, Kd_yaw = 13.0, 2.0, 10.0
            max_blind_speed = 750
            
            cmd_yaw = (err_yaw_deg * Kp_yaw) + (self.integral_yaw * Ki_yaw) + (d_yaw * Kd_yaw)
            
            if abs(err_yaw_deg) > 5.0:
                cmd_fwd = 0 # 偏航太大时先转头
            else:
                cmd_fwd = (dist * Kp_pos) + (self.integral_fwd * Ki_pos) + (d_fwd * Kd_pos)
                # 盲飞巡航由于需要克服极大的动水阻力，保留起步推力
                if 0 < cmd_fwd < 150: cmd_fwd = 150
                if 0 > cmd_fwd > -150: cmd_fwd = -150
                
            cmd_fwd = max(-max_blind_speed, min(max_blind_speed, cmd_fwd))
            cmd_yaw = max(-max_blind_speed, min(max_blind_speed, cmd_yaw))

        # 🌟 核心输出：包含安全封印的 cmd_z
        self.api.send_rc(cmd_fwd, 0, cmd_yaw, z=cmd_z)
        
        # 🌟 统一炫酷数据大盘
        if self.task_mode == 2:
            if self.t2_phase in ["TRACKING", "COASTING"]:
                phase_tag = "👁️[锁定微调]" if self.t2_phase == "TRACKING" else "👻[幽灵滑行]"
                v_ratio_pct = v_state.get("ratio", 0) * 100 if is_vision_locked else getattr(self, "last_vision_ratio", 0) * 100
                sys.stdout.write(f"\r{phase_tag} 偏航:{err_yaw_deg:>5.1f}° | 视距:{dist:>5.2f}m | 占比:{v_ratio_pct:>4.1f}% | 推力:前{int(cmd_fwd):>4},转{int(cmd_yaw):>4}   ")
        else:
            status_tag = "✅[DVL]" if is_dvl_valid else "⚠️[滑行]"
            sys.stdout.write(f"\r{status_tag} 距终点:{dist:4.2f}m | 偏航:{err_yaw_deg:>5.1f}° | 推力: 前{int(cmd_fwd):>4}, 转{int(cmd_yaw):>4}  ")
        sys.stdout.flush()

    def tick_evaluating(self):
        """评估帧：替代原来那个阻塞的 input() 循环"""
        self.api.send_rc(0, 0, 0) # 保持悬停心跳
        
        # 仅用于控制终端打印频率，避免每秒刷屏 20 次
        if int(time.time() * 20) % 10 == 0: 
            with self.api.data_lock:
                curr_mode = self.api.fc_state["mode"]
                r_status = self.api.rtk_state["status"]
            sys.stdout.write(f"\r[EVALUATING] {curr_mode} 悬停中 | RTK: {r_status} | 等待上位机下发微调或跳过指令 (cmd='1'/'2'/'N')...   ")
            sys.stdout.flush()

    def tick_aborted(self):
        """紧急停止帧"""
        self.api.send_rc(0, 0, 0)

    # ==========================================
    # 🌟 处理评估面板的 UDP 指令
    # ==========================================
    def handle_evaluating_commands(self, cmd):
        """专门处理在 EVALUATING 状态下收到的 UDP 指令"""
        with self.api.data_lock:
            r_lat, r_lon = self.api.rtk_state["lat"], self.api.rtk_state["lon"]
            r_head = self.api.rtk_state["heading"]
            r_stat = self.api.rtk_state["status"]
            u_active = self.api.usbl_state["active"]
            u_msg = self.api.usbl_state["status_msg"]
            u_x, u_y = self.api.usbl_state["raw_target_x"], self.api.usbl_state["raw_target_y"]

        if cmd == 'N':
            print("\n⏩ 收到跳过指令！前往下一航点...")
            self.current_pt_index += 1
            self.load_next_waypoint() 

        elif cmd == '1':
            print("\n🚨 收到上位机授权！准备 RTK 突进...")
            if r_lat != 0 and r_lon != 0 and r_stat in ["固定(Fix)", "浮点(DGPS)", "浮点(Float)"]:
                curr_rtk_x, curr_rtk_y = self.gps_to_local_ned(r_lat, r_lon)
                drift_x = self.target_rtk_x - curr_rtk_x
                drift_y = self.target_rtk_y - curr_rtk_y
                rtk_err = math.hypot(drift_x, drift_y)

                # 🌟 终极修复 3：统一所有模式的微调投影矩阵！
                # 将地球绝对误差无缝旋转并投射到当前漂移的航行坐标系中！
                if r_head <= 0:
                    print("⛔ 未获取到有效 RTK 航向，无法进行补偿投影！")
                    return
                curr_yaw_rad = self.get_true_state()[2] 
                offset_rad = math.radians(r_head) - curr_yaw_rad
                local_drift_x = drift_x * math.cos(offset_rad) + drift_y * math.sin(offset_rad)
                local_drift_y = -drift_x * math.sin(offset_rad) + drift_y * math.cos(offset_rad)
                drift_x, drift_y = local_drift_x, local_drift_y

                if rtk_err > 0.10:
                    print(f"🚀 启动 RTK 坐标突进 (抵消漂移 {rtk_err:.2f}m)...")
                    self.current_target_true_x += drift_x
                    self.current_target_true_y += drift_y

                    # 👇 QA 灰度测试开关：仅当处于模式 4 时，才进行掰正脑子的操作！
                    # 👇 QA 强化防线：直接读取底层滤波后的平滑偏置，彻底无视波浪颠簸！
                    if self.heading_mode == 4:
                        with self.api.data_lock:
                            is_aligned = self.api.align_state.get("is_aligned", False)
                            smoothed_offset = self.api.align_state.get("yaw_offset", 0.0)
                        
                        if is_aligned:
                            self.update_segment_frame(new_yaw_offset=smoothed_offset)
                        else:
                            print("⚠️ 警告：底层双天线滤波未收敛，系统拒绝使用跳动数据，已跳过本次航向校准！")
                            self.update_segment_frame(new_yaw_offset=None) # 仅平移原点，不更新角度

                    self.integral_fwd = 0.0
                    self.integral_yaw = 0.0
                    # ... 后面保持不变 ...
                    self.last_dvl_move_time = time.time()
                    self.is_fine_tune = True

                    # 🚨 QA 核心修复 2：微调突进前，必须解除 POSHOLD，切回定深！
                    print("\n🌊 正在切回 DEPTH_HOLD (定深) 模式准备突进...")
                    self.api.send_command({"action": "set_mode", "mode_id": 2})
                    time.sleep(0.5)
                    
                    self.state = EngineState.NAVIGATING 
                else:
                    print("✅ 当前航点精度极高，无需补偿！")

        elif cmd == '2' and self.task_mode == 2:
            print("\n🚨 收到上位机授权！准备 USBL 突进...")
            if u_active and u_msg in ["在线", "需校准"]:
                usbl_err = math.hypot(u_x, u_y)
                if usbl_err > 0.10:
                    curr_true_x, curr_true_y, curr_true_yaw_rad = self.get_true_state()
                    # u_x 和 u_y 已经是物理防反转修正过的相对坐标，直接旋转到全局真值
                    u_drift_x = u_x * math.cos(curr_true_yaw_rad) - u_y * math.sin(curr_true_yaw_rad)
                    u_drift_y = u_x * math.sin(curr_true_yaw_rad) + u_y * math.cos(curr_true_yaw_rad)

                    print(f"🚀 启动 USBL 物理寻靶突进 (移动 {usbl_err:.2f}m)...")
                    self.current_target_true_x += u_drift_x
                    self.current_target_true_y += u_drift_y
                    
                    # 🌟 细节防线：突进前重置历史积分
                    self.integral_fwd = 0.0
                    self.integral_yaw = 0.0
                    self.last_dvl_move_time = time.time()

                    # 🚨 QA 核心修复 2：微调突进前，必须解除 POSHOLD，切回定深！
                    print("\n🌊 正在切回 DEPTH_HOLD (定深) 模式准备突进...")
                    self.api.send_command({"action": "set_mode", "mode_id": 2})
                    time.sleep(0.5)
                    
                    self.state = EngineState.NAVIGATING
                else:
                    print("✅ USBL 信标已在极近距离，无需突进！")
            else:
                print(f"⚠️ USBL 状态异常 ({u_msg})，无法执行突进！")

if __name__ == "__main__":
    engine = ROVNavEngine()
    engine.run()