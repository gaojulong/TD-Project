import socket
import json
import threading
import time
import math
import tkinter as tk
from tkinter import ttk
from tkinter import messagebox
import configparser
import os
import sys
import logging

# 添加父目录到 Python 路径，以便导入 logger_config
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from logger_config import setup_logger

# --- 初始化日志系统 ---
logger = setup_logger(name="Dashboard", log_level=logging.INFO)

# --- 加载配置文件 ---
config = configparser.ConfigParser()
config_path = os.path.join(os.path.dirname(__file__), '..', 'config.ini')
config.read(config_path, encoding='utf-8')

# --- 网络配置 (从配置文件读取) ---
ROV_IP = config.get('NETWORK', 'ROV_IP', fallback='192.168.2.2')
ENGINE_CMD_PORT = config.getint('NETWORK', 'ENGINE_CMD_PORT', fallback=10000)
DASHBOARD_LISTEN_PORT = config.getint('NETWORK', 'WINDOWS_PORT', fallback=8888)

# ================= 全局统一字体库 (已缩减字号以节省空间) =================
F_NORM = ("Microsoft YaHei", 9)                 # 常规正文
F_BOLD = ("Microsoft YaHei", 9, "bold")         # 加粗正文
F_SUBTITLE = ("Microsoft YaHei", 10, "bold")    # 小标题 / 重要状态
F_TITLE = ("Microsoft YaHei", 12, "bold")       # 大标题 / 核心测距
# ====================================================================

class GCSDashboard:
    def __init__(self, root):
        self.root = root
        self.root.title("ROV 地面监控站 (全景战术版 V3.0) - 双栏紧凑型")
        # 🌟 优化：改为宽屏比例，高度压制在 800 以内，适配绝大多数笔记本屏幕
        self.root.geometry("1100x800") 
        self.root.configure(padx=15, pady=10)

        self.telemetry_data = {}
        self.last_packet_time = 0.0  
        self.marker_lat = 0.0
        self.marker_lon = 0.0
        self.waypoints = [] 

        # ==========================================
        # 🌟 顶部区域：全局指挥与微调控制
        # ==========================================
        top_container = ttk.Frame(self.root)
        top_container.pack(fill="x", side="top", pady=(0, 5))

        # --- 战术指挥台 (左侧大框) ---
        cmd_frame = ttk.LabelFrame(top_container, text=" 🚀 V3.0 全景战术指挥台 ", padding=8)
        cmd_frame.pack(side="left", fill="both", expand=True, padx=(0, 5))
        
        row1 = ttk.Frame(cmd_frame)
        row1.pack(fill="x", pady=2)
        ttk.Label(row1, text="任务:").pack(side="left")
        self.cb_task = ttk.Combobox(row1, values=["1:单/多点巡航", "2:声学静态搜寻"], width=13, state="readonly")
        self.cb_task.current(0)
        self.cb_task.pack(side="left", padx=(2, 8))
        ttk.Label(row1, text="坐标:").pack(side="left")
        self.cb_coord = ttk.Combobox(row1, values=["1:相对(NED 米)", "2:绝对(Lat,Lon)"], width=13, state="readonly")
        self.cb_coord.current(0)
        self.cb_coord.pack(side="left", padx=(2, 8))
        ttk.Label(row1, text="航向:").pack(side="left")
        # 👇 QA 补丁：新增模式 4
        self.cb_heading = ttk.Combobox(row1, values=["1:双天线对齐", "2:手动偏置", "3:盲飞模式", "4:分段校准(实验)"], width=15, state="readonly")
        self.cb_heading.current(0)
        self.cb_heading.pack(side="left", padx=(2, 5))
        ttk.Label(row1, text="手工角:").pack(side="left")
        self.ent_real_yaw = ttk.Entry(row1, width=5)
        self.ent_real_yaw.insert(0, "0.0")
        self.ent_real_yaw.pack(side="left")

        row2 = ttk.Frame(cmd_frame)
        row2.pack(fill="x", pady=4)
        ttk.Label(row2, text="录入航点:").pack(side="left")
        self.ent_wp = ttk.Entry(row2, width=12)
        self.ent_wp.pack(side="left", padx=2)
        btn_add = ttk.Button(row2, text="➕ 添加", command=self.add_waypoint, width=6)
        btn_add.pack(side="left", padx=2)
        btn_clear = ttk.Button(row2, text="🗑️ 清空", command=self.clear_waypoints, width=6)
        btn_clear.pack(side="left", padx=2)
        self.listbox_wp = tk.Listbox(row2, height=2, width=30, font=("Courier", 9))
        self.listbox_wp.pack(side="right", fill="x", expand=True, padx=(5, 0))

        row3 = ttk.Frame(cmd_frame)
        row3.pack(fill="x", pady=2)
        btn_upload = ttk.Button(row3, text="📥 1. 下发配置", command=self.upload_mission)
        btn_upload.pack(side="left", padx=2, fill="x", expand=True)
        btn_start = ttk.Button(row3, text="🔥 2. 授权起飞", command=lambda: self.send_engine_cmd({"cmd": "start"}))
        btn_start.pack(side="left", padx=2, fill="x", expand=True)
        btn_abort = ttk.Button(row3, text="🚨 紧急切断", command=lambda: self.send_engine_cmd({"cmd": "abort"}))
        btn_abort.pack(side="right", padx=2, fill="x", expand=True)

        # --- HMI 微调面板 (右侧小框) ---
        hmi_frame = ttk.LabelFrame(top_container, text=" 🎯 悬停评估微调授权 ", padding=8)
        hmi_frame.pack(side="right", fill="both", expand=True)
        
        btn_rtk = ttk.Button(hmi_frame, text="✅ 授权 RTK 突进 (1)", command=lambda: self.send_engine_cmd({"cmd": "1"}))
        btn_rtk.pack(fill="x", pady=2)
        btn_usbl = ttk.Button(hmi_frame, text="✅ 授权 USBL 突进 (2)", command=lambda: self.send_engine_cmd({"cmd": "2"}))
        btn_usbl.pack(fill="x", pady=2)
        btn_skip = ttk.Button(hmi_frame, text="⏩ 跳过前往下一点 (N)", command=lambda: self.send_engine_cmd({"cmd": "N"}))
        btn_skip.pack(fill="x", pady=2)

        # ==========================================
        # 🌟 下方区域：左右双栏数据面板
        # ==========================================
        data_container = ttk.Frame(self.root)
        data_container.pack(fill="both", expand=True, side="top")

        # --- 左栏：系统状态与核心导航 ---
        left_col = ttk.Frame(data_container)
        left_col.pack(side="left", fill="both", expand=True, padx=(0, 5))

        sys_frame = ttk.LabelFrame(left_col, text=" 🖥️ 系统链路 ", padding=8)
        sys_frame.pack(fill="x", pady=(0, 5))
        self.lbl_link_status = ttk.Label(sys_frame, text="🔌 Sensor Hub: 🔴 未读取", foreground="red", font=F_SUBTITLE)
        self.lbl_link_status.pack(anchor="w", pady=(0, 2))
        self.lbl_main_status = ttk.Label(sys_frame, text="⚙️ 业务引擎: 离线", foreground="gray", font=F_BOLD)
        self.lbl_main_status.pack(anchor="w")

        nav_frame = ttk.LabelFrame(left_col, text=" 🧭 核心导航数据 ", padding=8)
        nav_frame.pack(fill="both", expand=True)
        self.lbl_step = ttk.Label(nav_frame, text="当前阶段: 等待接入...", font=F_NORM)
        self.lbl_step.pack(anchor="w", pady=(0, 2))
        self.lbl_start_gps = ttk.Label(nav_frame, text="任务起点: --", font=F_NORM)
        self.lbl_start_gps.pack(anchor="w")
        self.lbl_target_gps = ttk.Label(nav_frame, text="任务终点: --", font=F_NORM)
        self.lbl_target_gps.pack(anchor="w")
        self.lbl_total_dist = ttk.Label(nav_frame, text="航线总长: -- m", foreground="teal", font=F_BOLD)
        self.lbl_total_dist.pack(anchor="w", pady=(2, 5))
        
        self.lbl_target_rel = ttk.Label(nav_frame, text="目标相对: X --, Y --", font=F_NORM)
        self.lbl_target_rel.pack(anchor="w")
        self.lbl_curr_rel = ttk.Label(nav_frame, text="当前增量: X --, Y --", font=F_NORM)
        self.lbl_curr_rel.pack(anchor="w")
        self.lbl_true_yaw = ttk.Label(nav_frame, text="系统航向 (True Yaw): --°", foreground="purple", font=F_SUBTITLE)
        self.lbl_true_yaw.pack(anchor="w", pady=(5, 5))
        
        # 👇 QA 新增：展示系统锁定的起飞基准
        self.lbl_locked_yaw = ttk.Label(nav_frame, text="起飞锁定物理基准: --°", foreground="red", font=F_BOLD)
        self.lbl_locked_yaw.pack(anchor="w", pady=(0, 5))
        
        self.lbl_rtk_dist_start = ttk.Label(nav_frame, text="▶ 距起点 (RTK): -- m", foreground="darkgoldenrod", font=F_BOLD)
        self.lbl_rtk_dist_start.pack(anchor="w")
        self.lbl_dist = ttk.Label(nav_frame, text="🎯 距靶心 (推算): -- m", foreground="blue", font=F_TITLE)
        self.lbl_dist.pack(anchor="w", pady=(5, 2))
        self.lbl_rtk_dist_target = ttk.Label(nav_frame, text="🎯 距靶心 (RTK): -- m", foreground="darkorange", font=F_TITLE)
        self.lbl_rtk_dist_target.pack(anchor="w")

        # --- 右栏：传感器环境感知 ---
        right_col = ttk.Frame(data_container)
        right_col.pack(side="right", fill="both", expand=True, padx=(5, 0))

        rtk_frame = ttk.LabelFrame(right_col, text=" 📡 RTK 定位真值 ", padding=8)
        rtk_frame.pack(fill="x", pady=(0, 5))
        self.lbl_rtk_status = ttk.Label(rtk_frame, text="状态: 未接入 | 卫星数: 0", font=F_NORM)
        self.lbl_rtk_status.pack(anchor="w")
        self.lbl_rtk_pos = ttk.Label(rtk_frame, text="经纬度: 0.0000000, 0.0000000", font=F_NORM)
        self.lbl_rtk_pos.pack(anchor="w", pady=(0, 5))
        marker_frame = ttk.Frame(rtk_frame)
        marker_frame.pack(fill="x", pady=(2, 0))
        self.btn_set_marker = ttk.Button(marker_frame, text="📌 设为标记", command=self.set_local_marker)
        self.btn_set_marker.pack(side="left", padx=(0, 5))
        self.lbl_marker_pos = ttk.Label(marker_frame, text="标记点: 未设置", foreground="gray", font=F_NORM)
        self.lbl_marker_pos.pack(side="left")
        self.lbl_dist_to_marker = ttk.Label(rtk_frame, text="距标记点距离: -- m", foreground="teal", font=F_SUBTITLE)
        self.lbl_dist_to_marker.pack(anchor="w", pady=(5, 0))

        dvl_frame = ttk.LabelFrame(right_col, text=" 🌊 DVL 传感器 ", padding=8)
        dvl_frame.pack(fill="x", pady=(0, 5))
        self.lbl_dvl_status = ttk.Label(dvl_frame, text="状态: 离线", font=F_NORM)
        self.lbl_dvl_status.pack(anchor="w")
        self.lbl_dvl_pos = ttk.Label(dvl_frame, text="相对: X 0.00, Y 0.00 | IMU航向: 0.0°", font=F_NORM)
        self.lbl_dvl_pos.pack(anchor="w")
        self.lbl_dvl_alt = ttk.Label(dvl_frame, text="对底高度: -- m", foreground="#0066cc", font=F_BOLD)
        self.lbl_dvl_alt.pack(anchor="w", pady=(2, 0))

        fc_frame = ttk.LabelFrame(right_col, text=" ⚓ 飞控姿态 & 声学信标 ", padding=8)
        fc_frame.pack(fill="both", expand=True)
        self.lbl_fc_arm = ttk.Label(fc_frame, text="武装: 锁定 (DISARMED)", foreground="red", font=F_BOLD)
        self.lbl_fc_arm.pack(anchor="w")
        self.lbl_fc_mode = ttk.Label(fc_frame, text="模式: OFFLINE | 同步深度: 0.00 m", font=F_NORM)
        self.lbl_fc_mode.pack(anchor="w", pady=(2, 5))
        self.lbl_usbl_status = ttk.Label(fc_frame, text="USBL 状态: 离线", font=F_BOLD)
        self.lbl_usbl_status.pack(anchor="w")
        self.lbl_usbl_pos = ttk.Label(fc_frame, text="目标: X 0.00, Y 0.00, Z 0.00 | 距离: 0.00 m", font=F_NORM)
        self.lbl_usbl_pos.pack(anchor="w")

        threading.Thread(target=self.udp_receiver, daemon=True).start()
        self.update_ui()

    # ==========================================
    # 🌟 核心逻辑：航点管理与 JSON 下发
    # ==========================================
    def add_waypoint(self):
        raw_str = self.ent_wp.get().replace('，', ',').strip()
        if not raw_str: 
            return
        try:
            parts = raw_str.split(',')
            if len(parts) != 2:
                raise ValueError(f"需要 2 个值，但收到 {len(parts)} 个")
            val1, val2 = map(float, parts)
            self.waypoints.append([val1, val2])
            idx = len(self.waypoints)
            self.listbox_wp.insert(tk.END, f"[{idx}] 坐标: {val1}, {val2}")
            self.ent_wp.delete(0, tk.END)
            logger.info("添加航点 [%d]: (%.6f, %.6f)", idx, val1, val2)
        except ValueError as e:
            messagebox.showerror("格式错误", f"航点格式必须为数字，例如: 10,0 或 31.6,117.3\n错误: {str(e)}")
            logger.warning("航点录入格式错误: %s", raw_str)

    def clear_waypoints(self):
        self.waypoints.clear()
        self.listbox_wp.delete(0, tk.END)

    def upload_mission(self):
        if not self.waypoints:
            messagebox.showwarning("空任务", "请至少录入一个航点！")
            logger.warning("尝试下发空任务")
            return

        try:
            task_mode = int(self.cb_task.get()[0])
            coord_sys = int(self.cb_coord.get()[0])
            heading_mode = int(self.cb_heading.get()[0])
        except (ValueError, IndexError) as e:
            messagebox.showerror("配置错误", f"任务配置解析失败: {str(e)}")
            logger.error("任务配置解析失败: %s", str(e))
            return
        
        try:
            real_yaw = float(self.ent_real_yaw.get() or 0.0)
        except ValueError:
            real_yaw = 0.0
            logger.warning("手工航向角格式错误，使用默认值 0.0")
            
        if coord_sys == 2 and heading_mode == 3:
            messagebox.showerror("冲突拦截", "绝对经纬度模式(Coord=2)\n绝对禁止使用盲飞模式(Heading=3)！\n请修改基准后重试。")
            logger.warning("任务配置冲突: Coord=%d, Heading=%d", coord_sys, heading_mode)
            return

        payload = {
            "cmd": "upload_mission",
            "task_mode": task_mode,
            "coord_sys": coord_sys,
            "heading_mode": heading_mode,
            "real_yaw": real_yaw,
            "waypoints": self.waypoints
        }
        self.send_engine_cmd(payload)
        messagebox.showinfo("下发成功", f"任务配置已下发至引擎！\n共 {len(self.waypoints)} 个航点。\n请观察下方引擎状态，准备点击 START。")
        logger.info("任务下发成功 - 模式: %d, 坐标: %d, 航向: %d, 航点数: %d", 
                   task_mode, coord_sys, heading_mode, len(self.waypoints))

    def send_engine_cmd(self, cmd_dict):
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.settimeout(2.0)  # 设置超时
            json_data = json.dumps(cmd_dict).encode('utf-8')
            sock.sendto(json_data, (ROV_IP, ENGINE_CMD_PORT))
            sock.close()
            logger.info("📡 已向 ROV (%s) 发送指令: %s", ROV_IP, cmd_dict['cmd'])
        except socket.timeout:
            logger.error("❌ 指令发送超时，请检查网络连接")
        except socket.gaierror as e:
            logger.error("❌ 无法解析主机地址 %s: %s", ROV_IP, str(e))
        except Exception as e:
            logger.error("❌ 指令发送失败: %s", str(e), exc_info=True)

    # ==========================================
    # 数据接收与刷新逻辑
    # ==========================================
    def set_local_marker(self):
        data = self.telemetry_data
        if data:
            rtk = data.get("rtk", {})
            lat = rtk.get('lat', 0.0)
            lon = rtk.get('lon', 0.0)
            if lat != 0.0 and lon != 0.0:
                self.marker_lat = lat
                self.marker_lon = lon
                self.lbl_marker_pos.config(text=f"标记点: {lat:.7f}, {lon:.7f}", foreground="black")
            else:
                self.lbl_marker_pos.config(text="坐标无效，无法标记！", foreground="red")

    def calc_gps_dist(self, lat1, lon1, lat2, lon2):
        if lat1 == 0 or lat2 == 0 or lon1 == 0 or lon2 == 0: return 0.0
        R = 6378137.0
        d_lat = math.radians(lat2 - lat1)
        d_lon = math.radians(lon2 - lon1)
        a = math.sin(d_lat/2)**2 + math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.sin(d_lon/2)**2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
        return R * c

    def udp_receiver(self):
        udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            udp_socket.bind(("0.0.0.0", DASHBOARD_LISTEN_PORT))
            logger.info("Dashboard UDP 接收器已启动，监听端口 %d", DASHBOARD_LISTEN_PORT)
        except OSError as e:
            logger.critical("无法绑定到端口 %d: %s", DASHBOARD_LISTEN_PORT, str(e))
            raise
        
        while True:
            try:
                data, addr = udp_socket.recvfrom(4096)
                self.telemetry_data = json.loads(data.decode('utf-8'))
                self.last_packet_time = time.time()  
            except json.JSONDecodeError as e:
                logger.warning("遥测数据 JSON 解析失败 (来自 %s): %s", addr, str(e))
            except UnicodeDecodeError as e:
                logger.warning("遥测数据编码错误 (来自 %s): %s", addr, str(e))
            except OSError as e:
                logger.error("UDP 接收网络错误: %s", str(e))
                time.sleep(0.5)  # 网络错误后稍作等待
            except Exception as e:
                logger.error("UDP 接收异常: %s", str(e), exc_info=True)

    def update_ui(self):
        is_link_active = (time.time() - self.last_packet_time) < 1.5
        if is_link_active:
            self.lbl_link_status.config(text="🔌 Sensor Hub: 🟢 数据读取中", foreground="green")
        else:
            self.lbl_link_status.config(text="🔌 Sensor Hub: 🔴 未读取 (超时)", foreground="red")

        data = self.telemetry_data
        if data:
            is_running = data.get("main_running", False)
            nav, rtk, dvl, fc = data.get("nav", {}), data.get("rtk", {}), data.get("dvl", {}), data.get("fc", {})
            align, usbl = data.get("align", {}), data.get("usbl", {})

            s_lat, s_lon = nav.get('start_lat', 0), nav.get('start_lon', 0)
            t_lat, t_lon = nav.get('target_lat', 0), nav.get('target_lon', 0)
            c_lat, c_lon = rtk.get('lat', 0), rtk.get('lon', 0)

            if not is_running:
                self.lbl_main_status.config(text="⚙️ 业务引擎: ⭕ 待命中", foreground="gray")
                self.lbl_step.config(text="当前阶段: 等待接入...")
            else:
                self.lbl_main_status.config(text="⚙️ 业务引擎: 🟢 狂飙执行中...", foreground="green")
                self.lbl_step.config(text=f"当前阶段: 飞向航点 [{nav.get('current_step', 0)}]")
            
            self.lbl_true_yaw.config(text=f"系统航向 (True Yaw): {align.get('true_yaw', 0.0):.1f}°")
            self.lbl_start_gps.config(text=f"起点: {s_lat:.6f}, {s_lon:.6f}")
            self.lbl_target_gps.config(text=f"终点: {t_lat:.6f}, {t_lon:.6f}")
            self.lbl_total_dist.config(text=f"航线总长: {self.calc_gps_dist(s_lat, s_lon, t_lat, t_lon):.2f} m")
            
            self.lbl_target_rel.config(text=f"目标相对: X {nav.get('target_rel_x', 0):.2f}m, Y {nav.get('target_rel_y', 0):.2f}m")
            self.lbl_curr_rel.config(text=f"当前增量: X {fc.get('raw_x', 0):.2f}m, Y {fc.get('raw_y', 0):.2f}m")
            self.lbl_dist.config(text=f"🎯 距靶心 (推算): {nav.get('dist_to_target', 0):.2f} m")

            # 👇 QA 新增：实时刷新显示
            locked_yaw = nav.get('locked_yaw', 0.0)
            self.lbl_locked_yaw.config(text=f"起飞锁定物理基准: {locked_yaw:.1f}°")

            if s_lat != 0: self.lbl_rtk_dist_start.config(text=f"▶ 距起点 (RTK): {self.calc_gps_dist(c_lat, c_lon, s_lat, s_lon):.2f} m")
            if t_lat != 0: self.lbl_rtk_dist_target.config(text=f"🎯 距靶心 (RTK): {self.calc_gps_dist(c_lat, c_lon, t_lat, t_lon):.2f} m")

            rtk_stat_text = rtk.get('status', '未接入')
            if not rtk.get('active'): rtk_stat_text = "⚠️ 未连接"
            self.lbl_rtk_status.config(text=f"状态: {rtk_stat_text} | 星: {rtk.get('sats', 0)} | 🧭 {rtk.get('heading', 0):.1f}° | 仰: {rtk.get('pitch', 0):.1f}°")
            self.lbl_rtk_pos.config(text=f"经纬度: {c_lat:.7f}, {c_lon:.7f}")
            
            if self.marker_lat != 0.0:
                self.lbl_dist_to_marker.config(text=f"距标记点距离: {self.calc_gps_dist(c_lat, c_lon, self.marker_lat, self.marker_lon):.2f} m")

            self.lbl_dvl_status.config(text=f"状态: {'✅ 正常' if dvl.get('valid') else '⚠️ 失锁/离线'}")
            self.lbl_dvl_pos.config(text=f"相对: X {dvl.get('raw_x', 0):.2f}, Y {dvl.get('raw_y', 0):.2f} | IMU航向: {dvl.get('heading', 0):.1f}°")
            self.lbl_dvl_alt.config(text=f"对底高度: {dvl.get('altitude', 0.0):.2f} m")

            if fc.get('is_armed', False): self.lbl_fc_arm.config(text="武装: 🟢 已解锁", foreground="green")
            else: self.lbl_fc_arm.config(text="武装: 🔴 锁定", foreground="red")
            self.lbl_fc_mode.config(text=f"模式: {fc.get('mode', 'OFFLINE')} | 同步深度: {fc.get('qgc_depth', 0):.2f} m")
            
            usbl_msg = usbl.get("status_msg", "离线")
            color, prefix = "gray", "🔴"
            if usbl_msg == "在线": color, prefix = "green", "🟢"
            elif usbl_msg == "需校准": color, prefix = "#ff8c00", "🟡"
                
            self.lbl_usbl_status.config(text=f"USBL 状态: {prefix} {usbl_msg}", foreground=color)
            if usbl_msg in ["在线", "需校准"]:
                self.lbl_usbl_pos.config(text=f"目标: X {usbl.get('raw_target_x', 0):.2f}, Y {usbl.get('raw_target_y', 0):.2f}, Z {usbl.get('raw_target_z', 0):.2f} | 距离: {usbl.get('dist_to_target', 0):.2f} m", foreground="#1976d2")
            else:
                self.lbl_usbl_pos.config(text="目标: X --, Y --, Z -- | 距离: -- m", foreground="gray")

        self.root.after(100, self.update_ui)

if __name__ == "__main__":
    root = tk.Tk()
    app = GCSDashboard(root)
    root.mainloop()