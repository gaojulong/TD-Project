import socket
import json
import threading
import configparser
import os

# --- 加载配置文件 ---
config = configparser.ConfigParser()
config_path = os.path.join(os.path.dirname(__file__), '..', 'config.ini')
config.read(config_path, encoding='utf-8')

# --- 网络配置 (从配置文件读取) ---
LOCAL_PUB_PORT = config.getint('NETWORK', 'LOCAL_PUB_PORT', fallback=9998)
LOCAL_SUB_PORT = config.getint('NETWORK', 'LOCAL_SUB_PORT', fallback=9999)

class ROVApi:
    def __init__(self, recv_port=None, send_ip="127.0.0.1", send_port=None):
        # 如果未指定端口，则使用配置文件中的值
        self.recv_port = recv_port if recv_port is not None else LOCAL_PUB_PORT
        self.send_ip = send_ip
        self.send_port = send_port if send_port is not None else LOCAL_SUB_PORT
        
        # --- 核心状态黑板 ---
        self.main_running = False
        self.fc_state = {"mode": "UNKNOWN", "is_armed": False, "raw_x": 0.0, "raw_y": 0.0, "qgc_depth": 0.0, "raw_yaw": 0.0}
        self.dvl_state = {"active": False, "valid": False, "raw_x": 0.0, "raw_y": 0.0, "heading": 0.0, "altitude": 0.0}
        self.rtk_state = {"active": False, "status": "未接入", "sats": 0, "lat": 0.0, "lon": 0.0, "heading": 0.0, "pitch": 0.0}
        self.nav_data = {"current_step": 0, "start_lat": 0, "start_lon": 0, "target_lat": 0, "target_lon": 0, "dist_to_target": 0, "target_rel_x": 0.0, "target_rel_y": 0.0, "curr_true_yaw": 0.0}
        
        # 🌟 V2.8 新增三大感知状态 🌟
        self.align_state = {"true_yaw": 0.0, "yaw_offset": 0.0, "is_aligned": False}
        self.usbl_state = {"active": False, "status_msg": "离线", "raw_target_x": 0.0, "raw_target_y": 0.0, "raw_target_z": 0.0, "dist_to_target": 0.0}
        self.vision_state = {"active": False, "dx": 0, "dy": 0, "ratio": 0.0, "status_msg": "待接入"}
        
        self.data_lock = threading.Lock()
        
        # 启动遥测接收线程
        self.recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.recv_sock.bind(("0.0.0.0", self.recv_port))
        threading.Thread(target=self._recv_telemetry, daemon=True).start()

    def _recv_telemetry(self):
        while True:
            try:
                data, _ = self.recv_sock.recvfrom(4096)
                payload = json.loads(data.decode('utf-8'))
                with self.data_lock:
                    self.main_running = payload.get("main_running", False)
                    self.fc_state.update(payload.get("fc", {}))
                    self.dvl_state.update(payload.get("dvl", {}))
                    self.rtk_state.update(payload.get("rtk", {}))
                    self.nav_data.update(payload.get("nav", {}))
                    # 🌟 V2.8 解析新增数据
                    self.align_state.update(payload.get("align", {}))
                    self.usbl_state.update(payload.get("usbl", {}))
                    self.vision_state.update(payload.get("vision", {}))
            except Exception:
                pass

    def send_command(self, cmd_dict):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.sendto(json.dumps(cmd_dict).encode('utf-8'), (self.send_ip, self.send_port))
        sock.close()

    def send_rc(self, fwd, lat, yaw, z=500, btns=0):
        self.send_command({"action": "rc", "fwd": int(fwd), "lat": int(lat), "yaw": int(yaw), "z": int(z), "btns": int(btns)})

    # 👇 QA 修复：在括号最末尾，加上 locked_yaw 这个形参！
    def update_mission_state(self, step, s_lat, s_lon, t_lat, t_lon, dist, rel_x, rel_y, curr_yaw, curr_x, curr_y, locked_yaw):
        nav = {
            "current_step": step, "start_lat": s_lat, "start_lon": s_lon,
            "target_lat": t_lat, "target_lon": t_lon, "dist_to_target": dist,
            "target_rel_x": rel_x, "target_rel_y": rel_y, "curr_true_yaw": curr_yaw,
            "curr_rel_x": curr_x, "curr_rel_y": curr_y,
            "locked_yaw": locked_yaw # 👈 新增：引擎锁定的物理初始航向
        }
        self.send_command({"action": "update_mission", "nav_data": nav})
    # 👇 QA 补丁：新增专门广播 V3.0 状态机生命周期的方法
    def broadcast_engine_state(self, state_str):
        self.send_command({"action": "update_mission", "nav_data": {"engine_state": state_str}})