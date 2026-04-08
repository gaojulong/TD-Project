# ROV 系统配置说明

## 📋 配置文件位置
`missionV5/config.ini`

## 🔧 配置项说明

### [NETWORK] - 网络配置

| 配置项 | 默认值 | 说明 |
|--------|--------|------|
| `WINDOWS_IP` | 192.168.2.1 | Windows 地面站 IP 地址 |
| `WINDOWS_PORT` | 8888 | Windows 地面站监听端口（接收遥测数据） |
| `ROV_IP` | 192.168.2.2 | ROV 伴板计算机 IP 地址 |
| `LOCAL_PUB_PORT` | 9998 | Sensor Hub 发布遥测数据的端口 |
| `LOCAL_SUB_PORT` | 9999 | Engine 接收指令的端口 |
| `ENGINE_CMD_PORT` | 10000 | Dashboard 发送指令到 Engine 的端口 |

### [HARDWARE] - 硬件配置

| 配置项 | 默认值 | 说明 |
|--------|--------|------|
| `DVL_IP` | 192.168.2.150 | DVL 多普勒速度计 IP 地址 |
| `DVL_PORT` | 16171 | DVL 通信端口 |
| `RTK_PORT` | /dev/ttyUSB1 | RTK GPS 串口设备路径 |
| `RTK_BAUD` | 115200 | RTK 波特率 |
| `USBL_PORT` | /dev/ttyUSB0 | USBL 声学信标串口设备路径 |
| `USBL_BAUD` | 115200 | USBL 波特率 |
| `MAV_CONN_STR` | udpout:127.0.0.1:14552 | 飞控 MAVLink 连接字符串 |

### [MISSION] - 任务配置

| 配置项 | 默认值 | 说明 |
|--------|--------|------|
| `ORIGIN_LAT` | 31.600000 | 任务原点纬度（用于局部 NED 坐标系） |
| `ORIGIN_LON` | 117.300000 | 任务原点经度（用于局部 NED 坐标系） |

## 🚀 使用步骤

### 1. 修改配置
根据实际部署环境，编辑 `config.ini` 文件中的相应配置项。

**常见场景：**
- **更换测试场地**：修改 `[MISSION]` 中的 `ORIGIN_LAT` 和 `ORIGIN_LON`
- **不同网络环境**：修改 `[NETWORK]` 中的 IP 地址
- **更换硬件接口**：修改 `[HARDWARE]` 中的串口设备路径

### 2. 重启服务
修改配置后，需要重启相关服务才能生效：
```bash
# 重启 Sensor Hub
python sensorHub/sensor_hub.py

# 重启 Mission Planner Engine
python missionPlanner/engine.py

# 重启 Dashboard（Windows 地面站）
python missionPlanner/dashboard.py
```

### 3. 验证配置
启动后会看到类似以下日志，确认配置已加载：
```
📡 遥测广播已启动 -> 目标 IP: 192.168.2.1:8888
👂 业务引擎 V3.0 已启动！监听上位机指令于 UDP 端口: 10000
```

## ⚠️ 注意事项

1. **IP 地址必须匹配**：确保 `WINDOWS_IP` 和 `ROV_IP` 与实际网络环境一致
2. **端口冲突检查**：确保配置的端口未被其他程序占用
3. **串口权限**：Linux 系统下需要确保有访问 `/dev/ttyUSB*` 的权限
4. **防火墙设置**：确保防火墙允许配置的 UDP 端口通信
5. **配置文件编码**：请使用 UTF-8 编码保存 `config.ini`

## 🔍 故障排查

### 问题：无法连接到 ROV
- 检查 `ROV_IP` 是否正确
- 使用 `ping ROV_IP` 测试网络连通性
- 检查防火墙是否阻止了 UDP 通信

### 问题：传感器无数据
- 检查串口设备路径是否正确（`RTK_PORT`, `USBL_PORT`）
- 确认串口权限：`ls -l /dev/ttyUSB*`
- 检查波特率是否与硬件匹配

### 问题：地面站收不到数据
- 检查 `WINDOWS_IP` 是否为运行 dashboard.py 的机器 IP
- 确认 `WINDOWS_PORT` 未被占用
- 检查网络路由是否正确

## 📝 示例配置

### 开发环境（本地测试）
```ini
[NETWORK]
WINDOWS_IP = 127.0.0.1
ROV_IP = 127.0.0.1
```

### 实验室环境
```ini
[NETWORK]
WINDOWS_IP = 192.168.1.100
ROV_IP = 192.168.1.200

[HARDWARE]
DVL_IP = 192.168.1.150
```

### 外场测试
```ini
[MISSION]
ORIGIN_LAT = 39.904200  # 北京
ORIGIN_LON = 116.407400
```
