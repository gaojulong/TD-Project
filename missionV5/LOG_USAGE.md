# ROV 系统日志使用指南

## 📋 概述

本项目已集成统一的日志系统，替代了原有的 `print()` 输出，提供分级、多目标的日志记录功能。

## 🎯 日志特性

### 1. 分级日志
- **DEBUG**: 调试信息（RTK 原始数据、DVL JSON 解析等）
- **INFO**: 一般信息（连接成功、状态变更等）
- **WARNING**: 警告信息（超时、配置冲突等）
- **ERROR**: 错误信息（串口断开、数据处理失败等）
- **CRITICAL**: 严重错误（飞控拒绝解锁、致命故障等）

### 2. 多输出目标
每个模块的日志会同时输出到：
- **控制台** (Console): 实时显示所有级别日志
- **主日志文件** (`{模块名}.log`): 按大小轮转，单文件最大 5MB，保留 3 个备份
- **错误日志文件** (`{模块名}_error.log`): 仅记录 ERROR 及以上级别
- **警告日志文件** (`{模块名}_warning.log`): 仅记录 WARNING 及以上级别，按天轮转，保留 7 天

### 3. 自动轮转
- 防止日志文件无限增长
- 自动清理过期日志
- 支持时间轮转和大小轮转两种策略

## 📂 日志文件位置

```
missionV5/
├── logs/
│   ├── SensorHub.log              # 传感器中心主日志
│   ├── SensorHub_error.log        # 传感器中心错误日志
│   ├── SensorHub_warning.log      # 传感器中心警告日志
│   ├── NavEngine.log              # 导航引擎主日志
│   ├── NavEngine_error.log        # 导航引擎错误日志
│   ├── NavEngine_warning.log      # 导航引擎警告日志
│   ├── Dashboard.log              # 地面站主日志
│   ├── Dashboard_error.log        # 地面站错误日志
│   └── Dashboard_warning.log      # 地面站警告日志
```

## 🔧 使用方法

### 在代码中使用日志

```python
from logger_config import setup_logger
import logging

# 初始化日志器（通常在模块顶部）
logger = setup_logger(name="MyModule", log_level=logging.INFO)

# 不同级别的日志记录
logger.debug("这是调试信息：%s", variable)
logger.info("这是一般信息：%d", number)
logger.warning("这是警告信息")
logger.error("这是错误信息：%s", error_msg, exc_info=True)
logger.critical("这是严重错误！")
```

### 日志格式

```
2024-04-09 14:30:25 [INFO    ] SensorHub:83 - 📡 遥测广播已启动 -> 目标 IP: 192.168.2.1:8888
2024-04-09 14:30:26 [ERROR   ] NavEngine:489 - 
🚨 致命告警：DVL 彻底丢失导致位置解算停滞！
```

格式说明：
- `时间戳 [级别] 模块名:行号 - 消息内容`
- ERROR 级别会额外包含堆栈跟踪信息

## 🛠️ 配置选项

### 修改日志级别

编辑对应模块的初始化代码：

```python
# 更详细的日志（开发调试用）
logger = setup_logger(name="SensorHub", log_level=logging.DEBUG)

# 标准日志（生产环境用）
logger = setup_logger(name="SensorHub", log_level=logging.INFO)

# 仅记录警告和错误
logger = setup_logger(name="SensorHub", log_level=logging.WARNING)
```

### 修改日志目录

```python
logger = setup_logger(
    name="SensorHub",
    log_dir="/path/to/custom/logs"  # 自定义日志目录
)
```

### 修改日志文件大小限制

```python
logger = setup_logger(
    name="SensorHub",
    max_bytes=10 * 1024 * 1024,  # 10MB
    backup_count=5                # 保留 5 个备份
)
```

## 📊 各模块日志说明

### SensorHub (sensor_hub.py)
记录内容：
- DVL/RTK/USBL 连接状态
- 传感器数据接收情况
- 飞控通信状态
- 安全恢复事件（心跳超时、视觉失联等）

典型日志：
```
2024-04-09 14:30:25 [INFO    ] SensorHub:157 - DVL 线程启动，尝试连接 192.168.2.150:16171
2024-04-09 14:30:26 [INFO    ] SensorHub:162 - ✅ DVL 连接成功
2024-04-09 14:30:30 [WARNING ] SensorHub:105 - 
⚠️ [Sensor Hub] 业务引擎 RC 指令超时，自动挂起！
```

### NavEngine (engine.py)
记录内容：
- 任务下发与执行状态
- 起飞序列各阶段
- PID 控制模式切换
- 视觉追踪状态变化
- 紧急终止事件

典型日志：
```
2024-04-09 14:35:10 [INFO    ] NavEngine:125 - 👂 业务引擎 V3.0 已启动！监听上位机指令于 UDP 端口: 10000
2024-04-09 14:36:00 [INFO    ] NavEngine:282 - 🚀 起飞序列启动 - 任务模式: 2, 坐标系统: 1, 航向模式: 1
2024-04-09 14:36:05 [WARNING ] NavEngine:515 - 
👻 目标闪烁丢失，启动 2.5 秒看门狗防抖...
```

### Dashboard (dashboard.py)
记录内容：
- UDP 通信状态
- 指令发送情况
- 遥测数据接收异常

典型日志：
```
2024-04-09 14:30:20 [INFO    ] Dashboard:283 - Dashboard UDP 接收器已启动，监听端口 8888
2024-04-09 14:35:15 [INFO    ] Dashboard:251 - 📡 已向 ROV (192.168.2.2) 发送指令: upload_mission
```

## 🔍 故障排查

### 问题 1：找不到日志文件
**原因**: 日志目录尚未创建或程序未运行  
**解决**: 
1. 确保至少运行过一次程序
2. 检查 `missionV5/logs/` 目录是否存在
3. 查看控制台输出确认日志器初始化成功

### 问题 2：日志文件过大
**原因**: 日志级别设置过低（如 DEBUG）  
**解决**: 
1. 将日志级别改为 INFO 或 WARNING
2. 手动删除旧日志文件
3. 调整 `max_bytes` 参数

### 问题 3：看不到某些日志
**原因**: 日志级别过滤  
**解决**: 
- DEBUG 日志需要设置 `log_level=logging.DEBUG`
- 检查是否调用了正确的 logger 实例

### 问题 4：日志中文乱码
**原因**: 文件编码问题  
**解决**: 
- 日志系统已强制使用 UTF-8 编码
- 确保用支持 UTF-8 的编辑器打开（如 VS Code、Notepad++）

## 💡 最佳实践

1. **开发阶段**: 使用 DEBUG 级别，捕获所有细节
2. **测试阶段**: 使用 INFO 级别，关注关键流程
3. **生产环境**: 使用 WARNING 级别，仅记录异常
4. **定期检查**: 每周清理一次日志文件
5. **错误分析**: 优先查看 `{模块}_error.log` 快速定位问题
6. **性能监控**: 通过警告日志发现潜在问题（如超时、重试）

## 📝 示例场景

### 场景 1：DVL 连接失败
查看 `SensorHub_error.log`:
```
2024-04-09 14:30:26 [ERROR   ] SensorHub:221 - DVL 连接被拒绝，请检查设备是否在线
Traceback (most recent call last):
  File "sensor_hub.py", line 159, in dvl_thread
    sock.connect((DVL_IP, DVL_PORT))
ConnectionRefusedError: [WinError 10061] 由于目标计算机积极拒绝，无法连接。
```

### 场景 2：任务执行异常
查看 `NavEngine_warning.log`:
```
2024-04-09 14:36:10 [WARNING ] NavEngine:259 - 
🚨 拒绝起飞：绝对坐标模式必须等待 RTK 信号！当前状态: 单点(误差大)
```

### 场景 3：实时监控
在控制台观察 INFO 级别日志，了解系统运行状态。

## 🔄 从 print 迁移到 logger

原有代码：
```python
print(f"DVL 连接成功，IP: {DVL_IP}")
```

新代码：
```python
logger.info("DVL 连接成功，IP: %s", DVL_IP)
```

优势：
- ✅ 自动添加时间戳和模块信息
- ✅ 支持分级过滤
- ✅ 同时输出到文件和控制台
- ✅ 更好的性能（惰性字符串格式化）
- ✅ 便于日志分析和检索

---

**最后更新**: 2024-04-09  
**维护者**: ROV 开发团队
