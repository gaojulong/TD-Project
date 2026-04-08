import serial
import time
import sys

# === 串口配置 ===
SERIAL_PORT = '/dev/ttyUSB1' 
BAUD_RATE = 115200 

# === 数据黑板 ===
rtk_data = {
    "lat": 0.0,
    "lon": 0.0,
    "status": "未接入",
    "sats": 0,
    "hdop": 0.0,
    "heading": 0.0,
    "pitch": 0.0
}

status_map = {
    0: "❌ 无效",
    1: "🟡 单点定位",
    2: "🔵 伪距差分",
    4: "🟢 RTK固定解(Fix)",
    5: "🟠 RTK浮点解(Float)",
    6: "⚪ 惯导定位"
}

def parse_latlon(raw_val, direction):
    """将 NMEA 的 DDmm.mm 格式转换为十进制度数"""
    if not raw_val: return 0.0
    val = float(raw_val)
    degrees = int(val / 100)
    minutes = val - (degrees * 100)
    decimal = degrees + (minutes / 60.0)
    if direction in ['S', 'W']:
        decimal = -decimal
    return decimal

def auto_configure(ser):
    """自动下发指令，确保模块输出双天线定向语句"""
    print("⚙️ 正在向 BT-982K1 请求双天线定向数据流...")
    commands = [
        "CONFIG\r\n"   # 1Hz 航向和俯仰角输出
    ]
    for cmd in commands:
        ser.write(cmd.encode('ascii'))
        time.sleep(0.1)
    print("✅ 配置指令下发完成！\n")

def main():
    print(f"📡 正在连接 双天线RTK ({SERIAL_PORT} @ {BAUD_RATE}bps)...")
    
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1.0)
        auto_configure(ser)
        
        print("="*70)
        print("等待卫星数据锁定... (按 Ctrl+C 退出)")
        print("="*70)
        
        while True:
            
                
            line = ser.readline().decode('ascii', errors='replace').strip()
            if line:
                    print(f"🛰️ [RTK 原始数据] {line}")
                
    except serial.SerialException as e:
        print(f"\n❌ 串口打开失败: {e}")
    except KeyboardInterrupt:
        print("\n\n🛑 已安全退出测试。")
    finally:
        if 'ser' in locals() and ser.is_open:
            ser.close()

if __name__ == "__main__":
    main()
