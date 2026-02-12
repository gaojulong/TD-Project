import requests
import logging

# GPIO17 (BCM 17) 用于检测 DVL 电源状态：高电平=打开，低电平=关闭
DVL_POWER_GPIO = 17

url = "http://127.0.0.1:6040/mavlink"

try:
    import RPi.GPIO as GPIO
    _gpio_available = True
    _gpio_initialized = False
except (ImportError, RuntimeError):
    _gpio_available = False
    _gpio_initialized = False
    GPIO = None


def set_relay(relay_num: int, action: int):
    """
    控制 MAVLink 继电器开关
    relay_num: 继电器编号，对应 param1
    action: 1 开，2 关，对应 param2
    """
    payload = {
        "header": {
            "system_id": 255,
            "component_id": 0,
            "sequence": 0
        },
        "message": {
            "type": "COMMAND_LONG",
            "target_system": 1,
            "target_component": 1,
            "confirmation": 0,
            "command": {
                "type": "MAV_CMD_DO_SET_RELAY"
            },
            "param1": float(relay_num),
            "param2": float(action),
            "param3": 0.0,
            "param4": 0.0,
            "param5": 0.0,
            "param6": 0.0,
            "param7": 0.0
        }
    }

    try:
        resp = requests.post(url, json=payload, timeout=5)
        resp.raise_for_status()
        return resp.text
    except requests.RequestException as e:
        print(f"发送失败: {e}")
        return None


def _gpio_setup_input():
    """将 GPIO17 设为输入（仅首次调用时设置）"""
    global _gpio_initialized
    if not _gpio_available or GPIO is None:
        return False
    if _gpio_initialized:
        return True
    try:
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)
        GPIO.setup(DVL_POWER_GPIO, GPIO.IN)
        _gpio_initialized = True
        return True
    except Exception:
        return False


def get_dvl_power_status():
    """
    读取 GPIO17 引脚电平判断 DVL 电源状态。
    高电平 = 电源打开，低电平 = 电源关闭。
    返回: True=打开, False=关闭, None=无法读取（如非树莓派环境）
    """
    if not _gpio_available or GPIO is None:
        return None
    try:
        if not _gpio_setup_input():
            return None
        level = GPIO.input(DVL_POWER_GPIO)
        return bool(level)  # 高电平=True(打开), 低电平=False(关闭)
    except Exception as e:
        logging.warning("读取 DVL 电源 GPIO 失败: %s", e)
        return None


def open_dvl_pow():
    result = set_relay(relay_num=0, action=1)  # 打开继电器1
    logging.info("打开DVL供电")
    return result


def close_dvl_pow():
    result = set_relay(relay_num=0, action=0)  # 关闭继电器1
    logging.info("关闭DVL供电")
    return result


# 示例用法
if __name__ == "__main__":
    res = open_dvl_pow()  # 打开继电器1
    print(res)
