import requests
import logging

url = "http://127.0.0.1:6040/mavlink"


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
