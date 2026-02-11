import time
from ROVL_serial_thread import ROVLSerialThread
import logging
from logging.handlers import RotatingFileHandler

_log_handlers = [
    logging.StreamHandler(),
    RotatingFileHandler(
        "td_project.log",
        maxBytes=2 * 1024 * 1024,
        backupCount=5,
        encoding="utf-8",
    ),
]
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s - %(levelname)s - %(filename)s:%(lineno)d - %(message)s",
    handlers=_log_handlers
)

# =======================
# 主程序
# =======================
if __name__ == "__main__":
    reader = ROVLSerialThread(baudrate=115200, port_hint="COM12")
    reader.start()

    # 启动后发送 m0，通知设备开始工作
    reader.start_work()

    # 记录上一条已处理的原始字符串，避免重复打印同一条
    last_usrth_raw = None
    last_ustlc_raw = None
    last_userr_raw = None

    try:
        while True:
            time.sleep(0.1)  # 轮询频率可根据需要调整

            # =======================
            # 处理 USRTH（位置向量）
            # =======================
            usrth = reader.get_latest_usrth()
            if usrth is not None and usrth.valid and usrth.raw != last_usrth_raw:
                last_usrth_raw = usrth.raw

                data = usrth.to_dict()
                sr = data.get("sr")
                ls = data.get("ls")
                xyz = usrth.get_position_vector()

                if ls is not None and ls < 0:
                    logging.error("[MAIN][USRTH] 设备需要对时")
                if sr is None:
                    logging.error("[MAIN][USRTH] 未找到应答器")

                logging.info("[MAIN][USRTH] sr: %s XYZ: %s", sr, xyz)

            # =======================
            # 处理 USTLC（目标定位消息）
            # =======================
            ustlc = reader.get_latest_ustlc()
            if ustlc is not None and ustlc.valid and ustlc.raw != last_ustlc_raw:
                last_ustlc_raw = ustlc.raw

                # 直接打印解析出来的字段字典
                logging.info("[MAIN][USTLC] %s", ustlc.data)

            # =======================
            # 处理 USERR（错误消息）
            # =======================
            userr = reader.get_latest_userr()
            if userr is not None and userr.valid and userr.raw != last_userr_raw:
                last_userr_raw = userr.raw

                # 打印错误文本
                logging.error("[MAIN][USERR] %s", userr.message)

    except KeyboardInterrupt:
        logging.info("Stopping...")
        # 先发 m1 停止工作，再关闭串口线程
        reader.stop_work()
        time.sleep(0.1)  # 给设备一点处理时间（可选）
        reader.stop()
