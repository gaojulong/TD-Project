import time
from ROVL_serial_thread import ROVLSerialThread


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
                xyz = usrth.get_position_vector()

                print("[MAIN][USRTH] sr:", sr, "XYZ:", xyz)

            # =======================
            # 处理 USTLC（目标定位消息）
            # =======================
            ustlc = reader.get_latest_ustlc()
            if ustlc is not None and ustlc.valid and ustlc.raw != last_ustlc_raw:
                last_ustlc_raw = ustlc.raw

                # 直接打印解析出来的字段字典
                print("[MAIN][USTLC]", ustlc.data)

            # =======================
            # 处理 USERR（错误消息）
            # =======================
            userr = reader.get_latest_userr()
            if userr is not None and userr.valid and userr.raw != last_userr_raw:
                last_userr_raw = userr.raw

                # 打印错误文本
                print("[MAIN][USERR]", userr.message)

    except KeyboardInterrupt:
        print("Stopping...")
        # 先发 m1 停止工作，再关闭串口线程
        reader.stop_work()
        time.sleep(0.1)  # 给设备一点处理时间（可选）
        reader.stop()
