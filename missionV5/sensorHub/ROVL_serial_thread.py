import logging
import serial
import threading
import time
import glob
from typing import Optional
from USRTH_message import USRTHMessage
from USTLC_message import USTLCMessage
from USERR_message import USERRMessage


# =======================
# 串口读取线程（支持热插拔）
# =======================
class ROVLSerialThread(threading.Thread):
    def __init__(self, baudrate=115200, port_hint="/dev/ttyUSB"):
        super().__init__(daemon=True)
        self.baudrate = baudrate
        self.port_hint = port_hint
        self.serial_port = None
        self.running = True

        # 共享变量：最新一条 USRTH / USTLC / USERR 消息 + 互斥锁
        self.latest_usrth: Optional[USRTHMessage] = None
        self.latest_ustlc: Optional[USTLCMessage] = None
        self.latest_userr: Optional[USERRMessage] = None
        self._lock = threading.Lock()

    def connect(self):
        while self.running:
            port = self.port_hint
            if port:
                try:
                    self.serial_port = serial.Serial(port, self.baudrate, timeout=1)
                    logging.info("Connected to %s", port)
                    # 每次成功连接串口后，发送启动工作指令 m0
                    try:
                        self.start_work()
                    except Exception as e:
                        logging.error("Failed to send start_work after connect: %s", e)
                    return
                except Exception as e:
                    logging.error("Connect failed: %s", e)
            else:
                logging.info("Waiting for serial device...")
            time.sleep(2)

    def run(self):
        self.connect()
        buffer = ""

        while self.running:
            try:
                if not self.serial_port or not self.serial_port.is_open:
                    self.connect()
                    continue

                line = self.serial_port.readline().decode(errors="ignore").strip()
                if not line.startswith("$"):
                    continue

                self.handle_line(line)

            except serial.SerialException:
                logging.error("Serial disconnected")
                try:
                    self.serial_port.close()
                except:
                    pass
                self.serial_port = None
                time.sleep(2)

            except Exception as e:
                logging.error("%s", e)

    # ----------------------
    # 串口发送相关
    # ----------------------
    def send_command(self, cmd: str):
        """
        发送简单字符串指令，例如 'm0' / 'm1'。
        会自动补上换行符，按照 UTF-8 编码发送。
        """
        if not self.serial_port or not self.serial_port.is_open:
            logging.error("Cannot send command, serial not connected.")
            return

        data = (cmd.strip() + "\n").encode("utf-8", errors="ignore")
        try:
            self.serial_port.write(data)
            self.serial_port.flush()
            logging.info("TX %s", repr(cmd))
        except Exception as e:
            logging.error("Failed to send %s: %s", repr(cmd), e)

    def start_work(self):
        """发送 m0，表示开始工作。"""
        self.send_command("m0")

    def stop_work(self):
        """发送 m1，表示停止工作。"""
        self.send_command("m1")

    def handle_line(self, line: str):
        if line.startswith("$USRTH"):
            msg = USRTHMessage(line)
            if msg.valid:
                xyz = msg.get_position_vector()
                logging.info("[USRTH] %s XYZ: %s", msg.data, xyz)

                # 更新共享变量（加锁保证线程安全）
                with self._lock:
                    self.latest_usrth = msg

        elif line.startswith("$USTLC"):
            msg = USTLCMessage(line)
            if msg.valid:
                logging.info("[USTLC] %s", msg.data)

                # 更新最新一条 USTLC 消息
                with self._lock:
                    self.latest_ustlc = msg

        elif line.startswith("$USERR"):
            msg = USERRMessage(line)
            if msg.valid:
                # 根据官方文档，$USERR 可以安全忽略，这里仍然记录便于调试
                logging.error("[USERR] %s", msg.message)

                with self._lock:
                    self.latest_userr = msg

    def get_latest_usrth(self) -> Optional[USRTHMessage]:
        """
        线程安全地获取最新一条 USRTH 消息。
        """
        with self._lock:
            return self.latest_usrth

    def get_latest_ustlc(self) -> Optional[USTLCMessage]:
        """
        线程安全地获取最新一条 USTLC 消息。
        """
        with self._lock:
            return self.latest_ustlc

    def get_latest_userr(self) -> Optional[USERRMessage]:
        """
        线程安全地获取最新一条 USERR 错误消息。
        """
        with self._lock:
            return self.latest_userr

    def stop(self):
        self.running = False
        if self.serial_port:
            self.serial_port.close()
