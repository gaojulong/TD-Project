import logging
import math
from check_tools import check_nmea_checksum


class USRTHMessage:
    FIELD_NAMES = [
        "ab",  # Apparent bearing (math)
        "ac",  # Apparent bearing (compass)
        "ae",  # Apparent elevation
        "sr",  # Slant range
        "tb",  # True bearing (math)
        "cb",  # True bearing (compass)
        "te",  # True elevation
        "er",  # Euler roll
        "ep",  # Euler pitch
        "ey",  # Euler yaw
        "ch",  # Compass heading
        "db",  # AGC gain
        "ah",  # Autosync hardware
        "ag",  # GNSS autosync
        "ls",  # Last sync seconds
        "im",  # IMU status
        "oc",  # Operating channel
        "idx",  # Tx ID decoded
        "idq"  # Tx ID queried
    ]

    def __init__(self, raw: str):
        self.raw = raw.strip()
        self.valid = False
        self.data = {}

        self.parse()

    # --------------------
    def parse(self):
        if not self.raw.startswith("$USRTH"):
            return
        if not check_nmea_checksum(self.raw):
            return

        body = self.raw.split("*")[0]
        parts = body.split(",")[1:]

        for i, name in enumerate(self.FIELD_NAMES):
            self.data[name] = self._convert(parts[i]) if i < len(parts) else None

        self.valid = True

    # --------------------
    def _convert(self, v):
        if v == "":
            return None
        if v == "T":
            return True
        if v == "F":
            return False
        try:
            return float(v)
        except:
            return v

    # --------------------
    def to_dict(self):
        return self.data

    # --------------------
    def get_position_vector(self):
        """
        根据 slant range + true bearing + true elevation
        转换为接收器坐标系下的 XYZ (米)
        """
        sr = self.data.get("sr")
        bearing = self.data.get("tb")
        elevation = self.data.get("te")

        if sr is None or bearing is None or elevation is None:
            return None

        b = math.radians(bearing)
        e = math.radians(elevation)

        x = sr * math.cos(e) * math.cos(b)
        y = sr * math.cos(e) * math.sin(b)
        z = sr * math.sin(e)

        return x, y, z

    # --------------------
    def __str__(self):
        return f"USRTH(valid={self.valid}, data={self.data})"


if __name__ == '__main__':
    logging.basicConfig(level=logging.INFO)
    # msg = "$USRTH, 199.1, 160.9, -7.0, 1.5, 109.8, 340.2, -14.5, -1.3, -8.5, -90.0, 180.0, 16, T, T, 1452, CIMU, A, -2, -2,, *36"
    msg = "$USRTH,,,,,,,,21.6,31.2,103.6,346.4,16,T,T,203,CIMU,A,-2,-2,,*05"

    usrth = USRTHMessage(msg)

    logging.info("%s", usrth.to_dict())
    logging.info("XYZ: %s", usrth.get_position_vector())
