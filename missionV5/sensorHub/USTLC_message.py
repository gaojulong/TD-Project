from check_tools import check_nmea_checksum


# =======================
# USTLC 解析类 ($USTLC Target Location Message)
# 参考文档：
# https://docs.ceruleansonar.com/c/ethernet-rov-locator/communicating-with-the-rovl/messages-from-rovl-to-host/usdustlc-target-location-message
# 格式（文档+示例整理）：
# $USTLC,mv,di,ch,cc,lt,ln,hd,qw,qx,qy,qz,sr,rb,re,tb,te,ta,to,gn,sn,dtg,ts,vi*hh
# =======================
class USTLCMessage:
    """
    解析 Cerulean ROVL 的 $USTLC Target Location Message。

    字段含义（与官方文档一致）：
        mv  : message version         (e.g. 1.3)
        di  : device identifier       {MkII, MkIII, MkV}
        ch  : channel                 {A, B}
        cc  : GNSS compass connected  {T, F}
        lt  : GNSS compass latitude   (blank = no fix / no compass)
        ln  : GNSS compass longitude  (blank = no fix / no compass)
        hd  : GNSS compass heading (NED)
        qw,qx,qy,qz : ROVL 接收平台四元数 (ENU)
        sr  : slant range to ROV
        rb  : relative bearing to ROV
        re  : relative elevation to ROV
        tb  : true bearing to ROV
        te  : true elevation to ROV
        ta  : ROV latitude
        to  : ROV longitude
        gn  : analog AGC gain (dB, 16–82)
        sn  : seconds since last autosync/distance sync (MkII only)
        dtg : UTC "ddmmyy hhmmss.ss"  （仅 -e 版本且 GNSS 有 fix 时非空）
        ts  : time since boot, milliseconds (v1.2+)
        vi  : worst-case input voltage (V, v1.3+)

    注意：Cerulean 可能在末尾追加新字段，因此解析时只关心前面的
    已知字段，多出来的字段会被安全忽略，缺失字段会解析为 None。
    """

    # 根据官方文档整理的字段顺序
    FIELDS = [
        "mv",   # message version
        "di",   # device identifier
        "ch",   # channel
        "cc",   # gnss compass connected
        "lt",   # gnss latitude
        "ln",   # gnss longitude
        "hd",   # gnss heading (NED)
        "qw", "qx", "qy", "qz",  # quaternion (ENU)
        "sr",  # slant range
        "rb",  # relative bearing
        "re",  # relative elevation
        "tb",  # true bearing
        "te",  # true elevation
        "ta",  # rov latitude
        "to",  # rov longitude
        "gn",  # agc gain (dB)
        "sn",  # seconds since last autosync/distance sync (MkII)
        "dtg", # date/time group "ddmmyy hhmmss.ss" (UTC)
        "ts",  # time since boot (ms)
        "vi",  # worst case input voltage (V)
    ]

    def __init__(self, raw: str):
        self.raw = raw
        self.data = {}
        self.valid = False
        self.parse()

    def parse(self):
        """解析原始 $USTLC NMEA 文本到 data 字典。"""
        # 前缀校验
        if not self.raw.startswith("$USTLC"):
            return

        # NMEA 校验和校验
        if not check_nmea_checksum(self.raw):
            return

        # 去掉校验和部分，按逗号拆分
        body = self.raw.split("*", 1)[0]
        parts = body.split(",")[1:]  # 去掉 "$USTLC"

        # 逐字段解析，缺失字段填 None，多余字段忽略
        for i, name in enumerate(self.FIELDS):
            value = parts[i] if i < len(parts) else ""
            self.data[name] = self._convert(name, value)

        self.valid = True

    def _convert(self, field_name: str, v: str):
        """按字段类型做简单转换：空串->None，其它尽量转 float，否则原样字符串。"""
        if v == "":
            return None

        # dtg 明确是 "ddmmyy hhmmss.ss" 字符串，直接返回
        if field_name == "dtg":
            return v

        # 其它字段：能转成 float 就转，转不了就保持字符串
        try:
            return float(v)
        except Exception:
            return v
