from check_tools import check_nmea_checksum


# =======================
# USERR 错误消息解析
# 参考文档：
# https://docs.ceruleansonar.com/c/ethernet-rov-locator/communicating-with-the-rovl/messages-from-rovl-to-host/usduserr-error-message
#
# 格式：
#   $USERR,<message>*hh
#
# <message> 为一段不包含星号和换行的自由文本。
# 官方说明：所有 $USERR 消息都可以安全地忽略。
# 这里仍然做解析，方便在日志 / UI 中显示错误原因。
# =======================
class USERRMessage:
    def __init__(self, raw: str):
        self.raw = raw.strip()
        self.valid = False
        self.message = None

        self.parse()

    def parse(self):
        if not self.raw.startswith("$USERR"):
            return
        if not check_nmea_checksum(self.raw):
            return

        # 去掉校验和，形如 "$USERR,<message>"
        body = self.raw.split("*", 1)[0]
        parts = body.split(",", 1)

        # parts[0] = "$USERR", parts[1] = <message>（可能为空）
        if len(parts) >= 2:
            self.message = parts[1] or ""
        else:
            self.message = ""

        self.valid = True

    def __str__(self):
        return f"USERR(valid={self.valid}, message={self.message!r})"

