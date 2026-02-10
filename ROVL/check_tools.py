# =======================
# NMEA 校验工具
# =======================
def check_nmea_checksum(sentence: str) -> bool:
    try:
        data, checksum = sentence.split("*")
    except ValueError:
        return False

    calc = 0
    for c in data[1:]:
        calc ^= ord(c)

    return f"{calc:02X}" == checksum.upper()