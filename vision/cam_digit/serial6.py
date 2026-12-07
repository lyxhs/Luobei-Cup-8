# serial6.py - 串口帧格式（纯逻辑，不依赖 maix，电脑上可直接跑测试）
#
# 协议（电控给的 1.docx 第五节）：
#   帧 = AA 55 | 长度 | 命令 | 数据 | CRC8，固定 6 字节
#   红绿灯和路线都只有 1 个数据字节，所以长度恒为 01
#   CRC8：多项式 0x07、初值 0x00，只算「长度 + 命令 + 数据」，不含帧头 AA 55
#   电控每 500ms 收一帧；没有灯要发数据 00，不能停发

HDR = 0xAA
HDR2 = 0x55
CMD_LIGHT = 0x22
CMD_ROUTE = 0x23

LIGHT_FRAME = {"RED": 0x01, "GREEN": 0x02, "YELLOW": 0x03}
ROUTE_FRAME = {"1": 0x01, "2": 0x02, "3": 0x03}


def crc8(data):
    crc = 0x00
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def build_frame(cmd, data):
    body = bytes([0x01, cmd & 0xFF, data & 0xFF])
    return bytes([HDR, HDR2]) + body + bytes([crc8(body)])


def light_frame(light):
    return build_frame(CMD_LIGHT, LIGHT_FRAME.get(light, 0x00))


def route_frame(digit):
    return build_frame(CMD_ROUTE, ROUTE_FRAME.get(str(digit), 0x00))
