# serial6.py - 串口帧（纯逻辑，不依赖 maix）
# 帧 = AA 55 | 长度(01) | 命令 | 数据 | CRC8，共 6 字节
# CMD 0x22 灯(00 无 / 01 红 / 02 绿 / 03 黄)，CMD 0x23 路线(01/02/03)
# CRC8：多项式 0x07、初值 0x00，只算长度+命令+数据，不含帧头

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
