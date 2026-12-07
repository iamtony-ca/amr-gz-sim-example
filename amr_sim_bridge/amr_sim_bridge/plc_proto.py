"""Safety PLC (현장 주소·포트는 비공개 문서) TCP 프로토콜 encode/decode (ROS 의존 없음).

근거: ammr_src/.../sick/safety_plc/include/safety_plc/safety_plc_node.hpp, src/safety_plc_node.cpp

- 읽기 요청 10 B : [1]=0xF1, [3]=0x01, 나머지 0
- 쓰기 요청 22 B : SEND_PCK{u16 cmd=0xF200, u16 length[5] (length[0]=0x0A00), u8 data[10]}
                   → byte[0]=0x00, [1]=0xF2, [2]=0x00, [3]=0x0A, data 는 offset 12.
                   data[0] bit0 Narrow, bit1 LidarRestart, bit2 TransRight, bit3 Teaching, bit4 TransLeft
- 응답 60 B     : RCV_PCK{u16 cmd, u16 length[4], u8 data[50]} → [0]=0x00, [1]=0x1F, [2..9]=0, data offset 10
                   비트 b = data[b // 8] 의 bit (b % 8)  (= packet[10 + b//8])
"""

READ_REQ_LEN = 10
WRITE_REQ_LEN = 22
RESP_LEN = 60
RESP_DATA_OFFSET = 10
RESP_DATA_LEN = 50
WRITE_DATA_OFFSET = 12
CMD_READ = 0xF1
CMD_WRITE = 0xF2
RESP_MARK = 0x1F

# PLC_OUT (쓰기 data[0] 비트)
OUT_NARROW = 0
OUT_LIDAR_RESTART = 1
OUT_TRANS_RIGHT = 2
OUT_TEACHING = 3
OUT_TRANS_LEFT = 4

# PLC_IN (AMR_SCARA_2P_FOUP 활성 enum)
BIT = {
    'speed_level1': 32, 'speed_level2': 33, 'speed_level3': 34,
    'encoder_status': 35, 'stand_still': 36, 'monitor_status': 37,
    'ems_front': 40, 'ems_rear': 42, 'bumper': 44, 'reset_press': 47,
    'protective_front': 48, 'protective_rear': 50,
    'warning_front': 52, 'warning_rear': 53,
    'lidar_err_front': 54, 'lidar_err_rear': 55,
    'warning_side': 60, 'warning_top': 61, 'lidar_err_side': 62, 'lidar_err_top': 63,
    'protective_top': 64, 'protective_side': 66,
    'range1': 136, 'range2': 137, 'range3': 138, 'range4': 139,
    'range5': 144, 'range6': 145, 'range7': 146, 'range8': 147,
    'sto': 152, 'driving_sto2': 153, 'manipulator_sto1': 154, 'manipulator_sto2': 155,
    'extra_range1': 160, 'extra_range2': 161, 'extra_range3': 162, 'extra_range4': 163,
    'tp_use': 240, 'teach_mode': 241, 'repeat_mode': 242,
}
# 메시지에는 있으나 ReadStatus()가 채우지 않는 필드 (항상 0): lidar_restart_input, foup_detect

# 정상 상태에서 1 인 비트 (아키텍처 계약 8.3)
DEFAULT_ONE_BITS = (35, 37, 40, 42, 44, 48, 50, 52, 53, 60, 61, 64, 66, 152, 153, 154, 155)

# range 비트: B2(137)=range2, C2(139)=range4, D2(145)=range6, E2(147)=range8
RANGE_BITS = (137, 139, 145, 147)
RANGE_NARROW = (1, 1, 1, 0)
RANGE_TRANS = (1, 1, 1, 1)
RANGE_DEFAULT = (0, 0, 0, 1)


def get_bit(data, bit):
    return (data[bit // 8] >> (bit % 8)) & 1


def set_bit(data, bit, value):
    if value:
        data[bit // 8] |= (1 << (bit % 8))
    else:
        data[bit // 8] &= ~(1 << (bit % 8)) & 0xFF


def make_read_request():
    b = bytearray(READ_REQ_LEN)
    b[1] = CMD_READ
    b[3] = 0x01
    return bytes(b)


def make_write_request(out_byte0, extra=b''):
    b = bytearray(WRITE_REQ_LEN)
    b[0] = 0x00
    b[1] = CMD_WRITE
    b[2] = 0x00
    b[3] = 0x0A
    b[WRITE_DATA_OFFSET] = out_byte0 & 0xFF
    for i, v in enumerate(extra[:9]):
        b[WRITE_DATA_OFFSET + 1 + i] = v
    return bytes(b)


def range_bits_for_output(out_byte0):
    """쓰기 data[0] → (B2, C2, D2, E2). Narrow 우선, 다음 Trans, 그 외 기본."""
    if out_byte0 & (1 << OUT_NARROW):
        return RANGE_NARROW
    if out_byte0 & ((1 << OUT_TRANS_RIGHT) | (1 << OUT_TRANS_LEFT)):
        return RANGE_TRANS
    return RANGE_DEFAULT


def build_status_data(out_byte0=0, stand_still=True, overrides=None, extra_one_bits=(), extra_zero_bits=()):
    """50 B 상태 data. overrides: {필드이름: bool} (BIT 키)."""
    data = bytearray(RESP_DATA_LEN)
    for b in DEFAULT_ONE_BITS:
        set_bit(data, b, 1)
    set_bit(data, BIT['stand_still'], 1 if stand_still else 0)
    for b, v in zip(RANGE_BITS, range_bits_for_output(out_byte0)):
        set_bit(data, b, v)
    if out_byte0 & (1 << OUT_LIDAR_RESTART):
        pass  # 실 PLC 의 lidar restart 입력 반영 비트는 미확인 → 표현하지 않는다
    for name, v in (overrides or {}).items():
        if name in BIT:
            set_bit(data, BIT[name], 1 if v else 0)
    for b in extra_one_bits:
        if 0 <= b < RESP_DATA_LEN * 8:
            set_bit(data, b, 1)
    for b in extra_zero_bits:
        if 0 <= b < RESP_DATA_LEN * 8:
            set_bit(data, b, 0)
    return data


def make_response(data):
    assert len(data) == RESP_DATA_LEN
    pkt = bytearray(RESP_LEN)
    pkt[0] = 0x00
    pkt[1] = RESP_MARK
    pkt[RESP_DATA_OFFSET:RESP_DATA_OFFSET + RESP_DATA_LEN] = data
    return bytes(pkt)


def decode_response(pkt):
    """60 B 응답 → {필드: bool} (필드 safety_plc ReadStatus 와 같은 매핑)."""
    if len(pkt) < RESP_LEN or pkt[1] != RESP_MARK:
        raise ValueError('not a PLC response')
    data = pkt[RESP_DATA_OFFSET:RESP_DATA_OFFSET + RESP_DATA_LEN]
    return {k: bool(get_bit(data, b)) for k, b in BIT.items()}


class StreamParser:
    """TCP 바이트 스트림을 요청 단위로 자른다.

    feed(bytes) → [('read', pkt) | ('write', pkt) | ('junk', bytes)]
    byte[1] 로 종류를 판단한다(필드 노드와 Windows 모두 같은 형식).
    """

    def __init__(self):
        self.buf = bytearray()

    def feed(self, chunk):
        self.buf += chunk
        out = []
        while len(self.buf) >= 2:
            kind = self.buf[1]
            if kind == CMD_READ:
                if len(self.buf) < READ_REQ_LEN:
                    break
                out.append(('read', bytes(self.buf[:READ_REQ_LEN])))
                del self.buf[:READ_REQ_LEN]
            elif kind == CMD_WRITE:
                if len(self.buf) < WRITE_REQ_LEN:
                    break
                out.append(('write', bytes(self.buf[:WRITE_REQ_LEN])))
                del self.buf[:WRITE_REQ_LEN]
            else:
                # 재동기화: 1 B 버린다
                out.append(('junk', bytes(self.buf[:1])))
                del self.buf[:1]
        return out


# SetArea.srv input → 필드 safety_plc set_area() 동작 (plc_mode:=topic 용 재현)
#   0 SetNarrow(bit0=1) 1 ClearNarrow(bit0=0) 2 SetTransLeft(bit4=1) 3 SetTransRight(bit2=1)
#   4 ClearTrans(bit2=bit4=0) 5 RestartLidar(bit1=1) 6 ClearRestartLidar(bit1=0)
def apply_set_area(out_byte0, req):
    o = out_byte0
    if req == 0:
        o |= 1 << OUT_NARROW
    elif req == 1:
        o &= ~(1 << OUT_NARROW)
    elif req == 2:
        o |= 1 << OUT_TRANS_LEFT
    elif req == 3:
        o |= 1 << OUT_TRANS_RIGHT
    elif req == 4:
        o &= ~((1 << OUT_TRANS_RIGHT) | (1 << OUT_TRANS_LEFT))
    elif req == 5:
        o |= 1 << OUT_LIDAR_RESTART
    elif req == 6:
        o &= ~(1 << OUT_LIDAR_RESTART)
    return o & 0xFF
