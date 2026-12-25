"""Jetson <-> STM32 USB CDC frame protocol.

Frame: AA 55 | id | seq | len | payload[len] | xor
xor = id ^ seq ^ len ^ payload[0] ^ ... ^ payload[len-1]
All multi-byte fields are little-endian.
"""

from dataclasses import dataclass
import struct

SOF0 = 0xAA
SOF1 = 0x55
MAX_PAYLOAD = 64

ID_HOST_HEARTBEAT = 0x01
ID_UNIFIED_CMD = 0x10
ID_HOST_HELLO = 0x11
ID_MCU_STATE = 0x81
ID_MCU_HEARTBEAT = 0x82
ID_WHEEL_STATE = 0x83
ID_IMU_STATE = 0x84
ID_ODOM_STATE = 0x85
ID_GIMBAL_STATE = 0x86
ID_ROLL_DEBUG = 0x87

# 与固件 User/Communication/legacy/legacy_proto.h 保持同步
PROTOCOL_VERSION = 1

# 统一模式表（与遥控器共用，固件 behavior 层映射到总模式）
HOST_MODE_STOP = 0
HOST_MODE_FOLLOW = 1
HOST_MODE_TRANSLATE = HOST_MODE_FOLLOW  # 兼容旧名
HOST_MODE_SPIN = 2
HOST_MODE_HOLD = 3    # 驻守：AUTO_SENTINEL（小 yaw 扫描）+ 底盘小陀螺（需 roll 已抬起）
HOST_MODE_CRUISE = 4  # 巡航：底盘只平移（锁航向）+ 大 yaw 由主机角速度驱动（需 roll 已抬起）
HOST_MODE_TUNNEL = 5  # 过洞：roll 下放并保持，大 yaw 锁安全角，底盘平移 + 航向保持
HOST_MODE_TUNNEL_ALIGN = 6  # 洞对准：roll 下放并保持，底盘平移 + 主机角速度旋转对准
HOST_MODE_TUNNEL_EXIT = 7   # 出洞过渡：主动锁 yaw、禁止平移，允许抬 roll

# 上位机控制帧（UnifiedCmd）使用的模式计数字段含义：
#   vx_mm_s / vy_mm_s : 底盘平移（车体系）
#   wz_mdeg_s         : 展开态大 yaw 角速度；收起态固件忽略
#   chassis_mode      : HOST_MODE_*
#   chassis_status    : bit0 VALID / bit1 MOTION_ENABLE / bit2 HOST_ONLY

# Keep these layouts in sync with
# stm32_ws/legacy/Component/Communication/Src/communication_usb.h.
UNIFIED_CMD_FMT = '<iiHiiiiHBiiQ'
MCU_STATE_FMT = '<I8fBBH'
MCU_HEARTBEAT_FMT = '<IBBH'
WHEEL_STATE_FMT = '<IBBHH4f4f4B4B4h'
IMU_STATE_FMT = '<I3f3ff4fiBBI'
# u32 ts, f32 x/y/yaw/gyro/vx/vy, u32 odom_seq, u16 age_ms, u8 valid, u8 rsv
ODOM_STATE_FMT = '<I6fIHBB'
# u16 version, u16 caps, u32 seq
HOST_HELLO_FMT = '<HHI'
# u32 ts, i32 enc_yaw_udeg, i32 yaw_rate_mdeg_s, i32 pitch_udeg, u8 mode, u8 flags, u16 rsv
GIMBAL_STATE_FMT = '<IiiiBBH'
# u32 ts, i32 roll_pos/set/vel/tor/yaw, u16 flags, u8 state, u8 mode, u32 rsv
ROLL_DEBUG_FMT = '<IiiiiiHBBI'

UNIFIED_CMD_LEN = struct.calcsize(UNIFIED_CMD_FMT)
MCU_STATE_LEN = struct.calcsize(MCU_STATE_FMT)
MCU_HEARTBEAT_LEN = struct.calcsize(MCU_HEARTBEAT_FMT)
WHEEL_STATE_LEN = struct.calcsize(WHEEL_STATE_FMT)
IMU_STATE_LEN = struct.calcsize(IMU_STATE_FMT)
ODOM_STATE_LEN = struct.calcsize(ODOM_STATE_FMT)
HOST_HELLO_LEN = struct.calcsize(HOST_HELLO_FMT)
GIMBAL_STATE_LEN = struct.calcsize(GIMBAL_STATE_FMT)

assert UNIFIED_CMD_LEN == 45
assert MCU_STATE_LEN == 40
assert MCU_HEARTBEAT_LEN == 8
assert WHEEL_STATE_LEN == 58
assert IMU_STATE_LEN == 58
assert ODOM_STATE_LEN == 36
assert HOST_HELLO_LEN == 8
assert GIMBAL_STATE_LEN == 20
ROLL_DEBUG_LEN = struct.calcsize(ROLL_DEBUG_FMT)
assert ROLL_DEBUG_LEN == 32

# UnifiedCmd gimbal_status bits
CMD_GIMBAL_ROLL_TOGGLE = 0x0002  # bit1：切换 roll 抬起/收起（上升沿；bit0 留给视觉）

# UnifiedCmd chassis_status bits (must match communication_usb.h).
CMD_VALID = 0x0001
CMD_MOTION_ENABLE = 0x0002
CMD_HOST_ONLY = 0x0004

# 0x81 status 位（与固件 legacy_proto.h 一致）
STATE_HOST_ONLINE = 0x0001
STATE_INS_OK = 0x0002
STATE_GIMBAL_FB_OK = 0x0008
STATE_RC_ONLINE = 0x0010
STATE_RC_OVERRIDE = 0x0020
STATE_STOWED = 0x0040
STATE_RC_PRESENT = 0x0004  # 真实遥控在位（SBUS 帧新鲜）
STATE_TAKEOVER_PENDING = 0x0080  # 遥控已接管，正在等主机动作完成

# 0x86 flags 位
GIMBAL_FLAG_ENCODER_OK = 0x01
GIMBAL_FLAG_LIFTED = 0x02
GIMBAL_FLAG_HOST_ACTIVE = 0x04


@dataclass(frozen=True)
class Frame:
    msg_id: int
    seq: int
    payload: bytes


@dataclass
class ZeroUnifiedCmd:
    """Fail-safe command used when no fresh UnifiedCmd is available."""

    delta_yaw_udeg: int = 0
    delta_pitch_udeg: int = 0
    gimbal_status: int = 0
    vx_mm_s: int = 0
    vy_mm_s: int = 0
    wz_mdeg_s: int = 0
    chassis_mode: int = 0
    chassis_status: int = 0
    fire_on: bool = False
    fire_mode: int = 0
    burst_count: int = 0
    host_ts_ns: int = 0


def xor_checksum(msg_id, seq, payload):
    value = (msg_id ^ seq ^ len(payload)) & 0xFF
    for byte in payload:
        value ^= byte
    return value


def encode_frame(msg_id, seq, payload):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f'payload too long: {len(payload)}')
    return bytes((SOF0, SOF1, msg_id & 0xFF, seq & 0xFF, len(payload))) + payload + bytes(
        (xor_checksum(msg_id, seq, payload),)
    )


def encode_host_heartbeat(seq, mode=3, flags=0):
    payload = struct.pack('<BB', mode & 0xFF, flags & 0xFF)
    return encode_frame(ID_HOST_HEARTBEAT, seq, payload)


def encode_host_hello(seq, version=PROTOCOL_VERSION, caps=0):
    payload = struct.pack(HOST_HELLO_FMT, int(version) & 0xFFFF, int(caps) & 0xFFFF,
                          int(seq) & 0xFFFFFFFF)
    return encode_frame(ID_HOST_HELLO, seq, payload)


def encode_unified_cmd(seq, cmd, host_ts_ns=None):
    host_ts = cmd.host_ts_ns if host_ts_ns is None else host_ts_ns
    payload = struct.pack(
        UNIFIED_CMD_FMT,
        int(cmd.delta_yaw_udeg),
        int(cmd.delta_pitch_udeg),
        int(cmd.gimbal_status),
        int(cmd.vx_mm_s),
        int(cmd.vy_mm_s),
        int(cmd.wz_mdeg_s),
        int(cmd.chassis_mode),
        int(cmd.chassis_status),
        1 if cmd.fire_on else 0,
        int(cmd.fire_mode),
        int(cmd.burst_count),
        int(host_ts),
    )
    return encode_frame(ID_UNIFIED_CMD, seq, payload)


def decode_mcu_state(payload):
    if len(payload) != MCU_STATE_LEN:
        raise ValueError(f'mcu state length {len(payload)} != {MCU_STATE_LEN}')
    values = struct.unpack(MCU_STATE_FMT, payload)
    return {
        'mcu_ts_ms': values[0],
        'imu_roll': values[1],
        'imu_pitch': values[2],
        'imu_yaw': values[3],
        'gimbal_yaw': values[4],
        'gimbal_pitch': values[5],
        'vx': values[6],
        'vy': values[7],
        'wz': values[8],
        'mode': values[9],
        'status': values[10],
        'error_flags': values[11],
    }


def decode_wheel_state(payload):
    if len(payload) != WHEEL_STATE_LEN:
        raise ValueError(f'wheel state length {len(payload)} != {WHEEL_STATE_LEN}')
    values = struct.unpack(WHEEL_STATE_FMT, payload)
    return {
        'mcu_ts_ms': values[0],
        'online_mask': values[1],
        'mode': values[2],
        'chassis_status': values[3],
        'fault_flags': values[4],
        'speed_mps': list(values[5:9]),
        'position_rad': list(values[9:13]),
        'temp_mos_c': list(values[13:17]),
        'temp_motor_c': list(values[17:21]),
        # 2026-11-22 起固件把原“力矩 mNm”4×int16 改填电机电流（mA）。
        'current_ma': list(values[21:25]),
    }


def decode_imu_state(payload):
    if len(payload) != IMU_STATE_LEN:
        raise ValueError(f'imu state length {len(payload)} != {IMU_STATE_LEN}')
    values = struct.unpack(IMU_STATE_FMT, payload)
    return {
        'mcu_ts_ms': values[0],
        'gyro': list(values[1:4]),
        'accel': list(values[4:7]),
        'temperature_c': values[7],
        'quat_wxyz': list(values[8:12]),
        'imu_status': values[12],
        'valid_mask': values[13],
        'last_ok_ms': values[15],
    }


def decode_odom_state(payload):
    if len(payload) != ODOM_STATE_LEN:
        raise ValueError(f'odom state length {len(payload)} != {ODOM_STATE_LEN}')
    values = struct.unpack(ODOM_STATE_FMT, payload)
    return {
        'mcu_ts_ms': values[0],
        'x_m': values[1],
        'y_m': values[2],
        'yaw_rad': values[3],
        'gyro_rad_s': values[4],
        'vx_mps': values[5],
        'vy_mps': values[6],
        'odom_seq': values[7],
        'age_ms': values[8],
        'valid': bool(values[9]),
    }


def decode_gimbal_state(payload):
    if len(payload) != GIMBAL_STATE_LEN:
        raise ValueError(f'gimbal state length {len(payload)} != {GIMBAL_STATE_LEN}')
    ts, enc_yaw, yaw_rate, pitch, mode, flags, _rsv = struct.unpack(GIMBAL_STATE_FMT, payload)
    return {
        'mcu_ts_ms': ts,
        'enc_yaw_udeg': enc_yaw,
        'yaw_rate_mdeg_s': yaw_rate,
        'pitch_udeg': pitch,
        'mode': mode,
        'flags': flags,
        'lifted': bool(flags & GIMBAL_FLAG_LIFTED),
        'host_active': bool(flags & GIMBAL_FLAG_HOST_ACTIVE),
    }


def decode_roll_debug(payload):
    if len(payload) != ROLL_DEBUG_LEN:
        raise ValueError(f'roll debug length {len(payload)} != {ROLL_DEBUG_LEN}')
    ts, pos, setpoint, vel, tor, yaw, flags, state, mode, _rsv = struct.unpack(
        ROLL_DEBUG_FMT, payload)
    return {
        'mcu_ts_ms': ts,
        'roll_pos_udeg': pos,
        'roll_set_udeg': setpoint,
        'roll_vel_mdeg_s': vel,
        'roll_tor_mnm': tor,
        'yaw_pos_udeg': yaw,
        'flags': flags,
        'motor_state': state,
        'motor_mode': mode,
    }


def decode_mcu_heartbeat(payload):
    if len(payload) != MCU_HEARTBEAT_LEN:
        raise ValueError(f'mcu heartbeat length {len(payload)} != {MCU_HEARTBEAT_LEN}')
    ts, mode, status, error_flags = struct.unpack(MCU_HEARTBEAT_FMT, payload)
    return {
        'mcu_ts_ms': ts,
        'mode': mode,
        'status': status,
        'error_flags': error_flags,
    }


class FrameParser:
    """Incremental parser; feed arbitrary byte chunks and get complete frames."""

    def __init__(self):
        self._buffer = bytearray()
        self.errors = 0

    def feed(self, data):
        if data:
            self._buffer.extend(data)

        frames = []
        while True:
            # Drop bytes until a possible start-of-frame.
            while self._buffer and self._buffer[0] != SOF0:
                del self._buffer[0]
            if len(self._buffer) < 5:
                break
            if self._buffer[1] != SOF1:
                del self._buffer[0]
                continue

            msg_id = self._buffer[2]
            seq = self._buffer[3]
            length = self._buffer[4]
            if length > MAX_PAYLOAD:
                self.errors += 1
                del self._buffer[0]
                continue

            total = 6 + length
            if len(self._buffer) < total:
                break

            payload = bytes(self._buffer[5:5 + length])
            checksum = self._buffer[5 + length]
            if checksum != xor_checksum(msg_id, seq, payload):
                self.errors += 1
                del self._buffer[0]
                continue

            frames.append(Frame(msg_id, seq, payload))
            del self._buffer[:total]

        return frames
